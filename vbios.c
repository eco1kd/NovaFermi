// SPDX-License-Identifier: GPL-2.0
#include <linux/ctype.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

#define NV_BIT_SIGNATURE_LEN 6
static const u8 nv_bit_signature[NV_BIT_SIGNATURE_LEN] = {0xFF, 0xB8, 'B',
                                                          'I',  'T',  0x00};

struct nv_bit_header {
  u16 bcd_version;
  u8 header_size;
  u8 token_size;
  u8 token_count;
  u8 checksum;
};

/* Table dumps are useful when bring-up debugging a VBIOS; they are off by
 * default so a normal probe does not print every table as hex. */
static bool nv_fermi_dump_tables;
module_param_named(dump_tables, nv_fermi_dump_tables, bool, 0444);
MODULE_PARM_DESC(dump_tables,
                 "Print the raw BIT/DCB/CCB/GPIO tables at probe time "
                 "(default: false)");

#define NV_BIT_MIN_HEADER_SIZE (NV_BIT_SIGNATURE_LEN + 6)
#define NV_BIT_MIN_TOKEN_SIZE 6

int nv_fermi_read_vbios(struct nv_fermi_priv *priv) {
  struct pci_dev *pdev = priv->pdev;
  void __iomem *rom;
  size_t rom_size;

  rom = pci_map_rom(pdev, &rom_size);
  if (!rom || !rom_size) {
    pr_err(DRV_NAME ": failed to map the expansion ROM (VBIOS)\n");
    if (rom)
      pci_unmap_rom(pdev, rom);
    return -ENODEV;
  }

  priv->vbios = kmalloc(rom_size, GFP_KERNEL);
  if (!priv->vbios) {
    pci_unmap_rom(pdev, rom);
    return -ENOMEM;
  }

  memcpy_fromio(priv->vbios, rom, rom_size);
  priv->vbios_len = rom_size;

  pci_unmap_rom(pdev, rom);

  if (priv->vbios_len < 2 || priv->vbios[0] != 0x55 || priv->vbios[1] != 0xAA) {
    pr_warn(DRV_NAME
            ": VBIOS signature 0x55 0xAA not found (got 0x%02x 0x%02x) -- ROM "
            "may not be directly accessible without an ACPI/legacy fallback\n",
            priv->vbios_len >= 1 ? priv->vbios[0] : 0,
            priv->vbios_len >= 2 ? priv->vbios[1] : 0);
    kfree(priv->vbios);
    priv->vbios = NULL;
    priv->vbios_len = 0;
    return -EINVAL;
  }

  pr_info(DRV_NAME ": VBIOS read, size=%zu bytes, signature valid\n",
          priv->vbios_len);
  return 0;
}

static int nv_fermi_find_bit(struct nv_fermi_priv *priv, size_t *out_off) {
  size_t i;

  if (priv->vbios_len < NV_BIT_SIGNATURE_LEN)
    return -ENOENT;

  for (i = 0; i <= priv->vbios_len - NV_BIT_SIGNATURE_LEN; i++) {
    if (memcmp(priv->vbios + i, nv_bit_signature, NV_BIT_SIGNATURE_LEN) == 0) {
      *out_off = i;
      return 0;
    }
  }
  return -ENOENT;
}

static int nv_fermi_parse_bit_header(struct nv_fermi_priv *priv,
                                     size_t bit_sig_off,
                                     struct nv_bit_header *hdr,
                                     size_t *tokens_off) {
  const u8 *p;
  u8 sum = 0;
  size_t i;

  /* Bounds check first: the pointer is only formed once the fixed header
   * is known to lie inside the VBIOS image. */
  if (bit_sig_off + NV_BIT_SIGNATURE_LEN + 6 > priv->vbios_len)
    return -EINVAL;
  p = priv->vbios + bit_sig_off + NV_BIT_SIGNATURE_LEN;

  hdr->bcd_version = p[0] | (p[1] << 8);
  hdr->header_size = p[2];
  hdr->token_size = p[3];
  hdr->token_count = p[4];
  hdr->checksum = p[5];

  if (hdr->header_size < NV_BIT_MIN_HEADER_SIZE) {
    pr_err(DRV_NAME ": BIT header_size=%u is below the minimum of %u -- "
                    "corrupted image or unknown format\n",
           hdr->header_size, NV_BIT_MIN_HEADER_SIZE);
    return -EINVAL;
  }
  if (hdr->token_size < NV_BIT_MIN_TOKEN_SIZE) {
    pr_err(DRV_NAME ": BIT token_size=%u is below the minimum of %u -- "
                    "corrupted image or unknown format\n",
           hdr->token_size, NV_BIT_MIN_TOKEN_SIZE);
    return -EINVAL;
  }
  if (bit_sig_off + hdr->header_size > priv->vbios_len) {
    pr_err(DRV_NAME
           ": BIT header_size=%u runs past the end of the VBIOS (len=%zu)\n",
           hdr->header_size, priv->vbios_len);
    return -EINVAL;
  }

  for (i = 0; i < hdr->header_size; i++)
    sum += priv->vbios[bit_sig_off + i];
  if (sum != 0) {
    /* A bad header checksum means the table directory cannot be trusted:
     * every token offset read from it would be a guess. */
    pr_err(DRV_NAME ": BIT header checksum does not add up (sum=0x%02x, "
                    "expected 0x00) -- data is corrupted\n", sum);
    return -EINVAL;
  }

  *tokens_off = bit_sig_off + hdr->header_size;
  return 0;
}

int nv_fermi_bit_find(struct nv_fermi_priv *priv, u8 id,
                      struct nv_bit_token *out) {
  struct nv_bit_header hdr;
  size_t bit_off;
  size_t tokens_off;
  int i;

  if (nv_fermi_find_bit(priv, &bit_off)) {
    pr_err(DRV_NAME ": BIT signature not found in VBIOS\n");
    return -ENOENT;
  }

  if (nv_fermi_parse_bit_header(priv, bit_off, &hdr, &tokens_off))
    return -EINVAL;

  pr_debug(DRV_NAME ": BIT found at offset 0x%04zx, version=%u.%u, "
                    "header_size=%u token_size=%u token_count=%u\n",
           bit_off, hdr.bcd_version >> 8, hdr.bcd_version & 0xff,
           hdr.header_size, hdr.token_size, hdr.token_count);

  for (i = 0; i < hdr.token_count; i++) {
    size_t off = tokens_off + (size_t)i * hdr.token_size;
    const u8 *t;

    if (off + NV_BIT_MIN_TOKEN_SIZE > priv->vbios_len) {
      pr_warn(DRV_NAME
              ": token[%d] runs past the end of the VBIOS, stopping the scan\n",
              i);
      break;
    }
    t = priv->vbios + off;

    /* Called for every token lookup (PLL search, PERF, voltage, DRAM...):
     * debug level so a normal probe does not dump the directory N times. */
    pr_debug(DRV_NAME ":   BIT token[%d]: id='%c' (0x%02x) version=%u "
                      "length=%u offset=0x%04x\n",
             i, isprint(t[0]) ? t[0] : '?', t[0], t[1], t[2] | (t[3] << 8),
             t[4] | (t[5] << 8));

    if (t[0] == id) {
      out->id = t[0];
      out->version = t[1];
      out->length = t[2] | (t[3] << 8);
      out->offset = t[4] | (t[5] << 8);
      return 0;
    }
  }

  return -ENOENT;
}

/* Validate a DCB header candidate. The signature is mandatory: a pointer to
 * bytes that merely look like a header is not a DCB. Versions 0x30..0x41
 * share the layout used below (signature at +6, GPIO table at +10); older
 * and newer ones have a different layout and are refused. */
static int nv_fermi_dcb_validate(struct nv_fermi_priv *priv, u16 off) {
  u8 version, header_len;

  if (!off)
    return -ENOENT;
  if ((size_t)off + 10 > priv->vbios_len)
    return -EINVAL;
  if (nv_bios_u32(priv, (size_t)off + 6) != NV_DCB_SIGNATURE)
    return -EBADMSG;

  version = nv_bios_u8(priv, off);
  if (version < 0x30 || version > 0x41)
    return -EOPNOTSUPP;

  header_len = nv_bios_u8(priv, (size_t)off + 1);
  if (header_len < 10 || (size_t)off + header_len > priv->vbios_len)
    return -EINVAL;
  return 0;
}

static void nv_fermi_scan_dcb_candidates(struct nv_fermi_priv *priv,
                                         struct nv_bit_token *bit_i) {
  size_t i;
  size_t dump_len = min_t(size_t, (size_t)bit_i->length, 64);

  pr_info(DRV_NAME ": BIT 'i' token: version=%u length=%u offset=0x%04x\n",
          bit_i->version, bit_i->length, bit_i->offset);

  if (nv_fermi_dump_tables && (size_t)bit_i->offset + dump_len <= priv->vbios_len) {
    pr_info(DRV_NAME ": BIT 'i' table raw dump (%zu bytes at 0x%04x):\n",
            dump_len, bit_i->offset);
    print_hex_dump(KERN_INFO, DRV_NAME ": bit_i ", DUMP_PREFIX_OFFSET, 16, 1,
                   priv->vbios + bit_i->offset, dump_len, false);
  }

  for (i = 0; i + 2 <= dump_len; i += 2) {
    size_t off = bit_i->offset + i;
    u16 candidate;

    if (off + 2 > priv->vbios_len)
      break;
    candidate = priv->vbios[off] | (priv->vbios[off + 1] << 8);

    if (!candidate || (size_t)candidate + 4 > priv->vbios_len)
      continue;

    /* A1: the candidate scan is debug output; the header bytes are read
     * straight from the VBIOS buffer (candidate + 4 was bounds checked
     * above), so there is no unused pointer variable. */
    pr_debug(DRV_NAME ": candidate @ bit_i+0x%02zx -> 0x%04x: version=0x%02x "
                     "header_len=%u entry_count=%u entry_len=%u %s\n",
             i, candidate, priv->vbios[candidate],
             priv->vbios[candidate + 1], priv->vbios[candidate + 2],
             priv->vbios[candidate + 3],
             nv_fermi_dcb_validate(priv, candidate) ? "" : "VALID DCB");
  }
}

int nv_fermi_parse_dcb(struct nv_fermi_priv *priv, struct nv_dcb_header *dcb) {
  struct nv_bit_token bit_i;
  u16 dcb_off;
  int ret;
  const u8 *p;

  /* The DCB pointer lives at the fixed VBIOS offset 0x36 on every NV05+
   * board; this is the only location the VBIOS format defines. */
  dcb_off = nv_bios_u16(priv, 0x36);
  ret = nv_fermi_dcb_validate(priv, dcb_off);
  pr_info(DRV_NAME ": DCB pointer at 0x36: 0x%04x (%s, %d)\n", dcb_off,
          ret ? "rejected" : "signature valid", ret);

  /* BIT 'i' is the BIOS information token, not a DCB pointer. Its first word
   * is only tried when 0x36 is unusable, and only the same signature check
   * can make it acceptable. */
  if (nv_fermi_bit_find(priv, 'i', &bit_i) == 0) {
    nv_fermi_scan_dcb_candidates(priv, &bit_i);

    if (ret && bit_i.length >= 2) {
      u16 alt = nv_bios_u16(priv, bit_i.offset);

      if (!nv_fermi_dcb_validate(priv, alt)) {
        pr_warn(DRV_NAME ": DCB pointer at 0x36 is unusable, using the "
                         "signature-verified table at 0x%04x from BIT 'i'\n",
                alt);
        dcb_off = alt;
        ret = 0;
      }
    }
  }

  if (ret) {
    pr_err(DRV_NAME ": no DCB with a valid signature (0x%08x) found (%d)\n",
           NV_DCB_SIGNATURE, ret);
    return ret;
  }

  p = priv->vbios + dcb_off;
  dcb->offset = dcb_off;
  dcb->version = p[0];
  dcb->header_len = p[1];
  dcb->entry_count = p[2];
  dcb->entry_len = p[3];

  pr_info(DRV_NAME ": DCB at offset 0x%04x: version=0x%02x header_len=%u "
                   "entry_count=%u entry_len=%u\n",
          dcb->offset, dcb->version, dcb->header_len, dcb->entry_count,
          dcb->entry_len);

  if (nv_fermi_dump_tables &&
      (size_t)dcb_off + dcb->header_len <= priv->vbios_len) {
    pr_info(DRV_NAME ": DCB header raw dump (%u bytes):\n", dcb->header_len);
    print_hex_dump(KERN_INFO, DRV_NAME ": dcb_hdr ", DUMP_PREFIX_OFFSET, 16, 1,
                   p, dcb->header_len, false);
  }

  dcb->i2c_table_off = p[4] | (p[5] << 8);

  pr_info(DRV_NAME ": DCB i2c_table_off=0x%04x (confirmed)\n",
          dcb->i2c_table_off);

  /* O2: the bounds check and the warning belong to the dump only; a valid
   * table inside the VBIOS must not produce a message. */
  if (!nv_fermi_dump_tables)
    ;
  else if ((size_t)dcb->i2c_table_off + 4 <= priv->vbios_len) {
    const u8 *ip = priv->vbios + dcb->i2c_table_off;
    u8 i_header_len = ip[1];
    u8 i_entry_count = ip[2];
    u8 i_entry_len = ip[3];
    size_t i_full_len =
        (size_t)i_header_len + (size_t)i_entry_count * i_entry_len;

    if ((size_t)dcb->i2c_table_off + i_full_len <= priv->vbios_len) {
      pr_info(DRV_NAME ": I2C table raw dump (%zu bytes at 0x%04x, "
                       "entry_count=%u entry_len=%u):\n",
              i_full_len, dcb->i2c_table_off, i_entry_count, i_entry_len);
      print_hex_dump(KERN_INFO, DRV_NAME ": i2c_tbl ", DUMP_PREFIX_OFFSET, 16,
                     1, ip, i_full_len, false);
    } else {
      pr_warn(DRV_NAME ": i2c table claims %zu bytes but that runs past the "
                       "VBIOS end, skipping dump\n",
              i_full_len);
    }
  } else if (nv_fermi_dump_tables) {
    pr_warn(DRV_NAME ": i2c_table_off=0x%04x out of bounds, skipping dump\n",
            dcb->i2c_table_off);
  }

  if (dcb->header_len >= 12) {
    dcb->gpio_table_off = p[10] | (p[11] << 8);

    pr_info(DRV_NAME
            ": DCB gpio_table_off=0x%04x (confirmed by NVIDIA DCB 4.0 spec)\n",
            dcb->gpio_table_off);

    if (!nv_fermi_dump_tables)
      ;
    else if ((size_t)dcb->gpio_table_off + 4 <= priv->vbios_len) {
      u8 g_header_len = priv->vbios[dcb->gpio_table_off + 1];
      u8 g_entry_count = priv->vbios[dcb->gpio_table_off + 2];
      u8 g_entry_len = priv->vbios[dcb->gpio_table_off + 3];
      size_t g_full_len =
          (size_t)g_header_len + (size_t)g_entry_count * g_entry_len;

      if ((size_t)dcb->gpio_table_off + g_full_len <= priv->vbios_len) {
        pr_info(DRV_NAME ": GPIO table raw dump (%zu bytes at 0x%04x, "
                         "entry_count=%u entry_len=%u):\n",
                g_full_len, dcb->gpio_table_off, g_entry_count, g_entry_len);
        print_hex_dump(KERN_INFO, DRV_NAME ": gpio_tbl ", DUMP_PREFIX_OFFSET,
                       16, 1, priv->vbios + dcb->gpio_table_off, g_full_len,
                       false);
      }
    } else {
      pr_warn(DRV_NAME ": gpio_table_off=0x%04x out of bounds, skipping dump\n",
              dcb->gpio_table_off);
    }
  } else {
    pr_warn(DRV_NAME
            ": DCB header_len=%u too small to contain gpio_table_off\n",
            dcb->header_len);
  }

  if (dcb->header_len >= 20) {
    dcb->i2c_devices_table_off = p[18] | (p[19] << 8);

    pr_info(DRV_NAME ": DCB i2c_devices_table_off=0x%04x (NVIDIA DCB 4.0 spec, "
                     "separate from CCB)\n",
            dcb->i2c_devices_table_off);

    if (nv_fermi_dump_tables &&
        (size_t)dcb->i2c_devices_table_off + 4 <= priv->vbios_len) {
      const u8 *dp = priv->vbios + dcb->i2c_devices_table_off;
      u8 d_header_len = dp[1];
      u8 d_entry_count = dp[2];
      u8 d_entry_len = dp[3];
      size_t d_full_len =
          (size_t)d_header_len + (size_t)d_entry_count * d_entry_len;

      if ((size_t)dcb->i2c_devices_table_off + d_full_len <= priv->vbios_len) {
        pr_info(DRV_NAME ": I2C Devices table raw dump (%zu bytes at 0x%04x, "
                         "entry_count=%u entry_len=%u):\n",
                d_full_len, dcb->i2c_devices_table_off, d_entry_count,
                d_entry_len);
        print_hex_dump(KERN_INFO, DRV_NAME ": i2c_dev_tbl ", DUMP_PREFIX_OFFSET,
                       16, 1, dp, d_full_len, false);
      }
    }
  }

  if (nv_fermi_dump_tables && dcb->entry_count && dcb->entry_len) {
    size_t entries_off = (size_t)dcb_off + dcb->header_len;
    size_t dump_len = min_t(size_t, (size_t)dcb->entry_count * dcb->entry_len,
                            8u * dcb->entry_len);

    if (entries_off + dump_len <= priv->vbios_len) {
      pr_info(DRV_NAME ": DCB entries raw dump (first %zu bytes out of %u "
                       "entries of %u bytes each):\n",
              dump_len, dcb->entry_count, dcb->entry_len);
      print_hex_dump(KERN_INFO, DRV_NAME ": dcb_ent ", DUMP_PREFIX_OFFSET, 16,
                     1, priv->vbios + entries_off, dump_len, false);
    }
  }

  return 0;
}
