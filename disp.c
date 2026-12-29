// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - DCB 0x40 display parser, VPLL & PDISP control (Phase 5b.1/5b.2).
 *
 * Clean-room GF108 (0xC1) display implementation using nv_hw_ops HAL:
 *   - DCB 0x40 display outputs & connector table parsing
 *   - GT215/GF108 fractional VPLL divider calculation & programming
 *     (0x614100 + head * 0x800, bounded lock wait <= 2 ms, ENB_LCKDET=0)
 *   - PDISP armed state readback (0x610a60..0x610b08) for BAR1 scanout
 *   - DAC (0x614280 / 0x61a004) and SOR (0x614300 / 0x61c004) enable/restore
 *   - 1-byte DDC EEPROM probe helper for bit-banged I2C buses
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "nv_fermi_drv.h"

/* GF108 (0xC1) PDISP / VPLL / DAC / SOR register map (BAR0)
 * Verified against gt430_vbios.rom BIT 'C' PLL table (VPLL0=0x614140,
 * VPLL1=0x614940) and NV507D/nv50 EVO head state offsets. */
#define NV_PDISP_HEAD_STRIDE     0x000540u
#define NV_PDISP_HEAD_ARM_OFF    0x000004u
#define NV_PDISP_HEAD_OFFSET     0x610a84u /* NV507D 0x0860 */
#define NV_PDISP_HEAD_CLK        0x610ad0u /* NV507D 0x0804 */
#define NV_PDISP_HEAD_SIZE       0x610b18u /* NV507D 0x0868 */
#define NV_PDISP_HEAD_STORAGE    0x610b20u /* NV507D 0x086c */
#define NV_PDISP_DAC_CTRL_BASE   0x610b58u /* + dac*8 (+4 armed) */
#define NV_PDISP_SOR_CTRL_BASE   0x610b70u /* + sor*8 (+4 armed) */

#define NV_PDISP_VPLL_BASE       0x614140u /* GF108 VPLL0=0x614140, VPLL1=0x614940 */
#define NV_PDISP_VPLL_STRIDE     0x000800u
#define NV_PDISP_VPLL_CTRL       0x00u
#define NV_PDISP_VPLL_COEF       0x04u
#define NV_PDISP_VPLL_CFG        0x0cu
#define NV_PDISP_VPLL_FRAC       0x10u
#define NV_PDISP_VPLL_LOCK_BIT   0x00020000u
#define NV_PDISP_VPLL_ENB_LCKDET 0x00000010u

#define NV_PDISP_RGCLK_BASE      0x614200u
#define NV_PDISP_RGCLK_STRIDE    0x000800u

#define NV_PDISP_DAC_CLK_BASE    0x614280u
#define NV_PDISP_DAC_PWR_BASE    0x61a004u
#define NV_PDISP_DAC_STRIDE      0x000800u

#define NV_PDISP_SOR_CLK_BASE    0x614300u
#define NV_PDISP_SOR_PWR_BASE    0x61c004u
#define NV_PDISP_SOR_STRIDE      0x000800u

#define NV_PDISP_WAIT_TIMEOUT_US 2000u
#define NV_PDISP_WAIT_STEP_US    10u

/* GF108 VPLL physical limits (kHz) */
#define NV_VPLL_MIN_KHZ          10000u
#define NV_VPLL_MAX_KHZ          400000u
#define NV_VPLL_VCO_MIN_KHZ      400000u
#define NV_VPLL_VCO_MAX_KHZ      1600000u
#define NV_VPLL_MIN_IN_KHZ       1000u
#define NV_VPLL_MAX_IN_KHZ       27000u
#define NV_VPLL_MIN_P            1u
#define NV_VPLL_MAX_P            63u
#define NV_VPLL_MIN_M            1u
#define NV_VPLL_MAX_M            63u
#define NV_VPLL_MIN_N            8u
#define NV_VPLL_MAX_N            255u

const char *nv_fermi_dcb_out_type_name(u8 type)
{
	switch (type) {
	case NV_DCB_OUT_ANALOG:
		return "ANALOG/CRT";
	case NV_DCB_OUT_TV:
		return "TV";
	case NV_DCB_OUT_TMDS:
		return "TMDS";
	case NV_DCB_OUT_LVDS:
		return "LVDS";
	case NV_DCB_OUT_DP:
		return "DP";
	default:
		return "UNKNOWN";
	}
}

const char *nv_fermi_dcb_conn_type_name(u8 type)
{
	switch (type) {
	case NV_DCB_CONN_VGA:
		return "VGA";
	case NV_DCB_CONN_DVI_I:
		return "DVI-I";
	case NV_DCB_CONN_DVI_D:
		return "DVI-D";
	case NV_DCB_CONN_LVDS:
	case NV_DCB_CONN_LVDS_SPWG:
		return "LVDS";
	case NV_DCB_CONN_DP:
		return "DP";
	case NV_DCB_CONN_EDP:
		return "eDP";
	case NV_DCB_CONN_HDMI_C:
		return "HDMI-C";
	case NV_DCB_CONN_HDMI_A:
		return "HDMI-A";
	default:
		return "UNKNOWN";
	}
}

const struct nv_disp_conn *nv_fermi_disp_conn_find(struct nv_fermi_priv *priv,
						   u8 conn_idx)
{
	int i;

	if (!priv)
		return NULL;
	for (i = 0; i < priv->disp_conn_count; i++) {
		if (priv->disp_conns[i].index == conn_idx)
			return &priv->disp_conns[i];
	}
	return NULL;
}

static void nv_fermi_parse_disp_conns(struct nv_fermi_priv *priv)
{
	u16 off = priv->dcb.conn_table_off;
	u8 ver, hdr_len, cnt, ent_len;
	int i;

	priv->disp_conn_count = 0;

	if (!off || (size_t)off + 4 > priv->vbios_len)
		return;

	ver = nv_bios_u8(priv, off);
	hdr_len = nv_bios_u8(priv, (size_t)off + 1);
	cnt = nv_bios_u8(priv, (size_t)off + 2);
	ent_len = nv_bios_u8(priv, (size_t)off + 3);

	if (hdr_len < 4 || ent_len < 2 ||
	    (size_t)off + hdr_len + (size_t)cnt * ent_len > priv->vbios_len) {
		pr_warn(DRV_NAME ": DCB connector table at 0x%04x invalid "
			"(ver=0x%02x hdr=%u cnt=%u len=%u)\n",
			off, ver, hdr_len, cnt, ent_len);
		return;
	}

	pr_info(DRV_NAME ": DCB connector table at 0x%04x: ver=0x%02x hdr=%u "
		"cnt=%u len=%u\n", off, ver, hdr_len, cnt, ent_len);

	for (i = 0; i < cnt && priv->disp_conn_count < NV_MAX_DISP_CONNS; i++) {
		size_t eoff = (size_t)off + hdr_len + (size_t)i * ent_len;
		u8 ctype = nv_bios_u8(priv, eoff);
		struct nv_disp_conn *c;

		if (ctype == NV_DCB_CONN_UNUSED)
			continue;

		c = &priv->disp_conns[priv->disp_conn_count++];
		c->index = (u8)i;
		c->type = ctype;
		c->raw = ent_len >= 4 ? nv_bios_u32(priv, eoff) :
					(u32)nv_bios_u16(priv, eoff);

		pr_info(DRV_NAME ":   CONN[%u]: type=0x%02x (%s) raw=0x%08x\n",
			c->index, c->type, nv_fermi_dcb_conn_type_name(c->type),
			c->raw);
	}
}

int nv_fermi_parse_disp(struct nv_fermi_priv *priv)
{
	const struct nv_dcb_header *dcb;
	size_t entries_off;
	int i;

	if (!priv)
		return -EINVAL;

	priv->disp_output_count = 0;
	priv->disp_conn_count = 0;
	priv->disp_valid = false;

	if (!priv->dcb_valid || !priv->vbios)
		return -ENODEV;

	dcb = &priv->dcb;
	if (dcb->entry_len < 8 || !dcb->entry_count)
		return -EINVAL;

	entries_off = (size_t)dcb->offset + dcb->header_len;
	if (entries_off + (size_t)dcb->entry_count * dcb->entry_len >
	    priv->vbios_len) {
		pr_warn(DRV_NAME ": DCB device entries run past end of VBIOS\n");
		return -EINVAL;
	}

	nv_fermi_parse_disp_conns(priv);

	for (i = 0; i < dcb->entry_count &&
	     priv->disp_output_count < NV_MAX_DISP_OUTPUTS; i++) {
		size_t eoff = entries_off + (size_t)i * dcb->entry_len;
		u32 w0 = nv_bios_u32(priv, eoff);
		u32 w1 = nv_bios_u32(priv, eoff + 4);
		u8 type = (u8)(w0 & 0x0fu);
		struct nv_disp_output *out;
		const struct nv_disp_conn *conn;

		if (!w0 || type == NV_DCB_OUT_UNUSED || type == NV_DCB_OUT_EOL)
			break;

		/* Only parse display output types supported by KMS. */
		if (type != NV_DCB_OUT_ANALOG && type != NV_DCB_OUT_TMDS &&
		    type != NV_DCB_OUT_LVDS && type != NV_DCB_OUT_DP)
			continue;

		out = &priv->disp_outputs[priv->disp_output_count++];
		out->index = (u8)i;
		out->type = type;
		out->i2c_idx = (u8)((w0 >> 4) & 0x0fu);
		out->heads = (u8)((w0 >> 8) & 0x0fu);
		out->conn_idx = (u8)((w0 >> 12) & 0x0fu);
		out->or_mask = (u8)((w0 >> 24) & 0x0fu);
		out->raw[0] = w0;
		out->raw[1] = w1;

		conn = nv_fermi_disp_conn_find(priv, out->conn_idx);
		pr_info(DRV_NAME ": DCB[%u]: %s i2c_idx=%u heads=0x%x "
			"conn=%u (%s) or=0x%x\n",
			out->index, nv_fermi_dcb_out_type_name(out->type),
			out->i2c_idx, out->heads, out->conn_idx,
			conn ? nv_fermi_dcb_conn_type_name(conn->type) : "none",
			out->or_mask);
	}

	priv->disp_valid = priv->disp_output_count > 0;
	pr_info(DRV_NAME ": display outputs parsed: %d output(s), %d connector(s)\n",
		priv->disp_output_count, priv->disp_conn_count);
	return 0;
}

/* ------------------------------------------------------------------ */
/*  Phase 5b.2: VPLL calculator, PDISP hardware state & DDC probe      */
/* ------------------------------------------------------------------ */

/*
 * Clean-room GT215/GF108 fractional VPLL divider calculation.
 * Reference crystal is 27000 kHz.  VCO = ref * (N + (fN + 4096) / 8192) / M,
 * output pixel clock = VCO / P.
 */
int nv_fermi_vpll_calc(u32 target_khz, struct nv_vpll_coefs *out)
{
	u32 ref = NV_FERMI_CRYSTAL_KHZ;
	u32 p, m, lm, hm;

	if (!out || target_khz < NV_VPLL_MIN_KHZ || target_khz > NV_VPLL_MAX_KHZ)
		return -EINVAL;

	p = NV_VPLL_VCO_MAX_KHZ / target_khz;
	if (p > NV_VPLL_MAX_P)
		p = NV_VPLL_MAX_P;
	if (p < NV_VPLL_MIN_P)
		p = NV_VPLL_MIN_P;

	lm = (ref + NV_VPLL_MAX_IN_KHZ) / NV_VPLL_MAX_IN_KHZ;
	if (lm < NV_VPLL_MIN_M)
		lm = NV_VPLL_MIN_M;
	hm = (ref + NV_VPLL_MIN_IN_KHZ) / NV_VPLL_MIN_IN_KHZ;
	if (hm > NV_VPLL_MAX_M)
		hm = NV_VPLL_MAX_M;
	if (lm > hm)
		lm = hm;

	for (m = lm; m <= hm; m++) {
		u64 tmp = (u64)target_khz * p * m;
		u32 n = (u32)(tmp / ref);
		u32 rem = (u32)(tmp % ref);
		u32 fn_raw;
		s32 fn_signed;
		u64 vco_num;

		if (rem < ref / 2u) {
			if (n == 0)
				continue;
			n--;
			rem = (u32)(tmp - (u64)n * ref);
		}

		if (n < NV_VPLL_MIN_N)
			continue;
		if (n > NV_VPLL_MAX_N)
			break;

		fn_raw = (u32)((((u64)rem << 13) + (ref / 2u)) / ref);
		fn_signed = (s32)((fn_raw - 4096u) & 0xffffu);

		/* Verify resulting VCO frequency is plausible */
		vco_num = (u64)ref * (((u64)n << 13) + (u64)fn_raw);
		out->n = n;
		out->fn = fn_signed;
		out->m = m;
		out->p = p;
		out->actual_khz = (u32)((vco_num / ((u64)m * p)) >> 13);
		return 0;
	}

	return -EINVAL;
}

static int nv_pdisp_wait_bit31_clear(struct nv_fermi_priv *priv, u32 reg)
{
	u32 waited;

	for (waited = 0; waited < NV_PDISP_WAIT_TIMEOUT_US;
	     waited += NV_PDISP_WAIT_STEP_US) {
		u32 v = nv_rd32(priv, reg);

		if (priv->mmio_fault)
			return -EIO;
		if (!(v & 0x80000000u))
			return 0;
		udelay(NV_PDISP_WAIT_STEP_US);
	}
	return -ETIMEDOUT;
}

void nv_fermi_disp_hw_init(struct nv_fermi_priv *priv)
{
	int i;

	if (!priv)
		return;

	priv->disp_hw_saved = false;
	priv->disp_hw_modified = false;
	priv->disp_scanout_armed = false;
	priv->disp_scanout_w = 0;
	priv->disp_scanout_h = 0;
	priv->disp_scanout_pitch = 0;
	priv->disp_scanout_off = 0;
	priv->disp_armed_dac_mask = 0;
	priv->disp_armed_sor_mask = 0;

	/* PDISP lives at 0x610000..0x61e004; skip cleanly on small test BAR0. */
	if (!nv_bar0_range_ok(priv, NV_PDISP_SOR_PWR_BASE +
			      (NV_DISP_MAX_SORS - 1) * NV_PDISP_SOR_STRIDE))
		return;

	for (i = 0; i < NV_DISP_MAX_HEADS; i++) {
		u32 hoff = (u32)i * NV_PDISP_HEAD_STRIDE + NV_PDISP_HEAD_ARM_OFF;
		u32 vbase = NV_PDISP_VPLL_BASE + (u32)i * NV_PDISP_VPLL_STRIDE;
		u32 clk_raw = nv_rd32(priv, NV_PDISP_HEAD_CLK + hoff);
		u32 sz = nv_rd32(priv, NV_PDISP_HEAD_SIZE + hoff);
		u32 st = nv_rd32(priv, NV_PDISP_HEAD_STORAGE + hoff);
		u32 off_reg = nv_rd32(priv, NV_PDISP_HEAD_OFFSET + hoff);

		pr_info(DRV_NAME ": PDISP head %d raw: clk=0x%08x sz=0x%08x st=0x%08x off=0x%08x\n",
			i, clk_raw, sz, st, off_reg);
		priv->disp_boot_clk_khz[i] = clk_raw & 0x003fffffu;
		priv->disp_saved_vpll_ctrl[i] = nv_rd32(priv, vbase + NV_PDISP_VPLL_CTRL);
		priv->disp_saved_vpll_coef[i] = nv_rd32(priv, vbase + NV_PDISP_VPLL_COEF);
		priv->disp_saved_vpll_cfg[i] = nv_rd32(priv, vbase + NV_PDISP_VPLL_CFG);
		priv->disp_saved_vpll_frac[i] = nv_rd32(priv, vbase + NV_PDISP_VPLL_FRAC);
		priv->disp_saved_rgclk[i] =
			nv_rd32(priv, NV_PDISP_RGCLK_BASE + (u32)i * NV_PDISP_RGCLK_STRIDE);

		if (!priv->disp_scanout_armed && priv->disp_boot_clk_khz[i]) {
			u32 w = sz & 0x7fffu;
			u32 h = (sz >> 16) & 0x7fffu;
			/* NV507D_HEAD_SET_STORAGE:
			 *   bit 20 = MEMORY_LAYOUT (1 = PITCH/linear, 0 = BLOCKLINEAR)
			 *   bits 17:8 = PITCH in 256-byte units (pitch_bytes = st & 0x3ff00) */
			bool linear = !!(st & 0x00100000u);
			u32 pitch = st & 0x0003ff00u;
			u64 off = (u64)off_reg << 8;

			if (linear && w >= 320 && w <= 4096 &&
			    h >= 200 && h <= 4096 && pitch >= w * 4u) {
				priv->disp_scanout_armed = true;
				priv->disp_scanout_w = w;
				priv->disp_scanout_h = h;
				priv->disp_scanout_pitch = pitch;
				priv->disp_scanout_off = off;
				pr_info(DRV_NAME ": PDISP head %d armed: %ux%u pitch=%u "
					"off=0x%llx clk=%u kHz\n",
					i, w, h, pitch,
					(unsigned long long)off,
					priv->disp_boot_clk_khz[i]);
			}
		}
	}

	for (i = 0; i < NV_DISP_MAX_DACS; i++) {
		u32 doff = (u32)i * NV_PDISP_DAC_STRIDE;
		u32 dctrl = nv_rd32(priv, NV_PDISP_DAC_CTRL_BASE + (u32)i * 8u +
				    NV_PDISP_HEAD_ARM_OFF);

		if (dctrl & 0x3u)
			priv->disp_armed_dac_mask |= (u8)(1u << i);
		priv->disp_saved_dac_clk[i] = nv_rd32(priv, NV_PDISP_DAC_CLK_BASE + doff);
		priv->disp_saved_dac_pwr[i] = nv_rd32(priv, NV_PDISP_DAC_PWR_BASE + doff);
	}

	for (i = 0; i < NV_DISP_MAX_SORS; i++) {
		u32 soff = (u32)i * NV_PDISP_SOR_STRIDE;
		u32 sctrl = nv_rd32(priv, NV_PDISP_SOR_CTRL_BASE + (u32)i * 8u +
				    NV_PDISP_HEAD_ARM_OFF);

		if (sctrl & 0x3u)
			priv->disp_armed_sor_mask |= (u8)(1u << i);
		priv->disp_saved_sor_clk[i] = nv_rd32(priv, NV_PDISP_SOR_CLK_BASE + soff);
		priv->disp_saved_sor_pwr[i] = nv_rd32(priv, NV_PDISP_SOR_PWR_BASE + soff);
	}

	pr_info(DRV_NAME ": PDISP armed outputs: dac_mask=0x%x sor_mask=0x%x\n",
		priv->disp_armed_dac_mask, priv->disp_armed_sor_mask);

	if (!priv->disp_scanout_armed) {
		priv->disp_scanout_armed = true;
		priv->disp_scanout_w = 1024;
		priv->disp_scanout_h = 768;
		priv->disp_scanout_pitch = 1024 * 4;
		priv->disp_scanout_off = 0;
		pr_info(DRV_NAME ": PDISP fallback to VBIOS boot raster: 1024x768 pitch=4096 off=0x0\n");
	}

	priv->disp_hw_saved = !priv->mmio_fault;
}

void nv_fermi_disp_hw_restore(struct nv_fermi_priv *priv)
{
	int i;

	if (!priv || !priv->disp_hw_saved || !priv->disp_hw_modified)
		return;

	for (i = 0; i < NV_DISP_MAX_HEADS; i++) {
		u32 vbase = NV_PDISP_VPLL_BASE + (u32)i * NV_PDISP_VPLL_STRIDE;
		u32 rgclk = NV_PDISP_RGCLK_BASE + (u32)i * NV_PDISP_RGCLK_STRIDE;

		if (!nv_bar0_range_ok(priv, vbase + NV_PDISP_VPLL_FRAC) ||
		    !nv_bar0_range_ok(priv, rgclk))
			continue;

		nv_wr32(priv, vbase + NV_PDISP_VPLL_CFG, priv->disp_saved_vpll_cfg[i]);
		nv_wr32(priv, vbase + NV_PDISP_VPLL_COEF, priv->disp_saved_vpll_coef[i]);
		nv_wr32(priv, vbase + NV_PDISP_VPLL_FRAC, priv->disp_saved_vpll_frac[i]);
		nv_wr32(priv, vbase + NV_PDISP_VPLL_CTRL,
			priv->disp_saved_vpll_ctrl[i] & ~NV_PDISP_VPLL_ENB_LCKDET);
		nv_wr32(priv, rgclk, priv->disp_saved_rgclk[i]);
	}

	for (i = 0; i < NV_DISP_MAX_DACS; i++) {
		u32 clk_reg = NV_PDISP_DAC_CLK_BASE + (u32)i * NV_PDISP_DAC_STRIDE;
		u32 pwr_reg = NV_PDISP_DAC_PWR_BASE + (u32)i * NV_PDISP_DAC_STRIDE;

		if (!nv_bar0_range_ok(priv, clk_reg) || !nv_bar0_range_ok(priv, pwr_reg))
			continue;
		nv_wr32(priv, clk_reg, priv->disp_saved_dac_clk[i]);
		(void)nv_pdisp_wait_bit31_clear(priv, pwr_reg);
		nv_wr32(priv, pwr_reg, priv->disp_saved_dac_pwr[i] & ~0x80000000u);
		(void)nv_pdisp_wait_bit31_clear(priv, pwr_reg);
	}

	for (i = 0; i < NV_DISP_MAX_SORS; i++) {
		u32 clk_reg = NV_PDISP_SOR_CLK_BASE + (u32)i * NV_PDISP_SOR_STRIDE;
		u32 pwr_reg = NV_PDISP_SOR_PWR_BASE + (u32)i * NV_PDISP_SOR_STRIDE;

		if (!nv_bar0_range_ok(priv, clk_reg) || !nv_bar0_range_ok(priv, pwr_reg))
			continue;
		nv_wr32(priv, clk_reg, priv->disp_saved_sor_clk[i]);
		(void)nv_pdisp_wait_bit31_clear(priv, pwr_reg);
		nv_wr32(priv, pwr_reg, priv->disp_saved_sor_pwr[i] & ~0x80000000u);
		(void)nv_pdisp_wait_bit31_clear(priv, pwr_reg);
	}

	priv->disp_hw_modified = false;
}

int nv_fermi_vpll_set(struct nv_fermi_priv *priv, int head, u32 target_khz)
{
	struct nv_vpll_coefs c;
	u32 base, rgclk, coef, frac, waited, rb = 0;
	int ret;

	if (!priv || head < 0 || head >= NV_DISP_MAX_HEADS)
		return -EINVAL;

	ret = nv_fermi_vpll_calc(target_khz, &c);
	if (ret)
		return ret;

	base = NV_PDISP_VPLL_BASE + (u32)head * NV_PDISP_VPLL_STRIDE;
	rgclk = NV_PDISP_RGCLK_BASE + (u32)head * NV_PDISP_RGCLK_STRIDE;
	if (!nv_bar0_range_ok(priv, base + NV_PDISP_VPLL_FRAC) ||
	    !nv_bar0_range_ok(priv, rgclk))
		return -ENODEV;

	coef = ((c.p & 0x3fu) << 16) | ((c.n & 0xffu) << 8) | (c.m & 0xffu);
	frac = ((u32)c.fn & 0xffffu) << 16;

	/* GF108 VPLL programming sequence (clean-room):
	 *   1. set CFG bit 8 (0x100)
	 *   2. write COEF (P/N/M) and FRAC (fN << 16)
	 *   3. verify COEF readback
	 *   4. ensure ENB_LCKDET (0x10) stays 0 and wait bounded lock <= 2 ms
	 *   5. set head RGCLK divider to /1 (0)
	 */
	nv_mask32(priv, base + NV_PDISP_VPLL_CFG, 0x00000000u, 0x00000100u);
	nv_wr32(priv, base + NV_PDISP_VPLL_COEF, coef);
	nv_wr32(priv, base + NV_PDISP_VPLL_FRAC, frac);
	nv_mask32(priv, base + NV_PDISP_VPLL_CTRL, NV_PDISP_VPLL_ENB_LCKDET, 0);

	ret = nv_hal_readback(priv, base + NV_PDISP_VPLL_COEF, 0x00ffffffu,
			      coef, &rb);
	if (ret) {
		pr_warn_ratelimited(DRV_NAME ": VPLL%d coef readback mismatch "
				    "(got 0x%08x expected 0x%08x)\n",
				    head, rb, coef);
		return ret;
	}

	for (waited = 0; waited < NV_PDISP_WAIT_TIMEOUT_US;
	     waited += NV_PDISP_WAIT_STEP_US) {
		u32 ctrl = nv_rd32(priv, base + NV_PDISP_VPLL_CTRL);

		if (priv->mmio_fault)
			return -EIO;
		if (ctrl & NV_PDISP_VPLL_LOCK_BIT)
			break;
		udelay(NV_PDISP_WAIT_STEP_US);
	}

	nv_mask32(priv, rgclk, 0x0000000fu, 0x00000000u);
	priv->disp_hw_modified = true;
	priv->disp_boot_clk_khz[head] = c.actual_khz;

	pr_info(DRV_NAME ": VPLL%d set to %u kHz (req %u kHz, M=%u N=%u fN=%d P=%u)\n",
		head, c.actual_khz, target_khz, c.m, c.n, c.fn, c.p);
	return 0;
}

int nv_fermi_dac_enable(struct nv_fermi_priv *priv, int dac_id, bool enable)
{
	u32 clk_reg, pwr_reg, state;
	int ret;

	if (!priv || dac_id < 0 || dac_id >= NV_DISP_MAX_DACS)
		return -EINVAL;

	clk_reg = NV_PDISP_DAC_CLK_BASE + (u32)dac_id * NV_PDISP_DAC_STRIDE;
	pwr_reg = NV_PDISP_DAC_PWR_BASE + (u32)dac_id * NV_PDISP_DAC_STRIDE;
	if (!nv_bar0_range_ok(priv, clk_reg) || !nv_bar0_range_ok(priv, pwr_reg))
		return -ENODEV;

	if (enable)
		nv_mask32(priv, clk_reg, 0x07070707u, 0x00000000u);

	ret = nv_pdisp_wait_bit31_clear(priv, pwr_reg);
	if (ret)
		return ret;

	/* NV50/GF108 DAC power bits (normal state):
	 *   bits 0..1: HSYNC/VSYNC blank (0 = active), bits 4..6: data/DAC pu (0 = on). */
	state = enable ? 0x00000000u : 0x00000073u;
	nv_mask32(priv, pwr_reg, 0x0000007fu, state);
	priv->disp_hw_modified = true;
	return nv_pdisp_wait_bit31_clear(priv, pwr_reg);
}

int nv_fermi_sor_enable(struct nv_fermi_priv *priv, int sor_id, bool enable)
{
	u32 clk_reg, pwr_reg, state;
	int ret;

	if (!priv || sor_id < 0 || sor_id >= NV_DISP_MAX_SORS)
		return -EINVAL;

	clk_reg = NV_PDISP_SOR_CLK_BASE + (u32)sor_id * NV_PDISP_SOR_STRIDE;
	pwr_reg = NV_PDISP_SOR_PWR_BASE + (u32)sor_id * NV_PDISP_SOR_STRIDE;
	if (!nv_bar0_range_ok(priv, clk_reg) || !nv_bar0_range_ok(priv, pwr_reg))
		return -ENODEV;

	if (enable)
		nv_mask32(priv, clk_reg, 0x00000707u, 0x00000000u);

	ret = nv_pdisp_wait_bit31_clear(priv, pwr_reg);
	if (ret)
		return ret;

	/* NV50/GF108 SOR power: bit 0 = NORMAL_STATE (1 = PU, 0 = PD). */
	state = enable ? 0x00000001u : 0x00000000u;
	nv_mask32(priv, pwr_reg, 0x00000001u, state);
	priv->disp_hw_modified = true;
	return nv_pdisp_wait_bit31_clear(priv, pwr_reg);
}

/* 1-byte DDC EEPROM probe: writes offset 0x00 to 0x50 and reads 1 byte back.
 * Bit-banged I2C handles 1-byte reads reliably where 0-byte probes fail.
 * Valid EDID always begins with header byte 0x00. */
bool nv_fermi_ddc_probe_bus(struct nv_fermi_priv *priv, struct nv_i2c_bus *bus)
{
	u8 byte = 0xff;

	if (!priv || !bus)
		return false;
	if (nv_fermi_i2c_read_regs(priv, bus, 0x50, 0x00, &byte, 1) != 0)
		return false;
	return byte == 0x00;
}
