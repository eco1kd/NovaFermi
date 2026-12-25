// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - PCI glue (Phase 3).
 *
 * Only BAR0 (the MMIO register window) is requested and mapped.  There is no
 * DMA and no framebuffer code; ownership of the display stays with whatever
 * driver the user leaves bound to the GPU.  Probe reads the VBIOS, decodes the
 * DCB, GPIO and I2C/CCB tables, and registers the bit-banged I2C adapters.
 */
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/pm.h>

#include "nv_fermi_drv.h"

static const struct pci_device_id nv_fermi_pci_ids[] = {
	{ PCI_DEVICE(NV_VENDOR_ID_NVIDIA, NV_DEVICE_ID_GT430) },
	{ PCI_DEVICE(NV_VENDOR_ID_NVIDIA, NV_DEVICE_ID_GT630) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, nv_fermi_pci_ids);

/* Single teardown path: unmaps what was mapped, releases BAR0's region and
 * disables the device.  Safe to call with a partially set-up device. */
static void nv_fermi_release(struct nv_fermi_priv *priv)
{
	struct pci_dev *pdev = priv->pdev;

	nv_fermi_i2c_fini(priv);
	kfree(priv->vbios);
	priv->vbios = NULL;
	if (priv->bar0)
		iounmap(priv->bar0);
	priv->bar0 = NULL;
	pci_release_region(pdev, 0);
	pci_disable_device(pdev);
}

static int nv_fermi_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct nv_fermi_priv *priv;
	u32 boot0;
	int ret;

	pr_info(DRV_NAME ": found device %04x:%04x (bus %s), revision=0x%02x\n",
		id->vendor, id->device, pci_name(pdev), pdev->revision);

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->pdev = pdev;
	mutex_init(&priv->i2c_lock);
	pci_set_drvdata(pdev, priv);

	ret = pci_enable_device(pdev);
	if (ret) {
		pr_err(DRV_NAME ": pci_enable_device() failed, code %d\n", ret);
		pci_set_drvdata(pdev, NULL);
		return ret;
	}

	ret = pci_request_region(pdev, 0, DRV_NAME);
	if (ret) {
		pr_err(DRV_NAME ": pci_request_region(BAR0) failed, code %d\n", ret);
		goto err_disable;
	}

	priv->bar0_len = pci_resource_len(pdev, 0);
	priv->bar0 = pci_ioremap_bar(pdev, 0);
	if (!priv->bar0) {
		pr_err(DRV_NAME ": failed to map BAR0\n");
		ret = -ENOMEM;
		goto err_release;
	}
	pr_info(DRV_NAME ": BAR0 (MMIO) mapped, size=%llu bytes\n",
		(unsigned long long)priv->bar0_len);

	if (priv->bar0_len < NV_BAR0_MIN_SIZE) {
		pr_err(DRV_NAME ": BAR0 is only %llu bytes, need at least %u bytes for the registers this driver uses; refusing device\n",
			(unsigned long long)priv->bar0_len, NV_BAR0_MIN_SIZE);
		ret = -ENODEV;
		goto err_release;
	}

	boot0 = nv_rd32(priv, NV_PMC_BOOT_0);
	pr_info(DRV_NAME ": NV_PMC_BOOT_0 = 0x%08x (raw chip id)\n", boot0);
	pr_info(DRV_NAME ": chipset=0x%03x revision=0x%02x\n",
		NV_BOOT0_CHIPSET(boot0), NV_BOOT0_REVISION(boot0));

	if (NV_BOOT0_CHIPSET(boot0) != NV_CHIPSET_GF108) {
		pr_err(DRV_NAME ": chipset 0x%03x (NV_PMC_BOOT_0=0x%08x) is not the supported GF108 (0x%03x); refusing to drive this GPU\n",
			NV_BOOT0_CHIPSET(boot0), boot0, NV_CHIPSET_GF108);
		ret = -ENODEV;
		goto err_release;
	}

	ret = nv_fermi_read_vbios(priv);
	if (ret) {
		pr_warn(DRV_NAME ": VBIOS read failed (code %d) -- BIT/DCB parsing skipped\n", ret);
	} else {
		if (nv_fermi_parse_dcb(priv, &priv->dcb) == 0) {
			priv->dcb_valid = true;
			nv_fermi_parse_gpio(priv);
		} else {
			pr_warn(DRV_NAME ": DCB parsing failed -- I2C/GPIO tables unavailable\n");
		}
	}

	(void)nv_fermi_i2c_init(priv);

	if (priv->mmio_fault) {
		pr_err(DRV_NAME ": probe aborted: MMIO register 0x%06x (+4) is outside BAR0 (%llu bytes)\n",
			priv->mmio_fault_reg, (unsigned long long)priv->bar0_len);
		ret = -EIO;
	}

	if (ret) {
		nv_fermi_release(priv);
		pci_set_drvdata(pdev, NULL);
		return ret;
	}
	return 0;

err_release:
	pci_release_region(pdev, 0);
err_disable:
	pci_disable_device(pdev);
	pci_set_drvdata(pdev, NULL);
	return ret;
}

static void nv_fermi_remove(struct pci_dev *pdev)
{
	struct nv_fermi_priv *priv = pci_get_drvdata(pdev);

	if (priv) {
		nv_fermi_release(priv);
		pci_set_drvdata(pdev, NULL);
	}
	pr_info(DRV_NAME ": device %s released\n", pci_name(pdev));
}

/* Suspend/resume: the I2C adapters stay registered (no delete/re-add, no
 * renumbering); only the pad mux and bus latch the GPU reset cleared are
 * restored on resume. */
static int nv_fermi_suspend_dev(struct device *dev)
{
	struct nv_fermi_priv *priv = dev_get_drvdata(dev);

	if (!priv)
		return 0;
	pci_save_state(priv->pdev);
	return pci_set_power_state(priv->pdev, PCI_D3hot);
}

static int nv_fermi_resume_dev(struct device *dev)
{
	struct nv_fermi_priv *priv = dev_get_drvdata(dev);
	int ret;

	if (!priv)
		return 0;
	ret = pci_set_power_state(priv->pdev, PCI_D0);
	if (ret)
		pr_warn(DRV_NAME ": resume: pci_set_power_state(D0) failed (%d)\n",
			ret);
	pci_restore_state(priv->pdev);
	nv_fermi_i2c_resume(priv);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nv_fermi_pm_ops, nv_fermi_suspend_dev,
				nv_fermi_resume_dev);

static struct pci_driver nv_fermi_pci_driver = {
	.name     = DRV_NAME,
	.id_table = nv_fermi_pci_ids,
	.probe    = nv_fermi_probe,
	.remove   = nv_fermi_remove,
	.driver = {
		.pm        = &nv_fermi_pm_ops,
	},
};

static int __init nv_fermi_init(void)
{
	int ret;

	pr_info(DRV_NAME ": loading module %s (Fermi/GF108, Phase 3: VBIOS, DCB,\n"
		"GPIO tables and I2C engine; supported ids: 10de:0de1 GT 430, "
		"10de:0f00 GT 630/GF108)\n", NV_FERMI_VERSION);

	ret = pci_register_driver(&nv_fermi_pci_driver);
	if (ret) {
		pr_err(DRV_NAME ": failed to register pci_driver, error code %d\n", ret);
		return ret;
	}
	pr_info(DRV_NAME ": pci_driver registered successfully\n");
	return 0;
}

static void __exit nv_fermi_exit(void)
{
	pci_unregister_driver(&nv_fermi_pci_driver);
	pr_info(DRV_NAME ": module unloaded\n");
}

module_init(nv_fermi_init);
module_exit(nv_fermi_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("eco1kd");
MODULE_DESCRIPTION("Out-of-tree driver for NVIDIA Fermi GF108 (GT 430 / GT 630) - Phase 3: VBIOS/DCB/GPIO table decoding and the bit-banged I2C engine");
MODULE_VERSION(NV_FERMI_VERSION);
