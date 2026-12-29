// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - PCI glue (Phase 4 / 1.0.2, read-only monitor layer).
 *
 * Built on the 1.0.1 PCI/VBIOS/DCB/GPIO/I2C core.  1.0.2 adds, without
 * taking ownership of the display:
 *   - the hardware abstraction layer (nv_hw.c): every register access and
 *     every hardware operation goes through priv->hw;
 *   - the read-only VBIOS PERF/P-state parser (pstate.c);
 *   - the clock monitor (clk.c), the voltage monitor (volt.c +
 *     voltbios.c) and the thermal monitor (therm.c);
 *   - the read-only sysfs telemetry interface (sysfs.c), attached through
 *     driver.dev_groups;
 *   - the safety rules: MMIO bounds checking on every access, bounded PLL
 *     lock polling, hardware readback after the few read-support writes,
 *     a latched hw_fault, and hardware writes disabled by default.
 *
 * 1.0.2 does not change clocks, voltages, fan or P-states: the HAL has no
 * write callback and hw_write_enable defaults to 0.  The only register
 * writes in the whole driver are the I2C pad/bus operations and the thermal
 * sensor's read-support writes (fuse window, sensor setup).
 */
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/pm.h>
#ifndef NV_FERMI_HOST_TEST
#include <drm/drm_drv.h>
#endif

#include "nv_fermi_drv.h"

static const struct pci_device_id nv_fermi_pci_ids[] = {
	{ PCI_DEVICE(NV_VENDOR_ID_NVIDIA, NV_DEVICE_ID_GT430) },
	{ PCI_DEVICE(NV_VENDOR_ID_NVIDIA, NV_DEVICE_ID_GT630) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, nv_fermi_pci_ids);

/* Hardware write gate.  Boot default for priv->hw_write_enable: 0 = closed.
 * In 1.0.2 there is no state-changing write behind the gate (set_clock,
 * set_voltage and set_fan are NULL in the GF108 table), so the parameter
 * only records intent; it cannot enable a write that does not exist. */
static bool nv_fermi_hw_write_enable;
module_param_named(hw_write_enable, nv_fermi_hw_write_enable, bool, 0444);
MODULE_PARM_DESC(hw_write_enable,
		 "Write gate for state-changing hardware operations (default "
		 "0 = disabled). 1.0.2 is read-only: no clock/voltage/fan "
		 "write exists, so every such call returns -EOPNOTSUPP even "
		 "with 1. It does not gate the read-support writes (fuse "
		 "window, sensor setup, I2C)");

/* Memory reclock gate.  Retuning MCLK without putting DDR3 into self-refresh
 * (Falcon fexec) and pausing PDISP ISO corrupts an active framebuffer, so
 * P-state switches leave MCLK on its boot frequency unless this is set. */
static bool nv_fermi_mem_reclock_enable;
module_param_named(mem_reclock_enable, nv_fermi_mem_reclock_enable, bool, 0444);
MODULE_PARM_DESC(mem_reclock_enable,
		 "Allow P-state switches to retune the memory clock (default 0: "
		 "MCLK stays on the boot frequency; experimental, can cause screen "
		 "artifacts until DDR3 self-refresh / ISO pause are implemented)");

/* Single teardown path: unmaps what was mapped, releases BAR0's region and
 * disables the device.  Safe to call with a partially set-up device. */
static void nv_fermi_release(struct nv_fermi_priv *priv)
{
	struct pci_dev *pdev = priv->pdev;

	/* Unregister the DRM device first so userspace cannot start new
	 * DDC/EDID or KMS requests while the governor and I2C tear down. */
	nv_fermi_drm_unregister(priv);
	/* The governor must be quiescent before anything is restored or
	 * unmapped. */
	nv_fermi_gov_stop(priv);
	/* Restore clocks BEFORE voltage so we never undervolt high clocks. */
	nv_fermi_disp_hw_restore(priv);
	nv_fermi_clk_restore(priv);
	nv_fermi_volt_restore(priv);
	nv_fermi_fan_restore(priv);
	nv_fermi_i2c_fini(priv);
	kfree(priv->vbios);
	priv->vbios = NULL;
	if (priv->bar1) {
		iounmap(priv->bar1);
		priv->bar1 = NULL;
	}
	if (priv->bar1_requested) {
		pci_release_region(pdev, 1);
		priv->bar1_requested = false;
	}
	if (priv->bar0)
		iounmap(priv->bar0);
	priv->bar0 = NULL;
	pci_release_region(pdev, 0);
	pci_disable_device(pdev);
}

/* Re-read everything the monitor derives from hardware/VBIOS after a
 * suspend: the sensor setup the GPU reset cleared and the clock/voltage
 * state.  Nothing is written to clocks, voltages or the fan. */
static int nv_fermi_monitor_resume(struct nv_fermi_priv *priv)
{
	int ret;

	ret = nv_fermi_therm_init(priv);
	if (ret)
		pr_warn(DRV_NAME ": resume: thermal sensor re-init failed (%d)\n",
			ret);
	(void)nv_fermi_volt_init(priv);
	(void)nv_fermi_pmu_init(priv);
	nv_fermi_log_clocks(priv);
	return priv->mmio_fault ? -EIO : 0;
}

static int nv_fermi_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct nv_fermi_priv *priv;
	u32 boot0;
	int ret;

	pr_info(DRV_NAME ": found device %04x:%04x (bus %s), revision=0x%02x\n",
		id->vendor, id->device, pci_name(pdev), pdev->revision);

#ifdef NV_FERMI_HOST_TEST
	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
#else
	priv = devm_drm_dev_alloc(&pdev->dev, &nv_fermi_drm_driver,
				  struct nv_fermi_priv, drm);
	if (IS_ERR(priv))
		return PTR_ERR(priv);
#endif
	priv->pdev = pdev;
	mutex_init(&priv->i2c_lock);
	mutex_init(&priv->mon_lock);
	nv_fermi_gov_init(priv);
	/* The GF108 operation table is installed before any register access:
	 * nv_rd32()/nv_wr32() have no direct-ioread fallback. */
	nv_fermi_hw_init(priv);
	priv->hw_write_enable = nv_fermi_hw_write_enable;
	priv->mem_reclock_enable = nv_fermi_mem_reclock_enable;
	if (!priv->mem_reclock_enable)
		pr_warn(DRV_NAME ": mem_reclock_enable=0: MCLK stays on the boot "
			"frequency until DDR3 self-refresh / ISO pause are implemented\n");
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

	/* Phase 5b.2: map BAR1 (linear VRAM aperture) for DRM scanout. */
	priv->bar1_len = pci_resource_len(pdev, 1);
	if (priv->bar1_len >= (resource_size_t)(320 * 200 * 4)) {
		if (pci_request_region(pdev, 1, DRV_NAME) == 0) {
			priv->bar1_requested = true;
			priv->bar1 = pci_ioremap_bar(pdev, 1);
			if (priv->bar1) {
				pr_info(DRV_NAME ": BAR1 (VRAM) mapped, size=%llu bytes\n",
					(unsigned long long)priv->bar1_len);
			} else {
				pr_warn(DRV_NAME ": failed to map BAR1 (scanout unavailable)\n");
				pci_release_region(pdev, 1);
				priv->bar1_requested = false;
			}
		} else {
			pr_warn(DRV_NAME ": pci_request_region(BAR1) failed (scanout unavailable)\n");
		}
	}

	ret = nv_fermi_read_vbios(priv);
	if (ret) {
		pr_warn(DRV_NAME ": VBIOS read failed (code %d) -- BIT/DCB/PERF parsing skipped\n", ret);
		ret = 0;
	} else {
		if (nv_fermi_parse_dcb(priv, &priv->dcb) == 0) {
			priv->dcb_valid = true;
			nv_fermi_parse_gpio(priv);
			(void)nv_fermi_parse_disp(priv);
		} else {
			pr_warn(DRV_NAME ": DCB parsing failed -- I2C/GPIO tables unavailable\n");
		}
	}

	(void)nv_fermi_i2c_init(priv);
	nv_fermi_disp_hw_init(priv);

	/* Phase 4 (1.0.2): read-only monitor layer.  Each step is independent:
	 * a missing table or sensor is reported and the rest keeps working.
	 * Thermal sensor is initialized before voltage so vmap mode 1 entries
	 * (temperature-dependent) can read the sensor during probe. */
	(void)nv_fermi_parse_perf(priv);
	(void)nv_fermi_clk_init(priv);
	nv_fermi_log_clocks(priv);
	if (nv_fermi_therm_init(priv))
		pr_info(DRV_NAME ": thermal monitor unavailable; reported as such\n");
	if (nv_fermi_volt_init(priv))
		pr_info(DRV_NAME ": voltage monitor unavailable; reported as such\n");
	(void)nv_fermi_parse_fan_table(priv);
	(void)nv_fermi_fan_init(priv);
	if (nv_fermi_pmu_init(priv))
		pr_info(DRV_NAME ": PPWR busyness counters unavailable\n");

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

	ret = devm_device_add_group(&pdev->dev, &nv_fermi_attr_group);
	if (ret) {
		pr_err(DRV_NAME ": failed to register sysfs attributes (%d)\n", ret);
		nv_fermi_release(priv);
		pci_set_drvdata(pdev, NULL);
		return ret;
	}

	(void)nv_fermi_gov_start(priv);

	ret = nv_fermi_drm_init(priv);
	if (ret) {
		pr_err(DRV_NAME ": DRM/KMS init failed (%d), rolling back\n", ret);
		nv_fermi_release(priv);
		pci_set_drvdata(pdev, NULL);
		return ret;
	}

	ret = nv_fermi_drm_register(priv);
	if (ret) {
		pr_err(DRV_NAME ": DRM/KMS register failed (%d), rolling back\n", ret);
		nv_fermi_release(priv);
		pci_set_drvdata(pdev, NULL);
		return ret;
	}

	return 0;

err_release:
	if (priv->bar1) {
		iounmap(priv->bar1);
		priv->bar1 = NULL;
	}
	if (priv->bar1_requested) {
		pci_release_region(pdev, 1);
		priv->bar1_requested = false;
	}
	if (priv->bar0) {
		iounmap(priv->bar0);
		priv->bar0 = NULL;
	}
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
 * restored on resume, then the monitor re-reads its state. */
static int nv_fermi_suspend_dev(struct device *dev)
{
	struct nv_fermi_priv *priv = dev_get_drvdata(dev);

	if (!priv)
		return 0;
	/* Stop the governor first: it must not write while clocks, voltage and
	 * the fan are restored or while the GPU is powered down. */
	nv_fermi_gov_stop(priv);
	/* Restore clocks BEFORE voltage so we never undervolt high clocks. */
	nv_fermi_disp_hw_restore(priv);
	nv_fermi_clk_restore(priv);
	nv_fermi_volt_restore(priv);
	nv_fermi_fan_restore(priv);
	pci_save_state(priv->pdev);
	return pci_set_power_state(priv->pdev, PCI_D3hot);
}

static int nv_fermi_resume_dev(struct device *dev)
{
	struct nv_fermi_priv *priv = dev_get_drvdata(dev);
	u32 boot0;
	int ret;

	if (!priv)
		return 0;
	ret = pci_set_power_state(priv->pdev, PCI_D0);
	if (ret)
		pr_warn(DRV_NAME ": resume: pci_set_power_state(D0) failed (%d)\n",
			ret);
	pci_restore_state(priv->pdev);

	/* Validate that the card really came back before trusting any
	 * register again (same check as probe). */
	boot0 = nv_rd32(priv, NV_PMC_BOOT_0);
	if (boot0 == 0xffffffffu || NV_BOOT0_CHIPSET(boot0) != NV_CHIPSET_GF108) {
		pr_err(DRV_NAME ": resume: NV_PMC_BOOT_0=0x%08x is not a GF108; refusing to re-read the GPU\n",
		       boot0);
		nv_fermi_hw_fault_set(priv, "resume_boot0", -ENODEV, 0);
		return -ENODEV;
	}

	nv_fermi_i2c_resume(priv);
	nv_fermi_disp_hw_init(priv);
	ret = nv_fermi_monitor_resume(priv);
	if (ret)
		pr_warn(DRV_NAME ": resume: monitor re-read incomplete (%d)\n", ret);
	/* Restart the governor only after sensors were re-initialised and the
	 * NV_PMC_BOOT_0 check passed. */
	if (!ret)
		(void)nv_fermi_gov_start(priv);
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
		.pm = &nv_fermi_pm_ops,
	},
};

static int __init nv_fermi_init(void)
{
	int ret;

	pr_info(DRV_NAME ": loading module %s (Fermi/GF108, Phase 4: HAL, "
		"PERF/P-state parser, clock/voltage/thermal monitors, read-only "
		"sysfs; supported ids: 10de:0de1 GT 430, 10de:0f00 GT 630/GF108)\n",
		NV_FERMI_VERSION);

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
MODULE_DESCRIPTION("Out-of-tree read-only monitor driver for NVIDIA Fermi GF108 (GT 430 / GT 630): HAL, VBIOS PERF/P-state, clock/voltage/thermal monitors, sysfs telemetry");
MODULE_VERSION(NV_FERMI_VERSION);
