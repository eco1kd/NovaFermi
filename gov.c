// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - Phase 5a in-kernel auto governor (GF108 / 0xC1)
 *
 * A delayed work (150 ms) that
 *   - picks a VBIOS PERF P-state from the PPWR GR busyness (fast up-step,
 *     slow down-step with hysteresis) and switches it through the existing
 *     safe nv_fermi_pstate_set() (voltage-before-rise / clocks-before-fall,
 *     ENB_LCKDET=0, PTHERM DI/DT window, mem_reclock_enable gate);
 *   - drives the fan along a piecewise-linear temperature curve with a
 *     temperature dead band, bounded by the VBIOS fan table duty range;
 *   - applies a hard thermal override (max fan, lowest P-state) when the
 *     temperature reaches therm_max_c or the sensor fails.
 *
 * Safety rules:
 *   - the governor never touches registers itself: every hardware change
 *     goes through priv->hw (nv_hal_set_fan / nv_fermi_pstate_set);
 *   - it writes only when hw_write_enable=1, gov_enable=1, the mode is
 *     "auto" and no hw_fault is latched.  With hw_write_enable=0 the work
 *     is never armed and a stray tick returns before touching anything;
 *   - a latched hw_fault stops it for good (until module reload);
 *   - every tick runs under priv->mon_lock; stop() must be called WITHOUT
 *     that lock, before the boot clocks/voltage/fan are restored and
 *     before BAR0 is unmapped.
 *   - a manual write to pstate_target / fan_duty_percent / voltage_target_uv
 *     switches the governor to "manual" so it cannot overwrite it.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "nv_fermi_drv.h"

static bool nv_fermi_gov_enable = true;
module_param_named(gov_enable, nv_fermi_gov_enable, bool, 0444);
MODULE_PARM_DESC(gov_enable,
		 "Enable the auto governor (default 1).  It still writes to the "
		 "hardware only when hw_write_enable=1");

#define NV_GOV_TICK_MS 150
#define NV_GOV_UP_TICKS 2     /* ticks above threshold before stepping up */
#define NV_GOV_DOWN_TICKS 8   /* ~1.2 s below threshold before stepping down */
#define NV_GOV_UP_MID_PCT 60  /* busy % needed to leave the lowest levels */
#define NV_GOV_UP_TOP_PCT 75  /* busy % needed to enter the top level */
#define NV_GOV_DOWN_PCT 20
#define NV_GOV_FAN_COLD_C 45
#define NV_GOV_FAN_MID_DUTY 75
#define NV_GOV_FAN_HYST_C 3
#define NV_GOV_FAN_FALLBACK_MIN 35
#define NV_GOV_FAN_FALLBACK_MAX 100

/* Piecewise-linear fan curve:
 *   t <= 45 C           : min_duty
 *   45 C < t < warn     : min_duty .. 75 %
 *   warn <= t < max     : 75 % .. max_duty
 *   t >= max            : max_duty
 * The mid point is clamped into [min_duty, max_duty]. */
int nv_fermi_gov_fan_curve(int temp_c, int min_duty, int max_duty, int warn_c,
			   int max_c) {
	int mid;

	if (max_duty < min_duty)
		max_duty = min_duty;
	mid = clamp(NV_GOV_FAN_MID_DUTY, min_duty, max_duty);

	if (temp_c <= NV_GOV_FAN_COLD_C)
		return min_duty;
	if (temp_c < warn_c) {
		if (warn_c <= NV_GOV_FAN_COLD_C)
			return mid;
		return min_duty + (mid - min_duty) * (temp_c - NV_GOV_FAN_COLD_C) /
				      (warn_c - NV_GOV_FAN_COLD_C);
	}
	if (temp_c < max_c) {
		if (max_c <= warn_c)
			return max_duty;
		return mid + (max_duty - mid) * (temp_c - warn_c) / (max_c - warn_c);
	}
	return max_duty;
}

static u32 nv_gov_core_khz(struct nv_fermi_priv *priv, u8 id) {
	const struct nv_pstate *ps = nv_fermi_pstate_find(priv, id);

	return ps ? ps->freq[NV_CLK_CORE] : 0;
}

/* Sorted (ascending core clock) list of the P-states the VBIOS offers. */
static void nv_gov_build_list(struct nv_fermi_priv *priv) {
	int i, j;

	priv->gov_np = 0;
	for (i = 0; i < priv->pstate_count; i++) {
		u8 id = priv->pstates[i].pstate;
		u32 khz = nv_gov_core_khz(priv, id);
		bool dup = false;

		if (!khz)
			continue;
		for (j = 0; j < priv->gov_np; j++)
			if (priv->gov_ids[j] == id)
				dup = true;
		if (dup || priv->gov_np >= NV_MAX_PSTATES)
			continue;
		j = priv->gov_np++;
		while (j > 0 && nv_gov_core_khz(priv, priv->gov_ids[j - 1]) > khz) {
			priv->gov_ids[j] = priv->gov_ids[j - 1];
			j--;
		}
		priv->gov_ids[j] = id;
	}
}

static void nv_gov_sync_idx(struct nv_fermi_priv *priv) {
	u8 id;
	int i;

	priv->gov_idx = -1;
	if (nv_fermi_pstate_get_active(priv, &id))
		return;
	for (i = 0; i < priv->gov_np; i++)
		if (priv->gov_ids[i] == id)
			priv->gov_idx = i;
}

static void nv_gov_reset_state(struct nv_fermi_priv *priv) {
	priv->gov_up_cnt = 0;
	priv->gov_down_cnt = 0;
	priv->gov_busy_valid = false;
	priv->gov_temp_valid = false;
	priv->gov_fan_pct = -1;
	priv->gov_fan_ref_valid = false;
	priv->gov_fan_ok = true;
	priv->gov_thermal_throttle = false;
	nv_gov_build_list(priv);
	nv_gov_sync_idx(priv);
}

static void nv_gov_fan_limits(struct nv_fermi_priv *priv, int *lo, int *hi) {
	*lo = NV_GOV_FAN_FALLBACK_MIN;
	*hi = NV_GOV_FAN_FALLBACK_MAX;
	if (priv->fan_table.present) {
		*lo = priv->fan_table.min_duty;
		*hi = priv->fan_table.max_duty ? priv->fan_table.max_duty : 100;
		if (*hi < *lo)
			*hi = *lo;
	}
}

/* Returns false when the governor must stop (hardware fault latched). */
static bool nv_gov_alive(struct nv_fermi_priv *priv) {
	if (priv->hw_fault || !priv->hw_write_enable) {
		priv->gov_running = false;
		return false;
	}
	return true;
}

static void nv_gov_apply_fan(struct nv_fermi_priv *priv, int want) {
	int ret;

	if (!priv->gov_fan_ok || want == priv->gov_fan_pct)
		return;
	ret = nv_hal_set_fan(priv, want);
	if (!ret) {
		priv->gov_fan_pct = want;
		return;
	}
	if (ret == -ENODEV || ret == -EOPNOTSUPP)
		priv->gov_fan_ok = false; /* no controllable fan: stop retrying */
	else
		pr_warn_ratelimited(DRV_NAME ": governor: set_fan(%d) failed (%d)\n",
				    want, ret);
}

static bool nv_gov_switch(struct nv_fermi_priv *priv, int idx) {
	int ret;

	if (idx < 0 || idx >= priv->gov_np || idx == priv->gov_idx)
		return false;
	ret = nv_fermi_pstate_set(priv, priv->gov_ids[idx]);
	priv->gov_up_cnt = 0;
	priv->gov_down_cnt = 0;
	if (ret) {
		pr_warn_ratelimited(DRV_NAME
				    ": governor: switch to P%u failed (%d)\n",
				    priv->gov_ids[idx], ret);
		return false;
	}
	priv->gov_idx = idx;
	priv->gov_switches++;
	return true;
}

/* One governor step.  The caller holds priv->mon_lock. */
void nv_fermi_gov_tick(struct nv_fermi_priv *priv) {
	int warn_c, max_c, fan_lo, fan_hi, temp = 0, want, ret;
	bool emergency, hot_rising;
	struct nv_pmu_busy busy;

	if (!priv || !priv->gov_enable || priv->gov_manual || !priv->gov_running)
		return;
	if (!nv_gov_alive(priv))
		return;
	priv->gov_ticks++;

	nv_fermi_therm_limits(&warn_c, &max_c);
	nv_gov_fan_limits(priv, &fan_lo, &fan_hi);

	/* 1. Temperature and hard thermal override. */
	ret = nv_hal_read_temperature(priv, &temp);
	priv->gov_temp_valid = !ret;
	if (!ret)
		priv->gov_temp_c = temp;
	emergency = ret || temp >= max_c;
	if (emergency) {
		if (!priv->gov_thermal_throttle)
			pr_warn_ratelimited(DRV_NAME ": governor: thermal override "
					    "(temp %s)\n",
					    ret ? "sensor error" : ">= therm_max_c");
		priv->gov_thermal_throttle = true;
	} else if (priv->gov_thermal_throttle && temp < warn_c) {
		priv->gov_thermal_throttle = false;
	}

	/* 2. Fan. */
	if (emergency) {
		want = fan_hi;
		priv->gov_fan_ref_valid = false;
	} else {
		want = priv->gov_fan_pct;
		hot_rising = temp >= warn_c;
		if (!priv->gov_fan_ref_valid || want < 0 || hot_rising ||
		    abs(temp - priv->gov_fan_ref_temp) >= NV_GOV_FAN_HYST_C) {
			want = nv_fermi_gov_fan_curve(temp, fan_lo, fan_hi, warn_c, max_c);
			priv->gov_fan_ref_temp = temp;
			priv->gov_fan_ref_valid = true;
		}
	}
	nv_gov_apply_fan(priv, want);
	if (!nv_gov_alive(priv))
		return;

	/* 3. P-state. */
	nv_gov_sync_idx(priv);
	if (priv->gov_np < 1 || priv->gov_idx < 0)
		return;

	if (priv->gov_thermal_throttle) {
		/* Coldest profile while throttled; no up-steps. */
		nv_gov_switch(priv, 0);
		nv_gov_alive(priv);
		return;
	}
	if (priv->gov_np < 2)
		return;

	ret = nv_fermi_pmu_sample(priv, &busy);
	priv->gov_busy_valid = !ret;
	if (ret) {
		priv->gov_up_cnt = 0;
		priv->gov_down_cnt = 0;
		return;
	}
	priv->gov_busy_pct = busy.pct[NV_PMU_SLOT_GR];

	{
		int cur = priv->gov_idx;
		int up_thr = (priv->gov_np > 2 && cur + 1 == priv->gov_np - 1)
				     ? NV_GOV_UP_TOP_PCT
				     : NV_GOV_UP_MID_PCT;

		if (cur + 1 < priv->gov_np && priv->gov_busy_pct > up_thr) {
			priv->gov_up_cnt++;
			priv->gov_down_cnt = 0;
		} else if (priv->gov_busy_pct < NV_GOV_DOWN_PCT) {
			priv->gov_down_cnt++;
			priv->gov_up_cnt = 0;
		} else {
			priv->gov_up_cnt = 0;
			priv->gov_down_cnt = 0;
		}

		if (priv->gov_up_cnt >= NV_GOV_UP_TICKS)
			nv_gov_switch(priv, cur + 1);
		else if (priv->gov_down_cnt >= NV_GOV_DOWN_TICKS && cur > 0)
			nv_gov_switch(priv, cur - 1);
	}
	nv_gov_alive(priv);
}

static void nv_gov_work_fn(struct work_struct *w) {
	struct nv_fermi_priv *priv =
		container_of(to_delayed_work(w), struct nv_fermi_priv, gov_work);
	bool again;

	mutex_lock(&priv->mon_lock);
	nv_fermi_gov_tick(priv);
	again = priv->gov_running && !priv->hw_fault;
	mutex_unlock(&priv->mon_lock);
	if (again)
		schedule_delayed_work(&priv->gov_work,
				      msecs_to_jiffies(NV_GOV_TICK_MS));
}

void nv_fermi_gov_init(struct nv_fermi_priv *priv) {
	priv->gov_enable = nv_fermi_gov_enable;
	priv->gov_manual = !priv->gov_enable;
	priv->gov_running = false;
	priv->gov_idx = -1;
	priv->gov_fan_pct = -1;
	priv->gov_fan_ok = true;
	INIT_DELAYED_WORK(&priv->gov_work, nv_gov_work_fn);
	priv->gov_inited = true;
}

/* Arm the governor.  Caller holds priv->mon_lock. */
int nv_fermi_gov_set_auto(struct nv_fermi_priv *priv) {
	int ret;

	if (!priv || !priv->gov_inited)
		return -ENODEV;
	if (!priv->gov_enable)
		return -EOPNOTSUPP;
	ret = nv_hal_write_gate(priv, "governor");
	if (ret)
		return ret;
	if (!priv->therm_ready)
		return -ENODEV; /* no temperature sensor: refuse to run blind */
	priv->gov_manual = false;
	nv_gov_reset_state(priv);
	priv->gov_running = true;
	schedule_delayed_work(&priv->gov_work, msecs_to_jiffies(NV_GOV_TICK_MS));
	return 0;
}

/* Manual override: called (with priv->mon_lock held) after a successful
 * manual write to pstate_target / fan_duty_percent / voltage_target_uv. */
void nv_fermi_gov_set_manual(struct nv_fermi_priv *priv) {
	if (!priv)
		return;
	priv->gov_manual = true;
	priv->gov_up_cnt = 0;
	priv->gov_down_cnt = 0;
}

/* probe()/resume(): arm only when the gate is open; never takes writes
 * otherwise.  Takes mon_lock itself. */
int nv_fermi_gov_start(struct nv_fermi_priv *priv) {
	int ret = 0;

	if (!priv || !priv->gov_inited)
		return -ENODEV;
	mutex_lock(&priv->mon_lock);
	if (!priv->gov_enable) {
		pr_info(DRV_NAME ": governor disabled (gov_enable=0)\n");
	} else if (priv->gov_manual) {
		/* keep the manual setting made before suspend */
	} else if (!priv->hw_write_enable) {
		pr_info(DRV_NAME ": governor idle (hw_write_enable=0, no hardware "
				 "writes)\n");
	} else {
		ret = nv_fermi_gov_set_auto(priv);
		if (ret)
			pr_info(DRV_NAME ": governor not started (%d)\n", ret);
		else
			pr_info(DRV_NAME ": governor running (auto, %d P-states)\n",
				priv->gov_np);
	}
	mutex_unlock(&priv->mon_lock);
	return ret;
}

/* remove()/suspend(): MUST be called without priv->mon_lock and BEFORE the
 * boot clocks/voltage/fan are restored and BAR0 is released. */
void nv_fermi_gov_stop(struct nv_fermi_priv *priv) {
	if (!priv || !priv->gov_inited)
		return;
	mutex_lock(&priv->mon_lock);
	priv->gov_running = false;
	mutex_unlock(&priv->mon_lock);
	cancel_delayed_work_sync(&priv->gov_work);
}
