// SPDX-License-Identifier: GPL-2.0
/*
 * Charging policy for the Samsung Galaxy Note 10.1 (p4note)
 *
 * The SMB347 charger and the MAX17042 fuel gauge have their own drivers,
 * this one only decides when charging is allowed and keeps the learned
 * capacities of the fuel gauge within sane limits. It does not register
 * a power supply.
 *
 * Based on the Samsung vendor kernel:
 *
 *  sec_battery.c
 *  charger systems for lithium-ion (Li+) batteries
 *
 *  Copyright (C) 2010 Samsung Electronics
 *
 *  max17042_battery.c
 *  fuel-gauge systems for lithium-ion (Li+) batteries
 *
 *  Copyright (C) 2010 Samsung Electronics
 */

#include <linux/alarmtimer.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/extcon.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/power/max17042_battery.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define POLL_INTERVAL_SEC		40

/* the charger has to run this long before a termination is trusted */
#define FULL_CHECK_DELAY_SEC		30
#define FULL_THRESHOLD_VFSOC		60
#define FULL_COMP_AVG_CURRENT_MA	25
#define RECHARGE_FLOOR_MV		4000

/* check VfFullCap every tenth poll */
#define VF_FULLCAP_CHECK_POLLS		10

#define FG_STATUS_BST			BIT(3)
#define FG_DPACC_DEFAULT		0x3200
#define FG_SOC_FULL			(100 << 8)

#define LOW_BATT_COMP_RANGE_NUM		5
#define LOW_BATT_COMP_LEVEL_NUM		2
#define MAX_LOW_BATT_CHECK_CNT		10

#define POWER_OFF_SOC_HIGH_MARGIN	0x200
#define POWER_OFF_VOLTAGE_HIGH_MARGIN	3500
#define POWER_OFF_VOLTAGE_NOW_LOW_MARGIN	3350
#define POWER_OFF_VOLTAGE_AVG_LOW_MARGIN	3400

/* reasons to keep the charger off while a cable is attached */
#define INHIBIT_TEMP			BIT(0)
#define INHIBIT_FULL			BIT(1)
#define INHIBIT_TIMER			BIT(2)

enum {
	FORCE_TEMP_NONE,
	FORCE_TEMP_HIGH,
	FORCE_TEMP_LOW,
};

struct p4note_low_batt_threshold {
	int offset;	/* mV */
	int slope;	/* uV per mA */
};

/**
 * struct p4note_cell - parameters of one battery vendor
 * @name: battery vendor
 * @capacity: nominal FullCAP register value
 * @vfcapacity: nominal FullCAPNom register value, the vendor kernel
 *		stores it in DesignCap as well
 * @low_batt_comp_start_vol: the low battery compensation is checked
 *			     below this cell voltage (in mV)
 * @trim_temp: the temperature above 47 degree Celsius needs a correction
 * @low_batt: voltage thresholds of the low battery compensation, indexed
 *	      by the current range and the SOC level (1% and 3%)
 */
struct p4note_cell {
	const char *name;
	u16 capacity;
	u16 vfcapacity;
	int low_batt_comp_start_vol;
	bool trim_temp;
	struct p4note_low_batt_threshold
		low_batt[LOW_BATT_COMP_RANGE_NUM][LOW_BATT_COMP_LEVEL_NUM];
};

/* upper limits (in mA) of the current ranges, the first range ends at 0 */
static const int p4note_current_ranges[LOW_BATT_COMP_RANGE_NUM] = {
	0, -200, -600, -1500, -2500,
};

static const struct p4note_cell p4note_cells[] = {
	{
		.name = "SDI",
		.capacity = 0x3730,
		.vfcapacity = 0x4996,
		.low_batt_comp_start_vol = 3600,
		.trim_temp = true,
		.low_batt = {
			{ { 3438, 0 }, { 3591, 0 } },
			{ { 3447, 45 }, { 3606, 78 } },
			{ { 3453, 54 }, { 3615, 92 } },
			{ { 3451, 53 }, { 3618, 94 } },
			{ { 3318, 0 }, { 3383, 0 } },
		},
	}, {
		.name = "ATL",
		.capacity = 0x3022,
		.vfcapacity = 0x4024,
		.low_batt_comp_start_vol = 3450,
		.low_batt = {
			{ { 3362, 0 }, { 3443, 0 } },
			{ { 3371, 40 }, { 3466, 111 } },
			{ { 3375, 50 }, { 3445, 77 } },
			{ { 3298, 0 }, { 3330, 0 } },
			/* the vendor kernel has no fifth range for ATL */
		},
	}, {
		.name = "BYD",
		.capacity = 0x36b0,
		.vfcapacity = 0x48ea,
		.low_batt_comp_start_vol = 3600,
		.low_batt = {
			{ { 3438, 0 }, { 3591, 0 } },
			{ { 3447, 45 }, { 3606, 78 } },
			{ { 3453, 54 }, { 3615, 92 } },
			{ { 3451, 53 }, { 3618, 94 } },
			{ { 3318, 0 }, { 3383, 0 } },
		},
	},
};

/**
 * struct p4note_battery - charging policy state
 * @dev: pointer to the device
 * @charger: SMB347 power supply
 * @fuel_gauge: MAX17042 power supply
 * @fg: register map of the MAX17042
 * @edev: extcon device reporting the charger type, may be %NULL
 * @psy_nb: power supply notifier
 * @event_work: handles the changes reported by the charger
 * @poll_work: periodic monitoring
 * @full_comp_work: second step of the full charge compensation
 * @alarm: wakes the system for @poll_work while a cable is attached
 * @lock: protects the state below
 * @cell: parameters of the detected battery vendor
 * @temp_high: charging stops at this temperature (in millidegree Celsius)
 * @temp_high_recovery: charging resumes below this temperature
 * @temp_low_recovery: charging resumes above this temperature
 * @temp_low: charging stops at this temperature
 * @recharge_voltage: a full battery is recharged below this voltage (in mV)
 * @charge_duration: maximum time (in seconds) to charge from a wall charger
 * @recharge_duration: maximum time (in seconds) of a recharge
 * @online: a charger cable is attached
 * @wall_charger: the attached cable is a dedicated charger
 * @charging: the charger is allowed to charge
 * @full: the battery was fully charged with the current cable
 * @recharging: the current charge cycle is a recharge
 * @inhibit: INHIBIT_* reasons that keep the charger off
 * @health: POWER_SUPPLY_HEALTH_* derived from the temperature
 * @charge_start: boot time (in seconds) the charger was enabled, %0 if off
 * @recharge_cnt: consecutive polls below @recharge_voltage
 * @vf_fullcap_cnt: polls since the last VfFullCap check
 * @prev_fullcap: FullCAP after the last full charge compensation
 * @prev_vffcap: FullCAPNom after the last VfFullCap check
 * @prev_repsoc: values of the last plausible fuel gauge state, restored
 *		 when the capacity registers get corrupted
 * @prev_vfsoc: see @prev_repsoc
 * @prev_remcap: see @prev_repsoc
 * @prev_mixcap: see @prev_repsoc
 * @prev_fullcapacity: see @prev_repsoc
 * @prev_vfcapacity: see @prev_repsoc
 * @prev_vfocv: see @prev_repsoc
 * @low_batt_comp_cnt: consecutive polls below the low battery thresholds
 * @low_batt_comp_flag: the low battery compensation was applied
 * @force_temp: FORCE_TEMP_* test override, set through debugfs
 * @debugfs: debugfs directory
 */
struct p4note_battery {
	struct device		*dev;
	struct power_supply	*charger;
	struct power_supply	*fuel_gauge;
	struct regmap		*fg;
	struct extcon_dev	*edev;
	struct notifier_block	psy_nb;
	struct work_struct	event_work;
	struct delayed_work	poll_work;
	struct delayed_work	full_comp_work;
	struct alarm		alarm;
	struct mutex		lock;

	const struct p4note_cell *cell;

	int			temp_high;
	int			temp_high_recovery;
	int			temp_low_recovery;
	int			temp_low;
	int			recharge_voltage;
	u32			charge_duration;
	u32			recharge_duration;

	bool			online;
	bool			wall_charger;
	bool			charging;
	bool			full;
	bool			recharging;
	unsigned int		inhibit;
	int			health;
	time64_t		charge_start;
	unsigned int		recharge_cnt;
	unsigned int		vf_fullcap_cnt;

	int			prev_fullcap;
	int			prev_vffcap;
	int			prev_repsoc;
	int			prev_vfsoc;
	int			prev_remcap;
	int			prev_mixcap;
	int			prev_fullcapacity;
	int			prev_vfcapacity;
	int			prev_vfocv;

	int	low_batt_comp_cnt[LOW_BATT_COMP_RANGE_NUM][LOW_BATT_COMP_LEVEL_NUM];
	bool			low_batt_comp_flag;

	u32			force_temp;
	struct dentry		*debugfs;
};

/* Returns the register value or a negative errno */
static int fg_read(struct p4note_battery *bat, unsigned int reg)
{
	unsigned int val;
	int ret;

	ret = regmap_read(bat->fg, reg, &val);
	if (ret < 0) {
		dev_err(bat->dev, "reading fuel gauge register %#x failed: %d\n",
			reg, ret);
		return ret;
	}

	return val;
}

static void fg_write(struct p4note_battery *bat, unsigned int reg, u16 val)
{
	int ret;

	ret = regmap_write(bat->fg, reg, val);
	if (ret < 0)
		dev_err(bat->dev, "writing fuel gauge register %#x failed: %d\n",
			reg, ret);
}

static void fg_write_and_verify(struct p4note_battery *bat, unsigned int reg,
				u16 val)
{
	int retries = 2;

	while (retries--) {
		fg_write(bat, reg, val);
		if (fg_read(bat, reg) == val)
			return;

		dev_err(bat->dev, "verifying fuel gauge register %#x failed\n",
			reg);
	}
}

/* in mV, the registers count in steps of 78.125uV */
static int fg_to_millivolt(int val)
{
	return val * 625 / 8000;
}

static int fg_read_voltage(struct p4note_battery *bat, unsigned int reg)
{
	int val = fg_read(bat, reg);

	return val < 0 ? val : fg_to_millivolt(val);
}

/* in mA, 1.5625uV per LSB across the 10mOhm sense resistor */
static int fg_read_current(struct p4note_battery *bat, unsigned int reg)
{
	int val = fg_read(bat, reg);

	if (val < 0)
		return 0;

	return (s16)val * 15625 / 100000;
}

static int fg_read_vfsoc(struct p4note_battery *bat)
{
	int val = fg_read(bat, MAX17042_VFSOC);

	return val < 0 ? val : val >> 8;
}

/* The vendor kernel scales RepSOC so that 99% reads as a full battery */
static int fg_read_soc(struct p4note_battery *bat)
{
	int val = fg_read(bat, MAX17042_RepSOC);

	if (val < 0)
		return val;

	return ((val >> 8) * 100 + (val & 0xff) * 100 / 256) / 99;
}

/* in millidegree Celsius */
static int fg_read_temp(struct p4note_battery *bat, int *temp)
{
	int status, val;

	status = fg_read(bat, MAX17042_STATUS);
	if (status < 0)
		return status;

	/* battery is absent */
	if (status & FG_STATUS_BST) {
		*temp = 20000;
		return 0;
	}

	val = fg_read(bat, MAX17042_TEMP);
	if (val < 0)
		return val;

	if (val & BIT(15)) {
		*temp = (s8)(val >> 8) * 1000;
		return 0;
	}

	*temp = (val >> 8) * 1000 + (val & 0xff) * 39 / 10;

	if (bat->cell->trim_temp) {
		if (*temp >= 47000 && *temp < 60000)
			*temp = *temp * 122 / 100 - 8950;
		else if (*temp >= 60000)
			*temp = *temp * 2 - 51000;
	}

	return 0;
}

static void fg_set_battery_type(struct p4note_battery *bat)
{
	int designcap = fg_read(bat, MAX17042_DesignCap);
	int i;

	/* an unknown battery is handled like the first type */
	bat->cell = &p4note_cells[0];

	for (i = 0; i < ARRAY_SIZE(p4note_cells); i++) {
		if (designcap == p4note_cells[i].vfcapacity ||
		    designcap == p4note_cells[i].vfcapacity - 1) {
			bat->cell = &p4note_cells[i];
			break;
		}
	}

	dev_info(bat->dev, "DesignCap %#06x, battery type %s%s\n", designcap,
		 bat->cell->name, i == ARRAY_SIZE(p4note_cells) ?
		 " (unknown, using the default)" : "");
}

/*
 * Full charge compensation: limit the FullCAP learned by the fuel gauge
 * to 50% - 110% of the nominal capacity and to a change of 10% per charge
 * cycle, then report a full battery.
 */
static void fg_fullcharged_compensation(struct p4note_battery *bat,
					bool pre_update)
{
	int capacity = bat->cell->capacity;
	int fullcap, new_fcap;

	fullcap = fg_read(bat, MAX17042_FullCAP);
	if (fullcap < 0)
		fullcap = capacity;

	new_fcap = fullcap;
	if (new_fcap > capacity * 110 / 100)
		new_fcap = capacity * 110 / 100;
	else if (new_fcap < capacity * 50 / 100)
		new_fcap = capacity * 50 / 100;
	else if (new_fcap > bat->prev_fullcap * 110 / 100)
		new_fcap = bat->prev_fullcap * 110 / 100;
	else if (new_fcap < bat->prev_fullcap * 90 / 100)
		new_fcap = bat->prev_fullcap * 90 / 100;

	dev_info(bat->dev, "full charge: FullCAP %#06x (previous %#06x) -> %#06x\n",
		 fullcap, bat->prev_fullcap, new_fcap);

	if (new_fcap != fullcap) {
		fg_write(bat, MAX17042_RepCap, new_fcap);
		fg_write(bat, MAX17042_FullCAP, new_fcap);
	}

	fg_write(bat, MAX17042_RepSOC, FG_SOC_FULL);
	fg_write(bat, MAX17042_SOC, FG_SOC_FULL);
	fg_write(bat, MAX17042_AvSOC, FG_SOC_FULL);

	/* the first step runs while the charge current still flows */
	if (!pre_update) {
		fullcap = fg_read(bat, MAX17042_FullCAP);
		if (fullcap > 0)
			bat->prev_fullcap = fullcap;
	}
}

/*
 * Limit the FullCAPNom learned by the fuel gauge to 50% - 110% of the
 * nominal value and to a change of +5%/-10% between two checks.
 */
static void fg_check_vf_fullcap_range(struct p4note_battery *bat)
{
	int vfcapacity = bat->cell->vfcapacity;
	int vffcap, new_vffcap;

	vffcap = fg_read(bat, MAX17042_FullCAPNom);
	if (vffcap < 0)
		vffcap = vfcapacity;

	new_vffcap = vffcap;
	if (new_vffcap > vfcapacity * 110 / 100)
		new_vffcap = vfcapacity * 110 / 100;
	else if (new_vffcap < vfcapacity * 50 / 100)
		new_vffcap = vfcapacity * 50 / 100;
	else if (new_vffcap > bat->prev_vffcap * 105 / 100)
		new_vffcap = bat->prev_vffcap * 105 / 100;
	else if (new_vffcap < bat->prev_vffcap * 90 / 100)
		new_vffcap = bat->prev_vffcap * 90 / 100;

	if (new_vffcap != vffcap) {
		dev_info(bat->dev, "FullCAPNom %#06x (previous %#06x) -> %#06x\n",
			 vffcap, bat->prev_vffcap, new_vffcap);

		fg_write(bat, MAX17042_dQacc, new_vffcap / 4);
		fg_write(bat, MAX17042_dPacc, FG_DPACC_DEFAULT);

		/* delay for register setting (dQacc, dPacc) */
		msleep(300);
	}

	vffcap = fg_read(bat, MAX17042_FullCAPNom);
	if (vffcap > 0)
		bat->prev_vffcap = vffcap;
}

/*
 * The capacity registers of the fuel gauge sometimes jump. Restore the
 * last plausible state when that happens.
 */
static void fg_check_cap_corruption(struct p4note_battery *bat)
{
	int vfsoc = fg_read_vfsoc(bat);
	int repsoc = fg_read_soc(bat);
	int mixcap = fg_read(bat, MAX17042_RemCap);
	int vfocv = fg_read(bat, MAX17042_OCVInternal);
	int remcap = fg_read(bat, MAX17042_RepCap);
	int fullcapacity = fg_read(bat, MAX17042_FullCAP);
	int vffullcapacity = fg_read(bat, MAX17042_FullCAPNom);

	if (vfsoc < 0 || repsoc < 0 || mixcap < 0 || vfocv < 0 ||
	    remcap < 0 || fullcapacity < 0 || vffullcapacity < 0)
		return;

	/* full charge learning and the low battery compensation are wanted */
	if ((vfsoc >= 70 && remcap >= fullcapacity * 995 / 1000 &&
	     remcap <= fullcapacity * 1005 / 1000) ||
	    bat->low_batt_comp_flag) {
		bat->prev_repsoc = repsoc;
		bat->prev_remcap = remcap;
		bat->prev_fullcapacity = fullcapacity;
	}

	/* a MixCap difference of 530 is 265mAh */
	if (abs(vfsoc - bat->prev_vfsoc) > 5 ||
	    abs(repsoc - bat->prev_repsoc) > 5 ||
	    abs(mixcap - bat->prev_mixcap) > 530) {
		dev_warn(bat->dev,
			 "fuel gauge recovery: VfSOC %d (%d), RepSOC %d (%d), MixCap %d (%d), VfOCV %#06x\n",
			 vfsoc, bat->prev_vfsoc, repsoc, bat->prev_repsoc,
			 mixcap / 2, bat->prev_mixcap / 2, vfocv);

		fg_write_and_verify(bat, MAX17042_RemCap, bat->prev_mixcap);
		fg_write(bat, MAX17042_OCVInternal, bat->prev_vfocv);
		msleep(200);

		fg_write_and_verify(bat, MAX17042_RepCap, bat->prev_remcap);
		vfsoc = fg_read(bat, MAX17042_VFSOC);
		if (vfsoc >= 0) {
			fg_write(bat, MAX17042_VFSOC0Enable, 0x0080);
			fg_write_and_verify(bat, MAX17042_VFSOC0, vfsoc);
			fg_write(bat, MAX17042_VFSOC0Enable, 0x0000);
		}

		fg_write_and_verify(bat, MAX17042_dQacc,
				    bat->prev_vfcapacity / 4);
		fg_write_and_verify(bat, MAX17042_dPacc, FG_DPACC_DEFAULT);
		fg_write_and_verify(bat, MAX17042_FullCAP,
				    bat->prev_fullcapacity);
		fg_write_and_verify(bat, MAX17042_FullCAPNom,
				    bat->prev_vfcapacity);
		msleep(200);

		dev_warn(bat->dev,
			 "fuel gauge recovery: new VfSOC %d, RepSOC %d, MixCap %d\n",
			 fg_read_vfsoc(bat), fg_read_soc(bat),
			 fg_read(bat, MAX17042_RemCap) / 2);
	} else {
		bat->prev_vfsoc = vfsoc;
		bat->prev_repsoc = repsoc;
		bat->prev_remcap = remcap;
		bat->prev_mixcap = mixcap;
		bat->prev_fullcapacity = fullcapacity;
		bat->prev_vfcapacity = vffullcapacity;
		bat->prev_vfocv = vfocv;
	}
}

/*
 * The battery is still full when the cable is removed, although it
 * discharged a little since the charger was turned off. Take the remaining
 * capacity as the new FullCAP so the user does not see a sudden drop.
 */
static void fg_reset_fullcap_in_fullcharge(struct p4note_battery *bat)
{
	int fullcap = fg_read(bat, MAX17042_FullCAP);
	int remcap = fg_read(bat, MAX17042_RepCap);

	if (fullcap <= 0 || remcap <= 0)
		return;

	dev_info(bat->dev, "cable removed while full: FullCAP %d, RepCap %d\n",
		 fullcap, remcap);

	if (remcap < fullcap)
		fg_write(bat, MAX17042_FullCAP, remcap);
}

static void reset_low_batt_comp_cnt(struct p4note_battery *bat)
{
	memset(bat->low_batt_comp_cnt, 0, sizeof(bat->low_batt_comp_cnt));
}

static void add_low_batt_comp_cnt(struct p4note_battery *bat, int range,
				  int level)
{
	int cnt = bat->low_batt_comp_cnt[range][level] + 1;

	/* increase the requested count value, and reset the others */
	reset_low_batt_comp_cnt(bat);
	bat->low_batt_comp_cnt[range][level] = cnt;
}

static bool below_low_batt_threshold(struct p4note_battery *bat, int range,
				     int level, int vcell, int current_ma)
{
	const struct p4note_low_batt_threshold *thr =
		&bat->cell->low_batt[range][level];

	return vcell < thr->offset + current_ma * thr->slope / 1000;
}

/* Prevent power off over 3500mV, force power off under 3400mV */
static void prevent_early_late_poweroff(struct p4note_battery *bat, int vcell)
{
	int repsoc, avg_vcell, fullcap;

	repsoc = fg_read(bat, MAX17042_RepSOC);
	if (repsoc < 0 || repsoc > POWER_OFF_SOC_HIGH_MARGIN)
		return;

	avg_vcell = fg_read_voltage(bat, MAX17042_AvgVCELL);
	fullcap = fg_read(bat, MAX17042_FullCAP);
	if (avg_vcell < 0 || fullcap < 0)
		return;

	if (vcell > POWER_OFF_VOLTAGE_HIGH_MARGIN) {
		/* FullCAP * 0.013 */
		fg_write(bat, MAX17042_RepCap, fullcap * 13 / 1000);
	} else if (vcell < POWER_OFF_VOLTAGE_NOW_LOW_MARGIN &&
		   avg_vcell < POWER_OFF_VOLTAGE_AVG_LOW_MARGIN) {
		/* FullCAP * 0.009 */
		fg_write(bat, MAX17042_RepCap, fullcap * 9 / 1000);
	} else {
		return;
	}

	dev_info(bat->dev, "low battery: RepSOC %#06x, %dmV (average %dmV)\n",
		 repsoc, vcell, avg_vcell);
}

/*
 * The fuel gauge overestimates the capacity of an almost empty battery.
 * Set it to 1% when the cell voltage stays below the threshold of the
 * present load.
 */
static void low_batt_compensation(struct p4note_battery *bat, int soc,
				  int vcell, int current_ma)
{
	int avg_current, min_current, fullcap;
	int range, level;
	bool reset = false;

	if (bat->low_batt_comp_flag ||
	    vcell > bat->cell->low_batt_comp_start_vol)
		goto out;

	avg_current = fg_read_current(bat, MAX17042_AvgCurrent);
	min_current = min(avg_current, current_ma);

	if (min_current < 0) {
		for (range = LOW_BATT_COMP_RANGE_NUM - 1; range > 0; range--) {
			if (min_current < p4note_current_ranges[range])
				break;
		}

		if (soc >= 2 && below_low_batt_threshold(bat, range, 0, vcell,
							 min_current))
			add_low_batt_comp_cnt(bat, range, 0);
		else if (soc >= 4 && below_low_batt_threshold(bat, range, 1,
							      vcell, min_current))
			add_low_batt_comp_cnt(bat, range, 1);
		else
			reset = true;
	}

	for (range = 0; range < LOW_BATT_COMP_RANGE_NUM; range++) {
		for (level = 0; level < LOW_BATT_COMP_LEVEL_NUM; level++) {
			if (bat->low_batt_comp_cnt[range][level] <
			    MAX_LOW_BATT_CHECK_CNT)
				continue;

			/*
			 * The 3% level is counted, but only the 1% level
			 * changes the capacity.
			 */
			fullcap = fg_read(bat, MAX17042_FullCAP);
			if (level == 0 && fullcap >= 0) {
				dev_info(bat->dev,
					 "low battery compensation: SOC %d, %dmV, %dmA\n",
					 soc, vcell, min_current);

				/* RepCap = FullCAP * 0.0104 */
				fg_write(bat, MAX17042_RepCap,
					 fullcap * 104 / 10000);
				/* 1% + 0x67 * 0.0039% = 1.4% */
				fg_write(bat, MAX17042_RepSOC, (1 << 8) | 0x67);
				bat->low_batt_comp_flag = true;
			}
			reset = true;
		}
	}

	if (reset)
		reset_low_batt_comp_cnt(bat);

out:
	prevent_early_late_poweroff(bat, vcell);
}

static int p4note_bat_charger_get(struct p4note_battery *bat,
				  enum power_supply_property psp)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(bat->charger, psp, &val);
	if (ret < 0)
		return ret;

	return val.intval;
}

/*
 * Enable or disable the charger according to the collected state. Setting the
 * charge behaviour triggers another charger event, so only the periodic poll
 * may set @recheck, otherwise a charger that does not stop causes a loop.
 */
static void p4note_bat_apply(struct p4note_battery *bat, bool recheck)
{
	bool enable = bat->online && !bat->inhibit;
	union power_supply_propval val;
	bool ignored;
	int ret;

	/* the charger may have lost its configuration and charge regardless */
	ignored = recheck && bat->online && bat->inhibit && !bat->charging &&
		  p4note_bat_charger_get(bat, POWER_SUPPLY_PROP_STATUS) ==
		  POWER_SUPPLY_STATUS_CHARGING;
	if (ignored)
		dev_warn(bat->dev, "still charging although inhibited (%#x)\n",
			 bat->inhibit);

	val.intval = bat->inhibit ?
		POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;

	if (ignored ||
	    p4note_bat_charger_get(bat, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR) !=
	    val.intval) {
		ret = power_supply_set_property(bat->charger,
					POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					&val);
		if (ret < 0)
			dev_err(bat->dev, "setting the charge behaviour failed: %d\n",
				ret);
	}

	if (enable == bat->charging)
		return;

	dev_info(bat->dev, "charging %s (inhibit %#x)\n",
		 enable ? "enabled" : "disabled", bat->inhibit);

	bat->charging = enable;
	if (enable) {
		/* record the start time for the absolute timer */
		bat->charge_start = ktime_get_boottime_seconds();
	} else {
		bat->charge_start = 0;
		bat->recharging = false;
	}
}

static void p4note_bat_update_cable(struct p4note_battery *bat)
{
	bool online, wall_charger = false;

	online = p4note_bat_charger_get(bat, POWER_SUPPLY_PROP_ONLINE) > 0;
	if (online && bat->edev)
		wall_charger = extcon_get_state(bat->edev,
						EXTCON_CHG_USB_DCP) > 0;

	if (online == bat->online && wall_charger == bat->wall_charger)
		return;

	dev_info(bat->dev, "cable %s%s\n", online ? "attached" : "removed",
		 wall_charger ? ", wall charger" : "");

	if (!online && bat->full)
		fg_reset_fullcap_in_fullcharge(bat);

	if (online) {
		bat->low_batt_comp_flag = false;
		reset_low_batt_comp_cnt(bat);
	}

	cancel_delayed_work(&bat->full_comp_work);

	/* every cable starts a new charge cycle */
	bat->online = online;
	bat->wall_charger = wall_charger;
	bat->full = false;
	bat->recharging = false;
	bat->recharge_cnt = 0;
	bat->inhibit &= INHIBIT_TEMP;
	bat->charging = false;
	bat->charge_start = 0;
}

static void p4note_bat_check_temp(struct p4note_battery *bat)
{
	int health = bat->health;
	int temp;

	if (fg_read_temp(bat, &temp) < 0)
		return;

	switch (bat->force_temp) {
	case FORCE_TEMP_HIGH:
		temp = bat->temp_high + 1;
		break;
	case FORCE_TEMP_LOW:
		temp = bat->temp_low - 1;
		break;
	}

	if (temp >= bat->temp_high)
		health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (temp <= bat->temp_low)
		health = POWER_SUPPLY_HEALTH_COLD;
	else if (temp <= bat->temp_high_recovery &&
		 temp >= bat->temp_low_recovery)
		health = POWER_SUPPLY_HEALTH_GOOD;

	if (health == bat->health)
		return;

	switch (health) {
	case POWER_SUPPLY_HEALTH_OVERHEAT:
		dev_warn(bat->dev, "battery overheat (%d >= %d), charging unavailable\n",
			 temp, bat->temp_high);
		break;
	case POWER_SUPPLY_HEALTH_COLD:
		dev_warn(bat->dev, "battery cold (%d <= %d), charging unavailable\n",
			 temp, bat->temp_low);
		break;
	default:
		dev_info(bat->dev, "battery recovery (%d, %d ~ %d), charging available\n",
			 temp, bat->temp_low_recovery,
			 bat->temp_high_recovery);
		break;
	}

	bat->health = health;
	if (health == POWER_SUPPLY_HEALTH_GOOD)
		bat->inhibit &= ~INHIBIT_TEMP;
	else
		bat->inhibit |= INHIBIT_TEMP;
}

/* The charger terminated the charge cycle, check for a full battery */
static void p4note_bat_check_full(struct p4note_battery *bat)
{
	int vfsoc;

	if (!bat->charging || bat->full ||
	    ktime_get_boottime_seconds() - bat->charge_start <
	    FULL_CHECK_DELAY_SEC)
		return;

	if (p4note_bat_charger_get(bat, POWER_SUPPLY_PROP_STATUS) !=
	    POWER_SUPPLY_STATUS_FULL)
		return;

	vfsoc = fg_read_vfsoc(bat);
	if (vfsoc <= FULL_THRESHOLD_VFSOC)
		return;

	dev_info(bat->dev, "battery is full (VfSOC %d%s)\n", vfsoc,
		 bat->recharging ? ", recharged" : "");

	bat->full = true;
	bat->inhibit |= INHIBIT_FULL;

	/* full charge compensation algorithm by MAXIM */
	fg_fullcharged_compensation(bat, true);
	power_supply_changed(bat->fuel_gauge);
	mod_delayed_work(system_freezable_wq, &bat->full_comp_work, HZ / 2);
}

static void p4note_bat_check_timer(struct p4note_battery *bat)
{
	u32 duration;

	if (!bat->wall_charger || !bat->charge_start)
		return;

	duration = bat->recharging ? bat->recharge_duration :
				     bat->charge_duration;
	if (ktime_get_boottime_seconds() <= bat->charge_start + duration)
		return;

	dev_info(bat->dev, "charging time is over\n");
	bat->inhibit |= INHIBIT_TIMER;
}

static void p4note_bat_check_recharge(struct p4note_battery *bat, int vcell)
{
	if (bat->charging || bat->health != POWER_SUPPLY_HEALTH_GOOD ||
	    !(bat->inhibit & (INHIBIT_FULL | INHIBIT_TIMER)) ||
	    (vcell > bat->recharge_voltage && vcell > RECHARGE_FLOOR_MV)) {
		bat->recharge_cnt = 0;
		return;
	}

	if (++bat->recharge_cnt < 2)
		return;

	dev_info(bat->dev, "recharging start (%dmV <= %dmV)\n", vcell,
		 bat->recharge_voltage);

	bat->recharge_cnt = 0;
	bat->recharging = true;
	bat->inhibit &= ~(INHIBIT_FULL | INHIBIT_TIMER);
}

static void p4note_bat_schedule_poll(struct p4note_battery *bat)
{
	if (bat->online) {
		/* keep monitoring the battery while the system sleeps */
		alarm_start_relative(&bat->alarm,
				     ktime_set(POLL_INTERVAL_SEC, 0));
	} else {
		alarm_try_to_cancel(&bat->alarm);
		mod_delayed_work(system_freezable_wq, &bat->poll_work,
				 POLL_INTERVAL_SEC * HZ);
	}
}

static void p4note_bat_poll_work(struct work_struct *work)
{
	struct p4note_battery *bat = container_of(to_delayed_work(work),
					struct p4note_battery, poll_work);
	int soc, vcell, current_ma;

	mutex_lock(&bat->lock);

	p4note_bat_update_cable(bat);
	p4note_bat_check_temp(bat);

	fg_check_cap_corruption(bat);

	if (++bat->vf_fullcap_cnt >= VF_FULLCAP_CHECK_POLLS) {
		fg_check_vf_fullcap_range(bat);
		bat->vf_fullcap_cnt = 0;
	}

	soc = fg_read_soc(bat);
	vcell = fg_read_voltage(bat, MAX17042_VCELL);
	current_ma = fg_read_current(bat, MAX17042_Current);

	if (soc >= 0 && vcell >= 0) {
		p4note_bat_check_timer(bat);
		p4note_bat_check_recharge(bat, vcell);

		if (!bat->charging)
			low_batt_compensation(bat, soc, vcell, current_ma);
	}

	p4note_bat_check_full(bat);
	p4note_bat_apply(bat, true);

	dev_dbg(bat->dev,
		"soc %d, vcell %dmV, current %dmA, charging %d, full %d, recharging %d, inhibit %#x\n",
		soc, vcell, current_ma, bat->charging, bat->full,
		bat->recharging, bat->inhibit);

	p4note_bat_schedule_poll(bat);

	mutex_unlock(&bat->lock);

	pm_relax(bat->dev);
}

static void p4note_bat_event_work(struct work_struct *work)
{
	struct p4note_battery *bat = container_of(work, struct p4note_battery,
						  event_work);
	bool online;

	mutex_lock(&bat->lock);

	online = bat->online;
	p4note_bat_update_cable(bat);
	p4note_bat_check_full(bat);
	p4note_bat_apply(bat, false);

	if (online != bat->online)
		p4note_bat_schedule_poll(bat);

	mutex_unlock(&bat->lock);
}

/* Second step of the full charge compensation, once the current is gone */
static void p4note_bat_full_comp_work(struct work_struct *work)
{
	struct p4note_battery *bat = container_of(to_delayed_work(work),
					struct p4note_battery, full_comp_work);

	mutex_lock(&bat->lock);

	if (!bat->full)
		goto out;

	if (fg_read_current(bat, MAX17042_AvgCurrent) >=
	    FULL_COMP_AVG_CURRENT_MA) {
		mod_delayed_work(system_freezable_wq, &bat->full_comp_work,
				 HZ / 2);
		goto out;
	}

	fg_fullcharged_compensation(bat, false);
	power_supply_changed(bat->fuel_gauge);
out:
	mutex_unlock(&bat->lock);
}

static enum alarmtimer_restart p4note_bat_alarm(struct alarm *alarm,
						ktime_t now)
{
	struct p4note_battery *bat = container_of(alarm, struct p4note_battery,
						  alarm);

	pm_stay_awake(bat->dev);
	mod_delayed_work(system_freezable_wq, &bat->poll_work, 0);

	return ALARMTIMER_NORESTART;
}

static int p4note_bat_psy_event(struct notifier_block *nb, unsigned long event,
				void *data)
{
	struct p4note_battery *bat = container_of(nb, struct p4note_battery,
						  psy_nb);

	if (event == PSY_EVENT_PROP_CHANGED && data == bat->charger)
		queue_work(system_freezable_wq, &bat->event_work);

	return NOTIFY_OK;
}

static void p4note_bat_parse_dt(struct p4note_battery *bat)
{
	struct device *dev = bat->dev;
	u32 val;

	bat->temp_high = 50000;
	bat->temp_high_recovery = 42000;
	bat->temp_low_recovery = 0;
	bat->temp_low = -5000;
	bat->recharge_voltage = 4150;
	bat->charge_duration = 10 * 60 * 60;
	bat->recharge_duration = 90 * 60;

	of_property_read_s32(dev->of_node, "samsung,temp-high-millicelsius",
			     &bat->temp_high);
	of_property_read_s32(dev->of_node,
			     "samsung,temp-high-recovery-millicelsius",
			     &bat->temp_high_recovery);
	of_property_read_s32(dev->of_node,
			     "samsung,temp-low-recovery-millicelsius",
			     &bat->temp_low_recovery);
	of_property_read_s32(dev->of_node, "samsung,temp-low-millicelsius",
			     &bat->temp_low);
	if (!device_property_read_u32(dev, "samsung,recharge-voltage-microvolt",
				      &val))
		bat->recharge_voltage = val / 1000;
	device_property_read_u32(dev, "samsung,charge-duration-sec",
				 &bat->charge_duration);
	device_property_read_u32(dev, "samsung,recharge-duration-sec",
				 &bat->recharge_duration);
}

static void p4note_bat_fg_init(struct p4note_battery *bat)
{
	fg_set_battery_type(bat);

	/* init parameters to prevent wrong compensation */
	bat->prev_fullcap = fg_read(bat, MAX17042_FullCAP);
	bat->prev_vffcap = fg_read(bat, MAX17042_FullCAPNom);
	if (bat->prev_fullcap <= 0)
		bat->prev_fullcap = bat->cell->capacity;
	if (bat->prev_vffcap <= 0)
		bat->prev_vffcap = bat->cell->vfcapacity;

	bat->prev_vfsoc = fg_read_vfsoc(bat);
	bat->prev_repsoc = fg_read_soc(bat);
	bat->prev_remcap = fg_read(bat, MAX17042_RepCap);
	bat->prev_mixcap = fg_read(bat, MAX17042_RemCap);
	bat->prev_vfocv = fg_read(bat, MAX17042_OCVInternal);
	bat->prev_fullcapacity = bat->prev_fullcap;
	bat->prev_vfcapacity = bat->prev_vffcap;

	dev_info(bat->dev, "FullCAP %#06x, FullCAPNom %#06x\n",
		 bat->prev_fullcap, bat->prev_vffcap);
}

static int p4note_bat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct p4note_battery *bat;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = dev;
	bat->health = POWER_SUPPLY_HEALTH_GOOD;
	mutex_init(&bat->lock);
	platform_set_drvdata(pdev, bat);

	bat->charger = devm_power_supply_get_by_phandle(dev, "charger");
	if (!bat->charger)
		return -EPROBE_DEFER;
	if (IS_ERR(bat->charger))
		return dev_err_probe(dev, PTR_ERR(bat->charger),
				     "missing charger\n");

	bat->fuel_gauge = devm_power_supply_get_by_phandle(dev, "fuel-gauge");
	if (!bat->fuel_gauge)
		return -EPROBE_DEFER;
	if (IS_ERR(bat->fuel_gauge))
		return dev_err_probe(dev, PTR_ERR(bat->fuel_gauge),
				     "missing fuel gauge\n");

	bat->fg = dev_get_regmap(bat->fuel_gauge->dev.parent, NULL);
	if (!bat->fg)
		return dev_err_probe(dev, -ENODEV,
				     "fuel gauge has no register map\n");

	if (device_property_present(dev, "extcon")) {
		bat->edev = extcon_get_edev_by_phandle(dev, 0);
		if (IS_ERR(bat->edev))
			return dev_err_probe(dev, PTR_ERR(bat->edev),
					     "missing extcon connection\n");
	}

	p4note_bat_parse_dt(bat);
	p4note_bat_fg_init(bat);

	INIT_WORK(&bat->event_work, p4note_bat_event_work);
	INIT_DELAYED_WORK(&bat->poll_work, p4note_bat_poll_work);
	INIT_DELAYED_WORK(&bat->full_comp_work, p4note_bat_full_comp_work);
	alarm_init(&bat->alarm, ALARM_BOOTTIME, p4note_bat_alarm);

	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;

	bat->debugfs = debugfs_create_dir("p4note-battery", NULL);
	debugfs_create_u32("force_temp", 0644, bat->debugfs, &bat->force_temp);

	bat->psy_nb.notifier_call = p4note_bat_psy_event;
	ret = power_supply_reg_notifier(&bat->psy_nb);
	if (ret) {
		debugfs_remove_recursive(bat->debugfs);
		device_init_wakeup(dev, false);
		return ret;
	}

	mod_delayed_work(system_freezable_wq, &bat->poll_work, 0);

	return 0;
}

static void p4note_bat_remove(struct platform_device *pdev)
{
	struct p4note_battery *bat = platform_get_drvdata(pdev);
	union power_supply_propval val = {
		.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
	};

	power_supply_unreg_notifier(&bat->psy_nb);
	cancel_work_sync(&bat->event_work);

	/* the alarm and the poll work start each other */
	alarm_cancel(&bat->alarm);
	cancel_delayed_work_sync(&bat->poll_work);
	alarm_cancel(&bat->alarm);
	cancel_delayed_work_sync(&bat->full_comp_work);

	debugfs_remove_recursive(bat->debugfs);
	device_init_wakeup(&pdev->dev, false);

	power_supply_set_property(bat->charger,
				  POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
}

static const struct of_device_id p4note_bat_of_match[] = {
	{ .compatible = "samsung,p4note-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4note_bat_of_match);

static struct platform_driver p4note_bat_driver = {
	.driver = {
		.name = "p4note-battery",
		.of_match_table = p4note_bat_of_match,
	},
	.probe = p4note_bat_probe,
	.remove_new = p4note_bat_remove,
};
module_platform_driver(p4note_bat_driver);

MODULE_DESCRIPTION("Samsung Galaxy Note 10.1 (p4note) charging policy");
MODULE_LICENSE("GPL");
