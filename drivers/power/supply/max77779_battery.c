// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only fuel-gauge driver for the Maxim MAX77779.
 *
 * The gauge is expected to have been configured by firmware. This driver only
 * exposes its live ModelGauge telemetry through the power-supply class.
 */

#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MAX77779_FG_POLL_INTERVAL	(30 * HZ)
#define MAX77779_FG_STATUS		0x00
#define MAX77779_FG_STATUS_BST		BIT(3)
#define MAX77779_FG_REPSOC		0x07
#define MAX77779_FG_TTE			0x11
#define MAX77779_FG_CYCLES		0x17
#define MAX77779_FG_AVG_VCELL		0x19
#define MAX77779_FG_VCELL		0x1a
#define MAX77779_FG_TEMP		0x1b
#define MAX77779_FG_CURRENT		0x1c
#define MAX77779_FG_TTF			0x20
#define MAX77779_FG_DEVNAME		0x21

struct max77779_fg {
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work poll_work;
	int last_capacity;
};

static const enum power_supply_property max77779_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int max77779_fg_read(struct max77779_fg *fg, unsigned int reg,
			    unsigned int *value)
{
	return regmap_read(fg->regmap, reg, value);
}

static int max77779_fg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct max77779_fg *fg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = max77779_fg_read(fg, MAX77779_FG_REPSOC, &reg);
		if (ret)
			return ret;
		if ((reg >> 8) >= 100) {
			val->intval = POWER_SUPPLY_STATUS_FULL;
			return 0;
		}

		ret = max77779_fg_read(fg, MAX77779_FG_CURRENT, &reg);
		if (ret)
			return ret;
		if ((s16)reg > 0)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if ((s16)reg < 0)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;

	case POWER_SUPPLY_PROP_PRESENT:
		ret = max77779_fg_read(fg, MAX77779_FG_STATUS, &reg);
		if (ret)
			return ret;
		val->intval = !(reg & MAX77779_FG_STATUS_BST);
		return 0;

	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;

	case POWER_SUPPLY_PROP_CAPACITY:
		ret = max77779_fg_read(fg, MAX77779_FG_REPSOC, &reg);
		if (ret)
			return ret;
		val->intval = min(reg >> 8, 100U);
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = max77779_fg_read(fg, MAX77779_FG_VCELL, &reg);
		if (ret)
			return ret;
		val->intval = div_u64((u64)reg * 78125, 1000);
		return 0;

	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		ret = max77779_fg_read(fg, MAX77779_FG_AVG_VCELL, &reg);
		if (ret)
			return ret;
		val->intval = div_u64((u64)reg * 78125, 1000);
		return 0;

	case POWER_SUPPLY_PROP_TEMP:
		ret = max77779_fg_read(fg, MAX77779_FG_TEMP, &reg);
		if (ret)
			return ret;
		val->intval = (s16)reg * 10 / 256;
		return 0;

	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = max77779_fg_read(fg, MAX77779_FG_CYCLES, &reg);
		if (ret)
			return ret;
		val->intval = DIV_ROUND_CLOSEST(reg, 4);
		return 0;

	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		ret = max77779_fg_read(fg, MAX77779_FG_TTE, &reg);
		if (ret)
			return ret;
		if (reg == U16_MAX)
			return -ENODATA;
		val->intval = reg * 5625 / 1000;
		return 0;

	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		ret = max77779_fg_read(fg, MAX77779_FG_TTF, &reg);
		if (ret)
			return ret;
		if (reg == U16_MAX)
			return -ENODATA;
		val->intval = reg * 5625 / 1000;
		return 0;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MAX77779";
		return 0;

	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Maxim Integrated";
		return 0;

	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc max77779_fg_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = max77779_fg_props,
	.num_properties = ARRAY_SIZE(max77779_fg_props),
	.get_property = max77779_fg_get_property,
};

static const struct regmap_config max77779_fg_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_NATIVE,
	.max_register = MAX77779_FG_DEVNAME,
	.cache_type = REGCACHE_NONE,
};

static void max77779_fg_poll(struct work_struct *work)
{
	struct max77779_fg *fg =
		container_of(to_delayed_work(work), struct max77779_fg,
			     poll_work);
	unsigned int reg;
	int capacity;

	if (!max77779_fg_read(fg, MAX77779_FG_REPSOC, &reg)) {
		capacity = min(reg >> 8, 100U);
		if (capacity != fg->last_capacity) {
			fg->last_capacity = capacity;
			power_supply_changed(fg->psy);
		}
	}

	schedule_delayed_work(&fg->poll_work, MAX77779_FG_POLL_INTERVAL);
}

static int max77779_fg_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct max77779_fg *fg;
	struct power_supply *psy;
	unsigned int devname;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->regmap = devm_regmap_init_i2c(client, &max77779_fg_regmap_config);
	if (IS_ERR(fg->regmap))
		return dev_err_probe(dev, PTR_ERR(fg->regmap),
				     "failed to initialize regmap\n");

	ret = max77779_fg_read(fg, MAX77779_FG_DEVNAME, &devname);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device name\n");

	psy_cfg.drv_data = fg;
	psy_cfg.fwnode = dev_fwnode(dev);

	psy = devm_power_supply_register(dev, &max77779_fg_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register power supply\n");

	fg->psy = psy;
	fg->last_capacity = -1;
	ret = devm_delayed_work_autocancel(dev, &fg->poll_work,
					   max77779_fg_poll);
	if (ret)
		return ret;
	schedule_delayed_work(&fg->poll_work, MAX77779_FG_POLL_INTERVAL);

	i2c_set_clientdata(client, fg);
	dev_info(dev, "MAX77779 fuel gauge registered (device %#04x)\n",
		 devname);

	return 0;
}

static const struct of_device_id max77779_fg_of_match[] = {
	{ .compatible = "maxim,max77779-fg" },
	{}
};
MODULE_DEVICE_TABLE(of, max77779_fg_of_match);

static const struct i2c_device_id max77779_fg_id[] = {
	{ "max77779-fg" },
	{}
};
MODULE_DEVICE_TABLE(i2c, max77779_fg_id);

static struct i2c_driver max77779_fg_driver = {
	.driver = {
		.name = "max77779-fg",
		.of_match_table = max77779_fg_of_match,
	},
	.probe = max77779_fg_probe,
	.id_table = max77779_fg_id,
};
module_i2c_driver(max77779_fg_driver);

MODULE_AUTHOR("Alex <alex92567@proton.me>");
MODULE_DESCRIPTION("Maxim MAX77779 read-only fuel gauge driver");
MODULE_LICENSE("GPL");
