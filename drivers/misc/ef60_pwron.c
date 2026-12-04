// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech ef60 (IM-A900): power-on information of the stock bootloader and
 * the stock automatic power-on after a low-battery charger boot.
 *
 * The Pantech SBL/LK leave a 40 byte record in SMEM item 135
 * (SMEM_ID_VENDOR1, stock msm_smem.h oem_pm_smem_vendor1_data_type). LK
 * decides a cable power-on from it: with the fuel gauge at SOC <= 4 it starts
 * the kernel with "androidboot.mode=charger" and marks
 * auto_power_on_soc_check = 1; above 4 % it boots Android. The stock kernel
 * then restarted into Android as soon as the gauge read more than 5 %
 * (CONFIG_PANTECH_PMIC_AUTO_PWR_ON in qpnp-charger.c).
 *
 * This driver only reads the record (SMEM is never written), shows it in
 * sysfs and repeats that stock restart. It never selects the charger mode
 * itself: it acts only when LK passed the charger mode on the command line.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/soc/qcom/smem.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "ef60_pwron_policy.h"

#define EF60_SMEM_VENDOR1	135
#define EF60_VENDOR1_SIZE	40
#define EF60_POLL_MS		5000	/* stock heartbeat period */

struct ef60_pwron {
	struct device *dev;
	u32 rec[EF60_VENDOR1_SIZE / 4];	/* snapshot taken at probe */
	struct ef60_pwron_state st;
	struct delayed_work poll;
	int count;
	int last_soc;
};

static int ef60_cmdline_has(const char *opt)
{
	const char *p = saved_command_line;
	size_t n = strlen(opt);

	while (p && (p = strstr(p, opt))) {
		if ((p == saved_command_line || p[-1] == ' ') && (p[n] == ' ' || p[n] == '\0'))
			return 1;
		p += n;
	}
	return 0;
}

static int ef60_read_soc(struct ef60_pwron *pw, int *soc)
{
	union power_supply_propval val;
	struct power_supply *psy;
	int ret;

	psy = power_supply_get_by_name("battery");
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	*soc = val.intval;
	return 0;
}

static void ef60_pwron_poll(struct work_struct *work)
{
	struct ef60_pwron *pw = container_of(to_delayed_work(work), struct ef60_pwron, poll);
	int soc = -1;
	int ok = !ef60_read_soc(pw, &soc);

	if (ok && soc != pw->last_soc) {
		dev_info(pw->dev, "offline charging: soc %d%%\n", soc);
		pw->last_soc = soc;
	}
	if (ef60_pwron_step(&pw->st, ok, soc, &pw->count)) {
		dev_info(pw->dev, "soc %d%% > %d%%: stock automatic power-on, restarting\n",
			 soc, EF60_AUTO_PWRON_SOC_MIN);
		orderly_reboot();
		return;
	}
	schedule_delayed_work(&pw->poll, msecs_to_jiffies(EF60_POLL_MS));
}

#define EF60_FIELD(_name, _idx)							\
static ssize_t _name##_show(struct device *dev, struct device_attribute *a, char *buf) \
{										\
	struct ef60_pwron *pw = dev_get_drvdata(dev);				\
	return sysfs_emit(buf, "%u\n", pw->rec[_idx]);				\
}										\
static DEVICE_ATTR_RO(_name)

EF60_FIELD(power_on_reason, 0);
EF60_FIELD(power_on_mode, 4);
EF60_FIELD(auto_power_on_soc_check, 9);

static ssize_t lk_charger_mode_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct ef60_pwron *pw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", pw->st.lk_charger_mode);
}
static DEVICE_ATTR_RO(lk_charger_mode);

static ssize_t auto_power_on_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct ef60_pwron *pw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", ef60_pwron_armed(&pw->st) ? "armed" : "off");
}
static DEVICE_ATTR_RO(auto_power_on);

static struct attribute *ef60_pwron_attrs[] = {
	&dev_attr_power_on_reason.attr,
	&dev_attr_power_on_mode.attr,
	&dev_attr_auto_power_on_soc_check.attr,
	&dev_attr_lk_charger_mode.attr,
	&dev_attr_auto_power_on.attr,
	NULL
};
ATTRIBUTE_GROUPS(ef60_pwron);

static int ef60_pwron_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ef60_pwron *pw;
	size_t size = 0;
	void *p;

	p = qcom_smem_get(QCOM_SMEM_HOST_ANY, EF60_SMEM_VENDOR1, &size);
	if (IS_ERR(p))
		return dev_err_probe(dev, PTR_ERR(p), "SMEM item %d\n", EF60_SMEM_VENDOR1);
	if (size < EF60_VENDOR1_SIZE)
		return dev_err_probe(dev, -EINVAL, "SMEM item %d: %zu bytes\n",
				     EF60_SMEM_VENDOR1, size);

	pw = devm_kzalloc(dev, sizeof(*pw), GFP_KERNEL);
	if (!pw)
		return -ENOMEM;
	pw->dev = dev;
	pw->last_soc = -1;
	memcpy_fromio(pw->rec, (void __iomem __force *)p, sizeof(pw->rec));
	pw->st.lk_charger_mode = ef60_cmdline_has("androidboot.mode=charger");
	pw->st.power_on_mode = pw->rec[4];
	pw->st.auto_soc_check = pw->rec[9];
	platform_set_drvdata(pdev, pw);

	dev_info(dev, "LK: reason %u mode %u auto_soc %u, charger boot %d, auto power-on %s\n",
		 pw->rec[0], pw->rec[4], pw->rec[9], pw->st.lk_charger_mode,
		 ef60_pwron_armed(&pw->st) ? "armed" : "off");

	INIT_DELAYED_WORK(&pw->poll, ef60_pwron_poll);
	if (ef60_pwron_armed(&pw->st))
		schedule_delayed_work(&pw->poll, msecs_to_jiffies(EF60_POLL_MS));
	return 0;
}

static void ef60_pwron_remove(struct platform_device *pdev)
{
	struct ef60_pwron *pw = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&pw->poll);
}

static const struct of_device_id ef60_pwron_of_match[] = {
	{ .compatible = "pantech,ef60-power-on" },
	{ }
};
MODULE_DEVICE_TABLE(of, ef60_pwron_of_match);

static struct platform_driver ef60_pwron_driver = {
	.driver = {
		.name = "ef60-power-on",
		.of_match_table = ef60_pwron_of_match,
		.dev_groups = ef60_pwron_groups,
	},
	.probe = ef60_pwron_probe,
	.remove = ef60_pwron_remove,
};
module_platform_driver(ef60_pwron_driver);

MODULE_DESCRIPTION("Pantech ef60 stock power-on record and automatic power-on");
MODULE_LICENSE("GPL");
