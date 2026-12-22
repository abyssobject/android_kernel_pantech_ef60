// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech ef60 (IM-A900): back cover detection switch.
 *
 * Port of the UEVENT mode of the vendor drivers/input/misc/gpio_switch.c
 * ("gpio_switch" platform driver) together with the part of the Android
 * switch class (drivers/switch/switch_class.c) it uses, neither of which
 * exists in mainline. On this board the vendor device tree has one such
 * switch:
 *
 *	sub_smart_cover2_detection {
 *		label = "sub_smart_cover2_detection";
 *		gpios = <65>; flag = <0>; event_mode = <1>; debounce_time = <10>;
 *	};
 *
 * TLMM GPIO 65 is the detection line of the "sound case", the back cover
 * with a piezo speaker (vendor name SUB_SMART_COVER_GPIO2, "for piezo
 * speaker"). The stock framework listens for the change uevent of
 * /sys/class/switch/sub_smart_cover2_detection and reads its "state" file,
 * so the user space interface is kept as it was:
 *
 *  - class "switch", device named by the label, attributes "name" and
 *    "state";
 *  - state = gpio level ^ flag; "state" reads "OFF" for 1 and "ON" for 0
 *    (gpio_switch_print_state()), i.e. with flag 0 a low line is "ON";
 *  - a change uevent with SWITCH_NAME= and SWITCH_STATE= whenever the
 *    state changes (switch_set_state()), including the first report at
 *    probe when the line is high (the switch starts at 0);
 *  - the line is an input with pull-up (pin configuration, device tree),
 *    interrupt on both edges, able to wake the system, and the vendor
 *    debounce: after an edge the line is sampled every debounce_time and
 *    reported once two samples in a row agree;
 *  - a 500 ms wakeup event with each report (wake_lock_timeout()).
 *
 * The vendor INPUTEVENT mode (the Hall IC "smart_cover", SW_LID) is
 * gpio-keys in the mainline device tree and is not handled here; neither is
 * the "gpio_switch_dev" misc device, which only acts on that switch and on
 * "sub_smart_cover1_detection", which this board does not have.
 */
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/kdev_t.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/workqueue.h>

/* GPIO_SWITCH_WAKE_LOCK_TIMEOUT */
#define EF60_GPIO_SWITCH_WAKE_MS	500

/* vendor include/linux/gpio_switch.h */
enum {
	DEBOUNCE_UNSTABLE	= BIT(0),	/* got irq, while debouncing */
	DEBOUNCE_PRESSED	= BIT(1),
	DEBOUNCE_NOTPRESSED	= BIT(2),
	DEBOUNCE_WAIT_IRQ	= BIT(3),	/* stable irq state */

	DEBOUNCE_UNKNOWN	= DEBOUNCE_PRESSED | DEBOUNCE_NOTPRESSED,
};

struct ef60_gpio_switch {
	struct device *dev;		/* platform device */
	struct device *sdev;		/* /sys/class/switch/<label> */
	struct gpio_desc *gpiod;
	const char *name;
	u32 flag;
	int irq;
	ktime_t debounce_time;
	u8 debounce;
	int debounce_count;
	struct hrtimer timer;
	struct work_struct work;
	int current_state;
	int last_state;
	int state;			/* switch_dev.state */
};

static const struct class ef60_switch_class = {
	.name = "switch",
};

static int ef60_gpio_switch_read(struct ef60_gpio_switch *sw)
{
	return gpiod_get_raw_value(sw->gpiod) ^ sw->flag;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct ef60_gpio_switch *sw = dev_get_drvdata(dev);

	/* gpio_switch_print_state() */
	return sysfs_emit(buf, "%s\n", sw->state ? "OFF" : "ON");
}
static DEVICE_ATTR_RO(state);

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct ef60_gpio_switch *sw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", sw->name);
}
static DEVICE_ATTR_RO(name);

static struct attribute *ef60_gpio_switch_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_name.attr,
	NULL
};
ATTRIBUTE_GROUPS(ef60_gpio_switch);

/* switch_set_state() */
static void ef60_gpio_switch_set_state(struct ef60_gpio_switch *sw, int state)
{
	char name_buf[120];
	char state_buf[120];
	char *envp[3] = { name_buf, state_buf, NULL };

	if (sw->state == state)
		return;
	sw->state = state;

	snprintf(name_buf, sizeof(name_buf), "SWITCH_NAME=%s", sw->name);
	snprintf(state_buf, sizeof(state_buf), "SWITCH_STATE=%s",
		 state ? "OFF" : "ON");
	kobject_uevent_env(&sw->sdev->kobj, KOBJ_CHANGE, envp);
}

/* gpio_switch_work(), PAN_UEVENT */
static void ef60_gpio_switch_work(struct work_struct *work)
{
	struct ef60_gpio_switch *sw =
		container_of(work, struct ef60_gpio_switch, work);

	if (sw->current_state == sw->last_state)
		return;

	ef60_gpio_switch_set_state(sw, sw->current_state);
	pm_wakeup_event(sw->dev, EF60_GPIO_SWITCH_WAKE_MS);
	sw->last_state = sw->current_state;
	dev_dbg(sw->dev, "data(%d) is sent by %s\n", sw->current_state, sw->name);
}

/* gpio_switch_irq_handler() */
static irqreturn_t ef60_gpio_switch_irq(int irq, void *data)
{
	struct ef60_gpio_switch *sw = data;

	if (sw->debounce & DEBOUNCE_WAIT_IRQ) {
		if (sw->debounce_count++ == 0) {
			sw->debounce = DEBOUNCE_UNSTABLE;
			hrtimer_start(&sw->timer, sw->debounce_time,
				      HRTIMER_MODE_REL);
		}
	}
	return IRQ_HANDLED;
}

/* gpio_switch_timer_func() */
static enum hrtimer_restart ef60_gpio_switch_timer(struct hrtimer *timer)
{
	struct ef60_gpio_switch *sw =
		container_of(timer, struct ef60_gpio_switch, timer);
	bool pressed;

	if (sw->debounce & DEBOUNCE_UNSTABLE)
		sw->debounce = DEBOUNCE_UNKNOWN;

	sw->current_state = ef60_gpio_switch_read(sw);
	pressed = sw->current_state != 1;
	if (pressed && (sw->debounce & DEBOUNCE_NOTPRESSED)) {
		sw->debounce = DEBOUNCE_PRESSED;
		goto check_again;
	}
	if (!pressed && (sw->debounce & DEBOUNCE_PRESSED)) {
		sw->debounce = DEBOUNCE_NOTPRESSED;
		goto check_again;
	}
	sw->debounce_count--;
	sw->debounce |= DEBOUNCE_WAIT_IRQ;
	schedule_work(&sw->work);

check_again:
	if (sw->debounce_count)
		hrtimer_start(&sw->timer, sw->debounce_time, HRTIMER_MODE_REL);
	return HRTIMER_NORESTART;
}

static void ef60_gpio_switch_stop(void *data)
{
	struct ef60_gpio_switch *sw = data;

	disable_irq(sw->irq);
	hrtimer_cancel(&sw->timer);
	cancel_work_sync(&sw->work);
}

static void ef60_gpio_switch_unregister(void *data)
{
	struct ef60_gpio_switch *sw = data;

	device_unregister(sw->sdev);
}

static int ef60_gpio_switch_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ef60_gpio_switch *sw;
	u32 debounce_ms;
	int ret;

	sw = devm_kzalloc(dev, sizeof(*sw), GFP_KERNEL);
	if (!sw)
		return -ENOMEM;
	sw->dev = dev;

	ret = device_property_read_string(dev, "label", &sw->name);
	if (ret)
		return dev_err_probe(dev, ret, "no label\n");
	ret = device_property_read_u32(dev, "pantech,flag", &sw->flag);
	if (ret)
		return dev_err_probe(dev, ret, "no pantech,flag\n");
	ret = device_property_read_u32(dev, "debounce-interval", &debounce_ms);
	if (ret)
		return dev_err_probe(dev, ret, "no debounce-interval\n");
	sw->flag &= 1;
	sw->debounce_time = ms_to_ktime(debounce_ms);

	sw->gpiod = devm_gpiod_get(dev, NULL, GPIOD_IN);
	if (IS_ERR(sw->gpiod))
		return dev_err_probe(dev, PTR_ERR(sw->gpiod), "no GPIO\n");
	sw->irq = gpiod_to_irq(sw->gpiod);
	if (sw->irq < 0)
		return dev_err_probe(dev, sw->irq, "no interrupt\n");

	sw->sdev = device_create_with_groups(&ef60_switch_class, NULL, MKDEV(0, 0),
					     sw, ef60_gpio_switch_groups, "%s",
					     sw->name);
	if (IS_ERR(sw->sdev))
		return dev_err_probe(dev, PTR_ERR(sw->sdev),
				     "switch device %s\n", sw->name);
	ret = devm_add_action_or_reset(dev, ef60_gpio_switch_unregister, sw);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/* first report, as init_gpios(): the switch starts at 0 */
	sw->current_state = ef60_gpio_switch_read(sw);
	ef60_gpio_switch_set_state(sw, sw->current_state);
	sw->last_state = sw->current_state;

	hrtimer_setup(&sw->timer, ef60_gpio_switch_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	sw->debounce = DEBOUNCE_UNKNOWN | DEBOUNCE_WAIT_IRQ;
	INIT_WORK(&sw->work, ef60_gpio_switch_work);

	ret = devm_request_irq(dev, sw->irq, ef60_gpio_switch_irq,
			       IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING,
			       sw->name, sw);
	if (ret)
		return dev_err_probe(dev, ret, "request_irq\n");
	ret = devm_add_action_or_reset(dev, ef60_gpio_switch_stop, sw);
	if (ret)
		return ret;
	enable_irq_wake(sw->irq);

	dev_info(dev, "label : %s , irq : %d , flag = %u , state %s\n",
		 sw->name, sw->irq, sw->flag, sw->state ? "OFF" : "ON");
	return 0;
}

static const struct of_device_id ef60_gpio_switch_of_match[] = {
	{ .compatible = "pantech,ef60-gpio-switch" },
	{ }
};
MODULE_DEVICE_TABLE(of, ef60_gpio_switch_of_match);

static struct platform_driver ef60_gpio_switch_driver = {
	.probe = ef60_gpio_switch_probe,
	.driver = {
		.name = "ef60-gpio-switch",
		.of_match_table = ef60_gpio_switch_of_match,
	},
};

static int __init ef60_gpio_switch_init(void)
{
	int ret;

	ret = class_register(&ef60_switch_class);
	if (ret)
		return ret;
	ret = platform_driver_register(&ef60_gpio_switch_driver);
	if (ret)
		class_unregister(&ef60_switch_class);
	return ret;
}
device_initcall(ef60_gpio_switch_init);

MODULE_DESCRIPTION("Pantech ef60 back cover detection switch (vendor gpio_switch, uevent mode)");
MODULE_LICENSE("GPL");
