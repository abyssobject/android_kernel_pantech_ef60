// SPDX-License-Identifier: GPL-2.0-only
/*
 * lp5523.c - LP5523, LP55231 LED Driver
 *
 * Copyright (C) 2010 Nokia Corporation
 * Copyright (C) 2012 Texas Instruments
 *
 * Contact: Samu Onkalo <samu.p.onkalo@nokia.com>
 *          Milo(Woogyom) Kim <milo.kim@ti.com>
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_data/leds-lp55xx.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "leds-lp55xx-common.h"

/* Memory is used like this:
 * 0x00 engine 1 program
 * 0x10 engine 2 program
 * 0x20 engine 3 program
 * 0x30 engine 1 muxing info
 * 0x40 engine 2 muxing info
 * 0x50 engine 3 muxing info
 */
#define LP5523_PAGES_PER_ENGINE		1
#define LP5523_MAX_LEDS			9

/* Registers */
#define LP5523_REG_ENABLE		0x00
#define LP5523_REG_OP_MODE		0x01
#define LP5523_REG_ENABLE_LEDS_MSB	0x04
#define LP5523_REG_ENABLE_LEDS_LSB	0x05
#define LP5523_REG_LED_CTRL_BASE	0x06
#define LP5523_REG_LED_PWM_BASE		0x16
#define LP5523_REG_LED_CURRENT_BASE	0x26
#define LP5523_REG_CONFIG		0x36

#define LP5523_REG_STATUS		0x3A
#define LP5523_ENGINE_BUSY		BIT(4)

#define LP5523_REG_RESET		0x3D
#define LP5523_REG_LED_TEST_CTRL	0x41
#define LP5523_REG_LED_TEST_ADC		0x42
#define LP5523_REG_MASTER_FADER_BASE	0x48
#define LP5523_REG_CH1_PROG_START	0x4C
#define LP5523_REG_CH2_PROG_START	0x4D
#define LP5523_REG_CH3_PROG_START	0x4E
#define LP5523_REG_PROG_PAGE_SEL	0x4F
#define LP5523_REG_PROG_MEM		0x50

/* Bit description in registers */
#define LP5523_ENABLE			0x40
#define LP5523_AUTO_INC			0x40
#define LP5523_PWR_SAVE			0x20
#define LP5523_PWM_PWR_SAVE		0x04
#define LP5523_CP_MODE_MASK		0x18
#define LP5523_CP_MODE_SHIFT		3
#define LP5523_AUTO_CLK			0x02
#define LP5523_DEFAULT_CONFIG \
	(LP5523_AUTO_INC | LP5523_PWR_SAVE | LP5523_AUTO_CLK | LP5523_PWM_PWR_SAVE)

#define LP5523_EN_LEDTEST		0x80
#define LP5523_LEDTEST_DONE		0x80
#define LP5523_RESET			0xFF
#define LP5523_ADC_SHORTCIRC_LIM	80
#define LP5523_EXT_CLK_USED		0x08
#define LP5523_ENG_STATUS_MASK		0x07

static int lp5523_init_program_engine(struct lp55xx_chip *chip);

/*
 * Boot rainbow of the Pantech VEGA Secret UP (ef60) home key, "pantech,boot-rainbow".
 *
 * Ported from the stock KitKat kernel (IM-A900S S0223237 boot.img; the code is not in the
 * published vendor source, it was read from the binary: ef60_boot_led_work, the pattern
 * tables EF60_BOOT_RAINBOW_PATTERN_1 and the lights HAL control path). The home key has two
 * RGB LEDs, left (D7 red, D1 green, D2 blue) and right (D8 red, D3 green, D4 blue).
 *
 * Every 230 ms the stock driver stops the engines, loads one or two programs into engine 1
 * (page 0) and engine 2 (page 1) and starts them. Each program is a LED map word, a
 * mux_map_start to it and one 255-step ramp (step 0.98 ms, so about 250 ms) up or down,
 * then end: the fade runs in the LP5523 itself. Step 0 lights both reds; steps 1..9 then
 * repeat, the right LED one step ahead of the left one:
 * red, yellow, green, cyan, blue, magenta, red ... (one cycle is 9 x 230 ms = 2.07 s).
 *
 * The stock driver starts it from probe unless the phone booted into the boot loader's
 * charging mode. On the stock phone it runs until Android has booted and the home screen
 * is up; here init ends it at sys.boot_completed through boot_rainbow (engines off, the
 * six RGB PWMs to 0, the button backlight left alone). Brightness the lights HAL sets on
 * the RGB channels meanwhile (battery LED) is kept and applied when the rainbow ends.
 *
 * In the boot loader's charging mode the stock driver instead "breathes" both reds
 * (OFFLINE_CHARGER ... LED DIMMING ON): RGB PWMs to 0, logarithmic dimming on the six RGB
 * channels, both reds to 31, one engine 1 program that ramps them 31 -> 255 -> 31 (224 steps
 * of 7.35 ms, 156 ms pauses, about 3.6 s per breath) for ever, green D1/D3 current to 2.0 mA.
 * Nothing in the charging mode turns it off, so it also stays on while the charger screen is
 * on (asked for by the user; the stock phone turned the LED off then).
 */
#define LP5523_RAINBOW_STEP_MS		230
#define LP5523_RAINBOW_LEDS		(BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(6) | BIT(7))
#define LP5523_RAINBOW_NONE		0xff
#define LP5523_RUN_ENG1			0x20
#define LP5523_RUN_ENG2			0x08

/* map, mux_map_start (engine 1 page 0x00, engine 2 page 0x10), ramp 255 up/down, end */
#define LP5523_RAINBOW_PROG(map, addr, ramp) \
	{ (map) >> 8, (map) & 0xff, 0x9c, (addr), (ramp), 0xff, 0xc0, 0x00 }
#define RB_UP1(map)	LP5523_RAINBOW_PROG(map, 0x00, 0x04)
#define RB_DOWN2(map)	LP5523_RAINBOW_PROG(map, 0x10, 0x05)

static const u8 lp5523_rainbow_prog[][LP55xx_BYTES_PER_PAGE] = {
	RB_UP1(0x0c0),		/*  0: D7+D8 red up (engine 1) */
	RB_UP1(0x004),		/*  1: D3 right green up */
	RB_UP1(0x001),		/*  2: D1 left green up */
	RB_DOWN2(0x080),	/*  3: D8 right red down (engine 2) */
	RB_DOWN2(0x040),	/*  4: D7 left red down */
	RB_UP1(0x008),		/*  5: D4 right blue up */
	RB_UP1(0x002),		/*  6: D2 left blue up */
	RB_DOWN2(0x004),	/*  7: D3 right green down */
	RB_DOWN2(0x001),	/*  8: D1 left green down */
	RB_UP1(0x080),		/*  9: D8 right red up */
	RB_UP1(0x040),		/* 10: D7 left red up */
	RB_DOWN2(0x008),	/* 11: D4 right blue down */
	RB_DOWN2(0x002),	/* 12: D2 left blue down */
};

/* program for engine 1 and engine 2 at each step (stock jump table order) */
static const u8 lp5523_rainbow_step[][2] = {
	{ 0, LP5523_RAINBOW_NONE },
	{ 1, LP5523_RAINBOW_NONE },
	{ 2, 3 },
	{ LP5523_RAINBOW_NONE, 4 },
	{ 5, LP5523_RAINBOW_NONE },
	{ 6, 7 },
	{ LP5523_RAINBOW_NONE, 8 },
	{ 9, LP5523_RAINBOW_NONE },
	{ 10, 11 },
	{ LP5523_RAINBOW_NONE, 12 },
};

/* stock DIMMING_RED_CHARGING: map D7+D8, ramp up 224, wait, ramp down 224, wait, loop */
static const u8 lp5523_charging_prog[LP55xx_BYTES_PER_PAGE] = {
	0x00, 0xc0, 0x9c, 0x00, 0x1e, 0xe0, 0x54, 0x00,
	0x1f, 0xe0, 0x54, 0x00, 0xa0, 0x02, 0x00, 0x00,
};
#define LP5523_CHARGING_START_PWM	31
#define LP5523_CHARGING_GREEN_CUR	20	/* 2.0 mA on D1 and D3 */
#define LP5523_LED_CTRL_LOG		0x20

struct lp5523_rainbow {
	struct lp55xx_chip *chip;
	struct lp55xx_led *leds;
	struct delayed_work work;
	bool on;
	bool charging;		/* charging-mode breathing instead of the boot rainbow */
	unsigned int step;
	/* rgb_blink: asked for (runs when no effect is on) */
	bool blink;
	u8 blink_rgb[3];
	unsigned int blink_on_ms;
	unsigned int blink_off_ms;
};

/* one LP5523 per phone carries the home key */
static struct lp5523_rainbow *lp5523_rainbow;

static int lp5523_rainbow_load(struct lp55xx_chip *chip, enum lp55xx_engine_index idx,
			       const u8 *prog)
{
	chip->engine_idx = idx;
	lp55xx_load_engine(chip);
	return i2c_smbus_write_i2c_block_data(chip->cl, LP5523_REG_PROG_MEM,
					      LP55xx_BYTES_PER_PAGE, prog);
}

/* chip->lock held: the stock charging-mode sequence */
static int lp5523_charging_run(struct lp55xx_chip *chip)
{
	int i, ret = 0;

	lp55xx_stop_all_engine(chip);
	for (i = 0; i < LP5523_MAX_LEDS; i++)
		if (LP5523_RAINBOW_LEDS & BIT(i))
			ret |= lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + i, 0);
	for (i = 0; i < LP5523_MAX_LEDS; i++)
		if (LP5523_RAINBOW_LEDS & BIT(i))
			ret |= lp55xx_write(chip, LP5523_REG_LED_CTRL_BASE + i,
					    LP5523_LED_CTRL_LOG);
	ret |= lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + 6, LP5523_CHARGING_START_PWM);
	ret |= lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + 7, LP5523_CHARGING_START_PWM);
	ret |= lp5523_rainbow_load(chip, LP55XX_ENGINE_1, lp5523_charging_prog);
	ret |= lp55xx_write(chip, LP5523_REG_ENABLE, LP5523_ENABLE | LP5523_RUN_ENG1);
	ret |= lp55xx_write(chip, LP5523_REG_OP_MODE, LP5523_RUN_ENG1);
	ret |= lp55xx_write(chip, LP5523_REG_LED_CURRENT_BASE + 0, LP5523_CHARGING_GREEN_CUR);
	ret |= lp55xx_write(chip, LP5523_REG_LED_CURRENT_BASE + 2, LP5523_CHARGING_GREEN_CUR);
	return ret;
}

static void lp5523_rainbow_work(struct work_struct *work)
{
	struct lp5523_rainbow *rb = container_of(to_delayed_work(work),
						 struct lp5523_rainbow, work);
	struct lp55xx_chip *chip = rb->chip;
	const u8 *s;
	u8 run = 0;
	int ret = 0;

	guard(mutex)(&chip->lock);

	if (!rb->on || rb->charging)
		return;

	s = lp5523_rainbow_step[rb->step];
	lp55xx_stop_all_engine(chip);
	if (s[0] != LP5523_RAINBOW_NONE) {
		ret |= lp5523_rainbow_load(chip, LP55XX_ENGINE_1, lp5523_rainbow_prog[s[0]]);
		run |= LP5523_RUN_ENG1;
	}
	if (s[1] != LP5523_RAINBOW_NONE) {
		ret |= lp5523_rainbow_load(chip, LP55XX_ENGINE_2, lp5523_rainbow_prog[s[1]]);
		run |= LP5523_RUN_ENG2;
	}
	ret |= lp55xx_write(chip, LP5523_REG_ENABLE, LP5523_ENABLE | run);
	ret |= lp55xx_write(chip, LP5523_REG_OP_MODE, run);
	if (ret)
		dev_warn_ratelimited(&chip->cl->dev, "boot rainbow step %u failed\n", rb->step);

	rb->step = rb->step < ARRAY_SIZE(lp5523_rainbow_step) - 1 ? rb->step + 1 : 1;
	queue_delayed_work(system_power_efficient_wq, &rb->work,
			   msecs_to_jiffies(LP5523_RAINBOW_STEP_MS));
}

static void lp5523_rainbow_start(struct lp5523_rainbow *rb)
{
	scoped_guard(mutex, &rb->chip->lock) {
		if (rb->on)
			return;
		rb->on = true;
		rb->charging = false;
		rb->step = 0;
	}
	queue_delayed_work(system_power_efficient_wq, &rb->work, 0);
	dev_info(&rb->chip->cl->dev, "boot rainbow on\n");
}

static void lp5523_charging_start(struct lp5523_rainbow *rb)
{
	int ret = 0;

	scoped_guard(mutex, &rb->chip->lock) {
		if (rb->on)
			return;
		rb->on = true;
		rb->charging = true;
		ret = lp5523_charging_run(rb->chip);
	}
	if (ret)
		dev_warn(&rb->chip->cl->dev, "charging LED: register write failed\n");
	dev_info(&rb->chip->cl->dev, "charging LED dimming on\n");
}

/* chip->lock held: true while the rainbow owns one of the channels in @leds */
static bool lp5523_rainbow_owns(struct lp55xx_chip *chip, unsigned int leds)
{
	struct lp5523_rainbow *rb = lp5523_rainbow;

	return rb && rb->chip == chip && (rb->on || rb->blink) && (leds & LP5523_RAINBOW_LEDS);
}

/*
 * Blinking of the home key RGB LED, "rgb_blink" (ef60).
 *
 * The lights HAL used the timer trigger on each of the six channels. Those are six software
 * timers, each started when its channel is set up: the red, green and blue of one colour were
 * on at different times (a magenta notification showed red, then blue), the left and the right
 * LED too, and the timers stop while the phone is suspended.
 *
 * Here the chip blinks: one engine per colour (engine 1 red D7+D8, engine 2 green D1+D3,
 * engine 3 blue D2+D4), each with the program
 *   map, mux_map_start, [2] set_pwm level, wait on, set_pwm 0, wait off, branch 2
 * and all of them started by the one write of OP_MODE, so the colours are on together for as
 * long as it runs, with the phone suspended as well.
 *
 * Measured on the phone (scripts/dev/lp5523_branch_probe.sh): the step of a branch counts from
 * the start of the engine's program, the address of mux_map_start is absolute, a wait of 31
 * units with the prescaler is 484 ms and a branch with count n runs its loop n + 1 times.
 */
#define LP5523_RUN_ENG3			0x02
#define LP5523_BLINK_UNIT_US		15625U
#define LP5523_BLINK_WAIT_MAX		31U
#define LP5523_BLINK_LOOPS_MAX		64U
#define LP5523_BLINK_MS_MAX		30000U

static u8 *lp5523_blink_wait(u8 *p, const u8 *prog, unsigned int ms)
{
	unsigned int units = DIV_ROUND_CLOSEST(min(ms, LP5523_BLINK_MS_MAX) * 1000,
					       LP5523_BLINK_UNIT_US);
	unsigned int full, rest;

	units = clamp(units, 1U, LP5523_BLINK_WAIT_MAX * LP5523_BLINK_LOOPS_MAX);
	full = units / LP5523_BLINK_WAIT_MAX;
	rest = units % LP5523_BLINK_WAIT_MAX;
	if (full) {
		unsigned int step = (p - prog) / 2;

		*p++ = 0x40 | LP5523_BLINK_WAIT_MAX << 1;
		*p++ = 0x00;
		if (full > 1) {
			unsigned int branch = 0xa000 | (full - 1) << 7 | step;

			*p++ = branch >> 8;
			*p++ = branch & 0xff;
		}
	}
	if (rest) {
		*p++ = 0x40 | rest << 1;
		*p++ = 0x00;
	}
	return p;
}

/* chip->lock held */
static int lp5523_blink_run(struct lp5523_rainbow *rb)
{
	static const u16 map[3] = { 0x0c0, 0x005, 0x00a };
	static const u8 run_bit[3] = { LP5523_RUN_ENG1, LP5523_RUN_ENG2, LP5523_RUN_ENG3 };
	struct lp55xx_chip *chip = rb->chip;
	u8 run = 0;
	int i, ret = 0;

	lp55xx_stop_all_engine(chip);
	for (i = 0; i < LP5523_MAX_LEDS; i++)
		if (LP5523_RAINBOW_LEDS & BIT(i))
			ret |= lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + i, 0);
	for (i = 0; i < 3; i++) {
		u8 prog[LP55xx_BYTES_PER_PAGE] = { };
		u8 *p = prog;

		if (!rb->blink_rgb[i])
			continue;
		*p++ = map[i] >> 8;
		*p++ = map[i] & 0xff;
		*p++ = 0x9c;
		*p++ = i * (LP55xx_BYTES_PER_PAGE / 2);
		*p++ = 0x40;
		*p++ = rb->blink_rgb[i];
		p = lp5523_blink_wait(p, prog, rb->blink_on_ms);
		*p++ = 0x40;
		*p++ = 0x00;
		p = lp5523_blink_wait(p, prog, rb->blink_off_ms);
		*p++ = 0xa0;
		*p++ = 0x02;
		ret |= lp5523_rainbow_load(chip, LP55XX_ENGINE_1 + i, prog);
		run |= run_bit[i];
	}
	ret |= lp55xx_write(chip, LP5523_REG_ENABLE, LP5523_ENABLE | run);
	ret |= lp55xx_write(chip, LP5523_REG_OP_MODE, run);
	return ret;
}

/* chip->lock held: after a blink, also the channels that are off */
static void lp5523_restore_rgb_all(struct lp5523_rainbow *rb);

/* chip->lock held: the RGB PWMs back to what the LED class last asked for */
static void lp5523_restore_rgb(struct lp5523_rainbow *rb)
{
	struct lp55xx_chip *chip = rb->chip;
	struct lp55xx_led *led;
	int i, j;

	for (i = 0, led = rb->leds; i < chip->num_leds; i++, led++) {
		if (led->mc_cdev.num_colors) {
			for (j = 0; j < led->mc_cdev.num_colors; j++)
				lp55xx_write(chip, LP5523_REG_LED_PWM_BASE +
					     led->mc_cdev.subled_info[j].channel,
					     led->mc_cdev.subled_info[j].brightness);
		} else if (led->brightness &&
			   (LP5523_RAINBOW_LEDS & BIT(led->chan_nr))) {
			lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + led->chan_nr,
				     led->brightness);
		}
	}
}

/* End the rainbow: engines off, RGB PWMs back to what the LED class last asked for. */
static void lp5523_rainbow_stop(struct lp5523_rainbow *rb)
{
	struct lp55xx_chip *chip = rb->chip;
	struct lp55xx_led *led;
	int i;

	scoped_guard(mutex, &chip->lock) {
		if (!rb->on)
			return;
		rb->on = false;
		lp55xx_stop_all_engine(chip);
		for (i = 0; i < LP5523_MAX_LEDS; i++)
			if (LP5523_RAINBOW_LEDS & BIT(i))
				lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + i, 0);
		if (rb->charging) {
			/* back to linear dimming and the device tree currents */
			for (i = 0; i < LP5523_MAX_LEDS; i++)
				if (LP5523_RAINBOW_LEDS & BIT(i))
					lp55xx_write(chip, LP5523_REG_LED_CTRL_BASE + i, 0);
			for (i = 0, led = rb->leds; i < chip->num_leds; i++, led++)
				lp55xx_write(chip, LP5523_REG_LED_CURRENT_BASE + led->chan_nr,
					     led->led_current);
		}
		if (rb->blink)
			lp5523_blink_run(rb);
		else
			lp5523_restore_rgb(rb);
	}
	cancel_delayed_work_sync(&rb->work);
	dev_info(&chip->cl->dev, "%s off\n", rb->charging ? "charging LED dimming" : "boot rainbow");
}

/*
 * While the rainbow runs, brightness for its channels is only remembered (led->brightness,
 * set by the caller); lp5523_rainbow_stop() writes it.
 */
static int lp5523_led_brightness(struct lp55xx_led *led)
{
	struct lp55xx_chip *chip = led->chip;

	guard(mutex)(&chip->lock);

	if (lp5523_rainbow_owns(chip, BIT(led->chan_nr)))
		return 0;
	return lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + led->chan_nr, led->brightness);
}

static int lp5523_multicolor_brightness(struct lp55xx_led *led)
{
	struct lp55xx_chip *chip = led->chip;
	unsigned int leds = 0;
	int i, ret = 0;

	guard(mutex)(&chip->lock);

	for (i = 0; i < led->mc_cdev.num_colors; i++)
		leds |= BIT(led->mc_cdev.subled_info[i].channel);
	if (lp5523_rainbow_owns(chip, leds))
		return 0;
	for (i = 0; i < led->mc_cdev.num_colors && !ret; i++)
		ret = lp55xx_write(chip, LP5523_REG_LED_PWM_BASE +
				   led->mc_cdev.subled_info[i].channel,
				   led->mc_cdev.subled_info[i].brightness);
	return ret;
}

static void lp5523_restore_rgb_all(struct lp5523_rainbow *rb)
{
	int i;

	for (i = 0; i < LP5523_MAX_LEDS; i++)
		if (LP5523_RAINBOW_LEDS & BIT(i))
			lp55xx_write(rb->chip, LP5523_REG_LED_PWM_BASE + i, 0);
	lp5523_restore_rgb(rb);
}

static ssize_t lp5523_effect_show(struct device *dev, char *buf, bool charging)
{
	struct lp5523_rainbow *rb = lp5523_rainbow;

	return sysfs_emit(buf, "%d\n", rb && rb->chip->cl == to_i2c_client(dev) &&
			  READ_ONCE(rb->on) && READ_ONCE(rb->charging) == charging);
}

/* 1 = start this effect (ending the other one), 0 = end it if it is the one running */
static ssize_t lp5523_effect_store(struct device *dev, const char *buf, size_t len,
				   bool charging)
{
	struct lp5523_rainbow *rb = lp5523_rainbow;
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (!rb || rb->chip->cl != to_i2c_client(dev))
		return -ENODEV;
	if (READ_ONCE(rb->on) && (on || READ_ONCE(rb->charging) == charging))
		lp5523_rainbow_stop(rb);
	if (on && charging)
		lp5523_charging_start(rb);
	else if (on)
		lp5523_rainbow_start(rb);
	return len;
}

static ssize_t boot_rainbow_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	return lp5523_effect_show(dev, buf, false);
}

static ssize_t boot_rainbow_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	return lp5523_effect_store(dev, buf, len, false);
}
static DEVICE_ATTR_RW(boot_rainbow);

static ssize_t charging_led_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	return lp5523_effect_show(dev, buf, true);
}

static ssize_t charging_led_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	return lp5523_effect_store(dev, buf, len, true);
}
static DEVICE_ATTR_RW(charging_led);

static ssize_t rgb_blink_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct lp5523_rainbow *rb = lp5523_rainbow;

	if (!rb || rb->chip->cl != to_i2c_client(dev))
		return -ENODEV;
	guard(mutex)(&rb->chip->lock);
	if (!rb->blink)
		return sysfs_emit(buf, "0\n");
	return sysfs_emit(buf, "%u %u %u %u %u\n", rb->blink_rgb[0], rb->blink_rgb[1],
			  rb->blink_rgb[2], rb->blink_on_ms, rb->blink_off_ms);
}

/*
 * "<red> <green> <blue> <on ms> <off ms>" (levels 0..255): blink with this colour;
 * "0": stop, the channels show the brightness of their LED class devices again.
 * While the boot rainbow or the charging effect runs the request is kept and starts when the
 * effect ends.
 */
static ssize_t rgb_blink_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t len)
{
	struct lp5523_rainbow *rb = lp5523_rainbow;
	unsigned int v[5];
	int n, ret = 0;

	if (!rb || rb->chip->cl != to_i2c_client(dev))
		return -ENODEV;
	n = sscanf(buf, "%u %u %u %u %u", &v[0], &v[1], &v[2], &v[3], &v[4]);
	if (n == 1 && !v[0]) {
		guard(mutex)(&rb->chip->lock);
		if (rb->blink) {
			rb->blink = false;
			if (!rb->on) {
				lp55xx_stop_all_engine(rb->chip);
				lp5523_restore_rgb_all(rb);
			}
		}
		return len;
	}
	if (n != 5 || v[0] > 255 || v[1] > 255 || v[2] > 255 || !v[3] || !v[4] ||
	    !(v[0] | v[1] | v[2]))
		return -EINVAL;
	scoped_guard(mutex, &rb->chip->lock) {
		rb->blink = true;
		rb->blink_rgb[0] = v[0];
		rb->blink_rgb[1] = v[1];
		rb->blink_rgb[2] = v[2];
		rb->blink_on_ms = v[3];
		rb->blink_off_ms = v[4];
		if (!rb->on)
			ret = lp5523_blink_run(rb);
	}
	if (ret)
		dev_warn(dev, "rgb blink: register write failed\n");
	return len;
}
static DEVICE_ATTR_RW(rgb_blink);

static int lp5523_post_init_device(struct lp55xx_chip *chip)
{
	int ret;
	int val;

	ret = lp55xx_write(chip, LP5523_REG_ENABLE, LP5523_ENABLE);
	if (ret)
		return ret;

	/* Chip startup time is 500 us, 1 - 2 ms gives some margin */
	usleep_range(1000, 2000);

	val = LP5523_DEFAULT_CONFIG;
	val |= (chip->pdata->charge_pump_mode << LP5523_CP_MODE_SHIFT) & LP5523_CP_MODE_MASK;

	ret = lp55xx_write(chip, LP5523_REG_CONFIG, val);
	if (ret)
		return ret;

	/* turn on all leds */
	ret = lp55xx_write(chip, LP5523_REG_ENABLE_LEDS_MSB, 0x01);
	if (ret)
		return ret;

	ret = lp55xx_write(chip, LP5523_REG_ENABLE_LEDS_LSB, 0xff);
	if (ret)
		return ret;

	return lp5523_init_program_engine(chip);
}

static void lp5523_run_engine(struct lp55xx_chip *chip, bool start)
{
	/* stop engine */
	if (!start) {
		lp55xx_stop_engine(chip);
		lp55xx_turn_off_channels(chip);
		return;
	}

	lp55xx_run_engine_common(chip);
}

static int lp5523_init_program_engine(struct lp55xx_chip *chip)
{
	int i;
	int j;
	int ret;
	u8 status;
	/* one pattern per engine setting LED MUX start and stop addresses */
	static const u8 pattern[][LP55xx_BYTES_PER_PAGE] =  {
		{ 0x9c, 0x30, 0x9c, 0xb0, 0x9d, 0x80, 0xd8, 0x00, 0},
		{ 0x9c, 0x40, 0x9c, 0xc0, 0x9d, 0x80, 0xd8, 0x00, 0},
		{ 0x9c, 0x50, 0x9c, 0xd0, 0x9d, 0x80, 0xd8, 0x00, 0},
	};

	/* hardcode 32 bytes of memory for each engine from program memory */
	ret = lp55xx_write(chip, LP5523_REG_CH1_PROG_START, 0x00);
	if (ret)
		return ret;

	ret = lp55xx_write(chip, LP5523_REG_CH2_PROG_START, 0x10);
	if (ret)
		return ret;

	ret = lp55xx_write(chip, LP5523_REG_CH3_PROG_START, 0x20);
	if (ret)
		return ret;

	/* write LED MUX address space for each engine */
	for (i = LP55XX_ENGINE_1; i <= LP55XX_ENGINE_3; i++) {
		chip->engine_idx = i;
		lp55xx_load_engine(chip);

		for (j = 0; j < LP55xx_BYTES_PER_PAGE; j++) {
			ret = lp55xx_write(chip, LP5523_REG_PROG_MEM + j,
					pattern[i - 1][j]);
			if (ret)
				goto out;
		}
	}

	lp5523_run_engine(chip, true);

	/* Let the programs run for couple of ms and check the engine status */
	usleep_range(3000, 6000);
	ret = lp55xx_read(chip, LP5523_REG_STATUS, &status);
	if (ret)
		goto out;
	status &= LP5523_ENG_STATUS_MASK;

	if (status != LP5523_ENG_STATUS_MASK) {
		dev_err(&chip->cl->dev,
			"could not configure LED engine, status = 0x%.2x\n",
			status);
		ret = -1;
	}

out:
	lp55xx_stop_all_engine(chip);
	return ret;
}

static ssize_t lp5523_selftest(struct device *dev,
			       struct device_attribute *attr,
			       char *buf)
{
	struct lp55xx_led *led = i2c_get_clientdata(to_i2c_client(dev));
	struct lp55xx_chip *chip = led->chip;
	struct lp55xx_platform_data *pdata = chip->pdata;
	int ret, pos = 0;
	u8 status, adc, vdd, i;

	guard(mutex)(&chip->lock);

	ret = lp55xx_read(chip, LP5523_REG_STATUS, &status);
	if (ret < 0)
		return sysfs_emit(buf, "FAIL\n");

	/* Check that ext clock is really in use if requested */
	if (pdata->clock_mode == LP55XX_CLOCK_EXT) {
		if  ((status & LP5523_EXT_CLK_USED) == 0)
			return sysfs_emit(buf, "FAIL\n");
	}

	/* Measure VDD (i.e. VBAT) first (channel 16 corresponds to VDD) */
	lp55xx_write(chip, LP5523_REG_LED_TEST_CTRL, LP5523_EN_LEDTEST | 16);
	usleep_range(3000, 6000); /* ADC conversion time is typically 2.7 ms */
	ret = lp55xx_read(chip, LP5523_REG_STATUS, &status);
	if (ret < 0)
		return sysfs_emit(buf, "FAIL\n");

	if (!(status & LP5523_LEDTEST_DONE))
		usleep_range(3000, 6000); /* Was not ready. Wait little bit */

	ret = lp55xx_read(chip, LP5523_REG_LED_TEST_ADC, &vdd);
	if (ret < 0)
		return sysfs_emit(buf, "FAIL\n");

	vdd--;	/* There may be some fluctuation in measurement */

	for (i = 0; i < pdata->num_channels; i++) {
		/* Skip disabled channels */
		if (pdata->led_config[i].led_current == 0)
			continue;

		/* Set default current */
		lp55xx_write(chip, LP5523_REG_LED_CURRENT_BASE + led->chan_nr,
			pdata->led_config[i].led_current);

		lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + led->chan_nr,
			     0xff);
		/* let current stabilize 2 - 4ms before measurements start */
		usleep_range(2000, 4000);
		lp55xx_write(chip, LP5523_REG_LED_TEST_CTRL,
			     LP5523_EN_LEDTEST | led->chan_nr);
		/* ADC conversion time is 2.7 ms typically */
		usleep_range(3000, 6000);
		ret = lp55xx_read(chip, LP5523_REG_STATUS, &status);
		if (ret < 0)
			return sysfs_emit(buf, "FAIL\n");

		if (!(status & LP5523_LEDTEST_DONE))
			usleep_range(3000, 6000); /* Was not ready. Wait. */

		ret = lp55xx_read(chip, LP5523_REG_LED_TEST_ADC, &adc);
		if (ret < 0)
			return sysfs_emit(buf, "FAIL\n");

		if (adc >= vdd || adc < LP5523_ADC_SHORTCIRC_LIM)
			pos += sysfs_emit_at(buf, pos, "LED %d FAIL\n",
					     led->chan_nr);

		lp55xx_write(chip, LP5523_REG_LED_PWM_BASE + led->chan_nr,
			     0x00);

		/* Restore current */
		lp55xx_write(chip, LP5523_REG_LED_CURRENT_BASE + led->chan_nr,
			     led->led_current);
		led++;
	}

	return pos == 0 ? sysfs_emit(buf, "OK\n") : pos;
}

LP55XX_DEV_ATTR_ENGINE_MODE(1);
LP55XX_DEV_ATTR_ENGINE_MODE(2);
LP55XX_DEV_ATTR_ENGINE_MODE(3);
LP55XX_DEV_ATTR_ENGINE_LEDS(1);
LP55XX_DEV_ATTR_ENGINE_LEDS(2);
LP55XX_DEV_ATTR_ENGINE_LEDS(3);
LP55XX_DEV_ATTR_ENGINE_LOAD(1);
LP55XX_DEV_ATTR_ENGINE_LOAD(2);
LP55XX_DEV_ATTR_ENGINE_LOAD(3);
static LP55XX_DEV_ATTR_RO(selftest, lp5523_selftest);
LP55XX_DEV_ATTR_MASTER_FADER(1);
LP55XX_DEV_ATTR_MASTER_FADER(2);
LP55XX_DEV_ATTR_MASTER_FADER(3);
static LP55XX_DEV_ATTR_RW(master_fader_leds, lp55xx_show_master_fader_leds,
			  lp55xx_store_master_fader_leds);

static struct attribute *lp5523_attributes[] = {
	&dev_attr_engine1_mode.attr,
	&dev_attr_engine2_mode.attr,
	&dev_attr_engine3_mode.attr,
	&dev_attr_engine1_load.attr,
	&dev_attr_engine2_load.attr,
	&dev_attr_engine3_load.attr,
	&dev_attr_engine1_leds.attr,
	&dev_attr_engine2_leds.attr,
	&dev_attr_engine3_leds.attr,
	&dev_attr_selftest.attr,
	&dev_attr_master_fader1.attr,
	&dev_attr_master_fader2.attr,
	&dev_attr_master_fader3.attr,
	&dev_attr_master_fader_leds.attr,
	&dev_attr_boot_rainbow.attr,
	&dev_attr_charging_led.attr,
	&dev_attr_rgb_blink.attr,
	NULL,
};

static const struct attribute_group lp5523_group = {
	.attrs = lp5523_attributes,
};

/* Chip specific configurations */
static struct lp55xx_device_config lp5523_cfg = {
	.reg_op_mode = {
		.addr = LP5523_REG_OP_MODE,
	},
	.reg_exec = {
		.addr = LP5523_REG_ENABLE,
	},
	.engine_busy = {
		.addr = LP5523_REG_STATUS,
		.mask  = LP5523_ENGINE_BUSY,
	},
	.reset = {
		.addr = LP5523_REG_RESET,
		.val  = LP5523_RESET,
	},
	.enable = {
		.addr = LP5523_REG_ENABLE,
		.val  = LP5523_ENABLE,
	},
	.prog_mem_base = {
		.addr = LP5523_REG_PROG_MEM,
	},
	.reg_led_pwm_base = {
		.addr = LP5523_REG_LED_PWM_BASE,
	},
	.reg_led_current_base = {
		.addr = LP5523_REG_LED_CURRENT_BASE,
	},
	.reg_master_fader_base = {
		.addr = LP5523_REG_MASTER_FADER_BASE,
	},
	.reg_led_ctrl_base = {
		.addr = LP5523_REG_LED_CTRL_BASE,
	},
	.pages_per_engine   = LP5523_PAGES_PER_ENGINE,
	.max_channel  = LP5523_MAX_LEDS,
	.post_init_device   = lp5523_post_init_device,
	.brightness_fn      = lp5523_led_brightness,
	.multicolor_brightness_fn = lp5523_multicolor_brightness,
	.set_led_current    = lp55xx_set_led_current,
	.firmware_cb        = lp55xx_firmware_loaded_cb,
	.run_engine         = lp5523_run_engine,
	.dev_attr_group     = &lp5523_group,
};

static const struct i2c_device_id lp5523_id[] = {
	{ .name = "lp5523",  .driver_data = (kernel_ulong_t)&lp5523_cfg },
	{ .name = "lp55231", .driver_data = (kernel_ulong_t)&lp5523_cfg },
	{ }
};

MODULE_DEVICE_TABLE(i2c, lp5523_id);

static const struct of_device_id of_lp5523_leds_match[] = {
	{ .compatible = "national,lp5523", .data = &lp5523_cfg, },
	{ .compatible = "ti,lp55231", .data = &lp5523_cfg, },
	{},
};

MODULE_DEVICE_TABLE(of, of_lp5523_leds_match);

static int lp5523_probe(struct i2c_client *client)
{
	struct lp5523_rainbow *rb;
	struct lp55xx_led *led;
	int ret;

	ret = lp55xx_probe(client);
	if (ret)
		return ret;

	if (!of_property_read_bool(client->dev.of_node, "pantech,boot-rainbow") || lp5523_rainbow)
		return 0;

	rb = devm_kzalloc(&client->dev, sizeof(*rb), GFP_KERNEL);
	if (!rb)
		return 0;
	led = i2c_get_clientdata(client);
	rb->chip = led->chip;
	rb->leds = led;
	INIT_DELAYED_WORK(&rb->work, lp5523_rainbow_work);
	lp5523_rainbow = rb;
	/* the boot loader's charging mode breathes red instead of the rainbow (stock) */
	if (strstr(saved_command_line, "androidboot.mode=charger"))
		lp5523_charging_start(rb);
	else
		lp5523_rainbow_start(rb);
	return 0;
}

static void lp5523_remove(struct i2c_client *client)
{
	struct lp55xx_led *led = i2c_get_clientdata(client);
	struct lp5523_rainbow *rb = lp5523_rainbow;

	if (rb && rb->chip == led->chip) {
		lp5523_rainbow_stop(rb);
		lp5523_rainbow = NULL;
	}
	lp55xx_remove(client);
}

static struct i2c_driver lp5523_driver = {
	.driver = {
		.name	= "lp5523x",
		.of_match_table = of_lp5523_leds_match,
	},
	.probe		= lp5523_probe,
	.remove		= lp5523_remove,
	.id_table	= lp5523_id,
};

module_i2c_driver(lp5523_driver);

MODULE_AUTHOR("Mathias Nyman <mathias.nyman@nokia.com>");
MODULE_AUTHOR("Milo Kim <milo.kim@ti.com>");
MODULE_DESCRIPTION("LP5523 LED engine");
MODULE_LICENSE("GPL");
