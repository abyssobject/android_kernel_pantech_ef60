// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCD9320 ("Taiko") headset plug detection.
 *
 * A reduced port of the vendor msm-3.4 MBHC driver
 * (sound/soc/codecs/wcd9xxx-mbhc.c) with the board data of the Pantech EF60
 * (sound/soc/msm/msm8974.c: mbhc_cfg and def_taiko_mbhc_cal(), with
 * CONFIG_PANTECH_SND and CONFIG_PANTECH_SND_QCOM_PATCH set):
 *  - the plug is detected by the codec's own mechanical insertion detection
 *    (mbhc_cfg.insert_detect, no GPIO), a normally open switch
 *    (gpio_level_insert = 0), reported by the MBHC_JACK_SWITCH interrupt;
 *  - the plug type is found by measuring the microphone line of MIC BIAS2
 *    with the MBHC ADC while the 20 uA insertion detection current source
 *    drives it (cs_enable_flags has MBHC_CS_ENABLE_INSERTION and
 *    MBHC_CS_ENABLE_POLLING).
 *
 * Every register write is the vendor one of the function named in the
 * comment above it. What is NOT ported (see also the comments marked
 * "not ported" below):
 *  - button detection and with it the MBHC polling state machine, the
 *    thresholds it needs (wcd9xxx_mbhc_calc_thres(),
 *    wcd9xxx_calibrate_hs_polling()) and the switch of the micbias to VDDIO
 *    while a headphone amplifier runs; once the plug type is known the MBHC
 *    block is shut down, removal comes from the mechanical switch;
 *  - the plug type measurement with the real micbias
 *    (wcd9xxx_codec_get_plug_type()), which the vendor driver only uses when
 *    MIC BIAS2 is already enabled when the plug goes in. With the vendor
 *    "MIC BIAS2 is headset only" handling (see wcd9320.c) that does not
 *    happen without a headset;
 *  - the second microphone (ANC headset) detection of the "6-pole-jack",
 *    the further detection of an extension cable by the microphone line
 *    trigger (wcd9xxx_enable_hs_detect()), the forced micbias for headsets
 *    with a threshold microphone (micbias_enable), headphone impedance
 *    detection (disabled in the vendor build of this board), the headphone
 *    over current interrupts and the headphone amplifier/DAC switch-off
 *    around jack reports (wcd9xxx_set_and_turnoff_hph_padac());
 *  - the internal RC oscillator: the vendor driver runs the first
 *    measurement from it when no audio is active and the following ones
 *    from MCLK. Here every measurement runs from MCLK, the clock the
 *    calibration is done with.
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "wcd9320.h"

/* vendor wcd9xxx-mbhc.c */
#define WCD9320_NUM_DCE_PLUG_INS_DETECT		5
#define WCD9320_HS_DETECT_PLUG_TIME_MS		(5 * 1000)
#define WCD9320_HS_DETECT_PLUG_INTERVAL_MS	100
#define WCD9320_SWCH_IRQ_DEBOUNCE_TIME_US	5000
#define WCD9320_GND_MIC_SWAP_THRESHOLD		2
#define WCD9320_VDDIO_MICBIAS_MV		1800
#define WCD9320_HPHL_STATUS_READY_WAIT_US	1000
#define WCD9320_MUX_SWITCH_READY_WAIT_MS	50
#define WCD9320_MEAS_INVALID_RANGE_LOW_MV	20
#define WCD9320_MEAS_INVALID_RANGE_HIGH_MV	80
#define WCD9320_CS_MEAS_INVALID_RANGE_LOW_MV	160
#define WCD9320_CS_MEAS_INVALID_RANGE_HIGH_MV	265
#define WCD9320_MBHC_NSC_CS			9
#define WCD9320_V_CS_HS_MAX			500
#define WCD9320_V_CS_NO_MIC			5
#define WCD9320_MB_MEAS_DELTA_MAX_MV		80
#define WCD9320_CS_MEAS_DELTA_MAX_MV		12
/* Pantech: HEADPHONE_REPORT_FORCE_SKIP_MAX_NUM */
#define WCD9320_HEADPHONE_REPORT_SKIP_NUM	5

/* vendor msm8974.c def_taiko_mbhc_cal(), CONFIG_PANTECH_SND values */
#define WCD9320_CAL_T_SHUTDOWN_PLUG_REM_US	255
#define WCD9320_CAL_MBHC_NSA			4
#define WCD9320_CAL_MBHC_NAVG			4
#define WCD9320_CAL_MIC_CURRENT			1	/* TAIKO_PID_MIC_5_UA */
#define WCD9320_CAL_V_NO_MIC			30
#define WCD9320_CAL_V_HS_MAX			2900
#define WCD9320_CAL_NC				1
#define WCD9320_CAL_N_MEAS			3
#define WCD9320_CAL_MBHC_NSC			11
static const u8 wcd9320_cal_fir_c[8] = { 62, 124 };
/* indexed by MCLK rate: 12.288 MHz, 9.6 MHz */
static const u8 wcd9320_cal_n_ready[2] = { 80, 68 };
static const u8 wcd9320_cal_n_cic[2] = { 60, 47 };
static const u8 wcd9320_cal_gain[2] = { 11, 9 };

/* vendor mbhc_cfg.micbias = MBHC_MICBIAS2 */
#define WCD9320_MBHC_MICBIAS			1
#define WCD9320_MBHC_MICB_CTL			WCD9320_A_MICB_2_CTL
#define WCD9320_MBHC_MICB_MBHC			WCD9320_A_MICB_2_MBHC

#define WCD9320_MBHC_JACK_MASK	(SND_JACK_HEADSET | SND_JACK_LINEOUT)

/* vendor enum wcd9xxx_mbhc_plug_type */
enum wcd9320_plug_type {
	PLUG_TYPE_INVALID = -1,
	PLUG_TYPE_NONE,
	PLUG_TYPE_HEADSET,
	PLUG_TYPE_HEADPHONE,
	PLUG_TYPE_HIGH_HPH,
	PLUG_TYPE_GND_MIC_SWAP,
};

/* vendor struct wcd9xxx_mbhc_detect */
struct wcd9320_mbhc_detect {
	u16 dce;
	u16 hphl_status;
	bool swap_gnd;
	bool mic_bias;
	int vdces;
	enum wcd9320_plug_type type;
};

struct wcd9320_mbhc {
	struct snd_soc_component *comp;
	struct device *dev;
	struct wcd9320_mbhc_cfg cfg;
	struct snd_soc_jack jack;

	/* vendor codec_resource_lock: detection state and MBHC block usage */
	struct mutex lock;
	struct work_struct correct_plug_work;
	bool work_stop;
	bool started;

	enum wcd9320_plug_type current_plug;
	int hph_status;
	bool cs_enabled;
	u8 scaling_mux_in;
	/* Pantech: find_plug_type_attempt_cnt */
	unsigned int attempt_cnt;

	/* vendor struct mbhc_internal_cal_data */
	s16 dce_z;
	s16 dce_nsc_cs_z;
	s16 sta_z;
	s16 dce_mb;
	s16 sta_mb;
	u32 t_dce;
	u32 t_sta;
	u32 t_sta_dce;
};

static void wcd9320_mbhc_usleep(u32 us)
{
	usleep_range(us, us + 100);
}

/* wcd9xxx_turn_onoff_override() */
static void wcd9320_mbhc_override(struct wcd9320_mbhc *mbhc, bool on)
{
	snd_soc_component_update_bits(mbhc->comp, WCD9320_A_CDC_MBHC_B1_CTL,
				      0x04, on ? 0x04 : 0x00);
}

/* wcd9xxx_turn_onoff_rel_detection() */
static void wcd9320_mbhc_rel_detection(struct wcd9320_mbhc *mbhc, bool on)
{
	snd_soc_component_update_bits(mbhc->comp, WCD9320_A_CDC_MBHC_B1_CTL,
				      0x02, on ? 0x02 : 0x00);
}

/* wcd9xxx_read_sta_result() */
static s16 wcd9320_mbhc_read_sta_result(struct snd_soc_component *comp)
{
	u8 msb, lsb;

	msb = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B3_STATUS);
	lsb = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B2_STATUS);

	return (s16)((msb << 8) | lsb);
}

/* wcd9xxx_read_dce_result() */
static s16 wcd9320_mbhc_read_dce_result(struct snd_soc_component *comp)
{
	u8 msb, lsb;

	msb = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B5_STATUS);
	lsb = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B4_STATUS);

	return (s16)((msb << 8) | lsb);
}

/*
 * __wcd9xxx_codec_sta_dce() with mbhc_cfg.do_recalibration = true. The
 * vendor code masks the "DCE estimation complete" interrupt around the
 * measurement; that interrupt is never enabled here.
 */
static s16 __wcd9320_mbhc_sta_dce(struct wcd9320_mbhc *mbhc, bool dce,
				  bool override_bypass, bool noreldetection)
{
	struct snd_soc_component *comp = mbhc->comp;
	s16 bias_value;

	if (noreldetection)
		wcd9320_mbhc_rel_detection(mbhc, false);

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x2, 0x0);
	/* turn on the override */
	if (!override_bypass)
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					      0x4, 0x4);
	if (dce) {
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x8, 0x8);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x4);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x8, 0x0);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x2, 0x2);
		wcd9320_mbhc_usleep(mbhc->t_sta_dce);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x4);
		wcd9320_mbhc_usleep(mbhc->t_dce);
		bias_value = wcd9320_mbhc_read_dce_result(comp);
	} else {
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x8, 0x8);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x2);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x8, 0x0);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x2, 0x2);
		wcd9320_mbhc_usleep(mbhc->t_sta_dce);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x2);
		wcd9320_mbhc_usleep(mbhc->t_sta);
		bias_value = wcd9320_mbhc_read_sta_result(comp);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x8, 0x8);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x0);
	}
	/* turn off the override after measuring the mic voltage */
	if (!override_bypass)
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					      0x04, 0x00);

	if (noreldetection)
		wcd9320_mbhc_rel_detection(mbhc, true);

	return bias_value;
}

/* wcd9xxx_codec_sta_dce(): bypass the override if it is already enabled */
static s16 wcd9320_mbhc_sta_dce(struct wcd9320_mbhc *mbhc, bool dce, bool norel)
{
	bool override_bypass;

	override_bypass = snd_soc_component_read(mbhc->comp,
						 WCD9320_A_CDC_MBHC_B1_CTL) & 0x04;

	return __wcd9320_mbhc_sta_dce(mbhc, dce, override_bypass, norel);
}

/*
 * __wcd9xxx_codec_sta_dce_v(), DCE case: ADC code to millivolt. A broken
 * calibration (no difference between the zero and the micbias code) gives
 * 0 mV instead of a division by zero.
 */
static int wcd9320_mbhc_dce_to_mv(struct wcd9320_mbhc *mbhc, u16 bias_value,
				  s16 z, u32 micb_mv)
{
	s16 value = (s16)bias_value;
	s16 mb = mbhc->dce_mb;

	if (mb == z)
		return 0;

	return (value - z) * (s32)micb_mv / (mb - z);
}

/*
 * wcd9xxx_update_mbhc_clk_rate(): clock rate dependent wait times and
 * timers. The clock is always MCLK here (see the header comment).
 */
static void wcd9320_mbhc_update_clk_rate(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	u32 rate = mbhc->cfg.mclk_rate;
	int idx = (rate == 12288000) ? 0 : 1;
	u8 ncic = wcd9320_cal_n_cic[idx];
	u8 npoll, nbounce_wait;

	mbhc->t_dce = (1000 * 512 * ncic * (WCD9320_CAL_N_MEAS + 1)) /
		      (rate / 1000);
	/* give extra margin to sta for safety */
	mbhc->t_sta = (1000 * 128 * (WCD9320_CAL_MBHC_NAVG + 1)) /
		      (rate / 1000) + 250;
	mbhc->t_sta_dce = ((1000 * 256) / (rate / 1000) *
			   wcd9320_cal_n_ready[idx]) + 10;

	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_TIMER_B1_CTL,
				wcd9320_cal_n_ready[idx]);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_TIMER_B6_CTL, ncic);

	if (rate == 12288000) {
		npoll = 4;
		nbounce_wait = 30;
	} else {
		npoll = 3;
		nbounce_wait = 23;
	}

	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_TIMER_B2_CTL, npoll);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_TIMER_B3_CTL,
				nbounce_wait);
}

/**
 * wcd9320_mbhc_mclk_on - the codec clock block was switched on (to MCLK)
 * @mbhc: headset detection
 *
 * wcd9xxx_event_notify(), WCD9XXX_EVENT_POST_MCLK_ON: change to the lower
 * TX anti aliasing filter frequency and program the clock rate dependent
 * values. Called with the clock lock of the codec driver held.
 */
void wcd9320_mbhc_mclk_on(struct wcd9320_mbhc *mbhc)
{
	snd_soc_component_update_bits(mbhc->comp, WCD9320_A_TX_COM_BIAS,
				      BIT(4), BIT(4));
	wcd9320_mbhc_update_clk_rate(mbhc);
}

/* wcd9xxx_swch_level_remove(), mbhc_cfg.insert_detect case */
static bool wcd9320_mbhc_swch_level_remove(struct wcd9320_mbhc *mbhc)
{
	return snd_soc_component_read(mbhc->comp,
				      WCD9320_A_MBHC_INSERT_DET_STATUS) & BIT(2);
}

/*
 * wcd9xxx_insert_detect_setup() with gpio_level_insert = 0 (Pantech:
 * normally open plug detection switch).
 */
static void wcd9320_mbhc_insert_detect_setup(struct wcd9320_mbhc *mbhc, bool ins)
{
	struct snd_soc_component *comp = mbhc->comp;

	/* disable detection to avoid a glitch */
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_INSERT_DETECT, 1, 0);
	snd_soc_component_write(comp, WCD9320_A_MBHC_INSERT_DETECT,
				0x6C | (ins ? BIT(1) : 0));
	/* re-enable detection */
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_INSERT_DETECT, 1, 1);
}

/*
 * wcd9xxx_jack_report(): the microphone state gates MIC BIAS2 (vendor
 * WCD9XXX_COND_HPH_MIC). The vendor jack has no DAPM pins either
 * (snd_soc_jack_report_no_dapm()).
 */
static void wcd9320_mbhc_jack_report(struct wcd9320_mbhc *mbhc, int status)
{
	wcd9320_set_hs_mic_present(mbhc->comp, status & SND_JACK_MICROPHONE);
	snd_soc_jack_report(&mbhc->jack, status, WCD9320_MBHC_JACK_MASK);
}

/*
 * wcd9xxx_report_plug(). Not ported: button release, the forced micbias
 * (micbias_enable), impedance detection, the over current reports and the
 * headphone PA/DAC handling (wcd9xxx_set_and_turnoff_hph_padac(),
 * wcd9xxx_clr_and_turnon_hph_padac()).
 *
 * @plug is the plug type to remember; a plug with swapped ground and
 * microphone contacts (vendor SND_JACK_UNSUPPORTED, which mainline does not
 * have) is reported as a headphone.
 */
static void wcd9320_mbhc_report_plug(struct wcd9320_mbhc *mbhc, bool insertion,
				     int jack_type, enum wcd9320_plug_type plug)
{
	lockdep_assert_held(&mbhc->lock);

	if (!insertion) {
		mbhc->hph_status &= ~jack_type;
		dev_info(mbhc->dev, "jack: removal (0x%x)\n", mbhc->hph_status);
		wcd9320_mbhc_jack_report(mbhc, mbhc->hph_status);
		mbhc->current_plug = PLUG_TYPE_NONE;
	} else {
		/*
		 * Report removal of the current jack type (vendor
		 * detect_extn_cable = true); headphone to headset does not
		 * report a headphone removal.
		 */
		if (!(mbhc->current_plug == PLUG_TYPE_HEADPHONE &&
		      jack_type == SND_JACK_HEADSET) &&
		    mbhc->hph_status && mbhc->hph_status != jack_type) {
			wcd9320_mbhc_jack_report(mbhc, 0);
			mbhc->hph_status &= ~WCD9320_MBHC_JACK_MASK;
		}

		mbhc->hph_status |= jack_type;
		mbhc->current_plug = plug;

		dev_info(mbhc->dev, "jack: insertion, plug type %d (0x%x)\n",
			 plug, mbhc->hph_status);
		wcd9320_mbhc_jack_report(mbhc, mbhc->hph_status);
	}
	/* set up the insert detection for the opposite event */
	wcd9320_mbhc_insert_detect_setup(mbhc, !insertion);
}

/*
 * wcd9xxx_shutdown_hs_removal_detect() / wcd9xxx_cleanup_hs_polling(). The
 * micbias is never switched to VDDIO here, so there is nothing to switch
 * back (__wcd9xxx_switch_micbias(mbhc, 0, false, false)).
 */
static void wcd9320_mbhc_cleanup_hs_polling(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	bool clk;

	lockdep_assert_held(&mbhc->lock);

	/* needs the MBHC clock */
	clk = !wcd9320_mclk_get(comp);

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x2, 0x2);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x6, 0x0);

	wcd9320_mbhc_usleep(WCD9320_CAL_T_SHUTDOWN_PLUG_REM_US);

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0xA, 0x8);

	if (clk)
		wcd9320_mclk_put(comp);

	snd_soc_component_write(comp, WCD9320_A_MBHC_SCALING_MUX_1, 0x00);
}

/* wcd9xxx_codec_hphr_gnd_switch() */
static void wcd9320_mbhc_hphr_gnd_switch(struct wcd9320_mbhc *mbhc, bool on)
{
	snd_soc_component_update_bits(mbhc->comp, WCD9320_A_MBHC_HPH, 0x01, on);
	if (on)
		usleep_range(5000, 5100);
}

/* wcd9xxx_hphl_status() */
static u16 wcd9320_mbhc_hphl_status(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	u16 hph, status;

	hph = snd_soc_component_read(comp, WCD9320_A_MBHC_HPH);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_HPH, 0x12, 0x02);
	wcd9320_mbhc_usleep(WCD9320_HPHL_STATUS_READY_WAIT_US);
	status = snd_soc_component_read(comp, WCD9320_A_RX_HPH_L_STATUS);
	snd_soc_component_write(comp, WCD9320_A_MBHC_HPH, hph);

	return status;
}

/*
 * wcd9xxx_mbhc_setup_hs_polling(), which also returns the first DCE
 * measurement. With do_recalibration the thresholds are not programmed
 * here (and they are not ported at all).
 */
static s16 wcd9320_mbhc_setup_hs_polling(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	u8 cfilt_mode;
	s16 bias_value;

	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x05, 0x01);

	/* make sure CFILT is in fast mode, save the current mode */
	cfilt_mode = snd_soc_component_read(comp, mbhc->cfg.cfilt_ctl_reg);
	snd_soc_component_update_bits(comp, mbhc->cfg.cfilt_ctl_reg, 0x70, 0x00);

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x2, 0x2);
	snd_soc_component_write(comp, WCD9320_A_MBHC_SCALING_MUX_1,
				mbhc->scaling_mux_in);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_SCALING_MUX_1,
				      0x80, 0x80);

	snd_soc_component_update_bits(comp, WCD9320_A_TX_7_MBHC_EN, 0x80, 0x80);
	snd_soc_component_update_bits(comp, WCD9320_A_TX_7_MBHC_EN, 0x1F, 0x1C);
	snd_soc_component_update_bits(comp, WCD9320_A_TX_7_MBHC_TEST_CTL,
				      0x40, 0x40);

	snd_soc_component_update_bits(comp, WCD9320_A_TX_7_MBHC_EN, 0x80, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x8, 0x8);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x8, 0x0);

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x2, 0x2);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x8, 0x8);

	/* don't flip the override */
	bias_value = __wcd9320_mbhc_sta_dce(mbhc, true, true, true);
	snd_soc_component_write(comp, mbhc->cfg.cfilt_ctl_reg, cfilt_mode);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_HPH, 0x13, 0x00);

	return bias_value;
}

/* wcd9xxx_get_z(): measure the ADC codes of 0 V */
static void wcd9320_mbhc_get_z(struct wcd9320_mbhc *mbhc, s16 *dce_z,
			       s16 *sta_z, bool norel)
{
	struct snd_soc_component *comp = mbhc->comp;
	unsigned int reg0, reg1;
	int change;

	/* pull down micbias to ground and disconnect the VDDIO switch */
	reg0 = snd_soc_component_read(comp, WCD9320_MBHC_MICB_CTL);
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL, 0x81, 0x1);
	reg1 = snd_soc_component_read(comp, WCD9320_MBHC_MICB_MBHC);
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC, BIT(7), 0);

	/*
	 * Disconnect the override from micbias (the vendor code passes the
	 * value 1 << 0 with the mask 1 << 4, which clears bit 4).
	 */
	change = snd_soc_component_update_bits(comp, WCD9320_A_MAD_ANA_CTRL,
					       BIT(4), 0);
	usleep_range(1000, 2000);
	if (sta_z)
		*sta_z = wcd9320_mbhc_sta_dce(mbhc, false, norel);
	if (dce_z)
		*dce_z = wcd9320_mbhc_sta_dce(mbhc, true, norel);

	/* connect the override from micbias */
	if (change > 0)
		snd_soc_component_update_bits(comp, WCD9320_A_MAD_ANA_CTRL,
					      BIT(4), BIT(4));
	/* disable the pull down of micbias to ground */
	snd_soc_component_write(comp, WCD9320_MBHC_MICB_MBHC, reg1);
	snd_soc_component_write(comp, WCD9320_MBHC_MICB_CTL, reg0);
}

/*
 * wcd9xxx_recalibrate() with is_cs_enable = true. The recomputation of the
 * polling thresholds from the new zero codes (wcd9xxx_mbhc_calc_thres(),
 * wcd9xxx_calibrate_hs_polling()) is not ported.
 */
static void wcd9320_mbhc_recalibrate(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	s16 sta_z = 0, dce_z = 0;
	unsigned int reg;
	int change;

	/* recalibrate dce_z and sta_z */
	reg = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B1_CTL);
	change = snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					       0x78, WCD9320_CAL_MBHC_NSC << 3);
	wcd9320_mbhc_get_z(mbhc, &dce_z, &sta_z, true);
	if (change > 0)
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_B1_CTL, reg);
	if (dce_z && sta_z) {
		mbhc->dce_z = dce_z;
		mbhc->sta_z = sta_z;
	} else {
		dev_warn(mbhc->dev, "failed to get new dce_z/sta_z 0x%x/0x%x\n",
			 dce_z, sta_z);
	}

	/* recalibrate dce_nsc_cs_z */
	dce_z = 0;
	reg = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B1_CTL);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x78,
				      WCD9320_MBHC_NSC_CS << 3);
	wcd9320_mbhc_get_z(mbhc, &dce_z, NULL, true);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_B1_CTL, reg);
	if (dce_z)
		mbhc->dce_nsc_cs_z = dce_z;
}

/* wcd9xxx_turn_onoff_current_source() */
static void wcd9320_mbhc_current_source(struct wcd9320_mbhc *mbhc, bool on,
					bool highhph)
{
	struct snd_soc_component *comp = mbhc->comp;

	lockdep_assert_held(&mbhc->lock);

	if (on == mbhc->cs_enabled)
		return;

	if (on) {
		/* Nsc to 9 */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					      0x78, 0x48);
		/* pull down diode bit to 0 */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC,
					      0x01, 0x00);
		/* keep the low power insertion/removal detection disabled */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_INT_CTL,
					      0x01, 0x00);
		/*
		 * Enable the micbias current source: 20 uA, insertion
		 * detection current source enable, schmitt trigger enable.
		 */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC,
					      0xF0, 0xF0);
		/* disconnect the MBHC override from micbias and LDO_H */
		snd_soc_component_update_bits(comp, WCD9320_A_MAD_ANA_CTRL,
					      0x10, 0x00);
		mbhc->cs_enabled = true;
	} else {
		/* connect the MBHC override from micbias and LDO_H */
		snd_soc_component_update_bits(comp, WCD9320_A_MAD_ANA_CTRL,
					      0x10, 0x10);
		/* insertion detection current to the calibration value */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC, 0x60,
					      WCD9320_CAL_MIC_CURRENT << 5);
		if (!highhph) {
			/* insertion detection current source off */
			snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC,
						      0x80, 0x00);
			/* schmitt trigger off */
			snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC,
						      0x10, 0x00);
		}
		/* Nsc to the calibration value */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					      0x78, WCD9320_CAL_MBHC_NSC << 3);
		mbhc->cs_enabled = false;
	}
}

/*
 * wcd9xxx_cs_find_plug_type(). @size includes one unused entry, as in the
 * vendor code. Not ported: mbhc->micbias_enable for headsets whose
 * microphone has a threshold (it keeps MIC BIAS2 forced on in the vendor
 * driver; here MIC BIAS2 is only on while something records from it).
 */
static enum wcd9320_plug_type
wcd9320_mbhc_cs_find_plug_type(struct wcd9320_mbhc *mbhc,
			       struct wcd9320_mbhc_detect *dt, int size,
			       bool highhph, bool hphl_pa_on)
{
	struct wcd9320_mbhc_detect *d, *dprev = dt, *dmicbias = NULL, *dgnd = NULL;
	enum wcd9320_plug_type type = PLUG_TYPE_INVALID;
	int minv = 0, maxv = INT_MIN;
	int hs_max, no_mic, mb_mv;
	int highhph_cnt = 0;
	int i, ch, sz, delta_thr;
	s16 dce_z;

	sz = size - 1;
	for (i = 0, d = dt, ch = 0; i < sz; i++, d++) {
		if (d->mic_bias) {
			dce_z = mbhc->dce_z;
			mb_mv = mbhc->cfg.micb_mv;
			hs_max = WCD9320_CAL_V_HS_MAX;
			no_mic = WCD9320_CAL_V_NO_MIC;
		} else {
			dce_z = mbhc->dce_nsc_cs_z;
			mb_mv = WCD9320_VDDIO_MICBIAS_MV;
			hs_max = WCD9320_V_CS_HS_MAX;
			no_mic = WCD9320_V_CS_NO_MIC;
		}

		d->vdces = wcd9320_mbhc_dce_to_mv(mbhc, d->dce, dce_z, mb_mv);
		if (d->vdces < no_mic) {
			d->type = PLUG_TYPE_HEADPHONE;
		} else if (d->vdces >= hs_max) {
			d->type = PLUG_TYPE_HIGH_HPH;
			highhph_cnt++;
		} else {
			d->type = PLUG_TYPE_HEADSET;
		}

		dev_dbg(mbhc->dev, "DCE #%d, %04x, V %04d, HPHL %d TYPE %d%s%s\n",
			i, d->dce, d->vdces, d->hphl_status & 0x01, d->type,
			d->swap_gnd ? " (gnd swap)" : "",
			d->mic_bias ? " (micbias)" : "");

		ch += d->hphl_status & 0x01;
		if (!d->swap_gnd && !d->mic_bias) {
			if (maxv < d->vdces)
				maxv = d->vdces;
			if (!minv || minv > d->vdces)
				minv = d->vdces;
		}
		if ((!d->mic_bias &&
		     d->vdces >= WCD9320_CS_MEAS_INVALID_RANGE_LOW_MV &&
		     d->vdces <= WCD9320_CS_MEAS_INVALID_RANGE_HIGH_MV) ||
		    (d->mic_bias &&
		     d->vdces >= WCD9320_MEAS_INVALID_RANGE_LOW_MV &&
		     d->vdces <= WCD9320_MEAS_INVALID_RANGE_HIGH_MV)) {
			dev_dbg(mbhc->dev, "within invalid range\n");
			goto exit;
		}
	}

	delta_thr = (highhph_cnt == sz || highhph) ?
		    WCD9320_MB_MEAS_DELTA_MAX_MV : WCD9320_CS_MEAS_DELTA_MAX_MV;

	for (i = 0, d = dt; i < sz; i++, d++) {
		if (i > 0 && !d->mic_bias && !d->swap_gnd &&
		    d->type != dprev->type) {
			dev_dbg(mbhc->dev, "invalid, inconsistent types\n");
			goto exit;
		}

		if (!d->swap_gnd && !d->mic_bias &&
		    (abs(minv - d->vdces) > delta_thr ||
		     abs(maxv - d->vdces) > delta_thr)) {
			dev_dbg(mbhc->dev, "invalid, delta %dmv, %dmv and %dmv\n",
				d->vdces, minv, maxv);
			goto exit;
		} else if (d->swap_gnd) {
			dgnd = d;
		}

		if (!d->mic_bias && !d->swap_gnd)
			dprev = d;
		else if (d->mic_bias)
			dmicbias = d;
	}
	if (dgnd && dt->type != PLUG_TYPE_HEADSET && dt->type != dgnd->type) {
		dev_dbg(mbhc->dev, "invalid, inconsistent types\n");
		goto exit;
	}

	type = dt->type;
	if (dmicbias) {
		if (dmicbias->type == PLUG_TYPE_HEADSET &&
		    (dt->type == PLUG_TYPE_HIGH_HPH ||
		     dt->type == PLUG_TYPE_HEADSET)) {
			type = PLUG_TYPE_HEADSET;
			if (dt->type == PLUG_TYPE_HIGH_HPH)
				dev_dbg(mbhc->dev,
					"headset with threshold on MIC detected\n");
		}
	}

	if (type == PLUG_TYPE_HEADSET && dgnd && !dgnd->mic_bias) {
		/* if the plug type is headphone report as GND_MIC_SWAP */
		if (dgnd->type == PLUG_TYPE_HEADPHONE) {
			type = PLUG_TYPE_GND_MIC_SWAP;
			/* the HPHL status is not checked for GND_MIC_SWAP */
			goto exit;
		} else if (dgnd->type != PLUG_TYPE_HEADSET && !dmicbias) {
			dev_dbg(mbhc->dev, "invalid, inconsistent types\n");
			type = PLUG_TYPE_INVALID;
		}
	}

	if (hphl_pa_on) {
		dev_dbg(mbhc->dev, "HPHL PA was on\n");
	} else if (ch != sz && ch > 0) {
		dev_dbg(mbhc->dev, "invalid, inconsistent HPHL\n");
		type = PLUG_TYPE_INVALID;
		goto exit;
	}

	/* if the HPHL PA was on, the HPHL status cannot be used */
	if (!hphl_pa_on &&
	    (type == PLUG_TYPE_HEADSET || type == PLUG_TYPE_HEADPHONE) &&
	    ch != sz) {
		dev_dbg(mbhc->dev, "invalid, not fully inserted, type %d\n", type);
		type = PLUG_TYPE_INVALID;
	}

	/*
	 * Pantech: workaround for a headphone event when a 4 pole headset is
	 * connected slowly.
	 */
	if (type == PLUG_TYPE_HEADPHONE &&
	    mbhc->attempt_cnt < WCD9320_HEADPHONE_REPORT_SKIP_NUM) {
		dev_dbg(mbhc->dev, "headphone forced to invalid, attempt %u\n",
			mbhc->attempt_cnt);
		type = PLUG_TYPE_INVALID;
	}

exit:
	dev_dbg(mbhc->dev, "plug type %d detected\n", type);
	return type;
}

/*
 * wcd9xxx_codec_cs_get_plug_type(). The vendor code votes for the audio
 * bandgap and the RC oscillator here (wcd9xxx_mbhc_ctrl_clk_bandgap()), this
 * port for the bandgap and MCLK.
 */
static enum wcd9320_plug_type
wcd9320_mbhc_cs_get_plug_type(struct wcd9320_mbhc *mbhc, bool highhph)
{
	struct wcd9320_mbhc_detect rt[WCD9320_NUM_DCE_PLUG_INS_DETECT] = { };
	struct snd_soc_component *comp = mbhc->comp;
	enum wcd9320_plug_type type;
	int i;

	lockdep_assert_held(&mbhc->lock);

	if (wcd9320_mclk_get(comp))
		return PLUG_TYPE_INVALID;

	rt[0].hphl_status = wcd9320_mbhc_hphl_status(mbhc);
	rt[0].dce = wcd9320_mbhc_setup_hs_polling(mbhc);

	for (i = 1; i < WCD9320_NUM_DCE_PLUG_INS_DETECT - 1; i++) {
		rt[i].swap_gnd = (i == WCD9320_NUM_DCE_PLUG_INS_DETECT - 3);
		rt[i].mic_bias = (i == WCD9320_NUM_DCE_PLUG_INS_DETECT - 4) &&
				 highhph;
		rt[i].hphl_status = wcd9320_mbhc_hphl_status(mbhc);
		if (rt[i].swap_gnd)
			wcd9320_mbhc_hphr_gnd_switch(mbhc, true);

		if (rt[i].mic_bias)
			wcd9320_mbhc_current_source(mbhc, false, false);

		rt[i].dce = __wcd9320_mbhc_sta_dce(mbhc, true, !highhph, true);
		if (rt[i].mic_bias)
			wcd9320_mbhc_current_source(mbhc, true, false);
		if (rt[i].swap_gnd)
			wcd9320_mbhc_hphr_gnd_switch(mbhc, false);
	}

	/* recalibrate the DCE/STA GND voltages */
	wcd9320_mbhc_recalibrate(mbhc);

	type = wcd9320_mbhc_cs_find_plug_type(mbhc, rt, ARRAY_SIZE(rt), highhph,
					      wcd9320_hphl_pa_is_on(comp));

	wcd9320_mclk_put(comp);

	return type;
}

/*
 * The vendor driver measures with the current source when MIC BIAS2 is off
 * (MBHC_CS_ENABLE_INSERTION / MBHC_CS_ENABLE_POLLING) and with the micbias
 * itself otherwise. Only the former is ported.
 */
static bool wcd9320_mbhc_cs_possible(struct wcd9320_mbhc *mbhc)
{
	return !(snd_soc_component_read(mbhc->comp, WCD9320_MBHC_MICB_CTL) & 0x80);
}

/*
 * wcd9xxx_find_plug_and_report(), without the ANC microphone detection.
 *
 * Deviations: for a headset the vendor driver keeps the clock and starts
 * the button polling; here the MBHC block is shut down as for a headphone.
 * For a high impedance plug the vendor driver arms the microphone line
 * trigger for further detection (wcd9xxx_enable_hs_detect()); that is not
 * ported, the plug stays reported as line out until it is removed.
 */
static void wcd9320_mbhc_find_plug_and_report(struct wcd9320_mbhc *mbhc,
					      enum wcd9320_plug_type plug_type)
{
	lockdep_assert_held(&mbhc->lock);

	if (plug_type == PLUG_TYPE_HEADPHONE &&
	    mbhc->current_plug == PLUG_TYPE_NONE) {
		wcd9320_mbhc_report_plug(mbhc, true, SND_JACK_HEADPHONE,
					 PLUG_TYPE_HEADPHONE);
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
	} else if (plug_type == PLUG_TYPE_GND_MIC_SWAP) {
		dev_info(mbhc->dev, "plug with swapped GND and MIC contacts\n");
		wcd9320_mbhc_report_plug(mbhc, true, SND_JACK_HEADPHONE,
					 PLUG_TYPE_GND_MIC_SWAP);
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
	} else if (plug_type == PLUG_TYPE_HEADSET) {
		/* if a headphone was reported, this only adds the mic line */
		wcd9320_mbhc_report_plug(mbhc, true, SND_JACK_HEADSET,
					 PLUG_TYPE_HEADSET);
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
	} else if (plug_type == PLUG_TYPE_HIGH_HPH) {
		/* high impedance device found, report as line out */
		if (mbhc->current_plug == PLUG_TYPE_NONE)
			wcd9320_mbhc_report_plug(mbhc, true, SND_JACK_LINEOUT,
						 PLUG_TYPE_HIGH_HPH);
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
	} else {
		dev_warn(mbhc->dev, "unexpected plug type %d (current %d)\n",
			 plug_type, mbhc->current_plug);
	}
}

/* wcd9xxx_schedule_hs_detect_plug() */
static void wcd9320_mbhc_schedule_correct_plug(struct wcd9320_mbhc *mbhc)
{
	lockdep_assert_held(&mbhc->lock);

	WRITE_ONCE(mbhc->work_stop, false);
	schedule_work(&mbhc->correct_plug_work);
}

/* wcd9xxx_cancel_hs_detect_plug(): called with the lock held, drops it */
static void wcd9320_mbhc_cancel_correct_plug(struct wcd9320_mbhc *mbhc)
{
	lockdep_assert_held(&mbhc->lock);

	WRITE_ONCE(mbhc->work_stop, true);
	mutex_unlock(&mbhc->lock);
	cancel_work_sync(&mbhc->correct_plug_work);
	mutex_lock(&mbhc->lock);
}

/* wcd9xxx_mbhc_decide_swch_plug() */
static void wcd9320_mbhc_decide_swch_plug(struct wcd9320_mbhc *mbhc)
{
	enum wcd9320_plug_type plug_type = PLUG_TYPE_INVALID;
	bool cs;

	lockdep_assert_held(&mbhc->lock);

	cs = wcd9320_mbhc_cs_possible(mbhc);
	mbhc->scaling_mux_in = 0x04;

	if (cs) {
		wcd9320_mbhc_current_source(mbhc, true, false);
		plug_type = wcd9320_mbhc_cs_get_plug_type(mbhc, false);
		/*
		 * For the other plug types the current source is disabled
		 * by the plug type correction work.
		 */
		if (plug_type == PLUG_TYPE_HEADSET)
			wcd9320_mbhc_current_source(mbhc, false, false);
	} else {
		/* not ported: wcd9xxx_codec_get_plug_type() */
		dev_warn(mbhc->dev,
			 "MIC BIAS2 is on, cannot measure the plug type now\n");
	}

	if (wcd9320_mbhc_swch_level_remove(mbhc)) {
		if (cs && mbhc->cs_enabled)
			wcd9320_mbhc_current_source(mbhc, false, false);
		dev_dbg(mbhc->dev, "switch level is low when determining plug\n");
		return;
	}

	if (plug_type == PLUG_TYPE_INVALID ||
	    plug_type == PLUG_TYPE_GND_MIC_SWAP) {
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
		wcd9320_mbhc_schedule_correct_plug(mbhc);
	} else if (plug_type == PLUG_TYPE_HEADPHONE) {
		wcd9320_mbhc_report_plug(mbhc, true, SND_JACK_HEADPHONE,
					 PLUG_TYPE_HEADPHONE);
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
		wcd9320_mbhc_schedule_correct_plug(mbhc);
	} else if (plug_type == PLUG_TYPE_HIGH_HPH) {
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
		wcd9320_mbhc_schedule_correct_plug(mbhc);
	} else {
		wcd9320_mbhc_find_plug_and_report(mbhc, plug_type);
	}
}

/*
 * wcd9xxx_correct_swch_plug(): poll the plug type for up to five seconds
 * after an insertion that did not give a headset right away.
 *
 * Deviations: the vendor work decides once whether the current source can
 * be used; here that is checked on every round, and a round with MIC BIAS2
 * on counts as an invalid measurement. At the end the current source is
 * always switched off completely and the removal detection by the
 * microphone line (wcd9xxx_enable_hs_detect(mbhc, 0, 0, false)) is not
 * armed: removal is reported by the mechanical switch.
 */
static void wcd9320_mbhc_correct_plug(struct work_struct *work)
{
	struct wcd9320_mbhc *mbhc = container_of(work, struct wcd9320_mbhc,
						 correct_plug_work);
	struct snd_soc_component *comp = mbhc->comp;
	enum wcd9320_plug_type plug_type = PLUG_TYPE_INVALID;
	int retry = 0, pt_gnd_mic_swap_cnt = 0, highhph_cnt = 0;
	bool correction = false, wrk_complete = true, highhph = false;
	unsigned long timeout;
	bool clk;

	/* vendor wcd9xxx_onoff_ext_mclk(mbhc, true) */
	clk = !wcd9320_mclk_get(comp);

	timeout = jiffies + msecs_to_jiffies(WCD9320_HS_DETECT_PLUG_TIME_MS);
	while (!time_after(jiffies, timeout)) {
		mbhc->attempt_cnt++;
		retry++;
		if (READ_ONCE(mbhc->work_stop)) {
			wrk_complete = false;
			break;
		}

		msleep(WCD9320_HS_DETECT_PLUG_INTERVAL_MS);
		if (wcd9320_mbhc_swch_level_remove(mbhc)) {
			wrk_complete = false;
			dev_dbg(mbhc->dev, "switch level is low\n");
			break;
		}

		/* can race with the removal interrupt */
		mutex_lock(&mbhc->lock);
		if (READ_ONCE(mbhc->work_stop)) {
			mutex_unlock(&mbhc->lock);
			wrk_complete = false;
			break;
		}
		if (wcd9320_mbhc_cs_possible(mbhc)) {
			wcd9320_mbhc_current_source(mbhc, true, false);
			plug_type = wcd9320_mbhc_cs_get_plug_type(mbhc, highhph);
		} else {
			plug_type = PLUG_TYPE_INVALID;
		}
		mutex_unlock(&mbhc->lock);

		dev_dbg(mbhc->dev, "attempt(%d) current_plug(%d) new_plug(%d)\n",
			retry, mbhc->current_plug, plug_type);

		/*
		 * Mic bias enable decision. CONFIG_PANTECH_SND_QCOM_PATCH also
		 * counts invalid measurements (car handsfree cable case).
		 */
		highhph_cnt = (plug_type == PLUG_TYPE_HIGH_HPH ||
			       plug_type == PLUG_TYPE_INVALID) ?
			      highhph_cnt + 1 : 0;
		/* wcd9xxx_mbhc_enable_mb_decision() */
		highhph = highhph_cnt > 2 && !(highhph_cnt & (highhph_cnt - 1));

		if (plug_type == PLUG_TYPE_INVALID) {
			dev_dbg(mbhc->dev, "invalid plug in attempt # %d\n", retry);
		} else if (plug_type == PLUG_TYPE_HEADPHONE) {
			/* good headphone detected, continue polling */
			mutex_lock(&mbhc->lock);
			if (mbhc->current_plug != plug_type)
				wcd9320_mbhc_report_plug(mbhc, true,
							 SND_JACK_HEADPHONE,
							 PLUG_TYPE_HEADPHONE);
			mutex_unlock(&mbhc->lock);
		} else if (plug_type == PLUG_TYPE_HIGH_HPH) {
			/* high HPH detected, continue polling */
			mutex_lock(&mbhc->lock);
			if (mbhc->current_plug != plug_type)
				wcd9320_mbhc_report_plug(mbhc, true,
							 SND_JACK_LINEOUT,
							 PLUG_TYPE_HIGH_HPH);
			mutex_unlock(&mbhc->lock);
		} else if (plug_type == PLUG_TYPE_GND_MIC_SWAP) {
			/*
			 * wcd9xxx_handle_gnd_mic_swap() without a US/EURO
			 * switch (swap_gnd_mic is NULL on this board): report
			 * the unsupported plug and continue polling.
			 */
			pt_gnd_mic_swap_cnt++;
			if (pt_gnd_mic_swap_cnt < WCD9320_GND_MIC_SWAP_THRESHOLD)
				continue;

			mutex_lock(&mbhc->lock);
			if (mbhc->current_plug != plug_type)
				wcd9320_mbhc_report_plug(mbhc, true,
							 SND_JACK_HEADPHONE,
							 PLUG_TYPE_GND_MIC_SWAP);
			mutex_unlock(&mbhc->lock);
			continue;
		} else {
			pt_gnd_mic_swap_cnt = 0;

			mutex_lock(&mbhc->lock);
			/* turn off the current source */
			wcd9320_mbhc_current_source(mbhc, false, false);
			wcd9320_mbhc_find_plug_and_report(mbhc, plug_type);
			mutex_unlock(&mbhc->lock);
			dev_dbg(mbhc->dev, "attempt %d found correct plug %d\n",
				retry, plug_type);
			correction = true;
			break;
		}
	}

	mbhc->attempt_cnt = 0;

	mutex_lock(&mbhc->lock);
	if (wrk_complete && plug_type == PLUG_TYPE_HIGH_HPH)
		/* polling is done, still a high impedance plug */
		wcd9320_mbhc_find_plug_and_report(mbhc, plug_type);

	if (!correction)
		wcd9320_mbhc_current_source(mbhc, false, false);
	mutex_unlock(&mbhc->lock);

	if (clk)
		wcd9320_mclk_put(comp);

	mutex_lock(&mbhc->lock);
	if ((mbhc->current_plug == PLUG_TYPE_HEADPHONE && wrk_complete) ||
	    mbhc->current_plug == PLUG_TYPE_GND_MIC_SWAP ||
	    (plug_type == PLUG_TYPE_INVALID && wrk_complete))
		wcd9320_mbhc_cleanup_hs_polling(mbhc);
	mutex_unlock(&mbhc->lock);
}

/**
 * wcd9320_mbhc_jack_switch_irq - handle the MBHC_JACK_SWITCH interrupt
 * @mbhc: headset detection
 *
 * wcd9xxx_mech_plug_detect_irq() / wcd9xxx_swch_irq_handler(). Runs in the
 * interrupt thread of the codec.
 */
void wcd9320_mbhc_jack_switch_irq(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	bool insert;

	/* wait here for the debounce time */
	usleep_range(WCD9320_SWCH_IRQ_DEBOUNCE_TIME_US,
		     WCD9320_SWCH_IRQ_DEBOUNCE_TIME_US + 100);

	mutex_lock(&mbhc->lock);
	if (!mbhc->started)
		goto out;

	insert = !wcd9320_mbhc_swch_level_remove(mbhc);
	dev_dbg(mbhc->dev, "jack switch: current plug type %d, insert %d\n",
		mbhc->current_plug, insert);

	if (mbhc->current_plug == PLUG_TYPE_NONE && insert) {
		/* cancel detect plug */
		wcd9320_mbhc_cancel_correct_plug(mbhc);

		if (mbhc->current_plug != PLUG_TYPE_NONE &&
		    mbhc->current_plug != PLUG_TYPE_HIGH_HPH &&
		    !(snd_soc_component_read(comp, WCD9320_A_MBHC_INSERT_DETECT) &
		      BIT(1)))
			goto out;

		/* disable the micbias pull down and the HPH switch to GND */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL,
					      0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_MBHC_HPH, 0x01, 0x00);

		/* wcd9xxx_mbhc_detect_plug_type() */
		if (!wcd9320_mbhc_swch_level_remove(mbhc))
			wcd9320_mbhc_decide_swch_plug(mbhc);
	} else if (mbhc->current_plug != PLUG_TYPE_NONE && !insert) {
		/* cancel detect plug */
		wcd9320_mbhc_cancel_correct_plug(mbhc);

		switch (mbhc->current_plug) {
		case PLUG_TYPE_HEADPHONE:
		case PLUG_TYPE_GND_MIC_SWAP:
			wcd9320_mbhc_report_plug(mbhc, false, SND_JACK_HEADPHONE,
						 PLUG_TYPE_NONE);
			break;
		case PLUG_TYPE_HEADSET:
			/* the vendor driver stops the button polling here */
			wcd9320_mbhc_cleanup_hs_polling(mbhc);
			wcd9320_mbhc_report_plug(mbhc, false, SND_JACK_HEADSET,
						 PLUG_TYPE_NONE);
			break;
		case PLUG_TYPE_HIGH_HPH:
			wcd9320_mbhc_report_plug(mbhc, false, SND_JACK_LINEOUT,
						 PLUG_TYPE_NONE);
			break;
		default:
			goto out;
		}

		snd_soc_component_write(comp, WCD9320_A_MBHC_SCALING_MUX_1, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL,
					      0x02, 0x00);

		/* enable the micbias pull down and the HPH switch to GND */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL,
					      0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9320_A_MBHC_HPH, 0x01, 0x01);
		/* make sure the mic trigger is turned off */
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL,
					      0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_MBHC,
					      0x90, 0x00);
		/* reset the MBHC state machine */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x08, 0x08);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_CLK_CTL,
					      0x08, 0x00);
		/* turn off the override */
		wcd9320_mbhc_override(mbhc, false);
	}
out:
	mutex_unlock(&mbhc->lock);
}

/* wcd9xxx_mbhc_setup() with the calibration of def_taiko_mbhc_cal() */
static void wcd9320_mbhc_setup(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	int idx = (mbhc->cfg.mclk_rate == 12288000) ? 0 : 1;
	int n;

	for (n = 0; n < 8; n++) {
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_FIR_B1_CFG,
					      0x07, n);
		snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_FIR_B2_CFG,
					wcd9320_cal_fir_c[n]);
	}

	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B2_CTL, 0x07,
				      WCD9320_CAL_NC);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_TIMER_B4_CTL, 0x70,
				      WCD9320_CAL_MBHC_NSA << 4);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_TIMER_B4_CTL, 0x0F,
				      WCD9320_CAL_N_MEAS);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_TIMER_B5_CTL,
				WCD9320_CAL_MBHC_NAVG);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x80, 0x80);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x78,
				      WCD9320_CAL_MBHC_NSC << 3);
	/* resmgr->reg_addr->micb_4_mbhc, MBHC_MICBIAS2 */
	snd_soc_component_update_bits(comp, WCD9320_A_MICB_4_MBHC, 0x03,
				      WCD9320_MBHC_MICBIAS);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x02, 0x02);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_SCALING_MUX_2,
				      0xF0, 0xF0);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B2_CTL, 0x78,
				      wcd9320_cal_gain[idx] << 3);
	snd_soc_component_update_bits(comp, WCD9320_A_MICB_2_MBHC, 0x04, 0x04);
}

static void wcd9320_mbhc_mux_to_micbias(struct snd_soc_component *comp)
{
	/* connect the MUX to micbias */
	snd_soc_component_write(comp, WCD9320_A_MBHC_SCALING_MUX_1, 0x02);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_SCALING_MUX_1,
				      0x80, 0x80);
	/*
	 * Hardware that has an external cap can delay the micbias ramping
	 * down up to 50ms.
	 */
	msleep(WCD9320_MUX_SWITCH_READY_WAIT_MS);
}

/* wcd9xxx_mbhc_cal(): ADC codes of 0 V and of the micbias voltage */
static void wcd9320_mbhc_cal(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;
	unsigned int cfilt_mode, reg0, reg1, reg2;

	wcd9320_mbhc_rel_detection(mbhc, false);

	/*
	 * LDO_H and CFILT are already configured (wcd9320_micbias_init()).
	 * Only need to make sure CFILT and the bandgap are in fast mode.
	 */
	cfilt_mode = snd_soc_component_read(comp, mbhc->cfg.cfilt_ctl_reg);
	snd_soc_component_update_bits(comp, mbhc->cfg.cfilt_ctl_reg, 0x40, 0x00);

	/*
	 * Micbias, CFILT, LDO_H and MBHC MUX mode settings to perform the ADC
	 * calibration. The vendor code writes the micbias number into the
	 * CFILT selection field of MICB_n_CTL (mbhc_cfg->micbias << 5); for
	 * MIC BIAS2 that is CFILT2, which is also what the board uses.
	 */
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL, 0x60,
				      WCD9320_MBHC_MICBIAS << 5);
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL, 0x01, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_LDO_H_MODE_1, 0x60, 0x60);
	snd_soc_component_write(comp, WCD9320_A_TX_7_MBHC_TEST_CTL, 0x78);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x04, 0x04);

	/* pull down micbias to ground */
	reg0 = snd_soc_component_read(comp, WCD9320_MBHC_MICB_CTL);
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL, 1, 1);
	/* disconnect the override from micbias (see wcd9320_mbhc_get_z()) */
	reg1 = snd_soc_component_read(comp, WCD9320_A_MAD_ANA_CTRL);
	snd_soc_component_update_bits(comp, WCD9320_A_MAD_ANA_CTRL, BIT(4), 0);
	wcd9320_mbhc_mux_to_micbias(comp);
	/* DCE measurement for 0 voltage */
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x0A);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x02);
	mbhc->dce_z = __wcd9320_mbhc_sta_dce(mbhc, true, true, false);

	/* compute dce_z for the current source */
	reg2 = snd_soc_component_read(comp, WCD9320_A_CDC_MBHC_B1_CTL);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x78,
				      WCD9320_MBHC_NSC_CS << 3);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x0A);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x02);
	mbhc->dce_nsc_cs_z = __wcd9320_mbhc_sta_dce(mbhc, true, true, false);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_B1_CTL, reg2);

	/* STA measurement for 0 voltage */
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x0A);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x02);
	mbhc->sta_z = __wcd9320_mbhc_sta_dce(mbhc, false, true, false);

	/* restore registers */
	snd_soc_component_write(comp, WCD9320_MBHC_MICB_CTL, reg0);
	snd_soc_component_write(comp, WCD9320_A_MAD_ANA_CTRL, reg1);

	/* DCE measurement for the micbias voltage */
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x0A);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x02);
	wcd9320_mbhc_mux_to_micbias(comp);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x04);
	wcd9320_mbhc_usleep(mbhc->t_dce);
	mbhc->dce_mb = wcd9320_mbhc_read_dce_result(comp);

	/* STA measurement for the micbias voltage */
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x0A);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x02);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_CLK_CTL, 0x02);
	wcd9320_mbhc_mux_to_micbias(comp);
	snd_soc_component_write(comp, WCD9320_A_CDC_MBHC_EN_CTL, 0x02);
	wcd9320_mbhc_usleep(mbhc->t_sta);
	mbhc->sta_mb = wcd9320_mbhc_read_sta_result(comp);

	/* restore default settings */
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_MBHC_B1_CTL, 0x04, 0x00);
	snd_soc_component_write(comp, mbhc->cfg.cfilt_ctl_reg, cfilt_mode);
	snd_soc_component_write(comp, WCD9320_A_MBHC_SCALING_MUX_1, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_SCALING_MUX_1,
				      0x80, 0x80);
	usleep_range(100, 200);

	wcd9320_mbhc_rel_detection(mbhc, true);
}

/**
 * wcd9320_mbhc_init - set up and calibrate the headset detection
 * @comp: codec component, being probed
 * @cfg: board data
 *
 * wcd9xxx_mbhc_init(), wcd9xxx_mbhc_start() and the first half of
 * wcd9xxx_init_and_calibrate(). Creates the jack; the insertion detection
 * is armed by wcd9320_mbhc_start() once the interrupt is enabled.
 *
 * Returns the headset detection or an ERR_PTR().
 */
struct wcd9320_mbhc *wcd9320_mbhc_init(struct snd_soc_component *comp,
				       const struct wcd9320_mbhc_cfg *cfg)
{
	struct wcd9320_mbhc *mbhc;
	int ret;

	if (cfg->mclk_rate != 12288000 && cfg->mclk_rate != 9600000)
		return ERR_PTR(-EINVAL);
	if (!cfg->micb_mv || !cfg->cfilt_ctl_reg)
		return ERR_PTR(-EINVAL);

	mbhc = devm_kzalloc(comp->dev, sizeof(*mbhc), GFP_KERNEL);
	if (!mbhc)
		return ERR_PTR(-ENOMEM);

	mbhc->comp = comp;
	mbhc->dev = comp->dev;
	mbhc->cfg = *cfg;
	mbhc->current_plug = PLUG_TYPE_NONE;
	mutex_init(&mbhc->lock);
	INIT_WORK(&mbhc->correct_plug_work, wcd9320_mbhc_correct_plug);

	/*
	 * The vendor driver has a "Headset Jack" and a "Button Jack"; there
	 * are no buttons here. No DAPM pins: the jack is reported from the
	 * codec, which must not depend on the routing of the board.
	 */
	ret = snd_soc_card_jack_new_pins(comp->card, "Headset Jack",
					 WCD9320_MBHC_JACK_MASK, &mbhc->jack,
					 NULL, 0);
	if (ret)
		return ERR_PTR(ret);

	snd_jack_add_new_kctl(mbhc->jack.jack, "Headphone", SND_JACK_HEADPHONE);
	snd_jack_add_new_kctl(mbhc->jack.jack, "Mic", SND_JACK_MICROPHONE);
	snd_jack_add_new_kctl(mbhc->jack.jack, "Line Out", SND_JACK_LINEOUT);

	/* wcd9xxx_mbhc_start(): put CFILT in fast mode by default */
	snd_soc_component_update_bits(comp, cfg->cfilt_ctl_reg, 0x40, 0x00);

	/* wcd9xxx_init_and_calibrate(): MCLK is enabled during calibration */
	ret = wcd9320_mclk_get(comp);
	if (ret)
		return ERR_PTR(ret);
	wcd9320_mbhc_mclk_on(mbhc);
	wcd9320_mbhc_setup(mbhc);
	wcd9320_mbhc_cal(mbhc);
	wcd9320_mclk_put(comp);

	dev_info(mbhc->dev,
		 "MBHC calibration: dce_z 0x%04x dce_cs_z 0x%04x dce_mb 0x%04x sta_z 0x%04x sta_mb 0x%04x\n",
		 mbhc->dce_z & 0xffff, mbhc->dce_nsc_cs_z & 0xffff,
		 mbhc->dce_mb & 0xffff, mbhc->sta_z & 0xffff,
		 mbhc->sta_mb & 0xffff);

	if (mbhc->dce_mb == mbhc->dce_z || mbhc->dce_mb == mbhc->dce_nsc_cs_z) {
		dev_err(mbhc->dev, "MBHC calibration failed\n");
		return ERR_PTR(-EIO);
	}

	return mbhc;
}

/**
 * wcd9320_mbhc_start - arm the insertion detection
 * @mbhc: headset detection
 *
 * Second half of wcd9xxx_init_and_calibrate() and
 * wcd9xxx_setup_jack_detect_irq(). Not ported: the programming of the
 * polling thresholds (wcd9xxx_calibrate_hs_polling()) and the enabling of
 * the headphone over current detection (RX_HPH_OCP_CTL bit 4), whose
 * interrupts have no handler here.
 */
void wcd9320_mbhc_start(struct wcd9320_mbhc *mbhc)
{
	struct snd_soc_component *comp = mbhc->comp;

	mutex_lock(&mbhc->lock);
	/* enable the micbias pull down and the HPH switch to GND */
	snd_soc_component_update_bits(comp, WCD9320_MBHC_MICB_CTL, 0x01, 0x01);
	snd_soc_component_update_bits(comp, WCD9320_A_MBHC_HPH, 0x01, 0x01);

	/* enable HPHL_10K_SW */
	snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_OCP_CTL,
				      BIT(1), BIT(1));

	mbhc->started = true;
	/* set up for insertion detection */
	wcd9320_mbhc_insert_detect_setup(mbhc, true);
	mutex_unlock(&mbhc->lock);
}

/**
 * wcd9320_mbhc_stop - stop the headset detection
 * @mbhc: headset detection
 *
 * The caller has masked the jack switch interrupt and waited for its
 * handler.
 */
void wcd9320_mbhc_stop(struct wcd9320_mbhc *mbhc)
{
	mutex_lock(&mbhc->lock);
	mbhc->started = false;
	wcd9320_mbhc_cancel_correct_plug(mbhc);
	/* disable the insertion detection */
	snd_soc_component_update_bits(mbhc->comp, WCD9320_A_MBHC_INSERT_DETECT,
				      1, 0);
	mutex_unlock(&mbhc->lock);
}
