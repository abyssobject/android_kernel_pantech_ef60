// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCD9320 ("Taiko") audio codec on SLIMbus: playback (RX) path and a
 * minimal capture (TX) path for the analog microphones.
 *
 * Ported from the vendor msm-3.4 kernel:
 *   sound/soc/codecs/wcd9320.c		(taiko_*)
 *   sound/soc/codecs/wcd9xxx-resmgr.c	(bandgap, clock block, RX bias)
 *   sound/soc/codecs/wcd9xxx-common.c	(class-H state machine)
 *   drivers/mfd/wcd9xxx-core.c		(bring-up, chip identification)
 *   drivers/mfd/wcd9xxx-slimslave.c	(SLIMbus port setup)
 * The driver structure follows the mainline wcd9335 driver. Every register
 * value written here comes from the vendor sources named in the comments;
 * codec register N is SLIMbus value element 0x800 + N for both the codec
 * (PGD) device and the interface device.
 *
 * Only Taiko 2.0 parts are supported (chip id minor 0x0001).
 *
 * Headset plug detection (a reduced MBHC) is in wcd9320-mbhc.c; this file
 * has the codec interrupt line, the SLIMbus port interrupt and the vendor
 * "MIC BIAS2 is headset only" handling that go with it.
 *
 * TODO (not ported yet):
 *  - DMIC, AUX PGA, IIR sidetone, RX mixer loopback to the SLIM TX ports
 *  - AIF2/AIF3 capture DAIs, 24 bit capture
 *  - headset buttons, ANC headset detection, the standalone micbias
 *    widgets, HPH impedance detection (see wcd9320-mbhc.c)
 *  - ANC, MAD, VI feedback (AIF4)
 *  - PA over current interrupts, SSR / re-enumeration, system suspend
 *    (the vendor code makes the codec interrupt a wakeup source)
 *  - AIF2/AIF3 playback DAIs, the RC oscillator clock source
 */
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/slimbus.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#include "wcd9320.h"

#define WCD9320_SLIM_MANF_ID		0x217
#define WCD9320_SLIM_PROD_CODE		0xa0

/* vendor wcd9xxx_codecs[]: TAIKO_MAJOR 0x102, minor 0x0 = 1.0, 0x1 = 2.0 */
#define WCD9320_CHIP_ID_MAJOR		0x0102
#define WCD9320_CHIP_ID_MINOR_1_0	0x0000
#define WCD9320_CHIP_ID_MINOR_2_0	0x0001

#define WCD9320_MCLK_CLK_12P288MHZ	12288000
#define WCD9320_MCLK_CLK_9P6MHZ		9600000

#define WCD9320_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |\
		       SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000 |\
		       SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000)
#define WCD9320_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE)
/*
 * Capture: the vendor DAI advertises the same rates as playback; only the
 * rates up to 48 kHz and 16 bit samples (the TX port sample size programmed
 * by taiko_codec_reg_init_val[]) are offered here for now.
 */
#define WCD9320_TX_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |\
			  SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000)
#define WCD9320_TX_FORMATS (SNDRV_PCM_FMTBIT_S16_LE)

/* vendor TAIKO_RX_PORT_START_NUMBER / TAIKO_RX_MAX / taiko_rx_chs[] */
#define WCD9320_RX_START		16
#define WCD9320_RX_MAX			13
/* the vendor driver only has "SLIM RXn MUX" widgets for RX1..RX7 */
#define WCD9320_NUM_RX_MUX		7
#define WCD9320_NUM_INTERPOLATORS	7

/* vendor TAIKO_TX_MAX / taiko_tx_chs[]: TX port n is SLIMbus port n */
#define WCD9320_TX_MAX			16
/* vendor NUM_DECIMATORS; there are "SLIM TXn MUX" widgets for TX1..TX10 */
#define WCD9320_NUM_DECIMATORS		10
#define WCD9320_NUM_TX_MUX		10
#define WCD9320_NUM_MICBIAS		4
#define WCD9320_NUM_CFILT		3

/* TXn (decimator n, 1 based) register from the TX1 one */
#define WCD9320_TX_REG(reg, dec)	((reg) + 8 * ((dec) - 1))

/* vendor CF_MIN_3DB_* */
#define WCD9320_CF_MIN_3DB_150HZ	0x2

/* vendor WATER_MARK_VAL: 12 byte water mark, port enable */
#define WCD9320_SLIM_WATER_MARK_VAL	((2 << 1) | 1)
#define WCD9320_SLIM_NUM_PORT_REG	3

/* vendor TAIKO_HPH_PA_SETTLE_COMP_ON / TAIKO_HPH_PA_SETTLE_COMP_OFF */
#define WCD9320_HPH_PA_SETTLE_COMP_ON_US	3000
#define WCD9320_HPH_PA_SETTLE_US	13000

/* vendor TAIKO_SLIM_IRQ_* (SLIM_PGD_PORT_INT_*_SOURCE register bits) */
#define WCD9320_SLIM_IRQ_OVERFLOW	BIT(0)
#define WCD9320_SLIM_IRQ_UNDERFLOW	BIT(1)
#define WCD9320_SLIM_IRQ_PORT_CLOSED	BIT(2)

/* give up on the interrupt line after this many passes with nothing pending */
#define WCD9320_IRQ_IDLE_MAX		50

/* vendor wcd9xxx-common.c */
#define WCD9320_BUCK_VREF_2V		0xFF
#define WCD9320_BUCK_VREF_1P8V		0xE6
#define WCD9320_BUCK_SETTLE_TIME_US	50
#define WCD9320_NCP_SETTLE_TIME_US	50
#define WCD9320_BUCK_UV_1P8		1800000
#define WCD9320_BUCK_UV_2P15		2150000

#define WCD9320_CLSH_STATE_IDLE		0
#define WCD9320_CLSH_STATE_EAR		BIT(0)
#define WCD9320_CLSH_STATE_LO		BIT(3)
#define WCD9320_CLSH_STATE_EAR_LO	(WCD9320_CLSH_STATE_EAR | \
					 WCD9320_CLSH_STATE_LO)

enum {
	WCD9320_CLSH_EVENT_PRE_DAC,
	WCD9320_CLSH_EVENT_POST_PA,
};

enum {
	WCD9320_NCP_FCLK_LEVEL_8,
	WCD9320_NCP_FCLK_LEVEL_5,
	WCD9320_NCP_FCLK_LEVEL_MAX,
};

enum {
	AIF1_PB = 0,
	AIF1_CAP,
	NUM_CODEC_DAIS,
};

/* vendor COMPANDER_*: 0 = speaker (RX7), 1 = HPH (RX1/2), 2 = lineouts (RX3..6) */
enum {
	COMPANDER_0 = 0,
	COMPANDER_1,
	COMPANDER_2,
	COMPANDER_MAX,
};

/* vendor COMPANDER_FS_*: the value of the CDC_COMPn_FS_CFG rate field */
enum {
	COMPANDER_FS_8KHZ = 0,
	COMPANDER_FS_16KHZ,
	COMPANDER_FS_32KHZ,
	COMPANDER_FS_48KHZ,
	COMPANDER_FS_96KHZ,
	COMPANDER_FS_192KHZ,
	COMPANDER_FS_MAX,
};

/* vendor RX_MIX1_INP_SEL_* */
enum {
	RX_MIX1_INP_SEL_ZERO = 0,
	RX_MIX1_INP_SEL_SRC1,
	RX_MIX1_INP_SEL_SRC2,
	RX_MIX1_INP_SEL_IIR1,
	RX_MIX1_INP_SEL_IIR2,
	RX_MIX1_INP_SEL_RX1,
	RX_MIX1_INP_SEL_RX2,
	RX_MIX1_INP_SEL_RX3,
	RX_MIX1_INP_SEL_RX4,
	RX_MIX1_INP_SEL_RX5,
	RX_MIX1_INP_SEL_RX6,
	RX_MIX1_INP_SEL_RX7,
};

struct wcd9320_reg_mask_val {
	u16 reg;
	u8 mask;
	u8 val;
};

struct wcd9320_slim_ch {
	u32 ch_num;
	u16 port;
	u16 shift;
	struct list_head list;
};

struct wcd9320_dai_data {
	struct list_head slim_ch_list;
	struct slim_stream_config sconfig;
	struct slim_stream_runtime *sruntime;
	/* ports connected (slim_stream_prepare()), channels may be removed */
	bool ports_connected;
	/* RX ports whose "port closed" interrupt is still to come */
	unsigned long closing_ports;
	struct completion ports_closed;
	struct device *dev;	/* for messages */
	bool stream_on;
};

struct wcd9320;

/* vendor struct hpf_work */
struct wcd9320_hpf_work {
	struct wcd9320 *wcd;
	u32 decimator;
	u8 tx_hpf_cut_of_freq;
	bool tx_hpf_bypass;
	struct delayed_work dwork;
};

/* micbias part of the vendor struct wcd9xxx_micbias_setting */
struct wcd9320_micbias_cfg {
	u32 ldoh_v;
	u32 cfilt_mv[WCD9320_NUM_CFILT];
	u32 cfilt_sel[WCD9320_NUM_MICBIAS];
	bool ext_cap[WCD9320_NUM_MICBIAS];
};

struct wcd9320 {
	struct device *dev;
	struct slim_device *slim;
	struct slim_device *slim_ifc_dev;
	struct regmap *regmap;
	struct regmap *if_regmap;
	struct gpio_desc *reset_gpio;
	/* external amplifier behind the line outputs, see wcd9320_codec_enable_lineout() */
	struct gpio_desc *lineout_amp_gpio;
	struct clk *mclk;
	struct snd_soc_component *component;
	struct mutex lock;	/* serialises the device-up handling */
	bool identified;

	u16 id_major;
	u16 id_minor;
	unsigned int mclk_rate;
	int buck_uv;
	int rx_h_uv;

	struct wcd9320_slim_ch rx_chs[WCD9320_RX_MAX];
	unsigned int num_rx_port;
	unsigned int rx_port_value[WCD9320_NUM_RX_MUX];
	struct wcd9320_dai_data dai[NUM_CODEC_DAIS];

	/* capture */
	struct wcd9320_slim_ch tx_chs[WCD9320_TX_MAX];
	unsigned int num_tx_port;
	int tx_port_value[WCD9320_TX_MAX];
	struct wcd9320_micbias_cfg micb;
	int adc_count;
	int cfilt_users[WCD9320_NUM_CFILT];
	struct wcd9320_hpf_work tx_hpf_work[WCD9320_NUM_DECIMATORS];

	/* class-H / charge pump bookkeeping, vendor struct wcd9xxx_clsh_cdc_data */
	u8 clsh_state;
	int clsh_users;
	int buck_users;
	int cp_users;
	int ncp_users[WCD9320_NCP_FCLK_LEVEL_MAX];

	/* bandgap and clock block votes ("MCLK" widget, headset detection) */
	struct mutex clk_lock;
	int clk_users;

	/* companders, vendor comp_enabled[] / comp_fs[] */
	int comp_enabled[COMPANDER_MAX];
	u32 comp_fs[COMPANDER_MAX];

	/* codec interrupt line, vendor drivers/mfd/wcd9xxx-irq.c */
	int irq;
	struct mutex irq_lock;	/* protects irq_masks[] and the mask registers */
	u8 irq_masks[WCD9320_NUM_IRQ_REGS];
	unsigned int irq_idle;

	/* headset detection */
	struct wcd9320_mbhc *mbhc;
	unsigned long hph_pa_on;	/* bit 0: HPHL, bit 1: HPHR */
	struct mutex micb_lock;	/* protects the three fields below */
	int micb2_users;
	bool hs_mic_present;
	bool micb2_hs_only;
};

static const char * const wcd9320_supplies[] = {
	"vdd-buck", "vdd-tx-h", "vdd-rx-h", "vddpx-1", "vdd-a-1p2v", "vddcx-1", "vddcx-2",
};

static const DECLARE_TLV_DB_SCALE(digital_gain, 0, 1, 0);
static const DECLARE_TLV_DB_SCALE(line_gain, 0, 7, 1);
static const DECLARE_TLV_DB_SCALE(analog_gain, 0, 25, 1);

static void wcd9320_apply(struct snd_soc_component *comp,
			  const struct wcd9320_reg_mask_val *tbl, size_t num)
{
	size_t i;

	for (i = 0; i < num; i++) {
		/*
		 * Full-register entries are written unconditionally: some of
		 * them (CDC_CLSH_K_DATA) are a data port written several times
		 * in a row and must never be dropped by the register cache.
		 */
		if (tbl[i].mask == 0xff)
			snd_soc_component_write(comp, tbl[i].reg, tbl[i].val);
		else
			snd_soc_component_update_bits(comp, tbl[i].reg,
						      tbl[i].mask, tbl[i].val);
	}
}

/*
 * Bandgap, clock block and RX bias: vendor wcd9xxx-resmgr.c.
 *
 * Only the audio-mode bandgap and the MCLK clock source are implemented;
 * the MBHC bandgap mode and the internal RC oscillator have no user yet.
 */

/* wcd9xxx_enable_bg(): enable the bandgap in slow mode with precharge */
static void wcd9320_enable_bg_audio(struct snd_soc_component *comp)
{
	snd_soc_component_update_bits(comp, WCD9320_A_BIAS_CENTRAL_BG_CTL, 0x80, 0x80);
	snd_soc_component_update_bits(comp, WCD9320_A_BIAS_CENTRAL_BG_CTL, 0x04, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_BIAS_CENTRAL_BG_CTL, 0x01, 0x01);
	usleep_range(1000, 1100);
	snd_soc_component_update_bits(comp, WCD9320_A_BIAS_CENTRAL_BG_CTL, 0x80, 0x00);
}

/* wcd9xxx_disable_bg() */
static void wcd9320_disable_bg(struct snd_soc_component *comp)
{
	snd_soc_component_update_bits(comp, WCD9320_A_BIAS_CENTRAL_BG_CTL, 0x03, 0x00);
	usleep_range(100, 200);
}

/*
 * diagnostic: clear the latched SLIMbus port status by hand (the interrupt
 * handler, wcd9320_slimbus_irq(), needs the codec interrupt in the device tree)
 */
static struct wcd9320 *wcd9320_diag;

static int wcd9320_clr_port_int_set(const char *val, const struct kernel_param *kp)
{
	struct wcd9320 *wcd = wcd9320_diag;
	unsigned int reg, st;

	if (!wcd || !wcd->if_regmap)
		return -ENODEV;

	for (reg = 0; reg < 4; reg++) {
		st = 0;
		regmap_read(wcd->if_regmap,
			    WCD9320_SLIM_PGD_PORT_INT_STATUS_RX_0 + reg, &st);
		regmap_write(wcd->if_regmap,
			     WCD9320_SLIM_PGD_PORT_INT_CLR_RX_0 + reg, 0xff);
		dev_info(wcd->dev, "port int status %u was 0x%02x, cleared\n", reg, st);
	}

	return 0;
}

static const struct kernel_param_ops wcd9320_clr_port_int_ops = {
	.set = wcd9320_clr_port_int_set,
};
module_param_cb(clr_port_int, &wcd9320_clr_port_int_ops, NULL, 0200);

/*
 * Diagnostic: run the codec from its internal RC oscillator instead of the
 * external MCLK (vendor wcd9xxx_enable_clock_block(resmgr, 1) and
 * wcd9xxx_resmgr_enable_config_mode(resmgr, 1)). Sample rates are only
 * approximate in this mode.
 */
static bool clk_rco;
module_param(clk_rco, bool, 0644);
MODULE_PARM_DESC(clk_rco, "clock the codec from its RC oscillator (diagnostic)");

static void wcd9320_enable_rco_block(struct snd_soc_component *comp)
{
	WARN_ON(snd_soc_component_read(comp, WCD9320_A_CLK_BUFF_EN2) & BIT(2));

	snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_FREQ, 0x10, 0x00);
	/* bandgap mode to fast */
	snd_soc_component_write(comp, WCD9320_A_BIAS_OSC_BG_CTL, 0x17);
	usleep_range(5, 10);
	snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_FREQ, 0x80, 0x80);
	snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_TEST, 0x80, 0x80);
	usleep_range(10, 20);
	snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_TEST, 0x80, 0x00);
	usleep_range(10000, 10100);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x08, 0x08);
	snd_soc_component_write(comp, WCD9320_A_CLK_BUFF_EN2, 0x02);
	usleep_range(1000, 1100);

	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x01, 0x01);
	usleep_range(1000, 1200);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x02, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x04, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_MCLK_CTL, 0x01, 0x01);
	usleep_range(50, 60);
}

/* wcd9xxx_enable_clock_block(resmgr, 0): switch the clock block to MCLK */
static void wcd9320_enable_mclk_block(struct snd_soc_component *comp)
{
	/* the clock must be off here */
	WARN_ON(snd_soc_component_read(comp, WCD9320_A_CLK_BUFF_EN2) & BIT(2));

	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x08, 0x00);
	/* if the RC oscillator is enabled, switch away from it */
	if (snd_soc_component_read(comp, WCD9320_A_RC_OSC_FREQ) & 0x80) {
		snd_soc_component_write(comp, WCD9320_A_CLK_BUFF_EN2, 0x02);
		/* wcd9xxx_resmgr_enable_config_mode(resmgr, 0) */
		snd_soc_component_update_bits(comp, WCD9320_A_BIAS_OSC_BG_CTL, 0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_FREQ, 0x80, 0x00);
	}
	/* clock source to external clock, clock buffer reference to VBG */
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x0C, 0x04);

	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x01, 0x01);
	/* sleep required by the codec hardware to enable the clock buffer */
	usleep_range(1000, 1200);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x02, 0x00);
	/* on MCLK */
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x04, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_MCLK_CTL, 0x01, 0x01);
	usleep_range(50, 60);
}

/* wcd9xxx_disable_clock_block() */
static void wcd9320_disable_clock_block(struct snd_soc_component *comp)
{
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x04, 0x00);
	usleep_range(50, 60);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN2, 0x02, 0x02);
	snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x05, 0x00);
	usleep_range(50, 60);
}

/**
 * wcd9320_mclk_get - vote for the external clock, the bandgap and the clock block
 * @comp: codec component
 *
 * The vendor machine driver has a "MCLK" supply widget that enables the
 * external clock and then calls taiko_mclk_enable(): audio bandgap vote
 * followed by the MCLK clock block. Here the codec owns the clock.
 *
 * The votes are counted (vendor wcd9xxx_resmgr_get_bandgap() /
 * wcd9xxx_resmgr_get_clk_block()): besides the "MCLK" widget the headset
 * detection needs the clock for its measurements. The vendor MBHC code votes
 * for the RC oscillator for some of them; here it always uses MCLK.
 */
int wcd9320_mclk_get(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	int ret = 0;

	mutex_lock(&wcd->clk_lock);
	if (wcd->clk_users++)
		goto out;

	ret = clk_prepare_enable(wcd->mclk);
	if (ret) {
		dev_err(wcd->dev, "failed to enable MCLK: %d\n", ret);
		wcd->clk_users--;
		goto out;
	}
	wcd9320_enable_bg_audio(comp);
	if (clk_rco) {
		dev_info(wcd->dev, "diagnostic: codec clocked from the RC oscillator\n");
		wcd9320_enable_rco_block(comp);
	} else {
		wcd9320_enable_mclk_block(comp);
		/* vendor WCD9XXX_EVENT_POST_MCLK_ON notification to MBHC */
		if (wcd->mbhc)
			wcd9320_mbhc_mclk_on(wcd->mbhc);
	}
out:
	mutex_unlock(&wcd->clk_lock);

	return ret;
}

/**
 * wcd9320_mclk_put - drop a vote taken with wcd9320_mclk_get()
 * @comp: codec component
 */
void wcd9320_mclk_put(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	mutex_lock(&wcd->clk_lock);
	if (WARN_ON(wcd->clk_users <= 0) || --wcd->clk_users)
		goto out;

	wcd9320_disable_clock_block(comp);
	/* leave RC oscillator mode (vendor enable_config_mode(resmgr, 0)) */
	if (snd_soc_component_read(comp, WCD9320_A_RC_OSC_FREQ) & 0x80) {
		snd_soc_component_update_bits(comp, WCD9320_A_CLK_BUFF_EN1, 0x08, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_BIAS_OSC_BG_CTL, 0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_RC_OSC_FREQ, 0x80, 0x00);
	}
	wcd9320_disable_bg(comp);
	clk_disable_unprepare(wcd->mclk);
out:
	mutex_unlock(&wcd->clk_lock);
}

static int wcd9320_codec_enable_mclk(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return wcd9320_mclk_get(comp);
	case SND_SOC_DAPM_POST_PMD:
		wcd9320_mclk_put(comp);
		break;
	}

	return 0;
}

/*
 * Class-H controller: vendor wcd9xxx-common.c.
 *
 * The vendor driver runs the headphone amplifier in class-AB ("high
 * performance") mode by default (module parameter high_perf_mode = 1), so
 * the HPH states of the class-H state machine are never entered there.
 * This port keeps that default: only the EAR and LINEOUT states are
 * implemented and HPH always uses wcd9320_hph_class_ab().
 */

/* wcd9xxx_enable_clsh_block() */
static void wcd9320_clsh_enable_block(struct snd_soc_component *comp, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if ((enable && ++wcd->clsh_users == 1) ||
	    (!enable && --wcd->clsh_users == 0))
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLSH_B1_CTL,
					      0x01, enable ? 0x01 : 0x00);
}

/* wcd9xxx_enable_anc_delay() */
static void wcd9320_clsh_enable_anc_delay(struct snd_soc_component *comp, bool on)
{
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLSH_B1_CTL,
				      0x02, on ? 0x02 : 0x00);
}

/* wcd9xxx_enable_buck() */
static void wcd9320_clsh_enable_buck(struct snd_soc_component *comp, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if ((enable && ++wcd->buck_users == 1) ||
	    (!enable && --wcd->buck_users == 0))
		snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_1,
					      0x80, enable ? 0x80 : 0x00);
}

/* wcd9xxx_chargepump_request() */
static void wcd9320_chargepump_request(struct snd_soc_component *comp, bool on)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (on) {
		if (++wcd->cp_users == 1)
			snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_CTL,
						      0x01, 0x01);
		return;
	}

	if (--wcd->cp_users < 0) {
		dev_warn(wcd->dev, "unbalanced charge pump disable\n");
		wcd->cp_users = 0;
	}
	if (wcd->cp_users == 0)
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_CTL,
					      0x01, 0x00);
}

/* wcd9xxx_cfg_clsh_param_common() */
static const struct wcd9320_reg_mask_val wcd9320_clsh_param_common[] = {
	{WCD9320_A_CDC_CLSH_BUCK_NCP_VARS, 0x3 << 0, 0},
	{WCD9320_A_CDC_CLSH_BUCK_NCP_VARS, 0x3 << 2, 1 << 2},
	{WCD9320_A_CDC_CLSH_BUCK_NCP_VARS, 0x1 << 4, 0},
	{WCD9320_A_CDC_CLSH_B2_CTL, 0x3 << 0, 0x01},
	{WCD9320_A_CDC_CLSH_B2_CTL, 0x3 << 2, 0x01 << 2},
	{WCD9320_A_CDC_CLSH_B2_CTL, 0xf << 4, 0x03 << 4},
	{WCD9320_A_CDC_CLSH_B3_CTL, 0xf << 4, 0x03 << 4},
	{WCD9320_A_CDC_CLSH_B3_CTL, 0xf << 0, 0x0B},
	{WCD9320_A_CDC_CLSH_B1_CTL, 0x1 << 5, 0x01 << 5},
	{WCD9320_A_CDC_CLSH_B1_CTL, 0x1 << 1, 0x01 << 1},
};

/* wcd9xxx_cfg_clsh_param_ear(), assumes a 10.7 ohm EAR load */
static const struct wcd9320_reg_mask_val wcd9320_clsh_param_ear[] = {
	{WCD9320_A_CDC_CLSH_B1_CTL, 0x1 << 7, 0},
	{WCD9320_A_CDC_CLSH_V_PA_HD_EAR, 0x3f, 0x0D},
	{WCD9320_A_CDC_CLSH_V_PA_MIN_EAR, 0x3f, 0x3A},
	{WCD9320_A_CDC_CLSH_IDLE_EAR_THSD, 0x3f, 0x26},
	{WCD9320_A_CDC_CLSH_FCLKONLY_EAR_THSD, 0x3f, 0x2C},
	{WCD9320_A_CDC_CLSH_I_PA_FACT_EAR_L, 0xff, 0xA9},
	{WCD9320_A_CDC_CLSH_I_PA_FACT_EAR_U, 0xff, 0x07},
	{WCD9320_A_CDC_CLSH_K_ADDR, 0x1 << 7, 0},
	{WCD9320_A_CDC_CLSH_K_ADDR, 0xf, 0x08},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x1b},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x00},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x2d},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x00},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x36},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x00},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x37},
	{WCD9320_A_CDC_CLSH_K_DATA, 0xff, 0x00},
};

/* wcd9xxx_clsh_comp_req(CLSH_COMPUTE_EAR) */
static void wcd9320_clsh_comp_req_ear(struct snd_soc_component *comp, bool on)
{
	snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLSH_B1_CTL,
				      0x10, on ? 0x10 : 0x00);
}

/* wcd9xxx_dynamic_bypass_buck_ctrl() */
static void wcd9320_clsh_dynamic_bypass_buck_ctrl(struct snd_soc_component *comp,
						  bool enable)
{
	if (!enable) {
		snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_1, 0x08, 0x00);
		snd_soc_component_write(comp, WCD9320_A_BUCK_MODE_4,
					WCD9320_BUCK_VREF_2V);
	}
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_3, 0x08,
				      enable ? 0x08 : 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0x02,
				      enable ? 0x00 : 0x02);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0x01,
				      enable ? 0x00 : 0x01);
	/* 50us sleep is required as per the class H HW design sequence */
	usleep_range(WCD9320_BUCK_SETTLE_TIME_US, WCD9320_BUCK_SETTLE_TIME_US + 10);
}

/* wcd9xxx_set_buck_mode() */
static void wcd9320_clsh_set_buck_mode(struct snd_soc_component *comp, u8 buck_vref)
{
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0x02, 0x02);
	snd_soc_component_write(comp, WCD9320_A_BUCK_MODE_4, buck_vref);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_1, 0x04, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_3, 0x04, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_3, 0x08, 0x00);
	usleep_range(WCD9320_BUCK_SETTLE_TIME_US, WCD9320_BUCK_SETTLE_TIME_US + 10);
}

/*
 * wcd9xxx_clsh_enable_post_pa(), called for all states except lineout.
 * Taiko does not support dynamic switching of vdd_cp (is_dynamic_vdd_cp is
 * false in taiko_codec_probe()), hence the last write.
 */
static void wcd9320_clsh_enable_post_pa(struct snd_soc_component *comp)
{
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0x02, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x20, 0x00);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_3, 0x04, 0x04);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_3, 0x08, 0x08);
}

/* wcd9xxx_set_fclk_get_ncp() */
static void wcd9320_clsh_get_ncp(struct snd_soc_component *comp, int fclk_level)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	wcd->ncp_users[fclk_level]++;

	snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x10, 0x00);
	/* fclk level 8 dominates level 5 */
	if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] > 0)
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x0F, 0x08);
	else if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_5] > 0)
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x0F, 0x05);
	snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x20, 0x20);

	/* enable NCP and wait until it settles down */
	if (snd_soc_component_update_bits(comp, WCD9320_A_NCP_EN, 0x01, 0x01) > 0)
		usleep_range(WCD9320_NCP_SETTLE_TIME_US,
			     WCD9320_NCP_SETTLE_TIME_US + 10);
}

/* wcd9xxx_set_fclk_put_ncp() */
static void wcd9320_clsh_put_ncp(struct snd_soc_component *comp, int fclk_level)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	wcd->ncp_users[fclk_level]--;

	if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] == 0 &&
	    wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_5] == 0)
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_EN, 0x01, 0x00);
	else if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] == 0)
		/* if dominating level 8 has gone, switch to 5 */
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x0F, 0x05);
}

/* wcd9xxx_ncp_bypass_enable() */
static void wcd9320_clsh_ncp_bypass_enable(struct snd_soc_component *comp, bool enable)
{
	snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x10,
				      enable ? 0x10 : 0x00);
	usleep_range(WCD9320_BUCK_SETTLE_TIME_US, WCD9320_BUCK_SETTLE_TIME_US + 10);
}

/* wcd9xxx_clsh_set_Iest() */
static void wcd9320_clsh_set_iest(struct snd_soc_component *comp, u8 value)
{
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0x01, 0x01);
	snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5, 0xFC, value << 2);
}

/* wcd9xxx_clsh_state_ear() */
static void wcd9320_clsh_state_ear(struct snd_soc_component *comp, bool enable)
{
	if (enable) {
		wcd9320_apply(comp, wcd9320_clsh_param_common,
			      ARRAY_SIZE(wcd9320_clsh_param_common));
		wcd9320_apply(comp, wcd9320_clsh_param_ear,
			      ARRAY_SIZE(wcd9320_clsh_param_ear));
		wcd9320_clsh_enable_block(comp, true);
		wcd9320_chargepump_request(comp, true);
		wcd9320_clsh_enable_anc_delay(comp, true);
		wcd9320_clsh_comp_req_ear(comp, true);
		wcd9320_clsh_set_buck_mode(comp, WCD9320_BUCK_VREF_2V);
		wcd9320_clsh_enable_buck(comp, true);
		wcd9320_clsh_get_ncp(comp, WCD9320_NCP_FCLK_LEVEL_8);
	} else {
		wcd9320_clsh_put_ncp(comp, WCD9320_NCP_FCLK_LEVEL_8);
		wcd9320_clsh_enable_buck(comp, false);
		wcd9320_clsh_comp_req_ear(comp, false);
		wcd9320_chargepump_request(comp, false);
		wcd9320_clsh_enable_block(comp, false);
	}
}

/* wcd9xxx_clsh_state_lo() */
static void wcd9320_clsh_state_lo(struct snd_soc_component *comp, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (enable) {
		wcd9320_clsh_set_buck_mode(comp, WCD9320_BUCK_VREF_1P8V);
		wcd9320_clsh_enable_buck(comp, true);
		wcd9320_clsh_get_ncp(comp, WCD9320_NCP_FCLK_LEVEL_5);

		if (wcd->buck_uv == WCD9320_BUCK_UV_1P8) {
			wcd9320_clsh_enable_buck(comp, false);
			snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC,
						      0x10, 0x10);
			/* NCP settle time recommended by codec specification */
			usleep_range(WCD9320_NCP_SETTLE_TIME_US,
				     WCD9320_NCP_SETTLE_TIME_US + 10);
		} else {
			/* NCP settle time recommended by codec specification */
			usleep_range(WCD9320_NCP_SETTLE_TIME_US,
				     WCD9320_NCP_SETTLE_TIME_US + 10);
			snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5,
						      0x01, 0x01);
			/* the vendor code writes (0xFC & 0xB) here */
			snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_5,
						      0xFC, 0x08);
		}
		snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_1, 0x04, 0x00);
	} else {
		wcd9320_clsh_put_ncp(comp, WCD9320_NCP_FCLK_LEVEL_5);
		if (wcd->buck_uv != WCD9320_BUCK_UV_1P8)
			wcd9320_clsh_enable_buck(comp, false);
	}
}

/*
 * wcd9xxx_clsh_state_ear_lo(). The NCP reference counting on the disable
 * path (always dropping an fclk level 8 user, also when the lineout goes
 * away) is the vendor behaviour and is kept as is.
 */
static void wcd9320_clsh_state_ear_lo(struct snd_soc_component *comp,
				      u8 req_state, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (enable) {
		wcd9320_clsh_dynamic_bypass_buck_ctrl(comp, false);
		wcd9320_clsh_enable_buck(comp, true);
		if (req_state & WCD9320_CLSH_STATE_EAR) {
			wcd9320_clsh_get_ncp(comp, WCD9320_NCP_FCLK_LEVEL_8);
			wcd9320_clsh_ncp_bypass_enable(comp, true);
			wcd9320_clsh_enable_block(comp, true);
			wcd9320_chargepump_request(comp, true);
			wcd9320_clsh_enable_anc_delay(comp, true);
			wcd9320_clsh_comp_req_ear(comp, true);
		}
		return;
	}

	wcd9320_clsh_put_ncp(comp, WCD9320_NCP_FCLK_LEVEL_8);
	wcd9320_clsh_ncp_bypass_enable(comp, false);
	if (req_state & WCD9320_CLSH_STATE_LO) {
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x20, 0x00);
		wcd9320_clsh_dynamic_bypass_buck_ctrl(comp, true);
	} else if (req_state & WCD9320_CLSH_STATE_EAR) {
		wcd9320_clsh_comp_req_ear(comp, false);
		if (wcd->buck_uv == WCD9320_BUCK_UV_1P8) {
			wcd9320_clsh_enable_buck(comp, false);
			wcd9320_clsh_ncp_bypass_enable(comp, true);
		} else {
			/* NCP settle time recommended by codec spec */
			usleep_range(WCD9320_NCP_SETTLE_TIME_US,
				     WCD9320_NCP_SETTLE_TIME_US + 10);
			wcd9320_clsh_set_iest(comp, 0x02);
		}
		snd_soc_component_update_bits(comp, WCD9320_A_BUCK_MODE_1, 0x04, 0x00);
		snd_soc_component_write(comp, WCD9320_A_BUCK_MODE_4,
					WCD9320_BUCK_VREF_1P8V);
	}
}

static void wcd9320_clsh_call_state(struct snd_soc_component *comp, u8 state,
				    u8 req_state, bool enable)
{
	switch (state) {
	case WCD9320_CLSH_STATE_EAR:
		wcd9320_clsh_state_ear(comp, enable);
		break;
	case WCD9320_CLSH_STATE_LO:
		wcd9320_clsh_state_lo(comp, enable);
		break;
	case WCD9320_CLSH_STATE_EAR_LO:
		wcd9320_clsh_state_ear_lo(comp, req_state, enable);
		break;
	default:
		dev_warn(comp->dev, "invalid class-H state 0x%x\n", state);
		break;
	}
}

/* wcd9xxx_clsh_fsm() */
static void wcd9320_clsh_fsm(struct snd_soc_component *comp, u8 req_state,
			     bool enable, int clsh_event)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	u8 old_state = wcd->clsh_state;
	u8 new_state;

	switch (clsh_event) {
	case WCD9320_CLSH_EVENT_PRE_DAC:
		/* PRE_DAC is only used for enable */
		new_state = old_state | req_state;
		if (new_state == old_state)
			return;
		wcd9320_clsh_call_state(comp, new_state, req_state, true);
		wcd->clsh_state = new_state;
		break;
	case WCD9320_CLSH_EVENT_POST_PA:
		if (!enable) {
			new_state = old_state & ~req_state;
			if (new_state == old_state)
				return;
			wcd9320_clsh_call_state(comp, old_state, req_state, false);
			wcd->clsh_state = new_state;
		} else if (!(wcd->clsh_state & WCD9320_CLSH_STATE_LO)) {
			wcd9320_clsh_enable_post_pa(comp);
		}
		break;
	}
}

/*
 * wcd9xxx_enable_high_perf_mode() with WCD9XXX_NON_UHQA_MODE: class-AB
 * headphone amplifier. 0x7A and 0x42 are the vendor __POR values of
 * RX_HPH_BIAS_PA and RX_HPH_x_PA_CTL. The buck reference counting
 * (a "disable" vote on enable, an "enable" vote on disable) is the vendor
 * behaviour.
 */
static void wcd9320_hph_class_ab(struct snd_soc_component *comp, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (enable) {
		wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8]++;
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_BIAS_PA, 0x7A);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_L_PA_CTL, 0x48);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_R_PA_CTL, 0x48);
		wcd9320_chargepump_request(comp, true);
		wcd9320_clsh_enable_anc_delay(comp, true);
		wcd9320_clsh_enable_buck(comp, false);
		if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] > 0)
			snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC,
						      0x0F, 0x08);
		snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC, 0x30, 0x30);

		/* enable NCP and wait until it settles down */
		if (snd_soc_component_update_bits(comp, WCD9320_A_NCP_EN,
						  0x01, 0x01) > 0)
			usleep_range(WCD9320_NCP_SETTLE_TIME_US,
				     WCD9320_NCP_SETTLE_TIME_US + 10);
	} else {
		snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_CHOP_CTL,
					      0x20, 0x20);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_L_PA_CTL, 0x42);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_R_PA_CTL, 0x42);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_BIAS_PA, 0x55);
		wcd9320_clsh_enable_buck(comp, true);
		wcd9320_chargepump_request(comp, false);
		wcd9320_clsh_enable_anc_delay(comp, false);
		wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8]--;
		if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] == 0 &&
		    wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_5] == 0)
			snd_soc_component_update_bits(comp, WCD9320_A_NCP_EN,
						      0x01, 0x00);
		else if (wcd->ncp_users[WCD9320_NCP_FCLK_LEVEL_8] == 0)
			snd_soc_component_update_bits(comp, WCD9320_A_NCP_STATIC,
						      0x0F, 0x05);
	}
}

/* Mixer controls */

static const char * const cf_text[] = {
	"MIN_3DB_4Hz", "MIN_3DB_75Hz", "MIN_3DB_150Hz"
};

static const struct soc_enum cf_rxmix1_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX1_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix2_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX2_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix3_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX3_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix4_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX4_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix5_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX5_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix6_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX6_B4_CTL, 0, 3, cf_text);
static const struct soc_enum cf_rxmix7_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_RX7_B4_CTL, 0, 3, cf_text);

/* taiko_2_x_ear_pa_gain_text */
static const char * const wcd9320_ear_pa_gain_text[] = {
	"POS_6_DB", "POS_4P5_DB", "POS_3_DB", "POS_1P5_DB",
	"POS_0_DB", "NEG_2P5_DB", "UNDEFINED", "NEG_12_DB"
};

static const struct soc_enum wcd9320_ear_pa_gain_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(wcd9320_ear_pa_gain_text),
			    wcd9320_ear_pa_gain_text);

static int wcd9320_pa_gain_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);

	ucontrol->value.enumerated.item[0] =
		(snd_soc_component_read(comp, WCD9320_A_RX_EAR_GAIN) & 0xE0) >> 5;

	return 0;
}

static int wcd9320_pa_gain_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	unsigned int item = ucontrol->value.enumerated.item[0];
	int ret;

	if (item >= ARRAY_SIZE(wcd9320_ear_pa_gain_text))
		return -EINVAL;

	ret = snd_soc_component_update_bits(comp, WCD9320_A_RX_EAR_GAIN,
					    0xE0, item << 5);

	return ret < 0 ? ret : !!ret;
}

/* vendor cf_decN_enum: TX high pass filter corner frequency */
#define WCD9320_CF_DEC_ENUM(dec) \
	SOC_ENUM_SINGLE(WCD9320_TX_REG(WCD9320_A_CDC_TX1_MUX_CTL, dec), 4, 3, cf_text)

static const struct soc_enum cf_dec_enum[WCD9320_NUM_DECIMATORS] = {
	WCD9320_CF_DEC_ENUM(1), WCD9320_CF_DEC_ENUM(2), WCD9320_CF_DEC_ENUM(3),
	WCD9320_CF_DEC_ENUM(4), WCD9320_CF_DEC_ENUM(5), WCD9320_CF_DEC_ENUM(6),
	WCD9320_CF_DEC_ENUM(7), WCD9320_CF_DEC_ENUM(8), WCD9320_CF_DEC_ENUM(9),
	WCD9320_CF_DEC_ENUM(10),
};

/*
 * taiko_tx_hpf_bypass_get() / taiko_tx_hpf_bypass_put(). As in the vendor
 * driver the "TXn HPF Switch" value is the *bypass* flag: 1 bypasses the
 * high pass filter of decimator n the next time it is powered up.
 */
static int wcd9320_tx_hpf_bypass_get(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int tx_index = kcontrol->private_value;

	if (tx_index < 1 || tx_index > WCD9320_NUM_DECIMATORS)
		return -EINVAL;

	ucontrol->value.integer.value[0] =
		wcd->tx_hpf_work[tx_index - 1].tx_hpf_bypass;

	return 0;
}

static int wcd9320_tx_hpf_bypass_put(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int tx_index = kcontrol->private_value;
	bool bypass = !!ucontrol->value.integer.value[0];

	if (tx_index < 1 || tx_index > WCD9320_NUM_DECIMATORS)
		return -EINVAL;

	if (wcd->tx_hpf_work[tx_index - 1].tx_hpf_bypass == bypass)
		return 0;

	wcd->tx_hpf_work[tx_index - 1].tx_hpf_bypass = bypass;

	return 1;
}

#define WCD9320_TX_HPF_SWITCH(dec) \
	SOC_SINGLE_BOOL_EXT("TX" #dec " HPF Switch", dec, \
			    wcd9320_tx_hpf_bypass_get, wcd9320_tx_hpf_bypass_put)

/*
 * taiko_snd_controls (without the IIR, ANC, MAD and compander controls) and
 * taiko_2_x_analog_gain_controls
 */
/*
 * Companders: vendor taiko_get_compander(), taiko_set_compander(),
 * taiko_config_gain_compander(), taiko_discharge_comp() and
 * taiko_config_compander().
 */

/* vendor comp_shift[]: compander 0's clock source is on interpolator 7 */
static const u8 wcd9320_comp_shift[COMPANDER_MAX] = { 4, 0, 2 };

/* vendor comp_rx_path[]: compander of each interpolator */
static const u8 wcd9320_comp_rx_path[WCD9320_NUM_INTERPOLATORS] = {
	COMPANDER_1, COMPANDER_1, COMPANDER_2, COMPANDER_2,
	COMPANDER_2, COMPANDER_2, COMPANDER_0,
};

/* vendor comp_samp_params[] */
static const struct {
	u8 peak_det_timeout;
	u8 rms_meter_div_fact;
	u8 rms_meter_resamp_fact;
} wcd9320_comp_samp_params[COMPANDER_FS_MAX] = {
	[COMPANDER_FS_8KHZ]   = { 0x06, 0x09, 0x06 },
	[COMPANDER_FS_16KHZ]  = { 0x07, 0x0A, 0x0C },
	[COMPANDER_FS_32KHZ]  = { 0x08, 0x0B, 0x1E },
	[COMPANDER_FS_48KHZ]  = { 0x09, 0x0B, 0x28 },
	[COMPANDER_FS_96KHZ]  = { 0x0A, 0x0C, 0x50 },
	[COMPANDER_FS_192KHZ] = { 0x0B, 0x0C, 0x50 },
};

static int wcd9320_compander_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	int c = ((struct soc_mixer_control *)kcontrol->private_value)->shift;

	ucontrol->value.integer.value[0] = wcd->comp_enabled[c];

	return 0;
}

static int wcd9320_compander_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	int c = ((struct soc_mixer_control *)kcontrol->private_value)->shift;
	int value = !!ucontrol->value.integer.value[0];
	int changed = wcd->comp_enabled[c] != value;

	wcd->comp_enabled[c] = value;

	/*
	 * As in the vendor driver the registers are written on every put,
	 * also when the value did not change.
	 */
	if (c == COMPANDER_1 && value) {
		/* wavegen to 5 msec */
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_CNP_WG_CTL, 0xDA);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_CNP_WG_TIME, 0x15);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_BIAS_WG_OCP, 0x2A);
		/* enable the chopper */
		snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_CHOP_CTL,
					      0x80, 0x80);
		snd_soc_component_write(comp, WCD9320_A_NCP_DTEST, 0x20);
	} else if (c == COMPANDER_1) {
		/* wavegen to 20 msec */
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_CNP_WG_CTL, 0xDB);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_CNP_WG_TIME, 0x58);
		snd_soc_component_write(comp, WCD9320_A_RX_HPH_BIAS_WG_OCP, 0x1A);
		/* disable the chopper block */
		snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_CHOP_CTL,
					      0x80, 0x00);
		snd_soc_component_write(comp, WCD9320_A_NCP_DTEST, 0x10);
	}

	return changed;
}

/* taiko_config_gain_compander(): PA gain from the compander or the register */
static void wcd9320_config_gain_compander(struct snd_soc_component *comp,
					  int c, bool enable)
{
	switch (c) {
	case COMPANDER_0:
		snd_soc_component_update_bits(comp, WCD9320_A_SPKR_DRV_GAIN,
					      BIT(2), enable ? 0 : BIT(2));
		break;
	case COMPANDER_1:
		snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_L_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		snd_soc_component_update_bits(comp, WCD9320_A_RX_HPH_R_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		break;
	case COMPANDER_2:
		snd_soc_component_update_bits(comp, WCD9320_A_RX_LINE_1_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		snd_soc_component_update_bits(comp, WCD9320_A_RX_LINE_3_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		snd_soc_component_update_bits(comp, WCD9320_A_RX_LINE_2_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		snd_soc_component_update_bits(comp, WCD9320_A_RX_LINE_4_GAIN,
					      BIT(5), enable ? 0 : BIT(5));
		break;
	}
}

/* taiko_config_compander(): event of the "COMPn_CLK" supply widgets */
static int wcd9320_config_compander(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	const int c = w->shift;
	const unsigned int base = c * 8;
	unsigned int rate = wcd->comp_fs[c];
	unsigned int mask, enable_mask;

	if (!wcd->comp_enabled[c])
		return 0;

	if (rate >= COMPANDER_FS_MAX)
		rate = COMPANDER_FS_48KHZ;

	/* compander 0 has a single channel */
	mask = (c == COMPANDER_0 ? 0x01 : 0x03) << wcd9320_comp_shift[c];
	enable_mask = (c == COMPANDER_0 ? 0x02 : 0x03);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* set the compander sample rate */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_FS_CFG + base,
					      0x07, rate);
		/* set the static gain offset for the HPH path */
		if (c == COMPANDER_1)
			snd_soc_component_update_bits(comp,
					WCD9320_A_CDC_COMP0_B4_CTL + base, 0x80,
					wcd->buck_uv == WCD9320_BUCK_UV_2P15 ?
					0x00 : 0x80);
		/* enable the RX interpolation path compander clocks */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RX_B2_CTL,
					      mask, mask);
		/* toggle the compander reset bits */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_RESET_B2_CTL,
					      mask, mask);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_RESET_B2_CTL,
					      mask, 0);

		/* set the gain source to the compander */
		wcd9320_config_gain_compander(comp, c, true);

		/* compander enable */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_B1_CTL + base,
					      enable_mask, enable_mask);

		/*
		 * taiko_discharge_comp(): level meter DIV factor to 5, RMS
		 * meter sampling to 0x01, then the worst case compander CnP
		 * sleep timeout.
		 */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_B2_CTL + base,
					      0xF0, 0x05 << 4);
		snd_soc_component_write(comp, WCD9320_A_CDC_COMP0_B3_CTL + base, 0x01);
		usleep_range(3000, 3100);

		/* set the sample rate dependent parameters */
		snd_soc_component_write(comp, WCD9320_A_CDC_COMP0_B3_CTL + base,
				wcd9320_comp_samp_params[rate].rms_meter_resamp_fact);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_B2_CTL + base,
				0xF0,
				wcd9320_comp_samp_params[rate].rms_meter_div_fact << 4);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_B2_CTL + base,
				0x0F,
				wcd9320_comp_samp_params[rate].peak_det_timeout);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* disable the compander */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_COMP0_B1_CTL + base,
					      enable_mask, 0x00);
		/* toggle the compander reset bits */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_RESET_B2_CTL,
					      mask, mask);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_RESET_B2_CTL,
					      mask, 0);
		/* turn off the clock for the compander in pair */
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RX_B2_CTL,
					      mask, 0);
		/* set the gain source to the register */
		wcd9320_config_gain_compander(comp, c, false);
		break;
	}

	return 0;
}

static const struct snd_kcontrol_new wcd9320_snd_controls[] = {
	SOC_SINGLE_EXT("COMP0 Switch", SND_SOC_NOPM, COMPANDER_0, 1, 0,
		       wcd9320_compander_get, wcd9320_compander_put),
	SOC_SINGLE_EXT("COMP1 Switch", SND_SOC_NOPM, COMPANDER_1, 1, 0,
		       wcd9320_compander_get, wcd9320_compander_put),
	SOC_SINGLE_EXT("COMP2 Switch", SND_SOC_NOPM, COMPANDER_2, 1, 0,
		       wcd9320_compander_get, wcd9320_compander_put),

	SOC_SINGLE_S8_TLV("RX1 Digital Volume", WCD9320_A_CDC_RX1_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX2 Digital Volume", WCD9320_A_CDC_RX2_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX3 Digital Volume", WCD9320_A_CDC_RX3_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX4 Digital Volume", WCD9320_A_CDC_RX4_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX5 Digital Volume", WCD9320_A_CDC_RX5_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX6 Digital Volume", WCD9320_A_CDC_RX6_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX7 Digital Volume", WCD9320_A_CDC_RX7_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),

	SOC_SINGLE("RX1 HPF Switch", WCD9320_A_CDC_RX1_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX2 HPF Switch", WCD9320_A_CDC_RX2_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX3 HPF Switch", WCD9320_A_CDC_RX3_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX4 HPF Switch", WCD9320_A_CDC_RX4_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX5 HPF Switch", WCD9320_A_CDC_RX5_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX6 HPF Switch", WCD9320_A_CDC_RX6_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX7 HPF Switch", WCD9320_A_CDC_RX7_B5_CTL, 2, 1, 0),

	SOC_ENUM("RX1 HPF cut off", cf_rxmix1_enum),
	SOC_ENUM("RX2 HPF cut off", cf_rxmix2_enum),
	SOC_ENUM("RX3 HPF cut off", cf_rxmix3_enum),
	SOC_ENUM("RX4 HPF cut off", cf_rxmix4_enum),
	SOC_ENUM("RX5 HPF cut off", cf_rxmix5_enum),
	SOC_ENUM("RX6 HPF cut off", cf_rxmix6_enum),
	SOC_ENUM("RX7 HPF cut off", cf_rxmix7_enum),

	SOC_ENUM_EXT("EAR PA Gain", wcd9320_ear_pa_gain_enum,
		     wcd9320_pa_gain_get, wcd9320_pa_gain_put),

	SOC_SINGLE_TLV("HPHL Volume", WCD9320_A_RX_HPH_L_GAIN, 0, 20, 1, line_gain),
	SOC_SINGLE_TLV("HPHR Volume", WCD9320_A_RX_HPH_R_GAIN, 0, 20, 1, line_gain),

	SOC_SINGLE_TLV("LINEOUT1 Volume", WCD9320_A_RX_LINE_1_GAIN, 0, 20, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT2 Volume", WCD9320_A_RX_LINE_2_GAIN, 0, 20, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT3 Volume", WCD9320_A_RX_LINE_3_GAIN, 0, 20, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT4 Volume", WCD9320_A_RX_LINE_4_GAIN, 0, 20, 1,
		       line_gain),

	SOC_SINGLE_TLV("SPK DRV Volume", WCD9320_A_SPKR_DRV_GAIN, 3, 8, 1,
		       line_gain),

	/* TX: decimator digital gain */
	SOC_SINGLE_S8_TLV("DEC1 Volume", WCD9320_A_CDC_TX1_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC2 Volume", WCD9320_A_CDC_TX2_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC3 Volume", WCD9320_A_CDC_TX3_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC4 Volume", WCD9320_A_CDC_TX4_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC5 Volume", WCD9320_A_CDC_TX5_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC6 Volume", WCD9320_A_CDC_TX6_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC7 Volume", WCD9320_A_CDC_TX7_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC8 Volume", WCD9320_A_CDC_TX8_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC9 Volume", WCD9320_A_CDC_TX9_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC10 Volume", WCD9320_A_CDC_TX10_VOL_CTL_GAIN,
			  -84, 40, digital_gain),

	SOC_ENUM("TX1 HPF cut off", cf_dec_enum[0]),
	SOC_ENUM("TX2 HPF cut off", cf_dec_enum[1]),
	SOC_ENUM("TX3 HPF cut off", cf_dec_enum[2]),
	SOC_ENUM("TX4 HPF cut off", cf_dec_enum[3]),
	SOC_ENUM("TX5 HPF cut off", cf_dec_enum[4]),
	SOC_ENUM("TX6 HPF cut off", cf_dec_enum[5]),
	SOC_ENUM("TX7 HPF cut off", cf_dec_enum[6]),
	SOC_ENUM("TX8 HPF cut off", cf_dec_enum[7]),
	SOC_ENUM("TX9 HPF cut off", cf_dec_enum[8]),
	SOC_ENUM("TX10 HPF cut off", cf_dec_enum[9]),

	WCD9320_TX_HPF_SWITCH(1),
	WCD9320_TX_HPF_SWITCH(2),
	WCD9320_TX_HPF_SWITCH(3),
	WCD9320_TX_HPF_SWITCH(4),
	WCD9320_TX_HPF_SWITCH(5),
	WCD9320_TX_HPF_SWITCH(6),
	WCD9320_TX_HPF_SWITCH(7),
	WCD9320_TX_HPF_SWITCH(8),
	WCD9320_TX_HPF_SWITCH(9),
	WCD9320_TX_HPF_SWITCH(10),

	/* TX: analog (ADC) gain, Taiko 2.0 registers */
	SOC_SINGLE_TLV("ADC1 Volume", WCD9320_A_CDC_TX_1_GAIN, 2, 19, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC2 Volume", WCD9320_A_CDC_TX_2_GAIN, 2, 19, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC3 Volume", WCD9320_A_CDC_TX_3_GAIN, 2, 19, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC4 Volume", WCD9320_A_CDC_TX_4_GAIN, 2, 19, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC5 Volume", WCD9320_A_CDC_TX_5_GAIN, 2, 19, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC6 Volume", WCD9320_A_CDC_TX_6_GAIN, 2, 19, 0,
		       analog_gain),
};

static const char * const rx_mix1_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2", "RX1", "RX2", "RX3", "RX4",
	"RX5", "RX6", "RX7"
};

static const char * const rx_mix2_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2"
};

static const char * const rx_rdac5_text[] = {
	"DEM4", "DEM3_INV"
};

static const char * const rx_rdac7_text[] = {
	"DEM6", "DEM5_INV"
};

static const char * const class_h_dsm_text[] = {
	"ZERO", "DSM_HPHL_RX1", "DSM_SPKR_RX7"
};

static const char * const rx1_interpolator_text[] = {
	"ZERO", "RX1 MIX2"
};

static const char * const rx2_interpolator_text[] = {
	"ZERO", "RX2 MIX2"
};

static const struct soc_enum rx_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX1_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX1_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx_mix1_inp3_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX1_B2_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx2_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX2_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx2_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX2_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx3_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX3_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx3_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX3_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx4_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX4_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx4_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX4_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx5_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX5_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx5_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX5_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx6_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX6_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx6_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX6_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx7_mix1_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX7_B1_CTL, 0, 12, rx_mix1_text);
static const struct soc_enum rx7_mix1_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX7_B1_CTL, 4, 12, rx_mix1_text);
static const struct soc_enum rx1_mix2_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX1_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx1_mix2_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX1_B3_CTL, 3, 5, rx_mix2_text);
static const struct soc_enum rx2_mix2_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX2_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx2_mix2_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX2_B3_CTL, 3, 5, rx_mix2_text);
static const struct soc_enum rx7_mix2_inp1_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX7_B3_CTL, 0, 5, rx_mix2_text);
static const struct soc_enum rx7_mix2_inp2_chain_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_RX7_B3_CTL, 3, 5, rx_mix2_text);
static const struct soc_enum rx_rdac5_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_MISC, 2, 2, rx_rdac5_text);
static const struct soc_enum rx_rdac7_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_MISC, 1, 2, rx_rdac7_text);
static const struct soc_enum class_h_dsm_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_CLSH_CTL, 4, 3, class_h_dsm_text);
static const struct soc_enum rx1_interpolator_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CLK_RX_B1_CTL, 0, 2, rx1_interpolator_text);
static const struct soc_enum rx2_interpolator_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CLK_RX_B1_CTL, 1, 2, rx2_interpolator_text);

static const struct snd_kcontrol_new rx_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP1 Mux", rx_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP2 Mux", rx_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx_mix1_inp3_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP3 Mux", rx_mix1_inp3_chain_enum);
static const struct snd_kcontrol_new rx2_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX2 MIX1 INP1 Mux", rx2_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx2_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX2 MIX1 INP2 Mux", rx2_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx3_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX3 MIX1 INP1 Mux", rx3_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx3_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX3 MIX1 INP2 Mux", rx3_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx4_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX4 MIX1 INP1 Mux", rx4_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx4_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX4 MIX1 INP2 Mux", rx4_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx5_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX5 MIX1 INP1 Mux", rx5_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx5_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX5 MIX1 INP2 Mux", rx5_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx6_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX6 MIX1 INP1 Mux", rx6_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx6_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX6 MIX1 INP2 Mux", rx6_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx7_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX7 MIX1 INP1 Mux", rx7_mix1_inp1_chain_enum);
static const struct snd_kcontrol_new rx7_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX7 MIX1 INP2 Mux", rx7_mix1_inp2_chain_enum);
static const struct snd_kcontrol_new rx1_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX1 MIX2 INP1 Mux", rx1_mix2_inp1_chain_enum);
static const struct snd_kcontrol_new rx1_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX1 MIX2 INP2 Mux", rx1_mix2_inp2_chain_enum);
static const struct snd_kcontrol_new rx2_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX2 MIX2 INP1 Mux", rx2_mix2_inp1_chain_enum);
static const struct snd_kcontrol_new rx2_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX2 MIX2 INP2 Mux", rx2_mix2_inp2_chain_enum);
static const struct snd_kcontrol_new rx7_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX7 MIX2 INP1 Mux", rx7_mix2_inp1_chain_enum);
static const struct snd_kcontrol_new rx7_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX7 MIX2 INP2 Mux", rx7_mix2_inp2_chain_enum);
static const struct snd_kcontrol_new rx_dac5_mux =
	SOC_DAPM_ENUM("RDAC5 MUX Mux", rx_rdac5_enum);
static const struct snd_kcontrol_new rx_dac7_mux =
	SOC_DAPM_ENUM("RDAC7 MUX Mux", rx_rdac7_enum);
static const struct snd_kcontrol_new class_h_dsm_mux =
	SOC_DAPM_ENUM("CLASS_H_DSM MUX Mux", class_h_dsm_enum);
static const struct snd_kcontrol_new rx1_interpolator =
	SOC_DAPM_ENUM("RX1 INTERP Mux", rx1_interpolator_enum);
static const struct snd_kcontrol_new rx2_interpolator =
	SOC_DAPM_ENUM("RX2 INTERP Mux", rx2_interpolator_enum);

static const struct snd_kcontrol_new dac1_switch[] = {
	SOC_DAPM_SINGLE("Switch", WCD9320_A_RX_EAR_EN, 5, 1, 0)
};

static const struct snd_kcontrol_new hphl_switch[] = {
	SOC_DAPM_SINGLE("Switch", WCD9320_A_RX_HPH_L_DAC_CTL, 6, 1, 0)
};

static const struct snd_kcontrol_new lineout3_ground_switch =
	SOC_DAPM_SINGLE("Switch", WCD9320_A_RX_LINE_3_DAC_CTL, 6, 1, 0);

static const struct snd_kcontrol_new lineout4_ground_switch =
	SOC_DAPM_SINGLE("Switch", WCD9320_A_RX_LINE_4_DAC_CTL, 6, 1, 0);

/* TODO: the vendor enum also has "AIF2_PB" and "AIF3_PB" */
static const char * const slim_rx_mux_text[] = {
	"ZERO", "AIF1_PB"
};

static const struct soc_enum slim_rx_mux_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(slim_rx_mux_text), slim_rx_mux_text);

static int slim_rx_mux_get(struct snd_kcontrol *kc,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct device *dev = snd_soc_dapm_to_dev(w->dapm);
	struct wcd9320 *wcd = dev_get_drvdata(dev);

	ucontrol->value.enumerated.item[0] = wcd->rx_port_value[w->shift];

	return 0;
}

static int slim_rx_mux_put(struct snd_kcontrol *kc,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct device *dev = snd_soc_dapm_to_dev(w->dapm);
	struct wcd9320 *wcd = dev_get_drvdata(dev);
	struct soc_enum *e = (struct soc_enum *)kc->private_value;
	unsigned int item = ucontrol->value.enumerated.item[0];
	u32 port_id = w->shift;

	if (item >= e->items)
		return -EINVAL;

	if (wcd->rx_port_value[port_id] == item)
		return 0;

	wcd->rx_port_value[port_id] = item;

	/* remove the channel from any list it is in before adding it */
	list_del_init(&wcd->rx_chs[port_id].list);
	if (item == 1)
		list_add_tail(&wcd->rx_chs[port_id].list,
			      &wcd->dai[AIF1_PB].slim_ch_list);

	snd_soc_dapm_mux_update_power(w->dapm, kc, item, e, NULL);

	return 1;
}

static const struct snd_kcontrol_new slim_rx_mux[WCD9320_NUM_RX_MUX] = {
	SOC_DAPM_ENUM_EXT("SLIM RX1 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX2 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX3 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX4 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX5 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX6 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX7 Mux", slim_rx_mux_enum,
			  slim_rx_mux_get, slim_rx_mux_put),
};

/*
 * TX (capture) muxes. The enum texts are the complete vendor ones so that
 * the register values match; only the ADC and decimator inputs have DAPM
 * routes (TODO: DMICn, ANCn_FB, ADCMB, RMIXn).
 */
static const char * const sb_tx1_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1"
};

static const char * const sb_tx2_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC2"
};

static const char * const sb_tx3_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC3"
};

static const char * const sb_tx4_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC4"
};

static const char * const sb_tx5_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC5"
};

static const char * const sb_tx6_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC6"
};

static const char * const sb_tx7_to_tx10_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6", "DEC7", "DEC8",
	"DEC9", "DEC10"
};

static const char * const dec1_mux_text[] = {
	"ZERO", "DMIC1", "ADC6",
};

static const char * const dec2_mux_text[] = {
	"ZERO", "DMIC2", "ADC5",
};

static const char * const dec3_mux_text[] = {
	"ZERO", "DMIC3", "ADC4",
};

static const char * const dec4_mux_text[] = {
	"ZERO", "DMIC4", "ADC3",
};

static const char * const dec5_mux_text[] = {
	"ZERO", "DMIC5", "ADC2",
};

static const char * const dec6_mux_text[] = {
	"ZERO", "DMIC6", "ADC1",
};

static const char * const dec7_mux_text[] = {
	"ZERO", "DMIC1", "DMIC6", "ADC1", "ADC6", "ANC1_FB", "ANC2_FB",
};

static const char * const dec8_mux_text[] = {
	"ZERO", "DMIC2", "DMIC5", "ADC2", "ADC5", "ANC1_FB", "ANC2_FB",
};

static const char * const dec9_mux_text[] = {
	"ZERO", "DMIC4", "DMIC5", "ADC2", "ADC3", "ADCMB", "ANC1_FB", "ANC2_FB",
};

static const char * const dec10_mux_text[] = {
	"ZERO", "DMIC3", "DMIC6", "ADC1", "ADC4", "ADCMB", "ANC1_FB", "ANC2_FB",
};

static const struct soc_enum sb_tx1_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B1_CTL, 0, 9, sb_tx1_mux_text);
static const struct soc_enum sb_tx2_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B2_CTL, 0, 9, sb_tx2_mux_text);
static const struct soc_enum sb_tx3_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B3_CTL, 0, 9, sb_tx3_mux_text);
static const struct soc_enum sb_tx4_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B4_CTL, 0, 9, sb_tx4_mux_text);
static const struct soc_enum sb_tx5_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B5_CTL, 0, 9, sb_tx5_mux_text);
static const struct soc_enum sb_tx6_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B6_CTL, 0, 9, sb_tx6_mux_text);
static const struct soc_enum sb_tx7_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B7_CTL, 0, 18,
			sb_tx7_to_tx10_mux_text);
static const struct soc_enum sb_tx8_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B8_CTL, 0, 18,
			sb_tx7_to_tx10_mux_text);
static const struct soc_enum sb_tx9_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B9_CTL, 0, 18,
			sb_tx7_to_tx10_mux_text);
static const struct soc_enum sb_tx10_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_SB_B10_CTL, 0, 18,
			sb_tx7_to_tx10_mux_text);

static const struct soc_enum dec1_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B1_CTL, 0, 3, dec1_mux_text);
static const struct soc_enum dec2_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B1_CTL, 2, 3, dec2_mux_text);
static const struct soc_enum dec3_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B1_CTL, 4, 3, dec3_mux_text);
static const struct soc_enum dec4_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B1_CTL, 6, 3, dec4_mux_text);
static const struct soc_enum dec5_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B2_CTL, 0, 3, dec5_mux_text);
static const struct soc_enum dec6_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B2_CTL, 2, 3, dec6_mux_text);
static const struct soc_enum dec7_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B2_CTL, 4, 7, dec7_mux_text);
static const struct soc_enum dec8_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B3_CTL, 0, 7, dec8_mux_text);
static const struct soc_enum dec9_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B3_CTL, 3, 8, dec9_mux_text);
static const struct soc_enum dec10_mux_enum =
	SOC_ENUM_SINGLE(WCD9320_A_CDC_CONN_TX_B4_CTL, 0, 8, dec10_mux_text);

static const struct snd_kcontrol_new sb_tx1_mux =
	SOC_DAPM_ENUM("SLIM TX1 MUX Mux", sb_tx1_mux_enum);
static const struct snd_kcontrol_new sb_tx2_mux =
	SOC_DAPM_ENUM("SLIM TX2 MUX Mux", sb_tx2_mux_enum);
static const struct snd_kcontrol_new sb_tx3_mux =
	SOC_DAPM_ENUM("SLIM TX3 MUX Mux", sb_tx3_mux_enum);
static const struct snd_kcontrol_new sb_tx4_mux =
	SOC_DAPM_ENUM("SLIM TX4 MUX Mux", sb_tx4_mux_enum);
static const struct snd_kcontrol_new sb_tx5_mux =
	SOC_DAPM_ENUM("SLIM TX5 MUX Mux", sb_tx5_mux_enum);
static const struct snd_kcontrol_new sb_tx6_mux =
	SOC_DAPM_ENUM("SLIM TX6 MUX Mux", sb_tx6_mux_enum);
static const struct snd_kcontrol_new sb_tx7_mux =
	SOC_DAPM_ENUM("SLIM TX7 MUX Mux", sb_tx7_mux_enum);
static const struct snd_kcontrol_new sb_tx8_mux =
	SOC_DAPM_ENUM("SLIM TX8 MUX Mux", sb_tx8_mux_enum);
static const struct snd_kcontrol_new sb_tx9_mux =
	SOC_DAPM_ENUM("SLIM TX9 MUX Mux", sb_tx9_mux_enum);
static const struct snd_kcontrol_new sb_tx10_mux =
	SOC_DAPM_ENUM("SLIM TX10 MUX Mux", sb_tx10_mux_enum);

/*
 * Decimator number (1..10) of a "DECn MUX" widget. The vendor code parses
 * the widget name; the clock enable bit of the widget says the same.
 */
static unsigned int wcd9320_dec_mux_to_decimator(struct snd_soc_dapm_widget *w)
{
	if (w->reg == WCD9320_A_CDC_CLK_TX_CLK_EN_B2_CTL)
		return w->shift + 9;

	return w->shift + 1;
}

/*
 * wcd9320_put_dec_enum(): besides the mux itself select the ADC or the
 * DMIC input of the decimator (TXn_MUX_CTL bit 0).
 */
static int wcd9320_put_dec_enum(struct snd_kcontrol *kc,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct soc_enum *e = (struct soc_enum *)kc->private_value;
	unsigned int dec_mux = ucontrol->value.enumerated.item[0];
	unsigned int decimator = wcd9320_dec_mux_to_decimator(w);
	u8 adc_dmic_sel;

	if (dec_mux >= e->items)
		return -EINVAL;

	if (decimator < 1 || decimator > WCD9320_NUM_DECIMATORS)
		return -EINVAL;

	if (decimator <= 6)
		adc_dmic_sel = (dec_mux == 1) ? 0x1 : 0x0;
	else
		adc_dmic_sel = (dec_mux == 1 || dec_mux == 2) ? 0x1 : 0x0;

	snd_soc_component_update_bits(comp,
				      WCD9320_TX_REG(WCD9320_A_CDC_TX1_MUX_CTL,
						     decimator),
				      0x1, adc_dmic_sel);

	return snd_soc_dapm_put_enum_double(kc, ucontrol);
}

#define WCD9320_DEC_ENUM(xname, xenum) \
{	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.info = snd_soc_info_enum_double, \
	.get = snd_soc_dapm_get_enum_double, \
	.put = wcd9320_put_dec_enum, \
	.private_value = (unsigned long)&xenum }

static const struct snd_kcontrol_new dec1_mux =
	WCD9320_DEC_ENUM("DEC1 MUX Mux", dec1_mux_enum);
static const struct snd_kcontrol_new dec2_mux =
	WCD9320_DEC_ENUM("DEC2 MUX Mux", dec2_mux_enum);
static const struct snd_kcontrol_new dec3_mux =
	WCD9320_DEC_ENUM("DEC3 MUX Mux", dec3_mux_enum);
static const struct snd_kcontrol_new dec4_mux =
	WCD9320_DEC_ENUM("DEC4 MUX Mux", dec4_mux_enum);
static const struct snd_kcontrol_new dec5_mux =
	WCD9320_DEC_ENUM("DEC5 MUX Mux", dec5_mux_enum);
static const struct snd_kcontrol_new dec6_mux =
	WCD9320_DEC_ENUM("DEC6 MUX Mux", dec6_mux_enum);
static const struct snd_kcontrol_new dec7_mux =
	WCD9320_DEC_ENUM("DEC7 MUX Mux", dec7_mux_enum);
static const struct snd_kcontrol_new dec8_mux =
	WCD9320_DEC_ENUM("DEC8 MUX Mux", dec8_mux_enum);
static const struct snd_kcontrol_new dec9_mux =
	WCD9320_DEC_ENUM("DEC9 MUX Mux", dec9_mux_enum);
static const struct snd_kcontrol_new dec10_mux =
	WCD9320_DEC_ENUM("DEC10 MUX Mux", dec10_mux_enum);

/*
 * slim_tx_mixer_get() / slim_tx_mixer_put(): "AIF1_CAP Mixer SLIM TXn"
 * assigns SLIMbus TX port n - 1 to the capture DAI. The vendor virtual
 * port validation is not needed with a single capture DAI.
 */
static int slim_tx_mixer_get(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct device *dev = snd_soc_dapm_to_dev(w->dapm);
	struct wcd9320 *wcd = dev_get_drvdata(dev);
	struct soc_mixer_control *mixer =
		(struct soc_mixer_control *)kc->private_value;
	int dai_id = w->shift;
	unsigned int port_id = mixer->shift;

	ucontrol->value.integer.value[0] =
		wcd->tx_port_value[port_id] == dai_id;

	return 0;
}

static int slim_tx_mixer_put(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct device *dev = snd_soc_dapm_to_dev(w->dapm);
	struct wcd9320 *wcd = dev_get_drvdata(dev);
	struct soc_mixer_control *mixer =
		(struct soc_mixer_control *)kc->private_value;
	int enable = !!ucontrol->value.integer.value[0];
	int dai_id = w->shift;
	unsigned int port_id = mixer->shift;

	if (dai_id != AIF1_CAP || port_id >= WCD9320_TX_MAX)
		return -EINVAL;

	/* only add to the list if the value is not set */
	if (enable && wcd->tx_port_value[port_id] != dai_id) {
		wcd->tx_port_value[port_id] = dai_id;
		list_add_tail(&wcd->tx_chs[port_id].list,
			      &wcd->dai[dai_id].slim_ch_list);
	} else if (!enable && wcd->tx_port_value[port_id] == dai_id) {
		wcd->tx_port_value[port_id] = -1;
		list_del_init(&wcd->tx_chs[port_id].list);
	} else {
		return 0;
	}

	snd_soc_dapm_mixer_update_power(w->dapm, kc, enable, NULL);

	return 1;
}

#define WCD9320_SLIM_TX_SWITCH(n) \
	SOC_SINGLE_EXT("SLIM TX" #n, SND_SOC_NOPM, (n) - 1, 1, 0, \
		       slim_tx_mixer_get, slim_tx_mixer_put)

static const struct snd_kcontrol_new aif1_cap_mixer[] = {
	WCD9320_SLIM_TX_SWITCH(1),
	WCD9320_SLIM_TX_SWITCH(2),
	WCD9320_SLIM_TX_SWITCH(3),
	WCD9320_SLIM_TX_SWITCH(4),
	WCD9320_SLIM_TX_SWITCH(5),
	WCD9320_SLIM_TX_SWITCH(6),
	WCD9320_SLIM_TX_SWITCH(7),
	WCD9320_SLIM_TX_SWITCH(8),
	WCD9320_SLIM_TX_SWITCH(9),
	WCD9320_SLIM_TX_SWITCH(10),
};

/* DAPM widget events */

/* taiko_codec_enable_int_port() */
static void wcd9320_codec_enable_int_port(struct wcd9320 *wcd,
					  struct wcd9320_dai_data *dai)
{
	struct wcd9320_slim_ch *ch;
	unsigned int reg, val, port_num;

	list_for_each_entry(ch, &dai->slim_ch_list, list) {
		if (ch->port >= WCD9320_RX_START) {
			port_num = ch->port - WCD9320_RX_START;
			reg = WCD9320_SLIM_PGD_PORT_INT_EN0 + (port_num / 8);
		} else {
			port_num = ch->port;
			reg = WCD9320_SLIM_PGD_PORT_INT_TX_EN0 + (port_num / 8);
		}
		val = 0;
		regmap_read(wcd->if_regmap, reg, &val);
		if (!(val & BIT(port_num % 8)))
			regmap_write(wcd->if_regmap, reg, val | BIT(port_num % 8));
	}
}

static void wcd9320_slim_stream_disconnect(struct wcd9320_dai_data *dai_data);

/*
 * taiko_codec_enable_slimrx(). The vendor code also sets up and tears down
 * the SLIMbus channels here; with the mainline SLIMbus stream API that is
 * done from the DAI hw_params/prepare/hw_free callbacks.
 */
static int wcd9320_codec_enable_slimrx(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (event == SND_SOC_DAPM_POST_PMU)
		wcd9320_codec_enable_int_port(wcd, &wcd->dai[w->shift]);
	else if (event == SND_SOC_DAPM_POST_PMD)
		wcd9320_slim_stream_disconnect(&wcd->dai[w->shift]);

	return 0;
}

/*
 * taiko_codec_enable_slimtx(). As on the RX side the SLIMbus channels are
 * handled by the DAI callbacks (wcd9xxx_cfg_slim_sch_tx() is split between
 * wcd9320_slim_set_hw_params() and the stream start in .trigger).
 */
static int wcd9320_codec_enable_slimtx(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (event == SND_SOC_DAPM_POST_PMU)
		wcd9320_codec_enable_int_port(wcd, &wcd->dai[w->shift]);

	return 0;
}

/*
 * __taiko_codec_enable_ldo_h(). The vendor code takes the audio bandgap and
 * the RC oscillator clock block around the register write. Here "LDO_H" is
 * supplied by "MCLK" (bandgap and MCLK clock block, as the vendor device
 * tree routes it) and sorted after it (DAPM subsequence 1), so the bandgap
 * and a clock are already running; the RC oscillator is not used.
 */
static int wcd9320_codec_enable_ldo_h(struct snd_soc_dapm_widget *w,
				      struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_LDO_H_MODE_1,
					      BIT(7), BIT(7));
		/* LDO enable requires 1ms to settle down */
		usleep_range(1000, 1100);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_LDO_H_MODE_1,
					      BIT(7), 0);
		break;
	}

	return 0;
}

static const u16 wcd9320_cfilt_ctl_reg[WCD9320_NUM_CFILT] = {
	WCD9320_A_MICB_CFILT_1_CTL,
	WCD9320_A_MICB_CFILT_2_CTL,
	WCD9320_A_MICB_CFILT_3_CTL,
};

/*
 * The MBHC part of wcd9xxx_resmgr_cfilt_get() / wcd9xxx_resmgr_cfilt_put():
 * WCD9XXX_EVENT_PRE_CFILT_n_ON and WCD9XXX_EVENT_POST_CFILT_n_OFF make
 * wcd9xxx_codec_switch_cfilt_mode() put the CFILT of the headset micbias
 * (MIC BIAS2) in slow mode while audio uses it and back in fast mode, which
 * the headset detection wants, afterwards.
 */
static void wcd9320_mbhc_cfilt_mode(struct snd_soc_component *comp,
				    unsigned int sel, bool fast)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (!wcd->mbhc || sel != wcd->micb.cfilt_sel[1])
		return;

	snd_soc_component_update_bits(comp, wcd9320_cfilt_ctl_reg[sel],
				      0x40, fast ? 0x00 : 0x40);
}

/* wcd9xxx_resmgr_cfilt_get() / wcd9xxx_resmgr_cfilt_put() */
static void wcd9320_cfilt_get(struct snd_soc_component *comp, unsigned int sel)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (sel >= WCD9320_NUM_CFILT)
		return;

	if (wcd->cfilt_users[sel]++ == 0) {
		wcd9320_mbhc_cfilt_mode(comp, sel, false);
		snd_soc_component_update_bits(comp, wcd9320_cfilt_ctl_reg[sel],
					      0x80, 0x80);
	}
}

static void wcd9320_cfilt_put(struct snd_soc_component *comp, unsigned int sel)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (sel >= WCD9320_NUM_CFILT)
		return;

	if (WARN_ON(wcd->cfilt_users[sel] == 0))
		return;

	if (--wcd->cfilt_users[sel] == 0) {
		snd_soc_component_update_bits(comp, wcd9320_cfilt_ctl_reg[sel],
					      0x80, 0x00);
		wcd9320_mbhc_cfilt_mode(comp, sel, true);
	}
}

static const u16 wcd9320_micb_ctl_reg[WCD9320_NUM_MICBIAS] = {
	WCD9320_A_MICB_1_CTL,
	WCD9320_A_MICB_2_CTL,
	WCD9320_A_MICB_3_CTL,
	WCD9320_A_MICB_4_CTL,
};

static const u16 wcd9320_micb_int_rbias_reg[WCD9320_NUM_MICBIAS] = {
	WCD9320_A_MICB_1_INT_RBIAS,
	WCD9320_A_MICB_2_INT_RBIAS,
	WCD9320_A_MICB_3_INT_RBIAS,
	WCD9320_A_MICB_4_INT_RBIAS,
};

/*
 * The enable bit of MICB_n_CTL, as taiko_codec_enable_micbias() handles it.
 *
 * While the headset detection runs (vendor taiko->mbhc_started) the users of
 * MIC BIAS2 are counted and, with "qcom,cdc-micbias2-headset-only" (vendor
 * micbias.bias2_is_headset_only, wcd9xxx_resmgr_add_cond_update_bits() with
 * WCD9XXX_COND_HPH_MIC), the bias is only switched on while a plug with a
 * microphone is in the jack: the detection measures the microphone line
 * with a small current source and needs the bias off for that.
 */
static void wcd9320_micb_enable(struct snd_soc_component *comp, unsigned int micb,
				unsigned int shift, bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int reg = wcd9320_micb_ctl_reg[micb];

	if (micb != 1 || !wcd->mbhc) {
		snd_soc_component_update_bits(comp, reg, BIT(shift),
					      enable ? BIT(shift) : 0);
		return;
	}

	mutex_lock(&wcd->micb_lock);
	if (enable) {
		if (++wcd->micb2_users == 1 &&
		    (!wcd->micb2_hs_only || wcd->hs_mic_present))
			snd_soc_component_update_bits(comp, reg, BIT(shift),
						      BIT(shift));
	} else if (wcd->micb2_users > 0 && --wcd->micb2_users == 0) {
		snd_soc_component_update_bits(comp, reg, BIT(shift), 0);
	}
	mutex_unlock(&wcd->micb_lock);
}

/**
 * wcd9320_set_hs_mic_present - the plug in the jack has / has no microphone
 * @comp: codec component
 * @present: a headset microphone is present
 *
 * Vendor wcd9xxx_resmgr_cond_update_cond(WCD9XXX_COND_HPH_MIC): switch
 * MIC BIAS2 if it is in use and "headset only".
 */
void wcd9320_set_hs_mic_present(struct snd_soc_component *comp, bool present)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	mutex_lock(&wcd->micb_lock);
	if (wcd->hs_mic_present != present) {
		wcd->hs_mic_present = present;
		if (wcd->micb2_hs_only && wcd->micb2_users > 0)
			snd_soc_component_update_bits(comp, WCD9320_A_MICB_2_CTL,
						      BIT(7), present ? BIT(7) : 0);
	}
	mutex_unlock(&wcd->micb_lock);
}

/*
 * taiko_codec_enable_micbias(). Of the notifications to MBHC only the CFILT
 * mode switch is ported (wcd9320_mbhc_cfilt_mode()); the others restart the
 * button polling or switch the micbias to VDDIO, which are not ported.
 */
static int wcd9320_codec_enable_micbias(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int micb, micb_int_reg, cfilt_sel;

	if (strstr(w->name, "MIC BIAS1")) {
		micb = 0;
	} else if (strstr(w->name, "MIC BIAS2")) {
		micb = 1;
	} else if (strstr(w->name, "MIC BIAS3")) {
		micb = 2;
	} else if (strstr(w->name, "MIC BIAS4")) {
		micb = 3;
	} else {
		dev_err(comp->dev, "invalid micbias %s\n", w->name);
		return -EINVAL;
	}

	micb_int_reg = wcd9320_micb_int_rbias_reg[micb];
	cfilt_sel = wcd->micb.cfilt_sel[micb];

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		wcd9320_cfilt_get(comp, cfilt_sel);

		if (strstr(w->name, "Internal1"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0xE0, 0xE0);
		else if (strstr(w->name, "Internal2"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0x1C, 0x1C);
		else if (strstr(w->name, "Internal3"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0x3, 0x3);
		else
			/* if not internal, write the register default value */
			snd_soc_component_write(comp, micb_int_reg, 0x24);

		wcd9320_micb_enable(comp, micb, w->shift, true);
		break;
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(5000, 5100);
		break;
	case SND_SOC_DAPM_POST_PMD:
		wcd9320_micb_enable(comp, micb, w->shift, false);

		if (strstr(w->name, "Internal1"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0x80, 0x00);
		else if (strstr(w->name, "Internal2"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0x10, 0x00);
		else if (strstr(w->name, "Internal3"))
			snd_soc_component_update_bits(comp, micb_int_reg, 0x2, 0x0);

		wcd9320_cfilt_put(comp, cfilt_sel);
		break;
	}

	return 0;
}

/* taiko_codec_enable_adc_block() */
static void wcd9320_codec_enable_adc_block(struct snd_soc_component *comp,
					   bool enable)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	if (enable) {
		wcd->adc_count++;
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_OTHR_CTL,
					      0x2, 0x2);
	} else {
		wcd->adc_count--;
		if (!wcd->adc_count)
			snd_soc_component_update_bits(comp,
						      WCD9320_A_CDC_CLK_OTHR_CTL,
						      0x2, 0x0);
	}
}

/* taiko_codec_enable_adc(), Taiko 2.0 register layout */
static int wcd9320_codec_enable_adc(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	unsigned int adc_reg;
	u8 init_bit;

	switch (w->reg) {
	case WCD9320_A_CDC_TX_1_GAIN:
		adc_reg = WCD9320_A_TX_1_2_TEST_CTL;
		init_bit = BIT(7);
		break;
	case WCD9320_A_CDC_TX_2_GAIN:
		adc_reg = WCD9320_A_TX_1_2_TEST_CTL;
		init_bit = BIT(6);
		break;
	case WCD9320_A_CDC_TX_3_GAIN:
		adc_reg = WCD9320_A_TX_3_4_TEST_CTL;
		init_bit = BIT(7);
		break;
	case WCD9320_A_CDC_TX_4_GAIN:
		adc_reg = WCD9320_A_TX_3_4_TEST_CTL;
		init_bit = BIT(6);
		break;
	case WCD9320_A_CDC_TX_5_GAIN:
		adc_reg = WCD9320_A_TX_5_6_TEST_CTL;
		init_bit = BIT(7);
		break;
	case WCD9320_A_CDC_TX_6_GAIN:
		adc_reg = WCD9320_A_TX_5_6_TEST_CTL;
		init_bit = BIT(6);
		break;
	default:
		dev_err(comp->dev, "invalid ADC register 0x%x\n", w->reg);
		return -EINVAL;
	}

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		wcd9320_codec_enable_adc_block(comp, true);
		snd_soc_component_update_bits(comp, adc_reg, init_bit, init_bit);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_update_bits(comp, adc_reg, init_bit, 0x00);
		break;
	case SND_SOC_DAPM_POST_PMD:
		wcd9320_codec_enable_adc_block(comp, false);
		break;
	}

	return 0;
}

/* tx_hpf_corner_freq_callback() */
static void wcd9320_tx_hpf_corner_freq_callback(struct work_struct *work)
{
	struct wcd9320_hpf_work *hpf_work =
		container_of(to_delayed_work(work), struct wcd9320_hpf_work, dwork);
	struct snd_soc_component *comp = hpf_work->wcd->component;

	if (!comp)
		return;

	snd_soc_component_update_bits(comp,
				      WCD9320_TX_REG(WCD9320_A_CDC_TX1_MUX_CTL,
						     hpf_work->decimator),
				      0x30, hpf_work->tx_hpf_cut_of_freq << 4);
}

/*
 * taiko_codec_enable_dec(): the decimator starts with the 150 Hz high pass
 * corner and is switched to the configured corner 300 ms later, exactly as
 * in the vendor driver (delayed work included).
 */
static int wcd9320_codec_enable_dec(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int decimator = wcd9320_dec_mux_to_decimator(w);
	unsigned int dec_reset_reg, tx_vol_ctl_reg, tx_mux_ctl_reg, tx_gain_reg;
	struct wcd9320_hpf_work *hpf;
	u8 dec_hpf_cut_of_freq;

	if (decimator < 1 || decimator > WCD9320_NUM_DECIMATORS)
		return -EINVAL;

	if (w->reg == WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL)
		dec_reset_reg = WCD9320_A_CDC_CLK_TX_RESET_B1_CTL;
	else if (w->reg == WCD9320_A_CDC_CLK_TX_CLK_EN_B2_CTL)
		dec_reset_reg = WCD9320_A_CDC_CLK_TX_RESET_B2_CTL;
	else
		return -EINVAL;

	hpf = &wcd->tx_hpf_work[decimator - 1];
	tx_vol_ctl_reg = WCD9320_TX_REG(WCD9320_A_CDC_TX1_VOL_CTL_CFG, decimator);
	tx_mux_ctl_reg = WCD9320_TX_REG(WCD9320_A_CDC_TX1_MUX_CTL, decimator);
	/* vendor tx_digital_gain_reg[] */
	tx_gain_reg = WCD9320_TX_REG(WCD9320_A_CDC_TX1_VOL_CTL_GAIN, decimator);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* enable TX digital mute */
		snd_soc_component_update_bits(comp, tx_vol_ctl_reg, 0x01, 0x01);

		snd_soc_component_update_bits(comp, dec_reset_reg,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, dec_reset_reg,
					      BIT(w->shift), 0x0);

		if (!hpf->tx_hpf_bypass) {
			dec_hpf_cut_of_freq =
				(snd_soc_component_read(comp, tx_mux_ctl_reg) & 0x30) >> 4;
			hpf->tx_hpf_cut_of_freq = dec_hpf_cut_of_freq;

			if (dec_hpf_cut_of_freq != WCD9320_CF_MIN_3DB_150HZ)
				snd_soc_component_update_bits(comp, tx_mux_ctl_reg, 0x30,
							      WCD9320_CF_MIN_3DB_150HZ << 4);

			/* enable HPF */
			snd_soc_component_update_bits(comp, tx_mux_ctl_reg, 0x08, 0x00);
		} else {
			/* bypass HPF */
			snd_soc_component_update_bits(comp, tx_mux_ctl_reg, 0x08, 0x08);
		}
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* disable TX digital mute */
		snd_soc_component_update_bits(comp, tx_vol_ctl_reg, 0x01, 0x00);

		if (hpf->tx_hpf_cut_of_freq != WCD9320_CF_MIN_3DB_150HZ &&
		    !hpf->tx_hpf_bypass)
			schedule_delayed_work(&hpf->dwork, msecs_to_jiffies(300));

		/* apply the digital gain after the decimator is enabled */
		snd_soc_component_write(comp, tx_gain_reg,
					snd_soc_component_read(comp, tx_gain_reg));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, tx_vol_ctl_reg, 0x01, 0x01);
		cancel_delayed_work_sync(&hpf->dwork);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/*
		 * As in the vendor code the saved corner frequency is restored
		 * even if the filter was bypassed (and nothing was saved).
		 */
		snd_soc_component_update_bits(comp, tx_mux_ctl_reg, 0x08, 0x08);
		snd_soc_component_update_bits(comp, tx_mux_ctl_reg, 0x30,
					      hpf->tx_hpf_cut_of_freq << 4);
		break;
	}

	return 0;
}

static const u16 wcd9320_rx_digital_gain_reg[WCD9320_NUM_INTERPOLATORS] = {
	WCD9320_A_CDC_RX1_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX2_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX3_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX4_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX5_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX6_VOL_CTL_B2_CTL,
	WCD9320_A_CDC_RX7_VOL_CTL_B2_CTL,
};

/* taiko_codec_enable_interpolator() */
static int wcd9320_codec_enable_interpolator(struct snd_soc_dapm_widget *w,
					     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	unsigned int reg;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), 0x0);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* apply the digital gain after the interpolator is enabled */
		if (w->shift < ARRAY_SIZE(wcd9320_rx_digital_gain_reg)) {
			reg = wcd9320_rx_digital_gain_reg[w->shift];
			snd_soc_component_write(comp, reg,
						snd_soc_component_read(comp, reg));
		}
		break;
	}

	return 0;
}

/* taiko_codec_enable_rx_bias() / wcd9xxx_resmgr_enable_rx_bias() */
static int wcd9320_codec_enable_rx_bias(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_RX_COM_BIAS, 0x80, 0x80);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_RX_COM_BIAS, 0x80, 0x00);
		break;
	}

	return 0;
}

/* taiko_codec_ear_dac_event() */
static int wcd9320_codec_ear_dac_event(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	if (event == SND_SOC_DAPM_PRE_PMU)
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_EAR, true,
				 WCD9320_CLSH_EVENT_PRE_DAC);

	return 0;
}

/* taiko_codec_enable_ear_pa() */
static int wcd9320_codec_enable_ear_pa(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_EAR, true,
				 WCD9320_CLSH_EVENT_POST_PA);
		usleep_range(5000, 5100);
		break;
	case SND_SOC_DAPM_POST_PMD:
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_EAR, false,
				 WCD9320_CLSH_EVENT_POST_PA);
		usleep_range(5000, 5100);
		break;
	}

	return 0;
}

/*
 * taiko_hphl_dac_event(), high_perf_mode = 1 branch. The impedance based
 * class-H configuration is skipped: the vendor kernel has HPH impedance
 * detection disabled for this board, so it never runs there either.
 */
static int wcd9320_hphl_dac_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RDAC_CLK_EN_CTL,
					      0x02, 0x02);
		wcd9320_hph_class_ab(comp, true);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX1_B3_CTL, 0xBC, 0x94);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX1_B4_CTL, 0x30, 0x10);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX1_B3_CTL, 0xBC, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX1_B4_CTL, 0x30, 0x00);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RDAC_CLK_EN_CTL,
					      0x02, 0x00);
		break;
	}

	return 0;
}

/* taiko_hphr_dac_event(), high_perf_mode = 1 branch */
static int wcd9320_hphr_dac_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RDAC_CLK_EN_CTL,
					      0x04, 0x04);
		snd_soc_component_update_bits(comp, w->reg, 0x40, 0x40);
		wcd9320_hph_class_ab(comp, true);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX2_B3_CTL, 0xBC, 0x94);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX2_B4_CTL, 0x30, 0x10);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX2_B3_CTL, 0xBC, 0x00);
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_RX2_B4_CTL, 0x30, 0x00);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CLK_RDAC_CLK_EN_CTL,
					      0x04, 0x00);
		snd_soc_component_update_bits(comp, w->reg, 0x40, 0x00);
		break;
	}

	return 0;
}

/*
 * taiko_hph_pa_event(), high_perf_mode = 1. Of the vendor PRE_PMU /
 * POST_PMD notifications to MBHC only the "HPH PA is on" state is kept
 * (mbhc->event_state): the plug type measurement cannot use the HPHL
 * status while that amplifier runs. The switch of the headset micbias to
 * VDDIO that the vendor MBHC does while a HPH PA is on belongs to the
 * button polling, which is not ported.
 */
static int wcd9320_hph_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	/* HPHL is bit 5 of RX_HPH_CNP_EN, HPHR bit 4 */
	unsigned int pa = (w->shift == 5) ? 0 : 1;
	unsigned int pa_settle_time = WCD9320_HPH_PA_SETTLE_US;

	if (wcd->comp_enabled[COMPANDER_1])
		pa_settle_time = WCD9320_HPH_PA_SETTLE_COMP_ON_US;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		set_bit(pa, &wcd->hph_pa_on);
		break;
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(pa_settle_time, pa_settle_time + 1000);
		break;
	case SND_SOC_DAPM_POST_PMD:
		usleep_range(pa_settle_time, pa_settle_time + 1000);
		clear_bit(pa, &wcd->hph_pa_on);
		wcd9320_hph_class_ab(comp, false);
		break;
	}

	return 0;
}

/**
 * wcd9320_hphl_pa_is_on - the left headphone amplifier is (being) enabled
 * @comp: codec component
 */
bool wcd9320_hphl_pa_is_on(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);

	return test_bit(0, &wcd->hph_pa_on);
}

/* taiko_lineout_dac_event() */
static int wcd9320_lineout_dac_event(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_LO, true,
				 WCD9320_CLSH_EVENT_PRE_DAC);
		snd_soc_component_update_bits(comp, w->reg, 0x40, 0x40);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, w->reg, 0x40, 0x00);
		break;
	}

	return 0;
}

static const u16 wcd9320_lineout_gain_reg[] = {
	WCD9320_A_RX_LINE_1_GAIN,
	WCD9320_A_RX_LINE_2_GAIN,
	WCD9320_A_RX_LINE_3_GAIN,
	WCD9320_A_RX_LINE_4_GAIN,
};

/*
 * taiko_codec_enable_lineout().
 *
 * On the EF60S/EF61K/EF62L boards the vendor code also drives TLMM GPIO 68
 * ("Piezo_amp") from here, msm8974_vega_Piezo_spk_amp_onoff(): high after
 * the lineout PA is up and its CnP time has passed, low before the PA goes
 * down. It is the enable of the amplifier that feeds the piezo speaker of
 * the "sound case" back cover from the line outputs. The vendor code does
 * that for every lineout PA and does not count users, so neither does this.
 * The GPIO is optional ("pantech,lineout-amp-gpios"); the vendor code puts
 * it low when the codec registers are initialised, which is what requesting
 * it as GPIOD_OUT_LOW at probe does.
 */
static int wcd9320_codec_enable_lineout(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int gain_reg;

	if (w->shift >= ARRAY_SIZE(wcd9320_lineout_gain_reg))
		return -EINVAL;
	gain_reg = wcd9320_lineout_gain_reg[w->shift];

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, gain_reg, 0x40, 0x40);
		break;
	case SND_SOC_DAPM_POST_PMU:
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_LO, true,
				 WCD9320_CLSH_EVENT_POST_PA);
		/* wait for CnP time after PA enable */
		usleep_range(5000, 5100);
		gpiod_set_value_cansleep(wcd->lineout_amp_gpio, 1);
		break;
	case SND_SOC_DAPM_POST_PMD:
		gpiod_set_value_cansleep(wcd->lineout_amp_gpio, 0);
		wcd9320_clsh_fsm(comp, WCD9320_CLSH_STATE_LO, false,
				 WCD9320_CLSH_EVENT_POST_PA);
		snd_soc_component_update_bits(comp, gain_reg, 0x40, 0x00);
		/* wait for CnP time after PA disable */
		usleep_range(5000, 5100);
		break;
	}

	return 0;
}

/*
 * taiko_codec_enable_spk_pa(). The vendor "VDD_SPKDRV" supply widget does
 * nothing on this hardware: there is no cdc-vdd-spkdrv regulator (the
 * speaker driver is fed from the battery) and its register writes are for
 * Taiko 1.0 or the 1.0-only spkr_drv_wrnd workaround. It is kept as an
 * empty supply so that the widget graph matches the vendor one.
 */
static int wcd9320_codec_enable_spk_pa(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9320_A_SPKR_DRV_EN, 0x80, 0x80);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_SPKR_DRV_EN, 0x80, 0x00);
		break;
	}

	return 0;
}

/* taiko_codec_dsm_mux_event() */
static int wcd9320_codec_dsm_mux_event(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	unsigned int reg_val, zoh_mux_val = 0x00;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		reg_val = snd_soc_component_read(comp, WCD9320_A_CDC_CONN_CLSH_CTL);

		if ((reg_val & 0x30) == 0x10)
			zoh_mux_val = 0x04;
		else if ((reg_val & 0x30) == 0x20)
			zoh_mux_val = 0x08;

		if (zoh_mux_val != 0x00)
			snd_soc_component_update_bits(comp, WCD9320_A_CDC_CONN_CLSH_CTL,
						      0x0C, zoh_mux_val);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9320_A_CDC_CONN_CLSH_CTL,
					      0x0C, 0x00);
		break;
	}

	return 0;
}

/*
 * Vendor SND_SOC_DAPM_MICBIAS_E(name, SND_SOC_NOPM, 7, 0, ...): an in-path
 * micbias widget (the board routes "AMICn" <- "MIC BIASn ..." <- microphone);
 * shift 7 is the enable bit of MICB_n_CTL used by the event handler.
 */
#define WCD9320_DAPM_MICBIAS(wname) \
(struct snd_soc_dapm_widget) { \
	.id = snd_soc_dapm_micbias, .name = wname, \
	SND_SOC_DAPM_INIT_REG_VAL(SND_SOC_NOPM, 7, 0), \
	.kcontrol_news = NULL, .num_kcontrols = 0, \
	.event = wcd9320_codec_enable_micbias, \
	.event_flags = SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU | \
		       SND_SOC_DAPM_POST_PMD}

#define WCD9320_DAPM_ADC(wname, wreg) \
	SND_SOC_DAPM_ADC_E(wname, NULL, wreg, 7, 0, wcd9320_codec_enable_adc, \
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU | \
			   SND_SOC_DAPM_POST_PMD)

#define WCD9320_DAPM_DEC_MUX(wname, wreg, wshift, wcontrol) \
	SND_SOC_DAPM_MUX_E(wname, wreg, wshift, 0, wcontrol, \
			   wcd9320_codec_enable_dec, \
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU | \
			   SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD)

static const struct snd_soc_dapm_widget wcd9320_dapm_widgets[] = {
	SND_SOC_DAPM_SUPPLY("MCLK", SND_SOC_NOPM, 0, 0, wcd9320_codec_enable_mclk,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* Earpiece */
	SND_SOC_DAPM_OUTPUT("EAR"),
	SND_SOC_DAPM_PGA_E("EAR PA", WCD9320_A_RX_EAR_EN, 4, 0, NULL, 0,
			   wcd9320_codec_enable_ear_pa,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MIXER_E("DAC1", WCD9320_A_RX_EAR_EN, 6, 0, dac1_switch,
			     ARRAY_SIZE(dac1_switch), wcd9320_codec_ear_dac_event,
			     SND_SOC_DAPM_PRE_PMU),

	SND_SOC_DAPM_AIF_IN_E("AIF1 PB", "AIF1 Playback", 0, SND_SOC_NOPM,
			      AIF1_PB, 0, wcd9320_codec_enable_slimrx,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_MUX("SLIM RX1 MUX", SND_SOC_NOPM, 0, 0, &slim_rx_mux[0]),
	SND_SOC_DAPM_MUX("SLIM RX2 MUX", SND_SOC_NOPM, 1, 0, &slim_rx_mux[1]),
	SND_SOC_DAPM_MUX("SLIM RX3 MUX", SND_SOC_NOPM, 2, 0, &slim_rx_mux[2]),
	SND_SOC_DAPM_MUX("SLIM RX4 MUX", SND_SOC_NOPM, 3, 0, &slim_rx_mux[3]),
	SND_SOC_DAPM_MUX("SLIM RX5 MUX", SND_SOC_NOPM, 4, 0, &slim_rx_mux[4]),
	SND_SOC_DAPM_MUX("SLIM RX6 MUX", SND_SOC_NOPM, 5, 0, &slim_rx_mux[5]),
	SND_SOC_DAPM_MUX("SLIM RX7 MUX", SND_SOC_NOPM, 6, 0, &slim_rx_mux[6]),

	SND_SOC_DAPM_MIXER("SLIM RX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX2", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX3", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX4", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX5", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX6", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX7", SND_SOC_NOPM, 0, 0, NULL, 0),

	/* Headphone */
	SND_SOC_DAPM_OUTPUT("HEADPHONE"),
	SND_SOC_DAPM_PGA_E("HPHL", WCD9320_A_RX_HPH_CNP_EN, 5, 0, NULL, 0,
			   wcd9320_hph_pa_event, SND_SOC_DAPM_PRE_PMU |
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MIXER_E("HPHL DAC", WCD9320_A_RX_HPH_L_DAC_CTL, 7, 0,
			     hphl_switch, ARRAY_SIZE(hphl_switch),
			     wcd9320_hphl_dac_event,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			     SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("HPHR", WCD9320_A_RX_HPH_CNP_EN, 4, 0, NULL, 0,
			   wcd9320_hph_pa_event, SND_SOC_DAPM_PRE_PMU |
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("HPHR DAC", NULL, WCD9320_A_RX_HPH_R_DAC_CTL, 7, 0,
			   wcd9320_hphr_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),

	/* Lineouts and speaker */
	SND_SOC_DAPM_OUTPUT("LINEOUT1"),
	SND_SOC_DAPM_OUTPUT("LINEOUT2"),
	SND_SOC_DAPM_OUTPUT("LINEOUT3"),
	SND_SOC_DAPM_OUTPUT("LINEOUT4"),
	SND_SOC_DAPM_OUTPUT("SPK_OUT"),

	SND_SOC_DAPM_PGA_E("LINEOUT1 PA", WCD9320_A_RX_LINE_CNP_EN, 0, 0, NULL, 0,
			   wcd9320_codec_enable_lineout,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT2 PA", WCD9320_A_RX_LINE_CNP_EN, 1, 0, NULL, 0,
			   wcd9320_codec_enable_lineout,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT3 PA", WCD9320_A_RX_LINE_CNP_EN, 2, 0, NULL, 0,
			   wcd9320_codec_enable_lineout,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT4 PA", WCD9320_A_RX_LINE_CNP_EN, 3, 0, NULL, 0,
			   wcd9320_codec_enable_lineout,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			   SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("SPK PA", SND_SOC_NOPM, 0, 0, NULL, 0,
			   wcd9320_codec_enable_spk_pa,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_DAC_E("LINEOUT1 DAC", NULL, WCD9320_A_RX_LINE_1_DAC_CTL, 7, 0,
			   wcd9320_lineout_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT2 DAC", NULL, WCD9320_A_RX_LINE_2_DAC_CTL, 7, 0,
			   wcd9320_lineout_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT3 DAC", NULL, WCD9320_A_RX_LINE_3_DAC_CTL, 7, 0,
			   wcd9320_lineout_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SWITCH("LINEOUT3 DAC GROUND", SND_SOC_NOPM, 0, 0,
			    &lineout3_ground_switch),
	SND_SOC_DAPM_DAC_E("LINEOUT4 DAC", NULL, WCD9320_A_RX_LINE_4_DAC_CTL, 7, 0,
			   wcd9320_lineout_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SWITCH("LINEOUT4 DAC GROUND", SND_SOC_NOPM, 0, 0,
			    &lineout4_ground_switch),

	/* the vendor taiko_spk_dac_event() is empty */
	SND_SOC_DAPM_DAC("SPK DAC", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_SUPPLY("VDD_SPKDRV", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MIXER("RX1 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX7 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MIXER("RX1 MIX2", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 MIX2", SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_MIXER_E("RX3 MIX1", WCD9320_A_CDC_CLK_RX_B1_CTL, 2, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX4 MIX1", WCD9320_A_CDC_CLK_RX_B1_CTL, 3, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX5 MIX1", WCD9320_A_CDC_CLK_RX_B1_CTL, 4, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX6 MIX1", WCD9320_A_CDC_CLK_RX_B1_CTL, 5, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX7 MIX2", WCD9320_A_CDC_CLK_RX_B1_CTL, 6, 0, NULL, 0,
			     wcd9320_codec_enable_interpolator,
			     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MUX_E("RX1 INTERP", WCD9320_A_CDC_CLK_RX_B1_CTL, 0, 0,
			   &rx1_interpolator, wcd9320_codec_enable_interpolator,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX_E("RX2 INTERP", WCD9320_A_CDC_CLK_RX_B1_CTL, 1, 0,
			   &rx2_interpolator, wcd9320_codec_enable_interpolator,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),

	SND_SOC_DAPM_MIXER("RX1 CHAIN", WCD9320_A_CDC_RX1_B6_CTL, 5, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 CHAIN", WCD9320_A_CDC_RX2_B6_CTL, 5, 0, NULL, 0),

	SND_SOC_DAPM_MUX("RX1 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP3", SND_SOC_NOPM, 0, 0, &rx_mix1_inp3_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx2_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx3_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx3_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx4_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx4_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx5_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx5_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx6_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx6_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP1", SND_SOC_NOPM, 0, 0, &rx7_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP2", SND_SOC_NOPM, 0, 0, &rx7_mix1_inp2_mux),
	/* TODO: the MIX2 inputs only select the IIR sidetone, not routed yet */
	SND_SOC_DAPM_MUX("RX1 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx1_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx1_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx2_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx2_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX7 MIX2 INP1", SND_SOC_NOPM, 0, 0, &rx7_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX7 MIX2 INP2", SND_SOC_NOPM, 0, 0, &rx7_mix2_inp2_mux),

	SND_SOC_DAPM_MUX("RDAC5 MUX", SND_SOC_NOPM, 0, 0, &rx_dac5_mux),
	SND_SOC_DAPM_MUX("RDAC7 MUX", SND_SOC_NOPM, 0, 0, &rx_dac7_mux),

	SND_SOC_DAPM_MUX_E("CLASS_H_DSM MUX", SND_SOC_NOPM, 0, 0,
			   &class_h_dsm_mux, wcd9320_codec_dsm_mux_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY("RX_BIAS", SND_SOC_NOPM, 0, 0,
			    wcd9320_codec_enable_rx_bias,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* companders; they only do something with "COMPn Switch" on */
	SND_SOC_DAPM_SUPPLY("COMP0_CLK", SND_SOC_NOPM, COMPANDER_0, 0,
			    wcd9320_config_compander,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY("COMP1_CLK", SND_SOC_NOPM, COMPANDER_1, 0,
			    wcd9320_config_compander,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY("COMP2_CLK", SND_SOC_NOPM, COMPANDER_2, 0,
			    wcd9320_config_compander,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	/*
	 * Lineout, ear and HPH PA mixers.
	 * TODO: the vendor mixers have "AUX_PGA_L/R Switch" controls for the
	 * analog AUX PGA inputs (TX side), not ported.
	 */
	SND_SOC_DAPM_MIXER("EAR_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("HPHL_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("HPHR_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("LINEOUT1_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("LINEOUT2_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("LINEOUT3_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("LINEOUT4_PA_MIXER", SND_SOC_NOPM, 0, 0, NULL, 0),

	/* TX */
	SND_SOC_DAPM_SUPPLY("CDC_CONN", WCD9320_A_CDC_CLK_OTHR_CTL, 2, 0, NULL, 0),

	/* subsequence 1: powered up after and down before "MCLK" */
	SND_SOC_DAPM_SUPPLY_S("LDO_H", 1, SND_SOC_NOPM, 7, 0,
			      wcd9320_codec_enable_ldo_h,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_INPUT("AMIC1"),
	SND_SOC_DAPM_INPUT("AMIC2"),
	SND_SOC_DAPM_INPUT("AMIC3"),
	SND_SOC_DAPM_INPUT("AMIC4"),
	SND_SOC_DAPM_INPUT("AMIC5"),
	SND_SOC_DAPM_INPUT("AMIC6"),

	WCD9320_DAPM_MICBIAS("MIC BIAS1 External"),
	WCD9320_DAPM_MICBIAS("MIC BIAS1 Internal1"),
	WCD9320_DAPM_MICBIAS("MIC BIAS1 Internal2"),
	WCD9320_DAPM_MICBIAS("MIC BIAS2 External"),
	WCD9320_DAPM_MICBIAS("MIC BIAS2 Internal1"),
	WCD9320_DAPM_MICBIAS("MIC BIAS2 Internal2"),
	WCD9320_DAPM_MICBIAS("MIC BIAS2 Internal3"),
	WCD9320_DAPM_MICBIAS("MIC BIAS3 External"),
	WCD9320_DAPM_MICBIAS("MIC BIAS3 Internal1"),
	WCD9320_DAPM_MICBIAS("MIC BIAS3 Internal2"),
	WCD9320_DAPM_MICBIAS("MIC BIAS4 External"),

	/* vendor taiko_2_dapm_widgets[] */
	WCD9320_DAPM_ADC("ADC1", WCD9320_A_CDC_TX_1_GAIN),
	WCD9320_DAPM_ADC("ADC2", WCD9320_A_CDC_TX_2_GAIN),
	WCD9320_DAPM_ADC("ADC3", WCD9320_A_CDC_TX_3_GAIN),
	WCD9320_DAPM_ADC("ADC4", WCD9320_A_CDC_TX_4_GAIN),
	WCD9320_DAPM_ADC("ADC5", WCD9320_A_CDC_TX_5_GAIN),
	WCD9320_DAPM_ADC("ADC6", WCD9320_A_CDC_TX_6_GAIN),

	WCD9320_DAPM_DEC_MUX("DEC1 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 0,
			     &dec1_mux),
	WCD9320_DAPM_DEC_MUX("DEC2 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 1,
			     &dec2_mux),
	WCD9320_DAPM_DEC_MUX("DEC3 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 2,
			     &dec3_mux),
	WCD9320_DAPM_DEC_MUX("DEC4 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 3,
			     &dec4_mux),
	WCD9320_DAPM_DEC_MUX("DEC5 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 4,
			     &dec5_mux),
	WCD9320_DAPM_DEC_MUX("DEC6 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 5,
			     &dec6_mux),
	WCD9320_DAPM_DEC_MUX("DEC7 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 6,
			     &dec7_mux),
	WCD9320_DAPM_DEC_MUX("DEC8 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B1_CTL, 7,
			     &dec8_mux),
	WCD9320_DAPM_DEC_MUX("DEC9 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B2_CTL, 0,
			     &dec9_mux),
	WCD9320_DAPM_DEC_MUX("DEC10 MUX", WCD9320_A_CDC_CLK_TX_CLK_EN_B2_CTL, 1,
			     &dec10_mux),

	SND_SOC_DAPM_MUX("SLIM TX1 MUX", SND_SOC_NOPM, 0, 0, &sb_tx1_mux),
	SND_SOC_DAPM_MUX("SLIM TX2 MUX", SND_SOC_NOPM, 1, 0, &sb_tx2_mux),
	SND_SOC_DAPM_MUX("SLIM TX3 MUX", SND_SOC_NOPM, 2, 0, &sb_tx3_mux),
	SND_SOC_DAPM_MUX("SLIM TX4 MUX", SND_SOC_NOPM, 3, 0, &sb_tx4_mux),
	SND_SOC_DAPM_MUX("SLIM TX5 MUX", SND_SOC_NOPM, 4, 0, &sb_tx5_mux),
	SND_SOC_DAPM_MUX("SLIM TX6 MUX", SND_SOC_NOPM, 5, 0, &sb_tx6_mux),
	SND_SOC_DAPM_MUX("SLIM TX7 MUX", SND_SOC_NOPM, 6, 0, &sb_tx7_mux),
	SND_SOC_DAPM_MUX("SLIM TX8 MUX", SND_SOC_NOPM, 7, 0, &sb_tx8_mux),
	SND_SOC_DAPM_MUX("SLIM TX9 MUX", SND_SOC_NOPM, 8, 0, &sb_tx9_mux),
	SND_SOC_DAPM_MUX("SLIM TX10 MUX", SND_SOC_NOPM, 9, 0, &sb_tx10_mux),

	SND_SOC_DAPM_MIXER("AIF1_CAP Mixer", SND_SOC_NOPM, AIF1_CAP, 0,
			   aif1_cap_mixer, ARRAY_SIZE(aif1_cap_mixer)),

	SND_SOC_DAPM_AIF_OUT_E("AIF1 CAP", "AIF1 Capture", 0, SND_SOC_NOPM,
			       AIF1_CAP, 0, wcd9320_codec_enable_slimtx,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_POST_PMD),
};

#define WCD9320_RX_MIX1_INP_ROUTES(name) \
	{name, "RX1", "SLIM RX1"}, \
	{name, "RX2", "SLIM RX2"}, \
	{name, "RX3", "SLIM RX3"}, \
	{name, "RX4", "SLIM RX4"}, \
	{name, "RX5", "SLIM RX5"}, \
	{name, "RX6", "SLIM RX6"}, \
	{name, "RX7", "SLIM RX7"}

#define WCD9320_SLIM_TX_DEC_ROUTES(name) \
	{name, "DEC1", "DEC1 MUX"}, \
	{name, "DEC2", "DEC2 MUX"}, \
	{name, "DEC3", "DEC3 MUX"}, \
	{name, "DEC4", "DEC4 MUX"}, \
	{name, "DEC5", "DEC5 MUX"}, \
	{name, "DEC6", "DEC6 MUX"}, \
	{name, "DEC7", "DEC7 MUX"}, \
	{name, "DEC8", "DEC8 MUX"}, \
	{name, "DEC9", "DEC9 MUX"}, \
	{name, "DEC10", "DEC10 MUX"}

/* RX part of the vendor audio_map[], followed by the TX part */
static const struct snd_soc_dapm_route wcd9320_audio_map[] = {
	/*
	 * In the vendor kernel "MCLK" is a machine driver widget routed to
	 * the codec bias widgets from the device tree.
	 */
	{"RX_BIAS", NULL, "MCLK"},

	/* Earpiece (RX MIX1) */
	{"EAR", NULL, "EAR PA"},
	{"EAR PA", NULL, "EAR_PA_MIXER"},
	{"EAR_PA_MIXER", NULL, "DAC1"},
	{"DAC1", NULL, "RX_BIAS"},

	/* Headset (RX MIX1 and RX MIX2) */
	{"HEADPHONE", NULL, "HPHL"},
	{"HEADPHONE", NULL, "HPHR"},

	{"HPHL", NULL, "HPHL_PA_MIXER"},
	{"HPHL_PA_MIXER", NULL, "HPHL DAC"},
	{"HPHL DAC", NULL, "RX_BIAS"},

	{"HPHR", NULL, "HPHR_PA_MIXER"},
	{"HPHR_PA_MIXER", NULL, "HPHR DAC"},
	{"HPHR DAC", NULL, "RX_BIAS"},

	{"DAC1", "Switch", "CLASS_H_DSM MUX"},
	{"HPHL DAC", "Switch", "CLASS_H_DSM MUX"},
	{"HPHR DAC", NULL, "RX2 CHAIN"},

	{"LINEOUT1", NULL, "LINEOUT1 PA"},
	{"LINEOUT2", NULL, "LINEOUT2 PA"},
	{"LINEOUT3", NULL, "LINEOUT3 PA"},
	{"LINEOUT4", NULL, "LINEOUT4 PA"},
	{"SPK_OUT", NULL, "SPK PA"},

	{"LINEOUT1 PA", NULL, "LINEOUT1_PA_MIXER"},
	{"LINEOUT1_PA_MIXER", NULL, "LINEOUT1 DAC"},

	{"LINEOUT2 PA", NULL, "LINEOUT2_PA_MIXER"},
	{"LINEOUT2_PA_MIXER", NULL, "LINEOUT2 DAC"},

	{"LINEOUT3 PA", NULL, "LINEOUT3_PA_MIXER"},
	{"LINEOUT3_PA_MIXER", NULL, "LINEOUT3 DAC"},

	{"LINEOUT4 PA", NULL, "LINEOUT4_PA_MIXER"},
	{"LINEOUT4_PA_MIXER", NULL, "LINEOUT4 DAC"},

	{"LINEOUT1 DAC", NULL, "RX3 MIX1"},

	{"RDAC5 MUX", "DEM3_INV", "RX3 MIX1"},
	{"RDAC5 MUX", "DEM4", "RX4 MIX1"},

	{"LINEOUT3 DAC", NULL, "RDAC5 MUX"},

	{"LINEOUT2 DAC", NULL, "RX5 MIX1"},

	{"RDAC7 MUX", "DEM5_INV", "RX5 MIX1"},
	{"RDAC7 MUX", "DEM6", "RX6 MIX1"},

	{"LINEOUT4 DAC", NULL, "RDAC7 MUX"},

	{"SPK PA", NULL, "SPK DAC"},
	{"SPK DAC", NULL, "RX7 MIX2"},
	{"SPK DAC", NULL, "VDD_SPKDRV"},

	{"CLASS_H_DSM MUX", "DSM_HPHL_RX1", "RX1 CHAIN"},

	/*
	 * As in the vendor map these are static routes: the "RXn INTERP"
	 * enum is the interpolator clock enable bit itself, which DAPM
	 * also drives as the widget power bit.
	 */
	{"RX1 INTERP", NULL, "RX1 MIX2"},
	{"RX1 CHAIN", NULL, "RX1 INTERP"},
	{"RX2 INTERP", NULL, "RX2 MIX2"},
	{"RX2 CHAIN", NULL, "RX2 INTERP"},

	{"LINEOUT1 DAC", NULL, "RX_BIAS"},
	{"LINEOUT2 DAC", NULL, "RX_BIAS"},
	{"LINEOUT3 DAC", NULL, "RX_BIAS"},
	{"LINEOUT4 DAC", NULL, "RX_BIAS"},
	{"SPK DAC", NULL, "RX_BIAS"},

	{"RX7 MIX1", NULL, "COMP0_CLK"},
	{"RX1 MIX1", NULL, "COMP1_CLK"},
	{"RX2 MIX1", NULL, "COMP1_CLK"},
	{"RX3 MIX1", NULL, "COMP2_CLK"},
	{"RX5 MIX1", NULL, "COMP2_CLK"},

	{"RX1 MIX1", NULL, "RX1 MIX1 INP1"},
	{"RX1 MIX1", NULL, "RX1 MIX1 INP2"},
	{"RX1 MIX1", NULL, "RX1 MIX1 INP3"},
	{"RX2 MIX1", NULL, "RX2 MIX1 INP1"},
	{"RX2 MIX1", NULL, "RX2 MIX1 INP2"},
	{"RX3 MIX1", NULL, "RX3 MIX1 INP1"},
	{"RX3 MIX1", NULL, "RX3 MIX1 INP2"},
	{"RX4 MIX1", NULL, "RX4 MIX1 INP1"},
	{"RX4 MIX1", NULL, "RX4 MIX1 INP2"},
	{"RX5 MIX1", NULL, "RX5 MIX1 INP1"},
	{"RX5 MIX1", NULL, "RX5 MIX1 INP2"},
	{"RX6 MIX1", NULL, "RX6 MIX1 INP1"},
	{"RX6 MIX1", NULL, "RX6 MIX1 INP2"},
	{"RX7 MIX1", NULL, "RX7 MIX1 INP1"},
	{"RX7 MIX1", NULL, "RX7 MIX1 INP2"},
	{"RX1 MIX2", NULL, "RX1 MIX1"},
	{"RX1 MIX2", NULL, "RX1 MIX2 INP1"},
	{"RX1 MIX2", NULL, "RX1 MIX2 INP2"},
	{"RX2 MIX2", NULL, "RX2 MIX1"},
	{"RX2 MIX2", NULL, "RX2 MIX2 INP1"},
	{"RX2 MIX2", NULL, "RX2 MIX2 INP2"},
	{"RX7 MIX2", NULL, "RX7 MIX1"},
	{"RX7 MIX2", NULL, "RX7 MIX2 INP1"},
	{"RX7 MIX2", NULL, "RX7 MIX2 INP2"},

	/* SLIMbus RX ports */
	{"SLIM RX1 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX2 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX3 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX4 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX5 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX6 MUX", "AIF1_PB", "AIF1 PB"},
	{"SLIM RX7 MUX", "AIF1_PB", "AIF1 PB"},

	{"SLIM RX1", NULL, "SLIM RX1 MUX"},
	{"SLIM RX2", NULL, "SLIM RX2 MUX"},
	{"SLIM RX3", NULL, "SLIM RX3 MUX"},
	{"SLIM RX4", NULL, "SLIM RX4 MUX"},
	{"SLIM RX5", NULL, "SLIM RX5 MUX"},
	{"SLIM RX6", NULL, "SLIM RX6 MUX"},
	{"SLIM RX7", NULL, "SLIM RX7 MUX"},

	WCD9320_RX_MIX1_INP_ROUTES("RX1 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX1 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX1 MIX1 INP3"),
	WCD9320_RX_MIX1_INP_ROUTES("RX2 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX2 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX3 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX3 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX4 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX4 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX5 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX5 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX6 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX6 MIX1 INP2"),
	WCD9320_RX_MIX1_INP_ROUTES("RX7 MIX1 INP1"),
	WCD9320_RX_MIX1_INP_ROUTES("RX7 MIX1 INP2"),

	/*
	 * TX part of the vendor audio_map[].
	 *
	 * "LDO_H" <- "MCLK" is in the vendor device tree (qcom,audio-routing).
	 * "CDC_CONN" <- "MCLK" is not a vendor route: it makes sure the codec
	 * clock runs for a capture path whose AMIC has no micbias (and thus
	 * no LDO_H) routed by the board. It adds no register write.
	 */
	{"LDO_H", NULL, "MCLK"},
	{"CDC_CONN", NULL, "MCLK"},

	{"MIC BIAS1 Internal1", NULL, "LDO_H"},
	{"MIC BIAS1 Internal2", NULL, "LDO_H"},
	{"MIC BIAS1 External", NULL, "LDO_H"},
	{"MIC BIAS2 Internal1", NULL, "LDO_H"},
	{"MIC BIAS2 Internal2", NULL, "LDO_H"},
	{"MIC BIAS2 Internal3", NULL, "LDO_H"},
	{"MIC BIAS2 External", NULL, "LDO_H"},
	{"MIC BIAS3 Internal1", NULL, "LDO_H"},
	{"MIC BIAS3 Internal2", NULL, "LDO_H"},
	{"MIC BIAS3 External", NULL, "LDO_H"},
	{"MIC BIAS4 External", NULL, "LDO_H"},

	/* ADC connections */
	{"ADC1", NULL, "AMIC1"},
	{"ADC2", NULL, "AMIC2"},
	{"ADC3", NULL, "AMIC3"},
	{"ADC4", NULL, "AMIC4"},
	{"ADC5", NULL, "AMIC5"},
	{"ADC6", NULL, "AMIC6"},

	/* decimator mux (TODO: DMICn, ANCn_FB inputs) */
	{"DEC1 MUX", "ADC6", "ADC6"},
	{"DEC1 MUX", NULL, "CDC_CONN"},
	{"DEC2 MUX", "ADC5", "ADC5"},
	{"DEC2 MUX", NULL, "CDC_CONN"},
	{"DEC3 MUX", "ADC4", "ADC4"},
	{"DEC3 MUX", NULL, "CDC_CONN"},
	{"DEC4 MUX", "ADC3", "ADC3"},
	{"DEC4 MUX", NULL, "CDC_CONN"},
	{"DEC5 MUX", "ADC2", "ADC2"},
	{"DEC5 MUX", NULL, "CDC_CONN"},
	{"DEC6 MUX", "ADC1", "ADC1"},
	{"DEC6 MUX", NULL, "CDC_CONN"},
	{"DEC7 MUX", "ADC1", "ADC1"},
	{"DEC7 MUX", "ADC6", "ADC6"},
	{"DEC7 MUX", NULL, "CDC_CONN"},
	{"DEC8 MUX", "ADC2", "ADC2"},
	{"DEC8 MUX", "ADC5", "ADC5"},
	{"DEC8 MUX", NULL, "CDC_CONN"},
	{"DEC9 MUX", "ADC2", "ADC2"},
	{"DEC9 MUX", "ADC3", "ADC3"},
	{"DEC9 MUX", NULL, "CDC_CONN"},
	{"DEC10 MUX", "ADC1", "ADC1"},
	{"DEC10 MUX", "ADC4", "ADC4"},
	{"DEC10 MUX", NULL, "CDC_CONN"},

	/* SLIMbus TX ports (TODO: the RMIXn loopback inputs of TX3/TX5/TX7) */
	{"SLIM TX1 MUX", "DEC1", "DEC1 MUX"},
	{"SLIM TX2 MUX", "DEC2", "DEC2 MUX"},
	{"SLIM TX3 MUX", "DEC3", "DEC3 MUX"},
	{"SLIM TX4 MUX", "DEC4", "DEC4 MUX"},
	{"SLIM TX5 MUX", "DEC5", "DEC5 MUX"},
	{"SLIM TX6 MUX", "DEC6", "DEC6 MUX"},
	WCD9320_SLIM_TX_DEC_ROUTES("SLIM TX7 MUX"),
	WCD9320_SLIM_TX_DEC_ROUTES("SLIM TX8 MUX"),
	WCD9320_SLIM_TX_DEC_ROUTES("SLIM TX9 MUX"),
	WCD9320_SLIM_TX_DEC_ROUTES("SLIM TX10 MUX"),

	{"AIF1_CAP Mixer", "SLIM TX1", "SLIM TX1 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX2", "SLIM TX2 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX3", "SLIM TX3 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX4", "SLIM TX4 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX5", "SLIM TX5 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX6", "SLIM TX6 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX7", "SLIM TX7 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX8", "SLIM TX8 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX9", "SLIM TX9 MUX"},
	{"AIF1_CAP Mixer", "SLIM TX10", "SLIM TX10 MUX"},

	{"AIF1 CAP", NULL, "AIF1_CAP Mixer"},
};

/* DAI operations */

/* taiko_set_interpolator_rate() */
static int wcd9320_set_interpolator_rate(struct snd_soc_dai *dai, u8 rate_val)
{
	struct snd_soc_component *comp = dai->component;
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;
	unsigned int reg, fs_reg, val1, val2, inp;
	int j;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list) {
		inp = ch->port - WCD9320_RX_START + RX_MIX1_INP_SEL_RX1;
		if (inp < RX_MIX1_INP_SEL_RX1 || inp > RX_MIX1_INP_SEL_RX7) {
			dev_err(wcd->dev, "invalid SLIM RX port %u for DAI %d\n",
				ch->port, dai->id);
			return -EINVAL;
		}

		reg = WCD9320_A_CDC_CONN_RX1_B1_CTL;
		for (j = 0; j < WCD9320_NUM_INTERPOLATORS; j++) {
			val1 = snd_soc_component_read(comp, reg);
			val2 = snd_soc_component_read(comp, reg + 1);

			if ((val1 & 0x0F) == inp || ((val1 >> 4) & 0x0F) == inp ||
			    (val2 & 0x0F) == inp) {
				fs_reg = WCD9320_A_CDC_RX1_B5_CTL + 8 * j;
				snd_soc_component_update_bits(comp, fs_reg,
							      0xE0, rate_val);
				/*
				 * the vendor COMPANDER_FS_* value passed along
				 * with the rate is the rate field itself
				 */
				wcd->comp_fs[wcd9320_comp_rx_path[j]] = rate_val >> 5;
			}

			/* RX1 and RX2 have three CONN registers, the rest two */
			reg += (j < 2) ? 3 : 2;
		}
	}

	return 0;
}

/*
 * taiko_set_rxsb_port_format(). The vendor code derives the port from the
 * SLIMbus channel number (channel - 128); with the vendor channel map
 * (RXn = channel 143 + n = port 15 + n) that is the port number itself.
 */
static int wcd9320_set_rxsb_port_format(struct snd_soc_dai *dai, u8 bit_sel)
{
	struct snd_soc_component *comp = dai->component;
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;
	unsigned int reg, shift, port;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list) {
		if (ch->port < WCD9320_RX_START ||
		    ch->port >= WCD9320_RX_START + WCD9320_NUM_RX_MUX)
			return -EINVAL;

		port = ch->port - WCD9320_RX_START;
		if (port <= 3) {
			reg = WCD9320_A_CDC_CONN_RX_SB_B1_CTL;
			shift = port << 1;
		} else {
			reg = WCD9320_A_CDC_CONN_RX_SB_B2_CTL;
			shift = (port - 4) << 1;
		}

		snd_soc_component_update_bits(comp, reg, 0x3 << shift,
					      bit_sel << shift);
	}

	return 0;
}

/* vendor SLIM_CLOSE_TIMEOUT: bound of the wait for the ports to close */
#define WCD9320_PORT_CLOSE_TIMEOUT_MS	1000

/*
 * A port closes when the ADSP has taken its channel out of the frame, a few
 * ms after the AFE port stopped. DISCONNECT_PORT sent before that, while the
 * port is still closing, now and then latches "underflow" together with the
 * port closed interrupt. The vendor driver waits for the interrupt too.
 */
static void wcd9320_slim_stream_stop(struct wcd9320_dai_data *dai_data)
{
	if (!dai_data->stream_on)
		return;

	if (dai_data->sconfig.direction == SNDRV_PCM_STREAM_PLAYBACK) {
		reinit_completion(&dai_data->ports_closed);
		WRITE_ONCE(dai_data->closing_ports,
			   dai_data->sconfig.port_mask >> WCD9320_RX_START);
	}
	slim_stream_disable(dai_data->sruntime);
	dai_data->stream_on = false;
}

static void wcd9320_slim_stream_disconnect(struct wcd9320_dai_data *dai_data)
{
	if (!dai_data->ports_connected || dai_data->stream_on)
		return;

	if (READ_ONCE(dai_data->closing_ports) &&
	    !wait_for_completion_timeout(&dai_data->ports_closed,
			msecs_to_jiffies(WCD9320_PORT_CLOSE_TIMEOUT_MS)))
		dev_err(dai_data->dev,
			"SLIM RX ports %#lx did not close\n",
			READ_ONCE(dai_data->closing_ports));

	slim_stream_unprepare(dai_data->sruntime);
	dai_data->ports_connected = false;
}

static void wcd9320_slim_stream_free(struct wcd9320_dai_data *dai_data)
{
	wcd9320_slim_stream_stop(dai_data);
	wcd9320_slim_stream_disconnect(dai_data);

	if (dai_data->sruntime) {
		slim_stream_free(dai_data->sruntime);
		dai_data->sruntime = NULL;
	}

	kfree(dai_data->sconfig.chs);
	dai_data->sconfig.chs = NULL;
	dai_data->sconfig.ch_count = 0;
}

/*
 * taiko_set_decimator_rate(): set the sample rate of every decimator that
 * feeds a SLIMbus TX port of this DAI.
 */
static int wcd9320_set_decimator_rate(struct snd_soc_dai *dai, u8 rate_val)
{
	struct snd_soc_component *comp = dai->component;
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	struct wcd9320_slim_ch *ch;
	unsigned int tx_port, val, decimator;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list) {
		tx_port = ch->port + 1;
		if (tx_port < 1 || tx_port > WCD9320_NUM_DECIMATORS) {
			dev_err(wcd->dev, "invalid SLIM TX%u port for DAI %d\n",
				tx_port, dai->id);
			return -EINVAL;
		}

		val = snd_soc_component_read(comp, WCD9320_A_CDC_CONN_TX_SB_B1_CTL +
						   (tx_port - 1));
		decimator = 0;

		if (tx_port <= 6) {
			val &= 0x0F;
			if (val == 0x8)
				decimator = tx_port;
		} else {
			val &= 0x1F;
			if (val >= 0x8 && val <= 0x11)
				decimator = (val - 0x8) + 1;
		}

		if (decimator) {
			/* the SLIM TX port has a decimator as input */
			snd_soc_component_update_bits(comp,
				WCD9320_TX_REG(WCD9320_A_CDC_TX1_CLK_FS_CTL, decimator),
				0x07, rate_val);
		} else if (val > 0x7) {
			/* 0 is no signal, 1..7 an RX mixer (RMIXn) */
			dev_err(wcd->dev, "wrong signal %u to SLIM TX%u\n",
				val, tx_port);
			return -EINVAL;
		}
	}

	return 0;
}

/*
 * Interface device part of the vendor wcd9xxx_cfg_slim_sch_rx() and
 * wcd9xxx_cfg_slim_sch_tx(): tell each port which ports share its channel
 * group, set the water mark and enable the port. Defining and activating
 * the data channels is left to the SLIMbus stream API (see
 * wcd9320_dai_prepare()).
 */
static int wcd9320_slim_set_hw_params(struct wcd9320 *wcd,
				      struct wcd9320_dai_data *dai_data,
				      int direction)
{
	struct slim_stream_config *cfg = &dai_data->sconfig;
	struct wcd9320_slim_ch *ch;
	unsigned int payload = 0;
	int ret, i;

	wcd9320_slim_stream_free(dai_data);

	cfg->direction = direction;
	cfg->port_mask = 0;

	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		cfg->ch_count++;
		payload |= BIT(ch->shift);
		cfg->port_mask |= BIT(ch->port);
	}

	if (!cfg->ch_count) {
		dev_err(wcd->dev, "no SLIM %s port is routed to the DAI\n",
			direction == SNDRV_PCM_STREAM_PLAYBACK ? "RX" : "TX");
		return -EINVAL;
	}

	cfg->chs = kcalloc(cfg->ch_count, sizeof(*cfg->chs), GFP_KERNEL);
	if (!cfg->chs) {
		cfg->ch_count = 0;
		return -ENOMEM;
	}

	i = 0;
	list_for_each_entry(ch, &dai_data->slim_ch_list, list) {
		cfg->chs[i++] = ch->ch_num;

		if (direction == SNDRV_PCM_STREAM_PLAYBACK) {
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SLIM_PGD_RX_PORT_MULTI_CHNL_0(ch->port),
					   payload);
			if (ret < 0)
				goto err;

			/* configure the slave port for water mark and enable */
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SLIM_PGD_RX_PORT_CFG(ch->port),
					   WCD9320_SLIM_WATER_MARK_VAL);
			if (ret < 0)
				goto err;
		} else {
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SLIM_PGD_TX_PORT_MULTI_CHNL_0(ch->port),
					   payload & 0x00FF);
			if (ret < 0)
				goto err;

			/* ports 8 to 15 */
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SLIM_PGD_TX_PORT_MULTI_CHNL_1(ch->port),
					   (payload & 0xFF00) >> 8);
			if (ret < 0)
				goto err;

			/* configure the slave port for water mark and enable */
			ret = regmap_write(wcd->if_regmap,
					   WCD9320_SLIM_PGD_TX_PORT_CFG(ch->port),
					   WCD9320_SLIM_WATER_MARK_VAL);
			if (ret < 0)
				goto err;
		}
	}

	dai_data->sruntime = slim_stream_allocate(wcd->slim, "WCD9320-SLIM");
	if (IS_ERR_OR_NULL(dai_data->sruntime)) {
		ret = dai_data->sruntime ? PTR_ERR(dai_data->sruntime) : -ENOMEM;
		dai_data->sruntime = NULL;
		goto err;
	}

	return 0;

err:
	dev_err(wcd->dev, "failed to set up the SLIMbus %s ports: %d\n",
		direction == SNDRV_PCM_STREAM_PLAYBACK ? "RX" : "TX", ret);
	wcd9320_slim_stream_free(dai_data);

	return ret;
}

/*
 * taiko_hw_params(), capture on SLIMbus. The vendor code only sets the
 * decimator rate here: the TX port sample size (CDC_CONN_TX_SB_Bn_CTL) is
 * programmed to 16 bit once by taiko_codec_reg_init_val[] and never
 * changed, so only 16 bit capture is accepted.
 */
static int wcd9320_hw_params_capture(struct snd_pcm_hw_params *params,
				     struct snd_soc_dai *dai, u8 tx_fs_rate)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];
	int ret;

	if (dai->id != AIF1_CAP)
		return -EINVAL;

	if (params_width(params) != 16) {
		dev_err(wcd->dev, "invalid capture sample width %d\n",
			params_width(params));
		return -EINVAL;
	}

	ret = wcd9320_set_decimator_rate(dai, tx_fs_rate);
	if (ret)
		return ret;

	dai_data->sconfig.rate = params_rate(params);
	dai_data->sconfig.bps = params_width(params);

	return wcd9320_slim_set_hw_params(wcd, dai_data,
					  SNDRV_PCM_STREAM_CAPTURE);
}

/* taiko_hw_params() on SLIMbus */
static int wcd9320_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];
	u8 tx_fs_rate, rx_fs_rate, bit_sel;
	int ret;

	switch (params_rate(params)) {
	case 8000:
		tx_fs_rate = 0x00;
		rx_fs_rate = 0x00;
		break;
	case 16000:
		tx_fs_rate = 0x01;
		rx_fs_rate = 0x20;
		break;
	case 32000:
		tx_fs_rate = 0x02;
		rx_fs_rate = 0x40;
		break;
	case 48000:
		tx_fs_rate = 0x03;
		rx_fs_rate = 0x60;
		break;
	case 96000:
		tx_fs_rate = 0x04;
		rx_fs_rate = 0x80;
		break;
	case 192000:
		tx_fs_rate = 0x05;
		rx_fs_rate = 0xA0;
		break;
	default:
		dev_err(wcd->dev, "invalid sampling rate %d\n", params_rate(params));
		return -EINVAL;
	}

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return wcd9320_hw_params_capture(params, dai, tx_fs_rate);

	if (dai->id != AIF1_PB)
		return -EINVAL;

	switch (params_width(params)) {
	case 16:
		bit_sel = 0x2;
		break;
	case 24:
		bit_sel = 0x0;
		break;
	default:
		dev_err(wcd->dev, "invalid sample width %d\n", params_width(params));
		return -EINVAL;
	}

	ret = wcd9320_set_interpolator_rate(dai, rx_fs_rate);
	if (ret)
		return ret;

	ret = wcd9320_set_rxsb_port_format(dai, bit_sel);
	if (ret)
		return ret;

	dai_data->sconfig.rate = params_rate(params);
	dai_data->sconfig.bps = params_width(params);

	return wcd9320_slim_set_hw_params(wcd, dai_data,
					  SNDRV_PCM_STREAM_PLAYBACK);
}

/*
 * The vendor driver defines, connects and activates the SLIMbus channels
 * when the AIF widget powers up (wcd9xxx_cfg_slim_sch_rx()), which is at
 * PCM prepare time; do the same with the stream API.
 */
static int wcd9320_dai_prepare(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];
	int ret;

	if (!dai_data->sruntime)
		return -EINVAL;

	if (dai_data->stream_on)
		return 0;

	if (!dai_data->ports_connected) {
		ret = slim_stream_prepare(dai_data->sruntime,
					  &dai_data->sconfig);
		if (ret) {
			dev_err(wcd->dev, "SLIMbus stream prepare failed: %d\n",
				ret);
			return ret;
		}
		dai_data->ports_connected = true;
	}

	ret = slim_stream_enable(dai_data->sruntime);
	if (ret) {
		dev_err(wcd->dev, "SLIMbus stream enable failed: %d\n", ret);
		wcd9320_slim_stream_disconnect(dai_data);
		return ret;
	}

	dai_data->stream_on = true;

	return 0;
}

static int wcd9320_dai_hw_free(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);

	/*
	 * The AFE port is still running here, so the RX ports cannot close
	 * yet: playback only removes its channels and disconnects from the
	 * AIF widget, which DAPM powers down after the AFE port stopped.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		wcd9320_slim_stream_stop(&wcd->dai[dai->id]);
	else
		wcd9320_slim_stream_free(&wcd->dai[dai->id]);

	return 0;
}

/*
 * taiko_set_channel_map() / wcd9xxx_init_slimslave(): slot i is the SLIMbus
 * channel number of RX port 16 + i, TX slot i that of TX port i. The machine
 * driver calls this once per back end with the same complete map, so both
 * directions are stored whichever DAI it is called on.
 */
static int wcd9320_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num,
				   const unsigned int *tx_slot,
				   unsigned int rx_num,
				   const unsigned int *rx_slot)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	unsigned int i;

	if (!rx_slot) {
		dev_err(wcd->dev, "no rx_slot\n");
		return -EINVAL;
	}

	/* the generic qcom machine driver hands over 16 slots; the codec has 13 RX ports */
	if (rx_num > WCD9320_RX_MAX)
		rx_num = WCD9320_RX_MAX;

	wcd->num_rx_port = rx_num;
	for (i = 0; i < rx_num; i++)
		wcd->rx_chs[i].ch_num = rx_slot[i];

	if (tx_slot) {
		if (tx_num > WCD9320_TX_MAX)
			tx_num = WCD9320_TX_MAX;

		wcd->num_tx_port = tx_num;
		for (i = 0; i < tx_num; i++)
			wcd->tx_chs[i].ch_num = tx_slot[i];
	}

	return 0;
}

static int wcd9320_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_slim_ch *ch;
	unsigned int i = 0;

	/* taiko_get_channel_map(): TX channels for the capture DAI */
	if (dai->id == AIF1_CAP) {
		if (!tx_slot || !tx_num) {
			dev_err(wcd->dev, "invalid tx_slot %p or tx_num %p\n",
				tx_slot, tx_num);
			return -EINVAL;
		}

		list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
			tx_slot[i++] = ch->ch_num;

		*tx_num = i;
		if (rx_num)
			*rx_num = 0;

		return 0;
	}

	if (!rx_slot || !rx_num) {
		dev_err(wcd->dev, "invalid rx_slot %p or rx_num %p\n", rx_slot, rx_num);
		return -EINVAL;
	}

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
		rx_slot[i++] = ch->ch_num;

	*rx_num = i;
	if (tx_num)
		*tx_num = 0;

	return 0;
}

/*
 * Start the SLIMbus stream at trigger time: DAPM has then already switched
 * on MCLK, the clock block and the RX path (they are powered from the PCM
 * prepare), which is the vendor order (AIF widget POST_PMU event comes after
 * the supply widgets). Starting it from .prepare fed the port while the
 * codec clock was still off. The capture DAI does the same: its vendor
 * AIF widget event (wcd9xxx_cfg_slim_sch_tx()) also runs after the whole
 * microphone path is powered.
 */
static int wcd9320_dai_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9320_dai_data *dai_data = &wcd->dai[dai->id];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		return wcd9320_dai_prepare(substream, dai);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		wcd9320_slim_stream_stop(dai_data);
		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
			wcd9320_slim_stream_disconnect(dai_data);
		break;
	default:
		break;
	}

	return 0;
}

static const struct snd_soc_dai_ops wcd9320_dai_ops = {
	.hw_params = wcd9320_hw_params,
	.trigger = wcd9320_dai_trigger,
	.hw_free = wcd9320_dai_hw_free,
	.set_channel_map = wcd9320_set_channel_map,
	.get_channel_map = wcd9320_get_channel_map,
};

static struct snd_soc_dai_driver wcd9320_slim_dais[] = {
	[AIF1_PB] = {
		.name = "wcd9320_rx1",
		.id = AIF1_PB,
		.playback = {
			.stream_name = "AIF1 Playback",
			.rates = WCD9320_RATES,
			.formats = WCD9320_FORMATS,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
	/* vendor "taiko_tx1" (which allows up to 4 channels and 192 kHz) */
	[AIF1_CAP] = {
		.name = "wcd9320_tx1",
		.id = AIF1_CAP,
		.capture = {
			.stream_name = "AIF1 Capture",
			.rates = WCD9320_TX_RATES,
			.formats = WCD9320_TX_FORMATS,
			.rate_min = 8000,
			.rate_max = 48000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &wcd9320_dai_ops,
	},
};

/* Codec initialisation */

#define WCD9320_REG_VAL(reg, val)	{reg, 0xff, val}

/* taiko_reg_defaults[] */
static const struct wcd9320_reg_mask_val wcd9320_reg_defaults[] = {
	/* set MCLK to 9.6 MHz */
	WCD9320_REG_VAL(WCD9320_A_CHIP_CTL, 0x02),
	WCD9320_REG_VAL(WCD9320_A_CDC_CLK_POWER_CTL, 0x03),

	/* EAR PA defaults */
	WCD9320_REG_VAL(WCD9320_A_RX_EAR_CMBUFF, 0x05),

	/* RX defaults */
	WCD9320_REG_VAL(WCD9320_A_CDC_RX1_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX2_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX3_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX4_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX5_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX6_B5_CTL, 0x78),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX7_B5_CTL, 0x78),

	/* RX1 and RX2 defaults */
	WCD9320_REG_VAL(WCD9320_A_CDC_RX1_B6_CTL, 0xA0),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX2_B6_CTL, 0xA0),

	/* RX3 to RX7 defaults */
	WCD9320_REG_VAL(WCD9320_A_CDC_RX3_B6_CTL, 0x80),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX4_B6_CTL, 0x80),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX5_B6_CTL, 0x80),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX6_B6_CTL, 0x80),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX7_B6_CTL, 0x80),

	/* MAD registers */
	WCD9320_REG_VAL(WCD9320_A_MAD_ANA_CTRL, 0xF1),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_MAIN_CTL_1, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_MAIN_CTL_2, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_1, 0x00),
	/* set SAMPLE_TX_EN bit */
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_2, 0x03),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_3, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_4, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_5, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_6, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_7, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_CTL_8, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_IIR_CTL_PTR, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_MAD_AUDIO_IIR_CTL_VAL, 0x40),
	WCD9320_REG_VAL(WCD9320_A_CDC_DEBUG_B7_CTL, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_CLK_OTHR_RESET_B1_CTL, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_CLK_OTHR_CTL, 0x00),
	WCD9320_REG_VAL(WCD9320_A_CDC_CONN_MAD, 0x01),

	/* set HPH path to low power mode */
	WCD9320_REG_VAL(WCD9320_A_RX_HPH_BIAS_PA, 0x55),

	/* BUCK default */
	WCD9320_REG_VAL(WCD9320_A_BUCK_CTRL_CCL_4, 0x51),
	WCD9320_REG_VAL(WCD9320_A_BUCK_CTRL_CCL_1, 0x5B),
};

/* taiko_2_0_reg_defaults[] */
static const struct wcd9320_reg_mask_val wcd9320_2_0_reg_defaults[] = {
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_1_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_2_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_1_2_ADC_IB, 0x44),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_3_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_4_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_3_4_ADC_IB, 0x44),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_5_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_6_GAIN, 0x2),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX_5_6_ADC_IB, 0x44),
	WCD9320_REG_VAL(WCD9320_A_BUCK_MODE_3, 0xCE),
	WCD9320_REG_VAL(WCD9320_A_BUCK_CTRL_VCL_1, 0x8),
	WCD9320_REG_VAL(WCD9320_A_BUCK_CTRL_CCL_4, 0x51),
	WCD9320_REG_VAL(WCD9320_A_NCP_DTEST, 0x10),
	WCD9320_REG_VAL(WCD9320_A_RX_HPH_CHOP_CTL, 0xA4),
	WCD9320_REG_VAL(WCD9320_A_RX_HPH_OCP_CTL, 0x69),
	WCD9320_REG_VAL(WCD9320_A_RX_HPH_CNP_WG_CTL, 0xDA),
	WCD9320_REG_VAL(WCD9320_A_RX_HPH_CNP_WG_TIME, 0x15),
	WCD9320_REG_VAL(WCD9320_A_RX_EAR_BIAS_PA, 0x76),
	WCD9320_REG_VAL(WCD9320_A_RX_EAR_CNP, 0xC0),
	WCD9320_REG_VAL(WCD9320_A_RX_LINE_BIAS_PA, 0x78),
	WCD9320_REG_VAL(WCD9320_A_RX_LINE_1_TEST, 0x2),
	WCD9320_REG_VAL(WCD9320_A_RX_LINE_2_TEST, 0x2),
	WCD9320_REG_VAL(WCD9320_A_RX_LINE_3_TEST, 0x2),
	WCD9320_REG_VAL(WCD9320_A_RX_LINE_4_TEST, 0x2),
	WCD9320_REG_VAL(WCD9320_A_SPKR_DRV_OCP_CTL, 0x97),
	WCD9320_REG_VAL(WCD9320_A_SPKR_DRV_CLIP_DET, 0x1),
	WCD9320_REG_VAL(WCD9320_A_SPKR_DRV_IEC, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX1_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX2_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX3_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX4_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX5_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX6_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX7_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX8_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX9_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_TX10_MUX_CTL, 0x48),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX1_B4_CTL, 0x8),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX2_B4_CTL, 0x8),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX3_B4_CTL, 0x8),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX4_B4_CTL, 0x8),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX5_B4_CTL, 0x8),
	WCD9320_REG_VAL(WCD9320_A_CDC_RX6_B4_CTL, 0x8),
	/* Pantech (CONFIG_PANTECH_SND): speaker path HPF 75 Hz instead of 4 Hz */
	WCD9320_REG_VAL(WCD9320_A_CDC_RX7_B4_CTL, 0x9),
	WCD9320_REG_VAL(WCD9320_A_CDC_VBAT_GAIN_UPD_MON, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_PA_RAMP_B1_CTL, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_PA_RAMP_B2_CTL, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_PA_RAMP_B3_CTL, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_PA_RAMP_B4_CTL, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_SPKR_CLIPDET_B1_CTL, 0x0),
	WCD9320_REG_VAL(WCD9320_A_CDC_COMP0_B4_CTL, 0x37),
	WCD9320_REG_VAL(WCD9320_A_CDC_COMP0_B5_CTL, 0x7f),
};

/* taiko_codec_reg_init_val[] */
static const struct wcd9320_reg_mask_val wcd9320_codec_reg_init_val[] = {
	/*
	 * Initialize current threshold to 350MA,
	 * number of wait and run cycles to 4096
	 */
	{WCD9320_A_RX_HPH_OCP_CTL, 0xE1, 0x61},
	{WCD9320_A_RX_COM_OCP_COUNT, 0xFF, 0xFF},
	{WCD9320_A_RX_HPH_L_TEST, 0x01, 0x01},
	{WCD9320_A_RX_HPH_R_TEST, 0x01, 0x01},

	/* Initialize gain registers to use register gain */
	{WCD9320_A_RX_HPH_L_GAIN, 0x20, 0x20},
	{WCD9320_A_RX_HPH_R_GAIN, 0x20, 0x20},
	{WCD9320_A_RX_LINE_1_GAIN, 0x20, 0x20},
	{WCD9320_A_RX_LINE_2_GAIN, 0x20, 0x20},
	{WCD9320_A_RX_LINE_3_GAIN, 0x20, 0x20},
	{WCD9320_A_RX_LINE_4_GAIN, 0x20, 0x20},
	{WCD9320_A_SPKR_DRV_GAIN, 0x04, 0x04},

	/* Use 16 bit sample size for TX1 to TX6 */
	{WCD9320_A_CDC_CONN_TX_SB_B1_CTL, 0x30, 0x20},
	{WCD9320_A_CDC_CONN_TX_SB_B2_CTL, 0x30, 0x20},
	{WCD9320_A_CDC_CONN_TX_SB_B3_CTL, 0x30, 0x20},
	{WCD9320_A_CDC_CONN_TX_SB_B4_CTL, 0x30, 0x20},
	{WCD9320_A_CDC_CONN_TX_SB_B5_CTL, 0x30, 0x20},
	{WCD9320_A_CDC_CONN_TX_SB_B6_CTL, 0x30, 0x20},

	/* Use 16 bit sample size for TX7 to TX10 */
	{WCD9320_A_CDC_CONN_TX_SB_B7_CTL, 0x60, 0x40},
	{WCD9320_A_CDC_CONN_TX_SB_B8_CTL, 0x60, 0x40},
	{WCD9320_A_CDC_CONN_TX_SB_B9_CTL, 0x60, 0x40},
	{WCD9320_A_CDC_CONN_TX_SB_B10_CTL, 0x60, 0x40},

	/* enable HPF filter for TX paths */
	{WCD9320_A_CDC_TX1_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX2_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX3_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX4_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX5_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX6_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX7_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX8_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX9_MUX_CTL, 0x8, 0x0},
	{WCD9320_A_CDC_TX10_MUX_CTL, 0x8, 0x0},

	/* Compander zone selection */
	{WCD9320_A_CDC_COMP0_B4_CTL, 0x3F, 0x37},
	{WCD9320_A_CDC_COMP1_B4_CTL, 0x3F, 0x37},
	{WCD9320_A_CDC_COMP2_B4_CTL, 0x3F, 0x37},
	{WCD9320_A_CDC_COMP0_B5_CTL, 0x7F, 0x7F},
	{WCD9320_A_CDC_COMP1_B5_CTL, 0x7F, 0x7F},
	{WCD9320_A_CDC_COMP2_B5_CTL, 0x7F, 0x7F},

	/*
	 * Setup wavegen timer to 20msec and disable chopper
	 * as default. This corresponds to Compander OFF
	 */
	{WCD9320_A_RX_HPH_CNP_WG_CTL, 0xFF, 0xDB},
	{WCD9320_A_RX_HPH_CNP_WG_TIME, 0xFF, 0x58},
	{WCD9320_A_RX_HPH_BIAS_WG_OCP, 0xFF, 0x1A},
	{WCD9320_A_RX_HPH_CHOP_CTL, 0xFF, 0x24},

	/* Choose max non-overlap time for NCP */
	{WCD9320_A_NCP_CLK, 0xFF, 0xFC},

	/* Program the 0.85 volt VBG_REFERENCE */
	{WCD9320_A_BIAS_CURR_CTL_2, 0xFF, 0x04},

	/* set MAD input MIC to DMIC1 */
	{WCD9320_A_CDC_CONN_MAD, 0x0F, 0x08},

	/* set DMIC CLK drive strength to 4mA */
	{WCD9320_A_HDRIVE_OVERRIDE, 0x07, 0x01},
};

/* taiko_codec_probe(): MCLK rate selection in CHIP_CTL */
static void wcd9320_set_mclk_rate_bits(struct snd_soc_component *comp,
				       unsigned int rate)
{
	if (rate == WCD9320_MCLK_CLK_12P288MHZ)
		snd_soc_component_update_bits(comp, WCD9320_A_CHIP_CTL, 0x06, 0x0);
	else if (rate == WCD9320_MCLK_CLK_9P6MHZ)
		snd_soc_component_update_bits(comp, WCD9320_A_CHIP_CTL, 0x06, 0x2);
}

/*
 * wcd9xxx_resmgr_get_k_val(): CFILT reference code for a micbias voltage.
 * LDO_H setting 3 is named both WCD9XXX_LDOH_2P85_V and WCD9XXX_LDOH_3P0_V
 * in the vendor header; the calculation uses the 3.0 V range for it.
 */
static int wcd9320_get_k_val(unsigned int ldoh_v, unsigned int cfilt_mv)
{
	unsigned int min_mv, max_mv;
	int rc;

	switch (ldoh_v) {
	case 0:	/* 1.95 V */
		min_mv = 160;
		max_mv = 1800;
		break;
	case 1:	/* 2.35 V */
		min_mv = 200;
		max_mv = 2200;
		break;
	case 2:	/* 2.75 V */
		min_mv = 240;
		max_mv = 2600;
		break;
	case 3:	/* 3.0 V */
		min_mv = 260;
		max_mv = 2875;
		break;
	default:
		return -EINVAL;
	}

	if (cfilt_mv < min_mv || cfilt_mv > max_mv)
		return -EINVAL;

	for (rc = 4; rc <= 44; rc++) {
		min_mv = max_mv * rc / 44;
		if (min_mv >= cfilt_mv) {
			rc -= 4;
			break;
		}
	}

	return rc;
}

/*
 * taiko_handle_pdata(), micbias part: LDO_H voltage, CFILT reference
 * voltages, CFILT selection and capless mode of each micbias. The TX front
 * end part (pdata->amic_settings) is not ported: the vendor device tree
 * parser never fills it, so those writes do not happen there either.
 */
static void wcd9320_micbias_init(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	const struct wcd9320_micbias_cfg *cfg = &wcd->micb;
	static const u16 cfilt_val_reg[WCD9320_NUM_CFILT] = {
		WCD9320_A_MICB_CFILT_1_VAL,
		WCD9320_A_MICB_CFILT_2_VAL,
		WCD9320_A_MICB_CFILT_3_VAL,
	};
	int k[WCD9320_NUM_CFILT];
	int i;

	for (i = 0; i < WCD9320_NUM_MICBIAS; i++) {
		if (cfg->cfilt_sel[i] >= WCD9320_NUM_CFILT) {
			dev_err(wcd->dev, "invalid micbias%d cfilt selection %u\n",
				i + 1, cfg->cfilt_sel[i]);
			return;
		}
	}

	for (i = 0; i < WCD9320_NUM_CFILT; i++) {
		k[i] = wcd9320_get_k_val(cfg->ldoh_v, cfg->cfilt_mv[i]);
		if (k[i] < 0) {
			dev_err(wcd->dev, "invalid LDO_H setting %u or cfilt%d voltage %u mV\n",
				cfg->ldoh_v, i + 1, cfg->cfilt_mv[i]);
			return;
		}
	}

	/* set voltage level and always use LDO */
	snd_soc_component_update_bits(comp, WCD9320_A_LDO_H_MODE_1, 0x0C,
				      cfg->ldoh_v << 2);

	for (i = 0; i < WCD9320_NUM_CFILT; i++)
		snd_soc_component_update_bits(comp, cfilt_val_reg[i], 0xFC,
					      k[i] << 2);

	for (i = 0; i < WCD9320_NUM_MICBIAS; i++)
		snd_soc_component_update_bits(comp, wcd9320_micb_ctl_reg[i], 0x60,
					      cfg->cfilt_sel[i] << 5);

	/* set micbias capless mode with tail current */
	for (i = 0; i < WCD9320_NUM_MICBIAS; i++)
		snd_soc_component_update_bits(comp, wcd9320_micb_ctl_reg[i], 0x1E,
					      cfg->ext_cap[i] ? 0x00 : 0x16);
}

static void wcd9320_codec_init(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	int i;

	/* taiko_update_reg_defaults(), Taiko 2.0 */
	wcd9320_apply(comp, wcd9320_reg_defaults, ARRAY_SIZE(wcd9320_reg_defaults));
	wcd9320_apply(comp, wcd9320_2_0_reg_defaults,
		      ARRAY_SIZE(wcd9320_2_0_reg_defaults));

	wcd9320_set_mclk_rate_bits(comp, wcd->mclk_rate);

	/* taiko_codec_init_reg() */
	wcd9320_apply(comp, wcd9320_codec_reg_init_val,
		      ARRAY_SIZE(wcd9320_codec_reg_init_val));

	/*
	 * taiko_handle_pdata(): micbias setup, then the bias reference for
	 * the CDC_VDDA_RX (vdd-rx-h) supply voltage. The TX front end, DMIC
	 * and OCP (pdata->ocp is not set from the vendor DT) parts are not
	 * ported.
	 */
	wcd9320_micbias_init(comp);

	if (wcd->rx_h_uv == 1800000)
		snd_soc_component_write(comp, WCD9320_A_BIAS_REF_CTL, 0x1C);
	else if (wcd->rx_h_uv == 2200000)
		snd_soc_component_write(comp, WCD9320_A_BIAS_REF_CTL, 0x1E);
	else
		dev_warn(wcd->dev,
			 "vdd-rx-h is %d uV, expected 1.8 V or 2.2 V; BIAS_REF_CTL left at reset value\n",
			 wcd->rx_h_uv);

	/*
	 * taiko_slim_interface_init_reg(): unmask the port interrupts of the
	 * interface device, handled by wcd9320_slimbus_irq() if the codec
	 * interrupt line is described in the device tree.
	 */
	for (i = 0; i < WCD9320_SLIM_NUM_PORT_REG; i++)
		regmap_write(wcd->if_regmap, WCD9320_SLIM_PGD_PORT_INT_EN0 + i, 0xFF);
}

/*
 * Codec interrupt line: vendor drivers/mfd/wcd9xxx-irq.c. The vendor code
 * registers an interrupt controller ("qcom,wcd9xxx-irq") with one nested
 * interrupt per source; with only two sources in use here the handlers are
 * called directly from the threaded handler of the line.
 */

/* wcd9xxx_irq_sync_unlock(): unmask / mask one source */
static void wcd9320_irq_enable(struct wcd9320 *wcd, unsigned int irq, bool enable)
{
	unsigned int reg = irq / BITS_PER_BYTE;
	u8 bit = BIT(irq % BITS_PER_BYTE);

	if (!wcd->irq)
		return;

	mutex_lock(&wcd->irq_lock);
	if (enable)
		wcd->irq_masks[reg] &= ~bit;
	else
		wcd->irq_masks[reg] |= bit;
	regmap_write(wcd->regmap, WCD9320_A_INTR_MASK0 + reg, wcd->irq_masks[reg]);
	mutex_unlock(&wcd->irq_lock);
}

/*
 * taiko_slimbus_irq(): SLIMbus port over/underflow and port closed.
 *
 * Deviations: the vendor handler uses "port closed" to wait for the ports
 * when a stream is torn down (dai[].ch_mask / dai_wait), which the mainline
 * SLIMbus stream API does not need. It also leaves the status of a port
 * whose interrupt is not enabled latched; here every reported status bit is
 * cleared, so a level interrupt cannot stay asserted because of it.
 */
static void wcd9320_slimbus_irq(struct wcd9320 *wcd)
{
	unsigned long status = 0;
	unsigned int val, int_val, reg;
	unsigned int i, j, port_id;
	bool tx;

	for (i = 0; i < 4; i++) {
		val = 0;
		regmap_read(wcd->if_regmap,
			    WCD9320_SLIM_PGD_PORT_INT_STATUS_RX_0 + i, &val);
		status |= (unsigned long)(val & 0xff) << (8 * i);
	}

	for_each_set_bit(j, &status, 32) {
		tx = j >= 16;
		port_id = tx ? j - 16 : j;
		reg = (tx ? WCD9320_SLIM_PGD_PORT_INT_TX_EN0 :
			    WCD9320_SLIM_PGD_PORT_INT_EN0) + port_id / 8;

		val = 0;
		regmap_read(wcd->if_regmap,
			    WCD9320_SLIM_PGD_PORT_INT_RX_SOURCE0 + j, &val);
		int_val = 0;
		if (val)
			regmap_read(wcd->if_regmap, reg, &int_val);

		/*
		 * Ignore interrupts for ports for which the interrupts are
		 * not specifically enabled.
		 */
		if (val && (int_val & BIT(port_id % 8))) {
			if (val & WCD9320_SLIM_IRQ_OVERFLOW)
				dev_err_ratelimited(wcd->dev,
					"overflow error on %s port %u, value %x\n",
					tx ? "TX" : "RX", port_id, val);
			if (val & WCD9320_SLIM_IRQ_UNDERFLOW)
				dev_err_ratelimited(wcd->dev,
					"underflow error on %s port %u, value %x\n",
					tx ? "TX" : "RX", port_id, val);
			/*
			 * Disable the interrupt of a port with an error; it
			 * is enabled again when the next stream starts
			 * (wcd9320_codec_enable_int_port()).
			 */
			if (val & (WCD9320_SLIM_IRQ_OVERFLOW |
				   WCD9320_SLIM_IRQ_UNDERFLOW))
				regmap_write(wcd->if_regmap, reg,
					     int_val ^ BIT(port_id % 8));
			if (val & WCD9320_SLIM_IRQ_PORT_CLOSED)
				dev_dbg(wcd->dev, "%s port %u closed, value %x\n",
					tx ? "TX" : "RX", port_id, val);
		}

		if (!tx && (val & WCD9320_SLIM_IRQ_PORT_CLOSED)) {
			struct wcd9320_dai_data *pb = &wcd->dai[AIF1_PB];

			if (test_and_clear_bit(port_id, &pb->closing_ports) &&
			    !READ_ONCE(pb->closing_ports))
				complete(&pb->ports_closed);
		}

		regmap_write(wcd->if_regmap,
			     WCD9320_SLIM_PGD_PORT_INT_CLR_RX_0 + j / 8,
			     BIT(j % 8));
	}
}

/* wcd9xxx_irq_thread() */
static irqreturn_t wcd9320_irq_thread(int irq, void *data)
{
	struct wcd9320 *wcd = data;
	struct wcd9320_mbhc *mbhc;
	u8 status[WCD9320_NUM_IRQ_REGS];
	unsigned int val;
	bool pending = false;
	int i, ret;

	for (i = 0; i < WCD9320_NUM_IRQ_REGS; i++) {
		ret = regmap_read(wcd->regmap, WCD9320_A_INTR_STATUS0 + i, &val);
		if (ret) {
			dev_err(wcd->dev,
				"failed to read the interrupt status (%d), interrupt disabled\n",
				ret);
			disable_irq_nosync(irq);
			return IRQ_NONE;
		}
		/* apply masking */
		mutex_lock(&wcd->irq_lock);
		status[i] = val & ~wcd->irq_masks[i];
		mutex_unlock(&wcd->irq_lock);
		if (status[i])
			pending = true;
	}

	if (!pending) {
		/*
		 * Not in the vendor code: the line is level triggered, so if
		 * it is asserted with nothing to handle (wrong GPIO or
		 * polarity in the device tree, floating line) this thread
		 * would spin. Give up on the interrupt in that case.
		 */
		if (++wcd->irq_idle > WCD9320_IRQ_IDLE_MAX) {
			dev_err(wcd->dev,
				"interrupt line asserted with nothing pending, interrupt disabled\n");
			disable_irq_nosync(irq);
		}
		return IRQ_NONE;
	}
	wcd->irq_idle = 0;

	/*
	 * Dispatch in the order of the vendor interrupt table (intr_tbl_v2):
	 * SLIMbus first, cleared after its handler, then the MBHC jack
	 * switch, cleared before its handler.
	 */
	if (status[0] & BIT(WCD9320_IRQ_SLIMBUS)) {
		wcd9320_slimbus_irq(wcd);
		regmap_write(wcd->regmap, WCD9320_A_INTR_CLEAR0,
			     BIT(WCD9320_IRQ_SLIMBUS));
		status[0] &= ~BIT(WCD9320_IRQ_SLIMBUS);
	}

	i = WCD9320_IRQ_MBHC_JACK_SWITCH / BITS_PER_BYTE;
	val = BIT(WCD9320_IRQ_MBHC_JACK_SWITCH % BITS_PER_BYTE);
	if (status[i] & val) {
		regmap_write(wcd->regmap, WCD9320_A_INTR_CLEAR0 + i, val);
		mbhc = READ_ONCE(wcd->mbhc);
		if (mbhc)
			wcd9320_mbhc_jack_switch_irq(mbhc);
		status[i] &= ~val;
	}

	/* failsafe: clear an unmasked interrupt nothing handles */
	for (i = 0; i < WCD9320_NUM_IRQ_REGS; i++) {
		if (!status[i])
			continue;
		dev_warn_ratelimited(wcd->dev, "unhandled interrupt, status%d 0x%02x\n",
				     i, status[i]);
		regmap_write(wcd->regmap, WCD9320_A_INTR_CLEAR0 + i, status[i]);
	}

	return IRQ_HANDLED;
}

/*
 * wcd9xxx_irq_init() and taiko_setup_irqs(). A missing or unusable
 * interrupt is not an error: playback and capture do not need it, only the
 * headset detection and the SLIMbus port error reports do.
 */
static void wcd9320_irq_init(struct wcd9320 *wcd)
{
	struct device *dev = wcd->dev;
	int irq, i, ret;

	irq = of_irq_get(dev->of_node, 0);
	if (irq <= 0) {
		dev_warn(dev, "no codec interrupt (%d): no headset detection\n", irq);
		return;
	}

	/*
	 * Mask all the interrupts. Only the SLIMbus interrupt is level
	 * triggered, all other ones are edge triggered.
	 */
	for (i = 0; i < WCD9320_NUM_IRQS; i++)
		wcd->irq_masks[i / BITS_PER_BYTE] |= BIT(i % BITS_PER_BYTE);

	for (i = 0; i < WCD9320_NUM_IRQ_REGS; i++) {
		regmap_write(wcd->regmap, WCD9320_A_INTR_LEVEL0 + i,
			     i == 0 ? BIT(WCD9320_IRQ_SLIMBUS) : 0);
		regmap_write(wcd->regmap, WCD9320_A_INTR_MASK0 + i,
			     wcd->irq_masks[i]);
	}

	ret = devm_request_threaded_irq(dev, irq, NULL, wcd9320_irq_thread,
					IRQF_TRIGGER_HIGH | IRQF_ONESHOT,
					"wcd9320", wcd);
	if (ret) {
		dev_warn(dev, "failed to request interrupt %d (%d): no headset detection\n",
			 irq, ret);
		return;
	}
	wcd->irq = irq;

	wcd9320_irq_enable(wcd, WCD9320_IRQ_SLIMBUS, true);
}

/* diagnostic: keep the headset detection (MBHC) off */
static bool jack_detect = true;
module_param(jack_detect, bool, 0444);
MODULE_PARM_DESC(jack_detect, "enable the headset plug detection (default on)");

/*
 * Start the headset detection: vendor taiko_codec_probe() ->
 * wcd9xxx_mbhc_init() and, from the machine driver, taiko_hs_detect() ->
 * wcd9xxx_mbhc_start(). The mainline machine driver in use (apq8096) sets up
 * no jack, so the jack is created by the codec. Failures only cost the
 * headset detection.
 */
static void wcd9320_mbhc_probe(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = snd_soc_component_get_drvdata(comp);
	unsigned int sel = wcd->micb.cfilt_sel[1];
	struct wcd9320_mbhc_cfg cfg = { };
	struct wcd9320_mbhc *mbhc;

	if (!wcd->irq)
		return;

	if (!jack_detect) {
		dev_info(wcd->dev, "headset detection disabled (jack_detect=0)\n");
		return;
	}

	if (sel >= WCD9320_NUM_CFILT)
		return;

	/* vendor mbhc_cfg: .micbias = MBHC_MICBIAS2, .mclk_rate */
	cfg.mclk_rate = wcd->mclk_rate;
	cfg.micb_mv = wcd->micb.cfilt_mv[sel];
	cfg.cfilt_ctl_reg = wcd9320_cfilt_ctl_reg[sel];

	mbhc = wcd9320_mbhc_init(comp, &cfg);
	if (IS_ERR(mbhc)) {
		dev_warn(wcd->dev, "no headset detection: %ld\n", PTR_ERR(mbhc));
		return;
	}

	wcd->mbhc = mbhc;
	wcd9320_irq_enable(wcd, WCD9320_IRQ_MBHC_JACK_SWITCH, true);
	wcd9320_mbhc_start(mbhc);
}

static int wcd9320_codec_probe(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = dev_get_drvdata(comp->dev);
	int i;

	if (!comp->regmap)
		snd_soc_component_init_regmap(comp, wcd->regmap);

	wcd->component = comp;
	wcd->clsh_state = WCD9320_CLSH_STATE_IDLE;
	/* vendor taiko_codec_probe() */
	for (i = 0; i < COMPANDER_MAX; i++) {
		wcd->comp_enabled[i] = 0;
		wcd->comp_fs[i] = COMPANDER_FS_48KHZ;
	}

	wcd9320_codec_init(comp);
	wcd9320_mbhc_probe(comp);

	return 0;
}

static void wcd9320_codec_remove(struct snd_soc_component *comp)
{
	struct wcd9320 *wcd = dev_get_drvdata(comp->dev);
	struct wcd9320_mbhc *mbhc = wcd->mbhc;
	int i;

	/* quiesce the headset detection before the component goes away */
	if (mbhc) {
		wcd9320_irq_enable(wcd, WCD9320_IRQ_MBHC_JACK_SWITCH, false);
		synchronize_irq(wcd->irq);
		wcd9320_mbhc_stop(mbhc);
		WRITE_ONCE(wcd->mbhc, NULL);
		wcd->micb2_users = 0;
		wcd->hs_mic_present = false;
	}

	for (i = 0; i < WCD9320_NUM_DECIMATORS; i++)
		cancel_delayed_work_sync(&wcd->tx_hpf_work[i].dwork);

	wcd->component = NULL;
}

static int wcd9320_codec_set_sysclk(struct snd_soc_component *comp,
				    int clk_id, int source,
				    unsigned int freq, int dir)
{
	struct wcd9320 *wcd = dev_get_drvdata(comp->dev);

	if (freq != WCD9320_MCLK_CLK_9P6MHZ && freq != WCD9320_MCLK_CLK_12P288MHZ)
		return -EINVAL;

	wcd->mclk_rate = freq;
	wcd9320_set_mclk_rate_bits(comp, freq);

	return clk_set_rate(wcd->mclk, freq);
}

static const struct snd_soc_component_driver wcd9320_component_drv = {
	.probe = wcd9320_codec_probe,
	.remove = wcd9320_codec_remove,
	.set_sysclk = wcd9320_codec_set_sysclk,
	.controls = wcd9320_snd_controls,
	.num_controls = ARRAY_SIZE(wcd9320_snd_controls),
	.dapm_widgets = wcd9320_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcd9320_dapm_widgets),
	.dapm_routes = wcd9320_audio_map,
	.num_dapm_routes = ARRAY_SIZE(wcd9320_audio_map),
	.endianness = 1,
};

/* Register maps */

/* taiko_volatile() */
static bool wcd9320_is_volatile_register(struct device *dev, unsigned int reg)
{
	/*
	 * Registers lower than 0x100 are top level registers, the ones from
	 * CDC_MBHC_EN_CTL on belong to MBHC.
	 */
	if (reg >= WCD9320_A_CDC_MBHC_EN_CTL || reg < 0x100)
		return true;

	/* IIR coefficient registers are not cacheable */
	if (reg >= WCD9320_A_CDC_IIR1_COEF_B1_CTL &&
	    reg <= WCD9320_A_CDC_IIR2_COEF_B2_CTL)
		return true;

	/* ANC filter registers are not cacheable */
	if (reg >= WCD9320_A_CDC_ANC1_IIR_B1_CTL &&
	    reg <= WCD9320_A_CDC_ANC1_LPF_B2_CTL)
		return true;
	if (reg >= WCD9320_A_CDC_ANC2_IIR_B1_CTL &&
	    reg <= WCD9320_A_CDC_ANC2_LPF_B2_CTL)
		return true;

	switch (reg) {
	/*
	 * Digital gain registers are not cacheable: the setting has to be
	 * written even if it is the same.
	 */
	case WCD9320_A_CDC_RX1_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX2_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX3_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX4_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX5_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX6_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_RX7_VOL_CTL_B2_CTL:
	case WCD9320_A_CDC_TX1_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX2_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX3_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX4_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX5_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX6_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX7_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX8_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX9_VOL_CTL_GAIN:
	case WCD9320_A_CDC_TX10_VOL_CTL_GAIN:
	/* HPH status registers and HPH PA enable */
	case WCD9320_A_RX_HPH_L_STATUS:
	case WCD9320_A_RX_HPH_R_STATUS:
	case WCD9320_A_RX_HPH_CNP_EN:
	case WCD9320_A_MBHC_INSERT_DET_STATUS:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL0:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL1:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL2:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL3:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL4:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL5:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL6:
	case WCD9320_A_CDC_SPKR_CLIPDET_VAL7:
	case WCD9320_A_CDC_VBAT_GAIN_MON_VAL:
	/* registers the vendor kernel hands to the ADSP (audio_reg_cfg[]) */
	case WCD9320_A_CDC_MAD_MAIN_CTL_1:
	case WCD9320_A_CDC_MAD_AUDIO_CTL_3:
	case WCD9320_A_CDC_MAD_AUDIO_CTL_4:
	case WCD9320_A_CDC_ANC1_GAIN_CTL:
		return true;
	default:
		return false;
	}
}

/*
 * No register defaults are given: the cache is filled from the hardware on
 * first access, so it always reflects the real reset values of the chip
 * revision (the vendor default table predates Taiko 2.0).
 */
static const struct regmap_config wcd9320_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_base = 0x800,
	.max_register = WCD9320_MAX_REGISTER,
	.cache_type = REGCACHE_MAPLE,
	.volatile_reg = wcd9320_is_volatile_register,
};

static const struct regmap_config wcd9320_ifc_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_base = 0x800,
	.max_register = WCD9320_SLIM_PGD_MAX_REGISTER,
};

/* Bus glue */

static void wcd9320_put_device_action(void *data)
{
	put_device(data);
}

static void wcd9320_regmap_exit_action(void *data)
{
	regmap_exit(data);
}

/* vendor wcd9xxx_bring_up() */
static void wcd9320_bring_up(struct wcd9320 *wcd)
{
	regmap_write(wcd->regmap, WCD9320_A_LEAKAGE_CTL, 0x4);
	regmap_write(wcd->regmap, WCD9320_A_CDC_CTL, 0);
	usleep_range(5000, 5100);
	regmap_write(wcd->regmap, WCD9320_A_CDC_CTL, 3);
	regmap_write(wcd->regmap, WCD9320_A_LEAKAGE_CTL, 3);
}

/* vendor wcd9xxx_check_codec_type() */
static int wcd9320_identify(struct wcd9320 *wcd)
{
	unsigned int id[5] = { 0 }, status = 0;
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = regmap_read(wcd->regmap, WCD9320_A_CHIP_ID_BYTE_0 + i, &id[i]);
		if (ret) {
			dev_err(wcd->dev, "read of register 0x%03x failed: %d\n",
				WCD9320_A_CHIP_ID_BYTE_0 + i, ret);
			return ret;
		}
	}
	regmap_read(wcd->regmap, WCD9320_A_CHIP_STATUS, &status);

	wcd->id_minor = id[0] | (id[1] << 8);
	wcd->id_major = id[2] | (id[3] << 8);

	dev_info(wcd->dev, "WCD9320 id %02x %02x %02x %02x version 0x%02x status 0x%02x (laddr %u)\n",
		 id[0], id[1], id[2], id[3], id[4], status, wcd->slim->laddr);

	return 0;
}

static int wcd9320_ifc_init(struct wcd9320 *wcd)
{
	struct device *dev = wcd->dev;
	struct device_node *ifc_dev_np;
	int ret;

	ifc_dev_np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!ifc_dev_np)
		return -ENOENT;

	wcd->slim_ifc_dev = of_slim_get_device(wcd->slim->ctrl, ifc_dev_np);
	of_node_put(ifc_dev_np);
	if (!wcd->slim_ifc_dev) {
		dev_err(dev, "unable to get the SLIMbus interface device\n");
		return -EINVAL;
	}

	ret = devm_add_action_or_reset(dev, wcd9320_put_device_action,
				       &wcd->slim_ifc_dev->dev);
	if (ret)
		return ret;

	ret = slim_get_logical_addr(wcd->slim_ifc_dev);
	if (ret) {
		dev_err(dev, "no logical address for the interface device: %d\n", ret);
		return ret;
	}

	wcd->if_regmap = regmap_init_slimbus(wcd->slim_ifc_dev,
					     &wcd9320_ifc_regmap_config);
	wcd9320_diag = wcd;
	if (IS_ERR(wcd->if_regmap))
		return dev_err_probe(dev, PTR_ERR(wcd->if_regmap),
				     "failed to allocate the interface register map\n");

	return devm_add_action_or_reset(dev, wcd9320_regmap_exit_action,
					wcd->if_regmap);
}

static int wcd9320_device_up(struct wcd9320 *wcd)
{
	struct device *dev = wcd->dev;
	int i, ret = 0;

	mutex_lock(&wcd->lock);
	/* TODO: the codec is only set up once; no SSR / re-enumeration */
	if (wcd->identified)
		goto out;

	if (!wcd->regmap) {
		wcd->regmap = devm_regmap_init_slimbus(wcd->slim, &wcd9320_regmap_config);
		if (IS_ERR(wcd->regmap)) {
			ret = PTR_ERR(wcd->regmap);
			wcd->regmap = NULL;
			dev_err(dev, "regmap init failed: %d\n", ret);
			goto out;
		}
	}

	wcd9320_bring_up(wcd);

	ret = wcd9320_identify(wcd);
	if (ret)
		goto out;
	wcd->identified = true;

	if (wcd->id_major != WCD9320_CHIP_ID_MAJOR ||
	    wcd->id_minor != WCD9320_CHIP_ID_MINOR_2_0) {
		dev_err(dev, "unsupported chip (major 0x%04x minor 0x%04x), only Taiko 2.0 is supported\n",
			wcd->id_major, wcd->id_minor);
		ret = -ENODEV;
		goto out;
	}

	ret = wcd9320_ifc_init(wcd);
	if (ret == -ENOENT) {
		dev_warn(dev, "no slim-ifc-dev in the device tree, the codec is not registered\n");
		ret = 0;
		goto out;
	}
	if (ret)
		goto out;

	wcd9320_irq_init(wcd);

	/* vendor taiko_rx_chs[] */
	init_completion(&wcd->dai[AIF1_PB].ports_closed);
	wcd->dai[AIF1_PB].dev = wcd->dev;
	for (i = 0; i < WCD9320_RX_MAX; i++) {
		wcd->rx_chs[i].port = WCD9320_RX_START + i;
		wcd->rx_chs[i].shift = i;
		INIT_LIST_HEAD(&wcd->rx_chs[i].list);
	}
	/* vendor taiko_tx_chs[] */
	for (i = 0; i < WCD9320_TX_MAX; i++) {
		wcd->tx_chs[i].port = i;
		wcd->tx_chs[i].shift = i;
		INIT_LIST_HEAD(&wcd->tx_chs[i].list);
		wcd->tx_port_value[i] = -1;
	}
	for (i = 0; i < NUM_CODEC_DAIS; i++)
		INIT_LIST_HEAD(&wcd->dai[i].slim_ch_list);
	/* vendor taiko_codec_probe(): TX high pass filter work */
	for (i = 0; i < WCD9320_NUM_DECIMATORS; i++) {
		wcd->tx_hpf_work[i].wcd = wcd;
		wcd->tx_hpf_work[i].decimator = i + 1;
		wcd->tx_hpf_work[i].tx_hpf_bypass = false;
		INIT_DELAYED_WORK(&wcd->tx_hpf_work[i].dwork,
				  wcd9320_tx_hpf_corner_freq_callback);
	}

	ret = devm_snd_soc_register_component(dev, &wcd9320_component_drv,
					      wcd9320_slim_dais,
					      ARRAY_SIZE(wcd9320_slim_dais));
	if (ret)
		dev_err(dev, "failed to register the codec component: %d\n", ret);
out:
	mutex_unlock(&wcd->lock);
	return ret;
}

static int wcd9320_supply_voltage(struct device *dev, const char *id)
{
	struct regulator *reg;
	int uv;

	reg = regulator_get(dev, id);
	if (IS_ERR(reg))
		return PTR_ERR(reg);

	uv = regulator_get_voltage(reg);
	regulator_put(reg);

	return uv;
}

/*
 * Micbias board data, vendor wcd9xxx_dt_parse_micbias_info(). The vendor
 * property names are read from the codec node; without
 * "qcom,cdc-micbias-ldoh-v" the values of the Pantech EF60 vendor device
 * tree are used (LDO_H setting 3, cfilt1 1.8 V, cfilt2/3 2.7 V, micbias1
 * on cfilt1, micbias2 on cfilt2, micbias3/4 on cfilt3, external bypass
 * capacitors on micbias1..3).
 */
static void wcd9320_parse_micbias(struct wcd9320 *wcd)
{
	static const struct wcd9320_micbias_cfg ef60_micbias = {
		.ldoh_v = 3,
		.cfilt_mv = { 1800, 2700, 2700 },
		.cfilt_sel = { 0, 1, 2, 2 },
		.ext_cap = { true, true, true, false },
	};
	struct device_node *np = wcd->dev->of_node;
	struct wcd9320_micbias_cfg *cfg = &wcd->micb;

	*cfg = ef60_micbias;

	/*
	 * The vendor device tree has this one on the sound card node; the
	 * mainline machine driver knows nothing about it, so it is read from
	 * the codec node. It only has an effect with headset detection.
	 */
	wcd->micb2_hs_only = of_property_read_bool(np, "qcom,cdc-micbias2-headset-only");

	if (of_property_read_u32(np, "qcom,cdc-micbias-ldoh-v", &cfg->ldoh_v))
		return;

	of_property_read_u32(np, "qcom,cdc-micbias-cfilt1-mv", &cfg->cfilt_mv[0]);
	of_property_read_u32(np, "qcom,cdc-micbias-cfilt2-mv", &cfg->cfilt_mv[1]);
	of_property_read_u32(np, "qcom,cdc-micbias-cfilt3-mv", &cfg->cfilt_mv[2]);
	of_property_read_u32(np, "qcom,cdc-micbias1-cfilt-sel", &cfg->cfilt_sel[0]);
	of_property_read_u32(np, "qcom,cdc-micbias2-cfilt-sel", &cfg->cfilt_sel[1]);
	of_property_read_u32(np, "qcom,cdc-micbias3-cfilt-sel", &cfg->cfilt_sel[2]);
	of_property_read_u32(np, "qcom,cdc-micbias4-cfilt-sel", &cfg->cfilt_sel[3]);
	cfg->ext_cap[0] = of_property_read_bool(np, "qcom,cdc-micbias1-ext-cap");
	cfg->ext_cap[1] = of_property_read_bool(np, "qcom,cdc-micbias2-ext-cap");
	cfg->ext_cap[2] = of_property_read_bool(np, "qcom,cdc-micbias3-ext-cap");
	cfg->ext_cap[3] = of_property_read_bool(np, "qcom,cdc-micbias4-ext-cap");
}

static int wcd9320_slim_probe(struct slim_device *slim)
{
	struct device *dev = &slim->dev;
	struct wcd9320 *wcd;
	int ret;

	wcd = devm_kzalloc(dev, sizeof(*wcd), GFP_KERNEL);
	if (!wcd)
		return -ENOMEM;

	wcd->dev = dev;
	wcd->slim = slim;
	wcd->mclk_rate = WCD9320_MCLK_CLK_9P6MHZ;
	mutex_init(&wcd->lock);
	mutex_init(&wcd->clk_lock);
	mutex_init(&wcd->irq_lock);
	mutex_init(&wcd->micb_lock);
	wcd9320_parse_micbias(wcd);

	wcd->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(wcd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->reset_gpio), "no reset GPIO\n");

	wcd->lineout_amp_gpio = devm_gpiod_get_optional(dev, "pantech,lineout-amp",
							GPIOD_OUT_LOW);
	if (IS_ERR(wcd->lineout_amp_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->lineout_amp_gpio),
				     "lineout amplifier GPIO\n");

	wcd->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(wcd->mclk))
		return dev_err_probe(dev, PTR_ERR(wcd->mclk), "failed to get mclk\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(wcd9320_supplies),
					     wcd9320_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the supplies\n");

	/*
	 * The vendor code picks class-H and bias settings from the buck
	 * (1.8 V or 2.15 V) and CDC_VDDA_RX (1.8 V or 2.2 V) voltages.
	 */
	wcd->buck_uv = wcd9320_supply_voltage(dev, "vdd-buck");
	wcd->rx_h_uv = wcd9320_supply_voltage(dev, "vdd-rx-h");

	dev_set_drvdata(dev, wcd);

	/* vendor sequence: hold reset low 20 ms, release, wait 20 ms */
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(wcd->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(wcd->reset_gpio, 0);
	msleep(20);

	dev_info(dev, "supplies on (buck %d uV, rx-h %d uV), reset released; waiting for the codec on the bus\n",
		 wcd->buck_uv, wcd->rx_h_uv);

	return 0;
}

static int wcd9320_slim_status(struct slim_device *slim, enum slim_device_status status)
{
	struct wcd9320 *wcd = dev_get_drvdata(&slim->dev);

	dev_info(&slim->dev, "SLIMbus device status %d\n", status);
	if (status == SLIM_DEVICE_STATUS_UP && wcd)
		return wcd9320_device_up(wcd);

	return 0;
}

static const struct slim_device_id wcd9320_slim_id[] = {
	{ WCD9320_SLIM_MANF_ID, WCD9320_SLIM_PROD_CODE, 0x1, 0x0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcd9320_slim_id);

static struct slim_driver wcd9320_slim_driver = {
	.driver = {
		.name = "wcd9320-slim",
	},
	.probe = wcd9320_slim_probe,
	.device_status = wcd9320_slim_status,
	.id_table = wcd9320_slim_id,
};
module_slim_driver(wcd9320_slim_driver);

MODULE_DESCRIPTION("WCD9320 (Taiko) codec driver");
MODULE_LICENSE("GPL");
