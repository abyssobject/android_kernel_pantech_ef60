/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Pantech ef60: automatic power-on decision of the stock kernel, kept free of
 * kernel headers so the same code is unit tested on the build host.
 *
 * Stock LK (aboot, target_check_power_on_reason) boots a cable power-on into
 * "androidboot.mode=charger" and sets auto_power_on_soc_check = 1 in SMEM
 * item 135 when the fuel gauge reports SOC <= 4 (power_on_mode = 0). The stock
 * kernel (qpnp-charger.c check_temperature_worker, every 5 s, with
 * CONFIG_PANTECH_PMIC_AUTO_PWR_ON=y) then restarts into Android once SOC > 5.
 */
#ifndef EF60_PWRON_POLICY_H
#define EF60_PWRON_POLICY_H

#define EF60_AUTO_PWRON_SOC_MIN	5	/* stock: restart when 5 < soc */
#define EF60_AUTO_PWRON_CONFIRM	2	/* consecutive polls above the threshold */

struct ef60_pwron_state {
	int lk_charger_mode;		/* LK put androidboot.mode=charger on the cmdline */
	unsigned int power_on_mode;	/* SMEM vendor1 @16, 0 = offline charging */
	unsigned int auto_soc_check;	/* SMEM vendor1 @36, LK's "SOC <= 4" mark */
};

/*
 * Returns 1 when this poll counts towards an automatic power-on. All of the
 * stock conditions are required; the LK cmdline flag in addition makes sure
 * the image really was started as the charger boot (not recovery, which LK
 * starts with the same SMEM values but without the charger mode).
 */
static inline int ef60_pwron_poll_ok(const struct ef60_pwron_state *s, int soc_valid, int soc)
{
	if (!s->lk_charger_mode || s->power_on_mode != 0 || !s->auto_soc_check)
		return 0;
	if (!soc_valid || soc < 0 || soc > 100)
		return 0;
	return soc > EF60_AUTO_PWRON_SOC_MIN;
}

/* Advances the confirmation counter; returns 1 when the restart is due. */
static inline int ef60_pwron_step(const struct ef60_pwron_state *s, int soc_valid, int soc,
				  int *count)
{
	if (!ef60_pwron_poll_ok(s, soc_valid, soc)) {
		*count = 0;
		return 0;
	}
	if (*count < EF60_AUTO_PWRON_CONFIRM)
		(*count)++;
	return *count >= EF60_AUTO_PWRON_CONFIRM;
}

/* Whether the auto power-on applies to this boot at all (poll worker needed). */
static inline int ef60_pwron_armed(const struct ef60_pwron_state *s)
{
	return s->lk_charger_mode && s->power_on_mode == 0 && s->auto_soc_check;
}

#endif
