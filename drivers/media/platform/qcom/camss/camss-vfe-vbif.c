// SPDX-License-Identifier: GPL-2.0-only
/*
 * camss-vfe-vbif.c
 *
 * Qualcomm MSM Camera Subsystem - VFE VBIF Module
 *
 * Copyright (c) 2025, The Linux Foundation. All rights reserved.
 *
 */

#include <linux/io.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-vbif.h"

#define VBIF_FIXED_SORT_EN	0x30
#define VBIF_FIXED_SORT_SEL0	0x34

/* MSM8974 v2/v3: the vendor kernel's VFE VBIF setup (msm_isp40.c) */
static const struct {
	u32 reg;
	u32 val;
} vfe_vbif_8x74[] = {
	{ 0x004, 0x00000001 },	/* CLKON */
	{ 0x0b0, 0x10101010 },	/* IN_RD_LIM_CONF0 */
	{ 0x0b4, 0x10101010 },	/* IN_RD_LIM_CONF1 */
	{ 0x0b8, 0x10101010 },	/* IN_RD_LIM_CONF2 */
	{ 0x0c0, 0x10101010 },	/* IN_WR_LIM_CONF0 */
	{ 0x0c4, 0x10101010 },	/* IN_WR_LIM_CONF1 */
	{ 0x0c8, 0x10101010 },	/* IN_WR_LIM_CONF2 */
	{ 0x0d0, 0x00000010 },	/* OUT_RD_LIM_CONF0 */
	{ 0x0d4, 0x00000010 },	/* OUT_WR_LIM_CONF0 */
	{ 0x0d8, 0x00000707 },	/* DDR_OUT_MAX_BURST */
	{ 0x0f0, 0x00000010 },	/* ARB_CTL */
	{ 0x178, 0x00000fff },	/* OUT_AXI_AOOO_EN */
	{ 0x17c, 0x0fff0fff },	/* OUT_AXI_AOOO */
	{ 0x124, 0x00000003 },	/* ROUND_ROBIN_QOS_ARB */
	{ 0x160, 0x22222222 },	/* OUT_AXI_AMEMTYPE_CONF0 */
	{ 0x164, 0x00002222 },	/* OUT_AXI_AMEMTYPE_CONF1 */
};

void vfe_vbif_write_reg(struct vfe_device *vfe, u32 reg, u32 val)
{
	writel_relaxed(val, vfe->vbif_base + reg);
}

int vfe_vbif_apply_settings(struct vfe_device *vfe)
{
	unsigned int i;

	if (vfe->camss->res->version == CAMSS_8x74) {
		for (i = 0; i < ARRAY_SIZE(vfe_vbif_8x74); i++)
			vfe_vbif_write_reg(vfe, vfe_vbif_8x74[i].reg,
					   vfe_vbif_8x74[i].val);
		return 0;
	}

	vfe_vbif_write_reg(vfe, VBIF_FIXED_SORT_EN, 0xfff);
	vfe_vbif_write_reg(vfe, VBIF_FIXED_SORT_SEL0, 0x555000);

	return 0;
}
