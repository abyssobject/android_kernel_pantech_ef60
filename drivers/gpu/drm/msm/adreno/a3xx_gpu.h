/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#ifndef __A3XX_GPU_H__
#define __A3XX_GPU_H__

#include "adreno_gpu.h"

/* arrg, somehow fb.h is getting pulled in: */
#undef ROP_COPY
#undef ROP_XOR

#include "a3xx.xml.h"

struct a3xx_gpu {
	struct adreno_gpu base;

	/* if OCMEM is used for GMEM: */
	struct adreno_ocmem ocmem;

	/*
	 * Bus votes and the OCMEM allocation are made on the first hw_init
	 * (first GPU use), not at bind time: on MSM8974 bind runs while the
	 * bootloader splash is still being scanned out with the bootloader's
	 * MDP setup, before the display driver has taken over.
	 */
	struct icc_path *icc_path;
	struct icc_path *ocmem_icc_path;
	bool late_res_done;
};
#define to_a3xx_gpu(x) container_of(x, struct a3xx_gpu, base)

extern const struct adreno_gpu_funcs a3xx_gpu_funcs;

#endif /* __A3XX_GPU_H__ */
