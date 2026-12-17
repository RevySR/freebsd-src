/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */
#ifndef _DEV_FDT_FDT_THERMAL_H_
#define	_DEV_FDT_FDT_THERMAL_H_

/* One cooling device may be shared by several independently sampled zones. */
struct fdt_thermal {
	SLIST_HEAD(, fdt_thermal_zone) zones;
	u_int interval;		/* Milliseconds until the next sample. */
	u_int maps;
	u_int active;
	u_int hot;
};

int fdt_thermal_bind(struct fdt_thermal *, device_t, u_int);
void fdt_thermal_unbind(struct fdt_thermal *);
int fdt_thermal_poll(struct fdt_thermal *, u_int *);

#endif
