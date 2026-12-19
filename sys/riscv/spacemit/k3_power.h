/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_K3_POWER_H_
#define	_SPACEMIT_K3_POWER_H_

struct k3_power;
struct syscon;

void k3_power_attach(device_t, struct syscon *);
int k3_power_get(device_t, int, struct k3_power **);
int k3_power_put(struct k3_power *);

#endif
