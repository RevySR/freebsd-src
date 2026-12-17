/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _MACHINE_PLIC_H_
#define _MACHINE_PLIC_H_

struct intr_irqsrc;

/* The front-end must deassert its source before PLIC completion. */
typedef void plic_ack_t(void *, u_int);
int plic_claim_msi(device_t, u_int, u_int, struct intr_irqsrc **,
    plic_ack_t *, void *);

void plic_unclaim_msi(u_int, struct intr_irqsrc **);

#endif
