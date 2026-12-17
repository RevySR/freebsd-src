/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _MACHINE_FPU_H_
#define	_MACHINE_FPU_H_

#include <machine/fpe.h>

struct fpu_kern_ctx;
struct thread;

#define	FPU_KERN_NOCTX	0x0004

void fpu_kern_enter(struct thread *, struct fpu_kern_ctx *, u_int);
void fpu_kern_leave(struct thread *, struct fpu_kern_ctx *);

#endif
