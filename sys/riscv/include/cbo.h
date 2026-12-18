/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025 Ruslan Bukin <br@bsdpad.com>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#ifndef	_RISCV_CBO_H_
#define	_RISCV_CBO_H_

extern u_int riscv_cbop_block_size;
extern u_int riscv_cboz_block_size;

void cbo_zicbom_setup_cache(int cbom_block_size);

/* Only use CBO.ZERO on complete, naturally aligned pages. */
static __inline void
riscv_cbo_zero_page(void *page, u_int block)
{
	char *p;

	for (p = page; p < (char *)page + PAGE_SIZE; p += block)
		__asm __volatile(".option push; .option arch, +zicboz\n"
		    "cbo.zero (%0); .option pop" :: "r"(p) : "memory");
}

static __inline void
riscv_prefetch_read(const void *p)
{

	__asm __volatile(".option push; .option arch, +zicbop\n"
	    "prefetch.r 0(%0); .option pop" :: "r"(p) : "memory");
}

static __inline void
riscv_prefetch_write(void *p)
{

	__asm __volatile(".option push; .option arch, +zicbop\n"
	    "prefetch.w 0(%0); .option pop" :: "r"(p) : "memory");
}

static __inline void
riscv_prefetch_instruction(vm_offset_t va)
{

	__asm __volatile(".option push; .option arch, +zicbop\n"
	    "prefetch.i 0(%0); .option pop" :: "r"(va) : "memory");
}

#endif	/* _RISCV_CBO_H_ */
