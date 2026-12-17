/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/efi.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/proc.h>
#include <sys/queue.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/pmap.h>
#include <vm/vm_extern.h>

#include <machine/cpu.h>
#include <machine/cpufunc.h>
#include <machine/md_var.h>
#include <machine/frame.h>
#include <machine/metadata.h>
#include <machine/setjmp.h>

int print_efirt_faults = 1;
u_long cnt_efirt_faults;

struct rtpage {
	SLIST_ENTRY(rtpage) link;
	pt_entry_t *table;
};

static SLIST_HEAD(, rtpage) rtpages = SLIST_HEAD_INITIALIZER(rtpages);
static pt_entry_t *rtroot;
static register_t rtsatp;

/* efirt serializes calls and pins the current thread. */
static register_t saved_satp, saved_sie;
static int saved_pf;
static jmp_buf *volatile fault_target;

void *
efi_phys_to_kva(vm_paddr_t pa)
{
	if (!PHYS_IN_DMAP(pa))
		return (NULL);
	return (PHYS_TO_DMAP(pa));
}

static pt_entry_t *
rt_table(void)
{
	struct rtpage *p;

	p = malloc(sizeof(*p), M_DEVBUF, M_WAITOK);
	p->table = contigmalloc(PAGE_SIZE, M_DEVBUF, M_WAITOK | M_ZERO,
	    0, ~0UL, PAGE_SIZE, 0);
	if (p->table == NULL) {
		free(p, M_DEVBUF);
		return (NULL);
	}
	SLIST_INSERT_HEAD(&rtpages, p, link);
	return (p->table);
}

void
efi_destroy_1t1_map(void)
{
	struct rtpage *p;

	while ((p = SLIST_FIRST(&rtpages)) != NULL) {
		SLIST_REMOVE_HEAD(&rtpages, link);
		contigfree(p->table, PAGE_SIZE, M_DEVBUF);
		free(p, M_DEVBUF);
	}
	rtroot = NULL;
	rtsatp = 0;
}

static bool
rt_enter_page(vm_paddr_t pa, pt_entry_t flags, int shift)
{
	pt_entry_t *table, *entry;

	table = rtroot;
	for (; shift > PAGE_SHIFT; shift -= 9) {
		entry = &table[(pa >> shift) & Ln_ADDR_MASK];
		if (*entry == 0) {
			table = rt_table();
			if (table == NULL)
				return (false);
			*entry = (atop(vtophys(table)) << PTE_PPN0_S) | PTE_V;
		} else {
			table = PHYS_TO_DMAP(ptoa(*entry >> PTE_PPN0_S));
		}
	}
	entry = &table[atop(pa) & Ln_ADDR_MASK];
	if (*entry != 0)
		return (false);
	*entry = (atop(pa) << PTE_PPN0_S) | flags;
	return (true);
}

bool
efi_create_1t1_map(struct efi_md *map, int ndesc, int descsz)
{
	struct efi_md *d;
	vm_paddr_t limit, pa, end;
	pt_entry_t flags;
	int i, shift;

	if (descsz < sizeof(*map))
		return (false);
	rtroot = rt_table();
	if (rtroot == NULL)
		return (false);
	/*
	 * Runtime MMIO may lie above the low half of Sv39. Use an extra
	 * level in the private firmware map only if a descriptor needs it
	 * and all harts support Sv48.
	 */
	shift = pmap_mode == PMAP_MODE_SV39 ? L1_SHIFT : L0_SHIFT;
	if (shift == L1_SHIFT && (mmu_caps & MMU_SV48) != 0) {
		limit = VM_MAX_USER_ADDRESS_SV39;
		for (i = 0, d = map; i < ndesc; i++,
		    d = efi_next_descriptor(d, descsz)) {
			if ((d->md_attr & EFI_MD_ATTR_RT) != 0 &&
			    (d->md_phys >= limit ||
			    d->md_pages > atop(limit - d->md_phys))) {
				shift = L0_SHIFT;
				break;
			}
		}
	}
	limit = shift == L1_SHIFT ? VM_MAX_USER_ADDRESS_SV39 :
	    VM_MAX_USER_ADDRESS_SV48;
	for (i = 0, d = map; i < ndesc; i++, d = efi_next_descriptor(d, descsz)) {
		if ((d->md_attr & EFI_MD_ATTR_RT) == 0)
			continue;
		pa = d->md_phys;
		if ((d->md_virt != pa && d->md_virt != 0) ||
		    (pa & PAGE_MASK) != 0 || pa >= limit ||
		    d->md_pages > atop(limit - pa)) {
			printf("EFI: invalid runtime range at %#lx\n", pa);
			goto fail;
		}
		flags = PTE_R | PTE_V | PTE_A;
		if ((d->md_attr & EFI_MD_ATTR_RO) == 0)
			flags |= PTE_W | PTE_D;
		if (d->md_type == EFI_MD_TYPE_RT_CODE &&
		    (d->md_attr & EFI_MD_ATTR_XP) == 0)
			flags |= PTE_X;
		flags |= pmap_memattr_bits((d->md_attr & EFI_MD_ATTR_WB) ?
		    VM_MEMATTR_DEFAULT : VM_MEMATTR_DEVICE);
		end = pa + ptoa(d->md_pages);
		for (; pa < end; pa += PAGE_SIZE)
			if (!rt_enter_page(pa, flags, shift))
				goto fail;
	}
	rtsatp = (shift == L1_SHIFT ? SATP_MODE_SV39 : SATP_MODE_SV48) |
	    atop(vtophys(rtroot));
	return (true);
fail:
	efi_destroy_1t1_map();
	return (false);
}

int
efi_arch_enter(void)
{
	CRITICAL_ASSERT(curthread);
	if (rtroot == NULL)
		return (ENXIO);
	saved_pf = vm_fault_disable_pagefaults();
	saved_sie = intr_disable();
	saved_satp = csr_read(satp);
	if (pmap_mode == PMAP_MODE_SV39 &&
	    (rtsatp & SATP_MODE_M) == SATP_MODE_SV48) {
		/* The top Sv48 slot covers the entire Sv39 kernel range. */
		rtroot[Ln_ENTRIES - 1] =
		    ((kernel_pmap->pm_satp & SATP_PPN_M) << PTE_PPN0_S) |
		    PTE_V;
	} else {
		/* The kernel part of the root table may grow after boot. */
		memcpy(&rtroot[Ln_ENTRIES / 2],
		    &kernel_pmap->pm_top[Ln_ENTRIES / 2], PAGE_SIZE / 2);
	}
	sfence_vma();
	csr_write(satp, rtsatp);
	sfence_vma();
	return (0);
}

void
efi_arch_leave(void)
{
	csr_write(satp, saved_satp);
	sfence_vma();
	intr_restore(saved_sie);
	vm_fault_enable_pagefaults(saved_pf);
}

bool
riscv_efi_fault(struct trapframe *tf)
{
	if (fault_target == NULL || tf->tf_sepc >= VM_MIN_KERNEL_ADDRESS)
		return (false);
	cnt_efirt_faults++;
	if (print_efirt_faults > 1 ||
	    (print_efirt_faults == 1 && cnt_efirt_faults == 1))
		printf("EFI runtime fault %lu at %#lx, address %#lx\n",
		    tf->tf_scause, tf->tf_sepc, tf->tf_stval);
	tf->tf_a[0] = (register_t)fault_target;
	tf->tf_a[1] = EFAULT;
	tf->tf_sepc = (register_t)longjmp;
	return (true);
}

int
efi_rt_arch_call(struct efirt_callinfo *ec)
{
	typedef register_t (*rtfunc_t)(register_t, register_t, register_t,
	    register_t, register_t);
	jmp_buf jb;
	int error;

	if (ec->ec_argcnt > 5)
		return (EINVAL);
	error = setjmp(jb);
	if (error == 0) {
		fault_target = &jb;
		ec->ec_efi_status = ((rtfunc_t)ec->ec_fptr)(ec->ec_arg1,
		    ec->ec_arg2, ec->ec_arg3, ec->ec_arg4, ec->ec_arg5);
	}
	fault_target = NULL;
	return (error);
}
