/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/pmc.h>
#include <sys/pmckern.h>
#include <sys/proc.h>

#include <vm/vm.h>
#include <vm/pmap.h>

#include <machine/cpu.h>
#include <machine/cpufunc.h>
#include <machine/frame.h>
#include <machine/intr.h>
#include <machine/md_var.h>
#include <machine/sbi.h>
#include <machine/stack.h>
#include <machine/thead.h>
#include <machine/vmparam.h>

/* SBI performance monitoring extension, RV64. */
#define	SBI_PMU			0x504d55
#define	PMU_NUM			0
#define	PMU_INFO		1
#define	PMU_MATCH		2
#define	PMU_START		3
#define	 PMU_SET_VALUE		(1UL << 0)
#define	PMU_STOP		4
#define	 PMU_RESET		(1UL << 0)
#define	PMU_FW_READ		5
#define	PMU_EVENT_INFO		8
#define	PMU_FW			(1UL << 63)
#define	PMU_EVENT_FW		0xf0000
#define	PMU_EVENT_RAW		0x20000
#define	PMU_MAX			64
#define	PMU_HARDWARE_MAX	32
#define	PMU_CYCLE		0
#define	PMU_INSTRET		2
#define	PMU_CSR_BASE		0xc00

struct rv_counter {
	u_int index;		/* SBI counter number, not the hwpmc row */
	u_int width;
	bool firmware;
};
struct rv_pmc {
	struct pmc_hw hw;
	uint64_t value;
	uint64_t initial;
	bool active;
};
static struct rv_counter rv_ctrs[PMU_MAX];
static struct rv_pmc *rv_cpu[MAXCPU];
static u_int rv_npmc;
static register_t rv_irq_mask;
/* Modified on the owning hart with local interrupts disabled. */
static uint64_t rv_sampling[MAXCPU];

static uint64_t
rv_csr_read(u_int index)
{
	/* The CSR number in a RISC-V instruction is an immediate. */
#define	READ_CTR(n)	case n: return (rdhpmcounter(n))
	switch (index) {
	case PMU_CYCLE:
		return (rdcycle());
	case PMU_INSTRET:
		return (rdinstret());
	READ_CTR(3); READ_CTR(4); READ_CTR(5); READ_CTR(6); READ_CTR(7);
	READ_CTR(8); READ_CTR(9); READ_CTR(10); READ_CTR(11); READ_CTR(12);
	READ_CTR(13); READ_CTR(14); READ_CTR(15); READ_CTR(16); READ_CTR(17);
	READ_CTR(18); READ_CTR(19); READ_CTR(20); READ_CTR(21); READ_CTR(22);
	READ_CTR(23); READ_CTR(24); READ_CTR(25); READ_CTR(26); READ_CTR(27);
	READ_CTR(28); READ_CTR(29); READ_CTR(30); READ_CTR(31);
	default:
		panic("invalid HPM counter %u", index);
	}
#undef READ_CTR
}

/*
 * A virtual PMC starts in the context switch path, where no error can
 * be returned to its owner. Check the event at allocation time when
 * the firmware supports SBI PMU_EVENT_GET_INFO.
 */
static bool
rv_event_supported(uint32_t event, uint64_t data)
{
	struct {
		uint32_t event;
		uint32_t output;
		uint64_t data;
	} info __aligned(16) = { event, 0, data };
	struct sbi_ret ret;

	ret = SBI_CALL4(SBI_PMU, PMU_EVENT_INFO, vtophys(&info), 0, 1, 0);
	if (ret.error == SBI_ERR_NOT_SUPPORTED)
		return (true);
	return (ret.error == 0 && (info.output & 1) != 0);
}

static int
rv_allocate(int cpu, int ri, struct pmc *pm, const struct pmc_op_pmcallocate *a)
{
	const struct rv_counter *ctr = &rv_ctrs[ri];
	u_int event;

	if (a->pm_class != PMC_CLASS_RISCV ||
	    (a->pm_caps & ~RISCV_PMC_CAPS) != 0 ||
	    a->pm_ev < PMC_EV_RISCV_FIRST || a->pm_ev > PMC_EV_RISCV_LAST)
		return (EINVAL);
	/* Sscofpmf reports overflow only for programmable counters. */
	if (has_sscofpmf && ctr->index < 3 && PMC_IS_SAMPLING_MODE(a->pm_mode))
		return (EOPNOTSUPP);
	if (a->pm_ev == PMC_EV_RISCV_RAW) {
		if (ctr->firmware || ctr->index < 3 ||
		    a->pm_md.pm_riscv_raw >> 48)
			return (EINVAL);
		event = PMU_EVENT_RAW;
		pm->pm_md.pm_riscv.pm_riscv_raw = a->pm_md.pm_riscv_raw;
	} else if (a->pm_ev >= PMC_EV_RISCV_FW_MISALIGNED_LOAD) {
		if (!ctr->firmware || PMC_IS_SAMPLING_MODE(a->pm_mode))
			return (EINVAL);
		event = PMU_EVENT_FW + a->pm_ev - PMC_EV_RISCV_FW_MISALIGNED_LOAD;
	} else {
		if (ctr->firmware ||
		    (ctr->index == PMU_CYCLE) != (a->pm_ev == PMC_EV_RISCV_CPU_CYCLES) ||
		    (ctr->index == PMU_INSTRET) != (a->pm_ev == PMC_EV_RISCV_INSTRUCTIONS))
			return (EINVAL);
		event = a->pm_ev - PMC_EV_RISCV_FIRST + 1;
	}
	pm->pm_md.pm_riscv.pm_riscv_evsel = event;
	if (event != PMU_EVENT_RAW)
		pm->pm_md.pm_riscv.pm_riscv_raw = 0;
	if (ctr->index >= 3 && !rv_event_supported(event,
	    pm->pm_md.pm_riscv.pm_riscv_raw))
		return (EOPNOTSUPP);
	return (0);
}

static int
rv_config(int cpu, int ri, struct pmc *pm)
{
	struct rv_pmc *p = &rv_cpu[cpu][ri];

	MPASS(pm == NULL || p->hw.phw_pmc == NULL);
	p->hw.phw_pmc = pm;
	return (0);
}

static int
rv_get_config(int cpu, int ri, struct pmc **pm)
{
	*pm = rv_cpu[cpu][ri].hw.phw_pmc;
	return (0);
}

static int
rv_read(int cpu, int ri, struct pmc *pm, pmc_value_t *val)
{
	const struct rv_counter *ctr = &rv_ctrs[ri];
	struct rv_pmc *p = &rv_cpu[cpu][ri];
	struct sbi_ret ret;
	uint64_t v;

	if (!p->active) {
		*val = p->value;
		return (0);
	}
	if (ctr->firmware) {
		ret = SBI_CALL1(SBI_PMU, PMU_FW_READ, ctr->index);
		if (ret.error != 0)
			return (EIO);
		v = ret.value;
	} else
		v = rv_csr_read(ctr->index);
	if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
		v = -v & (UINT64_MAX >> (64 - ctr->width));
		/*
		 * A context switch may precede the overflow interrupt.
		 * Leave the next sample due, not a wrapped reload count.
		 */
		if (v == 0 || v > pm->pm_sc.pm_reloadcount)
			v = 1;
	} else if (ctr->index < 3)
		v = p->value + (v - p->initial);
	*val = v & (UINT64_MAX >> (64 - ctr->width));
	return (0);
}

static void
rv_disarm(int cpu, u_int index)
{
	rv_sampling[cpu] &= ~(1UL << index);
	if (rv_sampling[cpu] == 0) {
		csr_clear(sie, rv_irq_mask);
		csr_clear(sip, rv_irq_mask);
	}
}

static int
rv_start(int cpu, int ri, struct pmc *pm)
{
	const struct rv_counter *ctr = &rv_ctrs[ri];
	struct rv_pmc *p = &rv_cpu[cpu][ri];
	struct sbi_ret ret;
	register_t s;
	uint64_t v;
	bool sampling;

	sampling = PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm));
	if (ctr->index < 3 && !sampling) {
		/* Count deltas without modifying the free-running counters. */
		p->initial = rv_csr_read(ctr->index);
		p->active = true;
		return (0);
	}
	s = intr_disable();
	if (ctr->index < 3) {
		ret = SBI_CALL3(SBI_PMU, PMU_STOP, ctr->index, 1, 0);
		if (ret.error != 0) {
			intr_restore(s);
			return (EIO);
		}
		p->initial = rv_csr_read(ctr->index);
	}
	ret = SBI_CALL5(SBI_PMU, PMU_MATCH, ctr->index, 1, 0,
	    pm->pm_md.pm_riscv.pm_riscv_evsel,
	    pm->pm_md.pm_riscv.pm_riscv_raw);
	if (ret.error != 0 || ret.value != ctr->index) {
		if (ctr->index < 3)
			SBI_CALL4(SBI_PMU, PMU_START, ctr->index, 1, 0, 0);
		intr_restore(s);
		return (EOPNOTSUPP);
	}
	v = sampling ? -p->value : p->value;
	ret = SBI_CALL4(SBI_PMU, PMU_START, ctr->index, 1, PMU_SET_VALUE, v);
	if (ret.error != 0) {
		SBI_CALL3(SBI_PMU, PMU_STOP, ctr->index, 1, PMU_RESET);
		if (ctr->index < 3)
			SBI_CALL4(SBI_PMU, PMU_START, ctr->index, 1,
			    PMU_SET_VALUE, p->initial);
		intr_restore(s);
		return (EIO);
	}
	p->active = true;
	if (sampling) {
		rv_sampling[cpu] |= 1UL << ctr->index;
		csr_set(sie, rv_irq_mask);
	}
	intr_restore(s);
	return (0);
}

static int
rv_stop(int cpu, int ri, struct pmc *pm)
{
	const struct rv_counter *ctr = &rv_ctrs[ri];
	struct rv_pmc *p = &rv_cpu[cpu][ri];
	struct sbi_ret ret;
	register_t s;
	int error;

	s = intr_disable();
	if (!p->active) {
		intr_restore(s);
		return (0);
	}
	if (PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
		rv_disarm(cpu, ctr->index);
	/* Firmware counters must be read before resetting their mapping. */
	error = 0;
	if (ctr->firmware)
		error = rv_read(cpu, ri, pm, &p->value);
	if (ctr->index >= 3 || PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
		ret = SBI_CALL3(SBI_PMU, PMU_STOP, ctr->index, 1, PMU_RESET);
		if (ret.error != 0)
			error = EIO;
	}
	if (!ctr->firmware) {
		/* Retain the actual elapsed count even after an overflow. */
		if (ctr->index < 3 && PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm)))
			p->initial += p->value + rv_csr_read(ctr->index);
		(void)rv_read(cpu, ri, pm, &p->value);
		if (ctr->index < 3 && PMC_IS_SAMPLING_MODE(PMC_TO_MODE(pm))) {
			ret = SBI_CALL4(SBI_PMU, PMU_START, ctr->index, 1,
			    PMU_SET_VALUE, p->initial);
			if (ret.error != 0)
				error = EIO;
		}
	}
	p->active = false;
	intr_restore(s);
	return (error);
}

static int
rv_write(int cpu, int ri, struct pmc *pm, pmc_value_t v)
{
	struct rv_pmc *p = &rv_cpu[cpu][ri];
	bool active = p->active;

	if (active && rv_stop(cpu, ri, pm) != 0)
		return (EIO);
	p->value = v;
	return (active ? rv_start(cpu, ri, pm) : 0);
}

static int
rv_release(int cpu, int ri, struct pmc *pm)
{
	return (0);
}

static int
rv_describe(int cpu, int ri, struct pmc_info *pi, struct pmc **pm)
{
	struct pmc_hw *hw = &rv_cpu[cpu][ri].hw;

	snprintf(pi->pm_name, sizeof(pi->pm_name), "RISCV-%s%u",
	    rv_ctrs[ri].firmware ? "FW" : "HPM", rv_ctrs[ri].index);
	pi->pm_class = PMC_CLASS_RISCV;
	pi->pm_enabled = (hw->phw_state & PMC_PHW_FLAG_IS_ENABLED) != 0;
	*pm = pi->pm_enabled ? hw->phw_pmc : NULL;
	return (0);
}

static int
rv_intr(struct trapframe *tf)
{
	u_int cpu = curcpu;
	struct pmc *pm;
	struct rv_pmc *p;
	uint64_t active, overflow, bit;
	u_int i, index;
	int error;

	/* Stop all samplers before acknowledging the shared overflow bit. */
	active = rv_sampling[cpu];
	if (active != 0)
		SBI_CALL3(SBI_PMU, PMU_STOP, 0, active, 0);
	if (has_sscofpmf)
		overflow = csr_read(0xda0) & active;	/* scountovf */
	else
		overflow = csr_read(0x5c5) & active;	/* scounterof */
	csr_clear(sip, rv_irq_mask);
	for (i = 0; i < rv_npmc; i++) {
		index = rv_ctrs[i].index;
		bit = 1UL << index;
		if ((active & bit) == 0)
			continue;
		p = &rv_cpu[cpu][i];
		pm = p->hw.phw_pmc;
		if ((overflow & bit) == 0) {
			error = SBI_CALL4(SBI_PMU, PMU_START, index, 1, 0, 0).error;
		} else {
			if (index < 3)
				p->initial += p->value + rv_csr_read(index);
			error = pm->pm_state == PMC_STATE_RUNNING ?
			    pmc_process_interrupt(PMC_HR, pm, tf) : EINVAL;
			p->value = pm->pm_sc.pm_reloadcount;
			if (error == 0)
				error = SBI_CALL4(SBI_PMU, PMU_START, index,
				    1, PMU_SET_VALUE, -p->value).error;
		}
		if (error != 0) {
			rv_disarm(cpu, index);
			p->active = false;
			if (index < 3)
				SBI_CALL4(SBI_PMU, PMU_START, index, 1,
				    PMU_SET_VALUE, p->initial);
			else
				SBI_CALL3(SBI_PMU, PMU_STOP, index, 1, PMU_RESET);
		}
	}
	if (overflow != 0)
		counter_u64_add(pmc_stats.pm_intr_processed, 1);
	else
		counter_u64_add(pmc_stats.pm_intr_ignored, 1);
	return (overflow != 0);
}

static int
rv_init_cpu(struct pmc_mdep *md, int cpu)
{
	struct pmc_hw *hw;
	int i, base;

	base = md->pmd_classdep[PMC_MDEP_CLASS_INDEX_RISCV].pcd_ri;
	rv_cpu[cpu] = malloc(rv_npmc * sizeof(struct rv_pmc), M_PMC,
	    M_WAITOK | M_ZERO);
	for (i = 0; i < rv_npmc; i++) {
		hw = &rv_cpu[cpu][i].hw;
		hw->phw_state = PMC_PHW_FLAG_IS_ENABLED |
		    PMC_PHW_CPU_TO_STATE(cpu) | PMC_PHW_INDEX_TO_STATE(i);
		pmc_pcpu[cpu]->pc_hwpmcs[base + i] = hw;
	}
	return (0);
}

static int
rv_fini_cpu(struct pmc_mdep *md, int cpu)
{
	csr_clear(sie, rv_irq_mask);
	rv_sampling[cpu] = 0;
	free(rv_cpu[cpu], M_PMC);
	rv_cpu[cpu] = NULL;
	return (0);
}

struct pmc_mdep *
pmc_md_initialize(void)
{
	struct pmc_mdep *md;
	struct pmc_classdep *pcd;
	struct sbi_ret ret;
	struct rv_counter *ctr;
	int i, count;

	if (has_sscofpmf)
		rv_irq_mask = 1UL << IRQ_COUNTER_OVERFLOW;
	else if (mvendorid == MVENDORID_THEAD && marchid == 0 && mimpid == 0)
		rv_irq_mask = 1UL << THEAD_PMU_IRQ;
	else
		return (NULL);
	if (sbi_probe_extension(SBI_PMU) <= 0)
		return (NULL);
	ret = SBI_CALL0(SBI_PMU, PMU_NUM);
	if (ret.error != 0 || ret.value <= 0 || ret.value > PMU_MAX)
		return (NULL);
	count = ret.value;
	rv_npmc = 0;
	for (i = 0; i < count; i++) {
		ret = SBI_CALL1(SBI_PMU, PMU_INFO, i);
		if (ret.error != 0)
			continue;
		ctr = &rv_ctrs[rv_npmc];
		ctr->index = i;
		ctr->firmware = (ret.value & PMU_FW) != 0;
		ctr->width = ctr->firmware ? 64 : ((ret.value >> 12) & 63) + 1;
		if (!ctr->firmware && (i == 1 || i >= PMU_HARDWARE_MAX ||
		    (ret.value & 0xfff) != PMU_CSR_BASE + i))
			continue;
		rv_npmc++;
	}
	if (rv_npmc == 0)
		return (NULL);

	snprintf(pmc_cpuid, sizeof(pmc_cpuid), "%lx-%lx-%lx",
	    mvendorid, marchid, mimpid);
	md = pmc_mdep_alloc(1);
	md->pmd_cputype = PMC_CPU_RISCV_SBI;
	md->pmd_intr = rv_intr;
	pcd = &md->pmd_classdep[PMC_MDEP_CLASS_INDEX_RISCV];
	pcd->pcd_class = PMC_CLASS_RISCV;
	pcd->pcd_caps = RISCV_PMC_CAPS;
	pcd->pcd_num = rv_npmc;
	pcd->pcd_width = 64;
	pcd->pcd_ri = md->pmd_npmc;
	pcd->pcd_allocate_pmc = rv_allocate;
	pcd->pcd_config_pmc = rv_config;
	pcd->pcd_get_config = rv_get_config;
	pcd->pcd_read_pmc = rv_read;
	pcd->pcd_write_pmc = rv_write;
	pcd->pcd_start_pmc = rv_start;
	pcd->pcd_stop_pmc = rv_stop;
	pcd->pcd_release_pmc = rv_release;
	pcd->pcd_describe = rv_describe;
	pcd->pcd_pcpu_init = rv_init_cpu;
	pcd->pcd_pcpu_fini = rv_fini_cpu;
	md->pmd_npmc += rv_npmc;
	return (md);
}

void
pmc_md_finalize(struct pmc_mdep *md)
{
	rv_npmc = 0;
}

int
pmc_save_kernel_callchain(uintptr_t *cc, int max, struct trapframe *tf)
{
	struct unwind_state state;
	int n;

	state.pc = tf->tf_sepc;
	state.fp = tf->tf_s[0];
	state.sp = tf->tf_sp;
	for (n = 0; n < max && INKERNEL(state.pc);) {
		cc[n++] = state.pc;
		if (!unwind_frame(curthread, &state))
			break;
	}
	return (n);
}

int
pmc_save_user_callchain(uintptr_t *cc, int max, struct trapframe *tf)
{
	uintptr_t pair[2], fp, pc;
	int n;

	fp = tf->tf_s[0];
	pc = tf->tf_sepc;
	for (n = 0; n < max && pc < VM_MAXUSER_ADDRESS;) {
		cc[n++] = pc;
		if (!__is_aligned(fp, sizeof(fp)) || fp < sizeof(pair) ||
		    copyin((void *)(fp - sizeof(pair)), pair, sizeof(pair)) != 0 ||
		    pair[0] <= fp)
			break;
		fp = pair[0];
		pc = pair[1];
	}
	return (n);
}
