/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K3 APBS PLLs. The output dividers share SWCR2 with the PLL. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>
#include <dev/syscon/syscon.h>
#include <dt-bindings/clock/spacemit,k3-clocks.h>

#include "syscon_if.h"
#include "k3_ccu.h"

#define	PLL_REF_HZ		24000000U
#define	PLL_SWCR1		0x00
#define	 PLL_CFG		0x0b000000U
#define	 PLL_INT_SHIFT		16
#define	 PLL_FRAC_BITS		22
#define	 PLL_FRAC_HI_MASK	0x3fffU
#define	PLL_SWCR2		0x04
#define	 PLL_FRAC_LO_BITS	8
#define	 PLL_FRAC_LO_SHIFT	8
#define	 PLL_FRAC_LO_MASK	(0xffU << PLL_FRAC_LO_SHIFT)
#define	 PLL_ENABLE		(1U << 16)
#define	PLL_SWCR3		0x08
#define	 PLL_TUNE_BASE		0xa0450000U
#define	 PLL_DOUBLE		(1U << 20)
#define	 PLL_DOUBLE_MIN_HZ	2000000000U
#define	MPMU_POSR		0x10
#define	 POSR_PLL_LOCK(id)	(1U << (24 + (id)))
#define	PLL_LOCK_US		3000
#define	PLL_POLL_US		5

struct k3_pll_rate {
	uint32_t hz;
	uint8_t tune;
};

struct k3_pll {
	struct syscon *syscon;
	const struct k3_pll_rate *rates;
	u_int nrates;
	u_int reg;
	uint32_t lock;
};

struct k3_pll_config {
	uint32_t swcr1;
	uint32_t fraction;
	uint32_t swcr3;
};

/* Tuning codes for the supported cluster operating points. */
#define	K3_MHZ(n)	((n) * 1000000U)
static const struct k3_pll_rate cluster_rates[] = {
	{ K3_MHZ(1050), 0x80 }, { K3_MHZ(1100), 0x81 }, { K3_MHZ(1150), 0x81 },
	{ K3_MHZ(1200), 0x81 }, { K3_MHZ(1250), 0x81 }, { K3_MHZ(1300), 0x82 },
	{ K3_MHZ(1350), 0x82 }, { K3_MHZ(1400), 0x82 }, { K3_MHZ(1450), 0x83 },
	{ K3_MHZ(1500), 0x83 }, { K3_MHZ(1550), 0x83 }, { K3_MHZ(1600), 0x84 },
	{ K3_MHZ(1650), 0x84 }, { K3_MHZ(1700), 0x84 }, { K3_MHZ(1750), 0x85 },
	{ K3_MHZ(1800), 0x85 }, { K3_MHZ(1850), 0x85 }, { K3_MHZ(1900), 0x86 },
	{ K3_MHZ(1950), 0x86 }, { K3_MHZ(2000), 0x86 }, { K3_MHZ(2050), 0x86 },
	{ K3_MHZ(2100), 0x87 }, { K3_MHZ(2150), 0x87 }, { K3_MHZ(2200), 0x87 },
	{ K3_MHZ(2250), 0x88 }, { K3_MHZ(2300), 0x88 }, { K3_MHZ(2350), 0x88 },
	{ K3_MHZ(2400), 0x89 }
};
static const struct k3_pll_rate fixed_rates[] = {
	[CLK_PLL1] = { 2457600000U, 0x89 },
	[CLK_PLL2] = { K3_MHZ(3000), 0x8c },
	[CLK_PLL6] = { K3_MHZ(3200), 0x8e },
	[CLK_PLL7] = { K3_MHZ(2800), 0x8b }
};

static void
k3_pll_encode(const struct k3_pll_rate *rate, struct k3_pll_config *cfg)
{
	uint64_t ratio;
	uint32_t ref;

	/* The 22 fractional bits are split across SWCR1 and SWCR2. */
	ref = PLL_REF_HZ;
	cfg->swcr3 = PLL_TUNE_BASE | (rate->tune << 8) | rate->tune;
	if (rate->hz >= PLL_DOUBLE_MIN_HZ) {
		cfg->swcr3 |= PLL_DOUBLE;
		ref *= 2;
	}
	ratio = (((uint64_t)rate->hz << PLL_FRAC_BITS) + ref / 2) / ref;
	cfg->swcr1 = PLL_CFG | ((ratio >> PLL_FRAC_BITS) << PLL_INT_SHIFT) |
	    ((ratio >> PLL_FRAC_LO_BITS) & PLL_FRAC_HI_MASK);
	cfg->fraction = (ratio << PLL_FRAC_LO_SHIFT) & PLL_FRAC_LO_MASK;
}

static void
k3_pll_read(struct k3_pll *pll, struct k3_pll_config *cfg)
{

	cfg->swcr1 = SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR1);
	cfg->fraction = SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR2) &
	    PLL_FRAC_LO_MASK;
	cfg->swcr3 = SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR3);
}

static int
k3_pll_write(struct k3_pll *pll, const struct k3_pll_config *cfg)
{
	struct k3_pll_config check;
	int error;

	error = SYSCON_WRITE_4(pll->syscon, pll->reg + PLL_SWCR1, cfg->swcr1);
	if (error == 0)
		error = SYSCON_WRITE_4(pll->syscon, pll->reg + PLL_SWCR3,
		    cfg->swcr3);
	if (error == 0)
		error = SYSCON_MODIFY_4(pll->syscon, pll->reg + PLL_SWCR2,
		    PLL_FRAC_LO_MASK, cfg->fraction);
	if (error != 0)
		return (error);
	fence();
	k3_pll_read(pll, &check);
	return (memcmp(&check, cfg, sizeof(check)) == 0 ? 0 : EIO);
}

static int
k3_pll_init(struct clknode *clk, device_t dev)
{

	clknode_init_parent_idx(clk, 0);
	return (0);
}

static int
k3_pll_recalc(struct clknode *clk, uint64_t *freq)
{
	struct k3_pll *pll = clknode_get_softc(clk);
	struct k3_pll_config cfg, cur;
	u_int i;

	k3_pll_read(pll, &cur);
	for (i = 0; i < pll->nrates; i++) {
		k3_pll_encode(&pll->rates[i], &cfg);
		if (memcmp(&cur, &cfg, sizeof(cur)) == 0) {
			*freq = *freq * pll->rates[i].hz / PLL_REF_HZ;
			return (0);
		}
	}
	/* Do not overwrite an unrecognized firmware configuration. */
	*freq = 0;
	return (0);
}

static int
k3_pll_set_freq(struct clknode *clk, uint64_t fin, uint64_t *freq, int flags,
    int *done)
{
	struct k3_pll *pll = clknode_get_softc(clk);
	const struct k3_pll_rate *best;
	struct k3_pll_config old, cfg;
	uint64_t delta, diff, rate;
	u_int i;
	int error;

	*done = 1;
	if (fin != PLL_REF_HZ || *freq == 0)
		return (EINVAL);
	best = NULL;
	delta = UINT64_MAX;
	for (i = 0; i < pll->nrates; i++) {
		rate = pll->rates[i].hz;
		if ((rate > *freq && !(flags & CLK_SET_ROUND_UP)) ||
		    (rate < *freq && !(flags & CLK_SET_ROUND_DOWN)))
			continue;
		diff = clk_freq_diff(rate, *freq);
		if (diff < delta) {
			delta = diff;
			best = &pll->rates[i];
		}
	}
	if (best == NULL)
		return (ERANGE);
	*freq = best->hz;
	if (flags & CLK_SET_DRYRUN)
		return (0);
	k3_pll_read(pll, &old);
	k3_pll_encode(best, &cfg);
	if (memcmp(&old, &cfg, sizeof(old)) == 0)
		return (0);
	if ((SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR2) &
	    PLL_ENABLE) != 0)
		return (EBUSY);
	error = k3_pll_write(pll, &cfg);
	if (error != 0)
		(void)k3_pll_write(pll, &old);
	return (error);
}

static int
k3_pll_get_gate(struct clknode *clk, bool *on)
{
	struct k3_pll *pll = clknode_get_softc(clk);
	struct syscon *mpmu;
	int error;

	*on = false;
	if ((SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR2) &
	    PLL_ENABLE) == 0)
		return (0);
	error = syscon_get_by_ofw_property(clknode_get_device(clk), 0,
	    "spacemit,mpmu", &mpmu);
	if (error != 0)
		return (error);
	*on = (SYSCON_READ_4(mpmu, MPMU_POSR) & pll->lock) != 0;
	return (0);
}

static int
k3_pll_gate(struct clknode *clk, bool on)
{
	struct k3_pll *pll = clknode_get_softc(clk);
	struct syscon *mpmu;
	uint64_t rate;
	bool enabled;
	u_int elapsed;
	int error;

	if (!on)
		return (SYSCON_MODIFY_4(pll->syscon, pll->reg + PLL_SWCR2,
		    PLL_ENABLE, 0));
	enabled = (SYSCON_READ_4(pll->syscon, pll->reg + PLL_SWCR2) &
	    PLL_ENABLE) != 0;
	/* The MPMU attaches after the PLL provider and owns the lock bits. */
	error = syscon_get_by_ofw_property(clknode_get_device(clk), 0,
	    "spacemit,mpmu", &mpmu);
	if (error != 0)
		return (error);
	if (!enabled) {
		rate = PLL_REF_HZ;
		k3_pll_recalc(clk, &rate);
		if (rate == 0)
			return (ENXIO);
		error = SYSCON_MODIFY_4(pll->syscon, pll->reg + PLL_SWCR2,
		    PLL_ENABLE, PLL_ENABLE);
		if (error != 0)
			return (error);
		fence();
	}
	for (elapsed = 0; elapsed < PLL_LOCK_US; elapsed += PLL_POLL_US) {
		if ((SYSCON_READ_4(mpmu, MPMU_POSR) & pll->lock) != 0)
			return (0);
		DELAY(PLL_POLL_US);
	}
	if (!enabled)
		(void)SYSCON_MODIFY_4(pll->syscon, pll->reg + PLL_SWCR2,
		    PLL_ENABLE, 0);
	return (ETIMEDOUT);
}

static clknode_method_t k3_pll_methods[] = {
	CLKNODEMETHOD(clknode_init,		k3_pll_init),
	CLKNODEMETHOD(clknode_recalc_freq,	k3_pll_recalc),
	CLKNODEMETHOD(clknode_set_freq,		k3_pll_set_freq),
	CLKNODEMETHOD(clknode_set_gate,		k3_pll_gate),
	CLKNODEMETHOD(clknode_get_gate,		k3_pll_get_gate),
	CLKNODEMETHOD_END
};
DEFINE_CLASS_1(k3_pll, k3_pll_class, k3_pll_methods, sizeof(struct k3_pll),
    clknode_class);

void
k3_pll_register(struct clkdom *domain, struct syscon *syscon, int id,
    const char *name, const char *osc, u_int swcr2)
{
	struct clknode_init_def def = {
		.id = id, .name = name, .parent_names = &osc, .parent_cnt = 1
	};
	struct k3_pll *pll;
	struct clknode *clk;

	if ((SYSCON_READ_4(syscon, swcr2) & PLL_ENABLE) != 0)
		def.flags |= CLK_NODE_CANNOT_STOP;
	clk = clknode_create(domain, &k3_pll_class, &def);
	if (clk == NULL)
		panic("Cannot create K3 PLL %s", name);
	pll = clknode_get_softc(clk);
	pll->syscon = syscon;
	pll->reg = swcr2 - PLL_SWCR2;
	pll->lock = POSR_PLL_LOCK(id);
	switch (id) {
	case CLK_PLL3:
	case CLK_PLL4:
	case CLK_PLL5:
	case CLK_PLL8:
		pll->rates = cluster_rates;
		pll->nrates = nitems(cluster_rates);
		if (id == CLK_PLL5 || id == CLK_PLL8) {
			while (pll->rates[pll->nrates - 1].hz > K3_MHZ(2000))
				pll->nrates--;
		}
		break;
	default:
		pll->rates = &fixed_rates[id];
		pll->nrates = 1;
		break;
	}
	if (clknode_register(domain, clk) == NULL)
		panic("Cannot register K3 PLL %s", name);
}
