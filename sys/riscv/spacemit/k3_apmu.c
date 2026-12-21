/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/*
 * K3 peripheral clock providers.  The reset controller and peripheral
 * drivers use the same syscon lock as the clock gates.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/sysctl.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/syscon/syscon.h>
#include <dev/syscon/syscon_generic.h>
#include <dt-bindings/clock/spacemit,k3-clocks.h>

#include "hwreset_if.h"
#include "syscon_if.h"
#include "k3_ccu.h"
#include "k3_pcie.h"
#include "k3_power.h"

struct k3_ccu {
	struct syscon_generic_softc syscon;
	struct clkdom *domain;
	enum k3_unit unit;
};

/* DDN output = input * multiplier / (prescale * divisor). */
struct k3_ddn {
	uint8_t mult_shift;
	uint8_t mult_width;
	uint8_t div_shift;
	uint8_t div_width;
	uint8_t prescale;
};

struct k3_clk {
	struct syscon *syscon;
	const struct k3_ddn *ddn;
	uint32_t gate;
	uint32_t fc;
	uint32_t reset_mask;
	uint32_t reset_asserted;
	uint32_t busy_mask;
	uint16_t reg;
	uint16_t mult;
	uint16_t div;
	uint8_t div_shift;
	uint8_t div_width;
	uint8_t mux_shift;
	uint8_t mux_mask;
	uint8_t div_inputs;
	uint8_t pending_div;
	bool system;
	bool referenced;
	bool inverted;
};

static void
k3_syscon_lock(device_t dev)
{
	struct k3_ccu *sc;

	sc = device_get_softc(dev);
	mtx_lock_spin(&sc->syscon.mtx);
}

static void
k3_syscon_unlock(device_t dev)
{
	struct k3_ccu *sc;

	sc = device_get_softc(dev);
	mtx_unlock_spin(&sc->syscon.mtx);
}

enum k3_unit
k3_ccu_unit(device_t dev)
{
	struct k3_ccu *sc = device_get_softc(dev);

	return (sc->unit);
}

#define	APBC_SOURCE_SHIFT	4
#define	APBC_RESET		(1U << 2)
#define	APBC_RTC_CLK_RST	0x028
#define	APBC_RTC_POWER		(1U << 7)
#define	APBC_ONEWIRE_CLK_RST	0x048
#define	APBC_DRO_CLK_RST	0x058
#define	APBC_IR0_CLK_RST	0x05c
#define	APBC_IR1_CLK_RST	0x01c
#define	APBC_TSEN_CLK_RST	0x06c
#define	APBC_IPC_CLK_RST	0x090
#define	APBC_SSP_BCLK_SHIFT	3
#define	APBC_SSPA5_CLK_RST	0x164
#define	APMU_UFS_CLK_RES_CTRL	0x268
#define	APMU_CSI_CCIC2_CTRL	0x024
#define	APMU_ISP_CTRL		0x038
#define	APMU_CCIC_CTRL		0x050
#define	APMU_ISIM_VCLK_CTRL	0x3f8
#define	APMU_ISIM_STRIDE	8
#define	APMU_ISIM_PORTS		4
#define	APMU_ESPI_CLK_CTRL	0x240
#define	APMU_ESPI_INTERNAL	(1U << 7)
#define	APMU_ESPI_SCLK_GATE	(1U << 3)
#define	APMU_TOP_DCLK_CTRL	0x158
#define	APMU_UCIE_CTRL		0x11c
#define	APMU_RCPU_CLK_CTRL	0x14c
#define	APMU_D1P_GATE_CTRL	0x040
#define	APMU_CCI550_CLK_CTRL	0x300
#define	APMU_CPU_C0_CLK_CTRL	0x38c
#define	APMU_CPU_C1_CLK_CTRL	0x390
#define	APMU_CPU_C2_CLK_CTRL	0x394
#define	APMU_CPU_C3_CLK_CTRL	0x208
#define	APMU_CPU_C1_PLL3	(1U << 13)
#define	APMU_CORE_FC		(1U << 12)
#define	APMU_CPU_DIV_INPUTS	4
#define	APMU_SDH0_CLK_RES_CTRL	0x054
#define	APMU_SDH1_CLK_RES_CTRL	0x058
#define	APMU_SDH2_CLK_RES_CTRL	0x0e0
#define	APMU_SDH_FC		(1U << 11)
#define	APMU_SDH_SOURCE_MASK	0x7U
#define	APMU_QSPI_CLK_RES_CTRL	0x60
#define	APMU_DMA_CLK_RES_CTRL	0x64
#define	APMU_QSPI_FC		(1U << 12)
#define	APMU_AES_CLK_RES_CTRL	0x68
#define	APMU_AES_WTM_RESET_N	(1U << 4)
#define	APMU_DTC_CLK_RES_CTRL	0x0ac
#define	APMU_VPU_CLK_RES_CTRL	0x0a4
#define	APMU_PMUA_MC_CTRL	0x0e8
#define	K3_CLOCK_NAME_SIZE	32
#define	K3_PLL1_REG		0x104
#define	K3_PLL2_REG		0x11c
#define	K3_PLL3_REG		0x128
#define	K3_PLL4_REG		0x134
#define	K3_PLL5_REG		0x140
#define	K3_PLL6_REG		0x14c
#define	K3_PLL7_REG		0x15c
#define	K3_PLL8_REG		0x184
#define	K3_MPMU_ACGR		0x1024
#define	K3_MPMU_APBCSCR		0x1050
#define	K3_MPMU_SUCCR		0x14
#define	K3_MPMU_SUCCR1		0x10b0
#define	K3_MPMU_WDTPCR		0x200
#define	K3_MPMU_RIPCCR		0x210
#define	K3_MPMU_FCCR		0x008
#define	K3_MPMU_ISCCR0		0x040
#define	K3_MPMU_ISCCR1		0x044
#define	K3_MPMU_I2S0_SYSCLK	0x1100
#define	K3_MPMU_I2S_CTRL	0x1114
#define	APMU_UFS_RESET_N	(1U << 0)
#define	APMU_UFS_FC		(1U << 8)
#define	APMU_UFS_SOURCE_MASK	0x7U
#define	APMU_QSPI_SOURCE_MASK	0x7U
#define	K3_CLK_CHANGE_POLLS	2000
#define	K3_CLK_CHANGE_POLL_US	5
#define	K3_APBC_SOURCE_WIDTH	3
#define	K3_APBC_SOURCE_MASK	((1U << K3_APBC_SOURCE_WIDTH) - 1)
#define	K3_APBC_PWM_COUNT	20
#define	APMU_EMAC_BUS_GATE	(1U << 0)
#define	APMU_EMAC_PTP_SHIFT	15

static int
k3_clk_init(struct clknode *clk, device_t dev)
{
	struct k3_clk *c = clknode_get_softc(clk);
	uint32_t idx;

	idx = 0;
	if (clknode_get_parents_num(clk) > 1)
		idx = (SYSCON_READ_4(c->syscon, c->reg) >> c->mux_shift) &
		    c->mux_mask;
	if (idx >= clknode_get_parents_num(clk))
		return (EINVAL);
	clknode_init_parent_idx(clk, idx);
	return (0);
}

static int
k3_clk_change(struct k3_clk *c, uint32_t val, uint32_t mask, uint32_t field)
{
	uint32_t v;
	int error, i;

	if ((val & c->fc) != 0)
		return (EBUSY);
	if ((val & mask) == field)
		return (0);
	if ((val & c->reset_mask) != c->reset_asserted)
		return (EBUSY);

	/* Latch the mux and divider together. */
	error = SYSCON_MODIFY_4(c->syscon, c->reg, mask, field);
	if (error != 0)
		return (error);
	fence();
	error = SYSCON_MODIFY_4(c->syscon, c->reg, c->fc, c->fc);
	if (error != 0)
		return (error);
	fence();
	for (i = 0; i < K3_CLK_CHANGE_POLLS; i++) {
		v = SYSCON_READ_4(c->syscon, c->reg);
		if ((v & c->fc) == 0)
			return ((v & mask) == field ? 0 : EIO);
		DELAY(K3_CLK_CHANGE_POLL_US);
	}
	return (ETIMEDOUT);
}

static int
k3_system_parent(struct clknode *clk)
{
	struct clknode *parent;
	bool on;
	int error;

	/*
	 * A system clock can run without any framework references.
	 * A temporarily enabled source could stop on its last release.
	 */
	for (parent = clknode_get_parent(clk);
	    parent != NULL && clknode_get_parents_num(parent) != 0;
	    parent = clknode_get_parent(parent)) {
		if ((clknode_get_flags(parent) & CLK_NODE_CANNOT_STOP) == 0)
			return (EBUSY);
		error = CLKNODE_GET_GATE(parent, &on);
		if (error != 0)
			return (error);
		if (!on)
			return (EBUSY);
	}
	return (0);
}

static int
k3_clk_mux(struct clknode *clk, int idx)
{
	struct k3_clk *c = clknode_get_softc(clk);
	uint32_t val, mask, field;
	int error;

	if (clknode_get_parents_num(clk) <= 1 || idx < 0 ||
	    idx >= clknode_get_parents_num(clk))
		return (EINVAL);
	val = SYSCON_READ_4(c->syscon, c->reg);
	mask = (uint32_t)c->mux_mask << c->mux_shift;
	field = (uint32_t)idx << c->mux_shift;
	if ((val & mask) != field) {
		/* The framework does not migrate active parent references. */
		if (c->referenced || (c->busy_mask != 0 &&
		    (val & c->busy_mask) == c->busy_mask))
			return (EBUSY);
		if (c->system ||
		    (clknode_get_flags(clk) & CLK_NODE_CANNOT_STOP) != 0) {
			error = k3_system_parent(clk);
			if (error != 0)
				return (error);
		}
	}
	/* A live SD or QSPI gate still holds a reference to its old parent. */
	if (c->fc != 0 && c->reset_mask == 0 && (val & c->gate) != 0 &&
	    (val & mask) != field)
		return (EBUSY);
	if (c->pending_div != 0) {
		mask |= ((1U << c->div_width) - 1) << c->div_shift;
		field |= (uint32_t)(c->pending_div - 1) << c->div_shift;
	}
	if (c->fc != 0)
		return (k3_clk_change(c, val, mask, field));
	if ((val & mask) == field)
		return (0);
	/* A peripheral must be gated or held in reset during reparenting. */
	if ((val & c->gate) != 0 && (c->reset_mask == 0 ||
	    (val & c->reset_mask) != c->reset_asserted))
		return (EBUSY);
	error = SYSCON_MODIFY_4(c->syscon, c->reg, mask, field);
	if (error != 0)
		return (error);
	fence();
	val = SYSCON_READ_4(c->syscon, c->reg);
	return ((val & mask) == field ? 0 : EIO);
}

static int
k3_ddn_set_freq(struct k3_clk *c, uint64_t fin, uint64_t *freq, int flags)
{
	const struct k3_ddn *ddn = c->ddn;
	uint64_t best, delta, diff, rate, scale, m, mult;
	uint32_t div_max, mult_max, div, mask, value;
	int error;

	if (fin == 0 || *freq == 0 || *freq > UINT32_MAX)
		return (ERANGE);
	div_max = (1U << ddn->div_width) - 1;
	mult_max = (1U << ddn->mult_width) - 1;
	best = value = 0;
	delta = UINT64_MAX;
	/* The closest rate for each divisor uses one of two multipliers. */
	for (div = 1; div <= div_max && delta != 0; div++) {
		scale = div * ddn->prescale;
		m = (*freq * scale) / fin;
		for (mult = MIN(m, mult_max); mult <= m + 1 && mult <= mult_max;
		    mult++) {
			rate = fin * mult / scale;
			if (rate == 0 ||
			    (rate > *freq && !(flags & CLK_SET_ROUND_UP)) ||
			    (rate < *freq && !(flags & CLK_SET_ROUND_DOWN)))
				continue;
			diff = rate > *freq ? rate - *freq : *freq - rate;
			if (diff < delta) {
				delta = diff;
				best = rate;
				value = (mult << ddn->mult_shift) |
				    (div << ddn->div_shift);
			}
		}
		if (m >= mult_max)
			break;
	}
	if (best == 0)
		return (ERANGE);
	*freq = best;
	if (flags & CLK_SET_DRYRUN)
		return (0);
	mask = (mult_max << ddn->mult_shift) | (div_max << ddn->div_shift);
	error = SYSCON_MODIFY_4(c->syscon, c->reg, mask, value);
	if (error != 0)
		return (error);
	fence();
	return ((SYSCON_READ_4(c->syscon, c->reg) & mask) == value ? 0 : EIO);
}

static int
k3_clk_set_freq(struct clknode *clk, uint64_t fin, uint64_t *freq, int flags,
    int *done)
{
	struct k3_clk *c = clknode_get_softc(clk);
	struct clknode *parent;
	const char **names;
	uint64_t prate, rate, best, delta, diff;
	int count, div, bestdiv, error, i, idx, maxdiv;

	if (c->ddn != NULL) {
		*done = 1;
		return (k3_ddn_set_freq(c, fin, freq, flags));
	}
	count = clknode_get_parents_num(clk);
	if (count <= 1 && (c->div_width == 0 || c->gate == 0)) {
		/* A fixed factor cannot pass an unscaled rate to a PLL. */
		if (c->mult != c->div) {
			*done = 1;
			rate = fin * c->mult / c->div;
			if (rate == 0 ||
			    (rate > *freq && !(flags & CLK_SET_ROUND_UP)) ||
			    (rate < *freq && !(flags & CLK_SET_ROUND_DOWN)))
				return (ERANGE);
			*freq = rate;
			return (0);
		}
		*done = 0;
		return (0);
	}
	*done = 1;
	if (c->div_width == 0 && fin == *freq)
		return (0);
	names = clknode_get_parent_names(clk);
	idx = -1;
	bestdiv = 0;
	best = 0;
	delta = UINT64_MAX;
	for (i = 0; i < count; i++) {
		if (names[i] == NULL || i > c->mux_mask)
			continue;
		parent = clknode_find_by_name(names[i]);
		if (parent == NULL ||
		    clknode_get_freq(parent, &prate) != 0 || prate == 0)
			continue;
		maxdiv = 1 << c->div_width;
		if (c->div_inputs != 0 && i >= c->div_inputs)
			maxdiv = 1;
		for (div = 1; div <= maxdiv; div++) {
			rate = prate / div;
			if (rate > *freq && !(flags & CLK_SET_ROUND_UP))
				continue;
			if (rate < *freq && !(flags & CLK_SET_ROUND_DOWN))
				continue;
			diff = rate > *freq ? rate - *freq : *freq - rate;
			if (diff < delta || (diff == delta &&
			    i == clknode_get_parent_idx(clk))) {
				idx = i;
				best = rate;
				bestdiv = div;
				delta = diff;
			}
		}
	}
	if (idx < 0)
		return (ERANGE);
	*freq = best;
	if (flags & CLK_SET_DRYRUN)
		return (0);
	if (count == 1) {
		uint32_t mask, val;

		mask = ((1U << c->div_width) - 1) << c->div_shift;
		val = SYSCON_READ_4(c->syscon, c->reg);
		if ((val & c->gate) != 0)
			return (EBUSY);
		error = SYSCON_MODIFY_4(c->syscon, c->reg, mask,
		    (bestdiv - 1) << c->div_shift);
		if (error != 0)
			return (error);
		fence();
		val = SYSCON_READ_4(c->syscon, c->reg);
		return (((val & mask) >> c->div_shift) == (uint32_t)(bestdiv - 1) ?
		    0 : EIO);
	}
	if (c->div_width == 0)
		return (clknode_set_parent_by_idx(clk, idx));
	/* The clock framework skips set_mux when only the divider changes. */
	if (c->div_inputs == 0 || idx < c->div_inputs)
		c->pending_div = bestdiv;
	if (idx == clknode_get_parent_idx(clk))
		error = k3_clk_mux(clk, idx);
	else
		error = clknode_set_parent_by_idx(clk, idx);
	c->pending_div = 0;
	return (error);
}

static int
k3_clk_recalc(struct clknode *clk, uint64_t *freq)
{
	struct k3_clk *c = clknode_get_softc(clk);
	const struct k3_ddn *ddn = c->ddn;
	uint32_t v, m, d;

	m = c->mult;
	d = c->div;
	if (ddn != NULL || c->div_width != 0) {
		v = SYSCON_READ_4(c->syscon, c->reg);
		if (ddn != NULL) {
			m = (v >> ddn->mult_shift) & ((1U << ddn->mult_width) - 1);
			d = (v >> ddn->div_shift) & ((1U << ddn->div_width) - 1);
			d *= ddn->prescale;
			/* Firmware can leave an unused DDN unprogrammed. */
			if (d == 0) {
				*freq = 0;
				return (0);
			}
		} else if (c->div_inputs == 0 ||
		    clknode_get_parent_idx(clk) < c->div_inputs)
			d = 1 + ((v >> c->div_shift) &
			    ((1U << c->div_width) - 1));
	}
	*freq = *freq * m / d;
	return (0);
}

static int
k3_clk_gate(struct clknode *clk, bool on)
{
	struct k3_clk *c = clknode_get_softc(clk);
	int error;

	if (c->gate == 0) {
		c->referenced = on;
		return (0);
	}
	error = SYSCON_MODIFY_4(c->syscon, c->reg, c->gate,
	    on != c->inverted ? c->gate : 0);
	fence();
	if (error == 0)
		c->referenced = on;
	return (error);
}

static int
k3_clk_get_gate(struct clknode *clk, bool *on)
{
	struct k3_clk *c = clknode_get_softc(clk);

	*on = c->gate == 0 || (SYSCON_READ_4(c->syscon, c->reg) &
	    c->gate) == (c->inverted ? 0 : c->gate);
	return (0);
}

static clknode_method_t k3_clk_methods[] = {
	CLKNODEMETHOD(clknode_init,		k3_clk_init),
	CLKNODEMETHOD(clknode_recalc_freq,	k3_clk_recalc),
	CLKNODEMETHOD(clknode_set_mux,		k3_clk_mux),
	CLKNODEMETHOD(clknode_set_freq,		k3_clk_set_freq),
	CLKNODEMETHOD(clknode_set_gate,		k3_clk_gate),
	CLKNODEMETHOD(clknode_get_gate,		k3_clk_get_gate),
	CLKNODEMETHOD_END
};

DEFINE_CLASS_1(k3_clk, k3_clk_class, k3_clk_methods, sizeof(struct k3_clk),
    clknode_class);

static void
k3_clock_register(struct k3_ccu *sc, int id, const char *name,
    const char **parents, int nparents, struct k3_clk c, int flags)
{
	struct clknode_init_def def = {
		.id = id, .name = name, .parent_names = parents,
		.parent_cnt = nparents, .flags = flags
	};
	struct clknode *clk;

	c.syscon = sc->syscon.syscon;
	if (c.div == 0)
		c.div = 1;
	if (c.mult == 0)
		c.mult = 1;
	clk = clknode_create(sc->domain, &k3_clk_class, &def);
	if (clk == NULL)
		panic("Cannot create K3 clock %s", name);
	*(struct k3_clk *)clknode_get_softc(clk) = c;
	if (clknode_register(sc->domain, clk) == NULL)
		panic("Cannot register K3 clock %s", name);
}

static void
k3_clock(struct k3_ccu *sc, int id, const char *name, const char *parent,
    struct k3_clk c, int flags)
{

	k3_clock_register(sc, id, name, &parent, 1, c, flags);
}

#define	GATE(r, b)	((struct k3_clk){ .reg = (r), .gate = 1U << (b) })
#define	FACTOR(m, d)	((struct k3_clk){ .mult = (m), .div = (d) })
#define	KEEP		CLK_NODE_CANNOT_STOP

static void
k3_plls(struct k3_ccu *sc, const char *osc)
{
	static const struct {
		int id, first, reg;
		const char *name;
	} roots[] = {
		{ CLK_PLL1, CLK_PLL1_D2, K3_PLL1_REG, "k3_pll1" },
		{ CLK_PLL2, CLK_PLL2_D1, K3_PLL2_REG, "k3_pll2" },
		{ CLK_PLL3, CLK_PLL3_D1, K3_PLL3_REG, "k3_pll3" },
		{ CLK_PLL4, CLK_PLL4_D1, K3_PLL4_REG, "k3_pll4" },
		{ CLK_PLL5, CLK_PLL5_D1, K3_PLL5_REG, "k3_pll5" },
		{ CLK_PLL6, CLK_PLL6_D1, K3_PLL6_REG, "k3_pll6" },
		{ CLK_PLL7, CLK_PLL7_D1, K3_PLL7_REG, "k3_pll7" },
		{ CLK_PLL8, CLK_PLL8_D1, K3_PLL8_REG, "k3_pll8" },
	};
	struct k3_clk c;
	char name[K3_CLOCK_NAME_SIZE];
	int i, j, first;

	for (i = 0; i < nitems(roots); i++) {
		k3_pll_register(sc->domain, sc->syscon.syscon, roots[i].id,
		    roots[i].name, osc, roots[i].reg);
		first = roots[i].id == CLK_PLL1 ? 2 : 1;
		for (j = first; j <= 8; j++) {
			c = GATE(roots[i].reg, j - 1);
			c.div = j;
			snprintf(name, sizeof(name), "%s_d%d", roots[i].name, j);
			k3_clock(sc, roots[i].first + j - first, name,
			    roots[i].name, c, KEEP);
		}
	}
	c = GATE(K3_PLL1_REG, 31);
	c.div = 64;
	k3_clock(sc, CLK_PLL1_D64, "k3_pll1_d64", "k3_pll1", c, KEEP);
	c = GATE(K3_PLL1_REG, 22);
	c.div_shift = 23;
	c.div_width = 5;
	k3_clock(sc, CLK_PLL1_DX, "k3_pll1_dx", "k3_pll1", c, KEEP);
	c = GATE(K3_PLL1_REG, 21);
	c.div = 10;
	/* This output also supplies the always-on remote CPU. */
	k3_clock(sc, CLK_PLL1_D10_AUD, "k3_pll1_audio", "k3_pll1", c, KEEP);
	k3_clock(sc, CLK_PLL1_D100_AUD, "k3_pll1_audio_d10", "k3_pll1_audio",
	    FACTOR(1, 10), 0);
	k3_clock(sc, CLK_PLL2_66, "k3_pll2_66m", "k3_pll2_d5",
	    FACTOR(1, 9), 0);
	k3_clock(sc, CLK_PLL2_33, "k3_pll2_33m", "k3_pll2_66m",
	    FACTOR(1, 2), 0);
	k3_clock(sc, CLK_PLL2_50, "k3_pll2_50m", "k3_pll2_d5",
	    FACTOR(1, 12), 0);
	k3_clock(sc, CLK_PLL2_25, "k3_pll2_25m", "k3_pll2_50m",
	    FACTOR(1, 2), 0);
	k3_clock(sc, CLK_PLL2_20, "k3_pll2_20m", "k3_pll2_d5",
	    FACTOR(1, 30), 0);
	k3_clock(sc, CLK_PLL6_80, "k3_pll6_80m", "k3_pll6_d5",
	    FACTOR(1, 8), 0);
	k3_clock(sc, CLK_PLL6_40, "k3_pll6_40m", "k3_pll6_d5",
	    FACTOR(1, 16), 0);
	k3_clock(sc, CLK_PLL6_20, "k3_pll6_20m", "k3_pll6_d5",
	    FACTOR(1, 32), 0);
	k3_clock(sc, CLK_PLL2_D24_125, "k3_125m", "k3_pll2_d3",
	    FACTOR(1, 8), 0);
	k3_clock(sc, CLK_PLL2_D120_25, "k3_25m", "k3_pll2_d3",
	    FACTOR(1, 40), 0);
}

static void
k3_audio_clocks(struct k3_ccu *sc, const char *xtal)
{
	static const struct k3_ddn sys_ddn = {
		.mult_shift = 15, .mult_width = 12,
		.div_shift = 0, .div_width = 15, .prescale = 1
	};
	static const struct k3_ddn port_ddn = {
		.mult_shift = 16, .mult_width = 16,
		.div_shift = 0, .div_width = 16, .prescale = 2
	};
	static const char *base[] = { "k3_i2s_153m", "k3_307m" };
	static const char *src[] = { "k3_25m6", "k3_i2s_base" };
	static const char *port2[] = { "k3_i2s_sys", "k3_i2s2_div" };
	static const struct {
		u_int port, shift;
	} ports[] = { { 0, 0 }, { 2, 4 }, { 3, 12 }, { 4, 16 }, { 5, 20 } };
	const char *sel[] = { "k3_614m", xtal, "k3_pll2_d5", xtal };
	char name[K3_CLOCK_NAME_SIZE], parent[K3_CLOCK_NAME_SIZE];
	struct k3_clk c;
	u_int i, port, shift;

	k3_clock(sc, CLK_MPMU_I2S_153P6, "k3_i2s_153m", "k3_307m",
	    FACTOR(1, 2), 0);
	c = (struct k3_clk){ .reg = K3_MPMU_FCCR, .mux_shift = 29,
	    .mux_mask = 1 };
	k3_clock_register(sc, CLK_MPMU_I2S_153P6_BASE, "k3_i2s_base",
	    base, nitems(base), c, 0);
	c = GATE(K3_MPMU_ISCCR1, 31);
	c.mux_shift = 30;
	c.mux_mask = 1;
	k3_clock_register(sc, CLK_MPMU_I2S_SYSCLK_SRC, "k3_i2s_src", src,
	    nitems(src), c, 0);
	c.reg = K3_MPMU_ISCCR0;
	k3_clock_register(sc, CLK_MPMU_I2S1_SYSCLK_SRC, "k3_i2s1_src", src,
	    nitems(src), c, 0);
	c = (struct k3_clk){ .reg = K3_MPMU_ISCCR0, .ddn = &sys_ddn };
	k3_clock(sc, CLK_MPMU_I2S1_SYSCLK, "k3_i2s1_sys", "k3_i2s1_src", c, 0);
	c.reg = K3_MPMU_ISCCR1;
	k3_clock(sc, CLK_MPMU_I2S_SYSCLK, "k3_i2s_sys", "k3_i2s_src", c, 0);
	k3_clock(sc, CLK_MPMU_I2S_BCLK_FACTOR, "k3_i2s_half", "k3_i2s_sys",
	    FACTOR(1, 2), 0);
	c = GATE(K3_MPMU_ISCCR1, 29);
	c.div_shift = 27;
	c.div_width = 2;
	k3_clock(sc, CLK_MPMU_I2S_BCLK, "k3_i2s_bclk", "k3_i2s_half", c, 0);

	/* Port 1 has its own DDN. Port 2 can also use the shared one. */
	for (i = 0; i < nitems(ports); i++) {
		port = ports[i].port;
		shift = ports[i].shift;
		c = (struct k3_clk){ .reg = K3_MPMU_I2S_CTRL,
		    .mux_shift = shift, .mux_mask = 3 };
		snprintf(parent, sizeof(parent), "k3_i2s%u_sel", port);
		k3_clock_register(sc, CLK_MPMU_I2S0_SYSCLK_SEL + i, parent,
		    sel, nitems(sel), c, 0);
		c = (struct k3_clk){
		    .reg = K3_MPMU_I2S0_SYSCLK + i * sizeof(uint32_t),
		    .ddn = &port_ddn };
		snprintf(name, sizeof(name), "k3_i2s%u_div", port);
		k3_clock(sc, CLK_MPMU_I2S0_SYSCLK_DIV + i, name, parent, c, 0);
		c = GATE(K3_MPMU_I2S_CTRL, shift + 2);
		if (port == 2) {
			c.mux_shift = 8;
			c.mux_mask = 1;
			k3_clock_register(sc, CLK_MPMU_I2S2_SYSCLK,
			    "k3_i2s2_sys", port2, nitems(port2), c, 0);
		} else {
			snprintf(parent, sizeof(parent), "k3_i2s%u_sys", port);
			k3_clock(sc, CLK_MPMU_I2S0_SYSCLK + i, parent, name,
			    c, 0);
		}
	}
}

static void
k3_mpmu(struct k3_ccu *sc, const char **ext)
{
	static const struct k3_ddn uart_ddn = {
		.mult_shift = 0, .mult_width = 13,
		.div_shift = 16, .div_width = 13, .prescale = 2
	};
	static const struct {
		const char *name, *parent;
		int gate, mult, div;
	} rates[] = {
		[CLK_MPMU_PLL1_307P2] = { "307m", "pll1_d8", 13, 1, 1 },
		[CLK_MPMU_PLL1_76P8] = { "76m", "307m", -1, 1, 4 },
		[CLK_MPMU_PLL1_61P44] = { "61m", "307m", -1, 1, 5 },
		[CLK_MPMU_PLL1_153P6] = { "153m", "pll1_d8", -1, 1, 2 },
		[CLK_MPMU_PLL1_102P4] = { "102m", "pll1_d8", 12, 1, 3 },
		[CLK_MPMU_PLL1_51P2] = { "51m", "pll1_d8", 7, 1, 6 },
		[CLK_MPMU_PLL1_51P2_AP] = { "51m_ap", "pll1_d8", 11, 1, 6 },
		[CLK_MPMU_PLL1_57P6] = { "57m", "pll1_d8", 8, 3, 16 },
		[CLK_MPMU_PLL1_25P6] = { "25m6", "pll1_d8", 4, 1, 12 },
		[CLK_MPMU_PLL1_12P8] = { "12m", "pll1_d8", 3, 1, 24 },
		[CLK_MPMU_PLL1_12P8_WDT] = { "12m_wdt", "pll1_d8", 19, 1, 24 },
		[CLK_MPMU_PLL1_6P4] = { "6m", "pll1_d8", 2, 1, 48 },
		[CLK_MPMU_PLL1_3P2] = { "3m", "6m", -1, 1, 2 },
		[CLK_MPMU_PLL1_1P6] = { "1m6", "6m", -1, 1, 4 },
		[CLK_MPMU_PLL1_0P8] = { "800k", "6m", -1, 1, 8 },
		[CLK_MPMU_PLL1_409P6] = { "409m", "pll1_d6", 0, 1, 1 },
		[CLK_MPMU_PLL1_204P8] = { "204m", "pll1_d6", 5, 1, 2 },
		[CLK_MPMU_PLL1_491] = { "491m", "pll1_d5", 21, 1, 1 },
		[CLK_MPMU_PLL1_245P76] = { "245m", "pll1_d5", 18, 1, 2 },
		[CLK_MPMU_PLL1_614] = { "614m", "pll1_d4", 15, 1, 1 },
		[CLK_MPMU_PLL1_47P26] = { "47m", "pll1_d4", 10, 1, 13 },
		[CLK_MPMU_PLL1_31P5] = { "31m", "pll1_d4", 6, 2, 39 },
		[CLK_MPMU_PLL1_819] = { "819m", "pll1_d3", 14, 1, 1 },
		[CLK_MPMU_PLL1_1228] = { "1228m", "pll1_d2", 16, 1, 1 },
	};
	/* Selectors 0 and 2 both use the 25.6 MHz source. */
	static const char *apb[] = {
		"k3_25m6", "k3_51m", "k3_25m6", "k3_102m"
	};
	struct k3_clk c;
	char name[K3_CLOCK_NAME_SIZE], parent[K3_CLOCK_NAME_SIZE];
	u_int i;

	for (i = 0; i < nitems(rates); i++) {
		c = FACTOR(rates[i].mult, rates[i].div);
		if (rates[i].gate >= 0) {
			c.reg = K3_MPMU_ACGR;
			c.gate = 1U << rates[i].gate;
		}
		snprintf(name, sizeof(name), "k3_%s", rates[i].name);
		snprintf(parent, sizeof(parent), "k3_%s", rates[i].parent);
		k3_clock(sc, i, name, parent, c, KEEP);
	}
	c = (struct k3_clk){ .reg = K3_MPMU_APBCSCR,
	    .mux_mask = 3, .system = true };
	k3_clock_register(sc, CLK_MPMU_APB, "k3_apb", apb, nitems(apb), c, 0);
	k3_clock(sc, CLK_MPMU_SLOW_UART, "k3_slow", ext[0],
	    GATE(K3_MPMU_ACGR, 1), 0);
	c = (struct k3_clk){ .reg = K3_MPMU_SUCCR, .ddn = &uart_ddn };
	k3_clock(sc, CLK_MPMU_SLOW_UART1, "k3_uartref1", "k3_153m", c, 0);
	c.reg = K3_MPMU_SUCCR1;
	k3_clock(sc, CLK_MPMU_SLOW_UART2, "k3_uartref2", "k3_614m", c, 0);
	k3_clock(sc, CLK_MPMU_WDT, "k3_wdt", "k3_25m6", GATE(K3_MPMU_WDTPCR, 1), 0);
	k3_clock(sc, CLK_MPMU_WDT_BUS, "k3_wdt_bus", "k3_apb", GATE(K3_MPMU_WDTPCR, 0), 0);
	k3_clock(sc, CLK_MPMU_RIPC, "k3_ripc", "k3_apb", GATE(K3_MPMU_RIPCCR, 0), 0);
	k3_audio_clocks(sc, ext[3]);
}

/* Each synchronous serial port has its own bit clock selector. */
static void
k3_ssp_clocks(struct k3_ccu *sc, const char *xtal)
{
	static const struct {
		const char *name;
		uint16_t reg;
		int bclk, core, bus;
	} ports[] = {
#define	SSP(port, label, offset)					\
		{ "k3_" label, offset, CLK_APBC_ ## port ## _BCLK,	\
		    CLK_APBC_ ## port, CLK_APBC_ ## port ## _BUS }
		SSP(I2S0, "i2s0", 0x080),
		SSP(I2S1, "i2s1", 0x084),
		SSP(I2S2, "i2s2", 0x088),
		SSP(I2S3, "i2s3", 0x08c),
		SSP(I2S4, "i2s4", 0x160),
		SSP(I2S5, "i2s5", APBC_SSPA5_CLK_RST),
#undef SSP
		{ "k3_spi0", 0x158, CLK_APBC_SPI0_I2S_BCLK,
		    CLK_APBC_SPI0, CLK_APBC_SPI0_BUS },
		{ "k3_spi1", 0x15c, CLK_APBC_SPI1_I2S_BCLK,
		    CLK_APBC_SPI1, CLK_APBC_SPI1_BUS },
		{ "k3_spi3", 0x07c, CLK_APBC_SPI3_I2S_BCLK,
		    CLK_APBC_SPI3, CLK_APBC_SPI3_BUS },
	};
	const char *bclk[] = { xtal, "k3_i2s_bclk" };
	char name[K3_CLOCK_NAME_SIZE], parent[K3_CLOCK_NAME_SIZE];
	const char *src[] = {
		"k3_6m", "k3_12m", "k3_25m6", "k3_51m",
		"k3_3m", "k3_1m6", "k3_800k", parent
	};
	struct k3_clk c;
	u_int i;

	for (i = 0; i < nitems(ports); i++) {
		snprintf(parent, sizeof(parent), "%s_bclk", ports[i].name);
		c = (struct k3_clk){ .reg = ports[i].reg,
		    .mux_shift = APBC_SSP_BCLK_SHIFT, .mux_mask = 1 };
		k3_clock_register(sc, ports[i].bclk, parent, bclk,
		    nitems(bclk), c, 0);
		c = GATE(ports[i].reg, 1);
		c.mux_shift = APBC_SOURCE_SHIFT;
		c.mux_mask = K3_APBC_SOURCE_MASK;
		c.reset_mask = APBC_RESET;
		c.reset_asserted = APBC_RESET;
		k3_clock_register(sc, ports[i].core, ports[i].name, src,
		    nitems(src), c, 0);
		snprintf(name, sizeof(name), "%s_bus", ports[i].name);
		k3_clock(sc, ports[i].bus, name, "k3_apb",
		    GATE(ports[i].reg, 0), 0);
	}
}

/* Adopt the firmware clock tree without changing live peripheral rates. */
static void
k3_apbc(struct k3_ccu *sc, const char **ext)
{
	static const uint16_t uart[] = {
		0, 4, 0x24, 0x70, 0x74, 0x78, 0x94, 0x98, 0x9c, 0x154
	};
	static const uint16_t twsi[] = {
		0x2c, 0x30, 0x38, 0x40, 0x4c, 0x60, 0x20
	};
	static const uint16_t timers[] = {
		0x34, 0x44, 0x11c, 0x120, 0x124, 0x128, 0x12c, 0x130
	};
	static const uint16_t can[] = { 0xa0, 0xa4, 0x148, 0x14c, 0x150 };
	static const char *can_src[] = {
		"k3_pll6_20m", "k3_pll6_40m", "k3_pll6_80m"
	};
	const char *uart_src[] = { "k3_57m", "k3_uartref1", "k3_uartref2" };
	const char *twsi_src[] = { "k3_31m", "k3_51m", "k3_61m" };
	const char *timer_src[] = {
		"k3_12m", ext[0], "k3_6m", ext[2], ext[1]
	};
	const char *pwm_src[] = { "k3_12m", ext[0] };
	struct k3_clk c;
	char name[K3_CLOCK_NAME_SIZE];
	u_int i, idx, reg;

#define	PAIR(id, bus, off, label, index, src) do {			\
	reg = (off);							\
	c = GATE(reg, 1);						\
	c.mux_shift = APBC_SOURCE_SHIFT;				\
	c.mux_mask = K3_APBC_SOURCE_MASK;				\
	c.reset_mask = APBC_RESET;					\
	c.reset_asserted = APBC_RESET;					\
	idx = (SYSCON_READ_4(sc->syscon.syscon, reg) >> c.mux_shift) &	\
	    c.mux_mask;							\
	snprintf(name, sizeof(name), "k3_" label "%u_bus", index);	\
	k3_clock(sc, (bus), name, "k3_apb", GATE(reg, 0), 0);		\
	if (idx < nitems(src)) {						\
		snprintf(name, sizeof(name), "k3_" label "%u", index);	\
		k3_clock_register(sc, (id), name, src, nitems(src),	\
		    c, 0);						\
	}								\
} while (0)
	for (i = 0; i < nitems(uart); i++)
		PAIR(CLK_APBC_UART0 + i, CLK_APBC_UART0_BUS + i, uart[i],
		    "uart", i == 0 ? 0 : i + 1, uart_src);
	for (i = 0; i < nitems(twsi); i++)
		PAIR(CLK_APBC_TWSI0 + i, CLK_APBC_TWSI0_BUS + i, twsi[i],
		    "twsi", i < 3 ? i : i < 6 ? i + 1 : 8, twsi_src);
	for (i = 0; i < nitems(timers); i++)
		PAIR(CLK_APBC_TIMERS0 + i, CLK_APBC_TIMERS0_BUS + i,
		    timers[i], "timer", i, timer_src);
	for (i = 0; i < K3_APBC_PWM_COUNT; i++)
		PAIR(CLK_APBC_PWM0 + i, CLK_APBC_PWM0_BUS + i,
		    i < 4 ? 0x0c + 4 * i : 0xa8 + 4 * (i - 4), "pwm", i,
		    pwm_src);
	for (i = 0; i < nitems(can); i++)
		PAIR(CLK_APBC_CAN0 + i, CLK_APBC_CAN0_BUS + i, can[i],
		    "can", i, can_src);
#undef PAIR
	k3_ssp_clocks(sc, ext[1]);
	k3_clock(sc, CLK_APBC_GPIO, "k3_gpio", ext[3], GATE(8, 1), 0);
	k3_clock(sc, CLK_APBC_GPIO_BUS, "k3_gpio_bus", "k3_apb", GATE(8, 0), 0);
	k3_clock(sc, CLK_APBC_AIB, "k3_aib", ext[3], GATE(0x3c, 1), 0);
	k3_clock(sc, CLK_APBC_AIB_BUS, "k3_aib_bus", "k3_apb", GATE(0x3c, 0), 0);
	c = GATE(APBC_RTC_CLK_RST, 1);
	c.gate |= APBC_RTC_POWER;
	k3_clock(sc, CLK_APBC_RTC, "k3_rtc", ext[0], c, 0);
	k3_clock(sc, CLK_APBC_RTC_BUS, "k3_rtc_bus", "k3_apb",
	    GATE(APBC_RTC_CLK_RST, 0), 0);
	k3_clock(sc, CLK_APBC_ONEWIRE, "k3_onewire", ext[3],
	    GATE(APBC_ONEWIRE_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_ONEWIRE_BUS, "k3_onewire_bus", "k3_apb",
	    GATE(APBC_ONEWIRE_CLK_RST, 0), 0);
	k3_clock(sc, CLK_APBC_DRO, "k3_dro", "k3_apb",
	    GATE(APBC_DRO_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_IR0, "k3_ir0", "k3_apb",
	    GATE(APBC_IR0_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_IR1, "k3_ir1", "k3_apb",
	    GATE(APBC_IR1_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_TSEN, "k3_tsen", "k3_apb",
	    GATE(APBC_TSEN_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_TSEN_BUS, "k3_tsen_bus", "k3_apb",
	    GATE(APBC_TSEN_CLK_RST, 0), 0);
	k3_clock(sc, CLK_APBC_IPC_AP2RCPU, "k3_ipc", "k3_apb",
	    GATE(APBC_IPC_CLK_RST, 1), 0);
	k3_clock(sc, CLK_APBC_IPC_AP2RCPU_BUS, "k3_ipc_bus", "k3_apb",
	    GATE(APBC_IPC_CLK_RST, 0), 0);
}

static void
k3_core_clocks(struct k3_ccu *sc)
{
	static const struct {
		uint16_t reg;
		const char *direct, *half;
	} clusters[] = {
		{ APMU_CPU_C0_CLK_CTRL, "k3_pll3_d1", "k3_pll3_d2" },
		{ APMU_CPU_C1_CLK_CTRL, "k3_pll4_d1", "k3_pll4_d2" },
		{ APMU_CPU_C2_CLK_CTRL, "k3_pll5_d1", "k3_pll5_d2" },
		{ APMU_CPU_C3_CLK_CTRL, "k3_pll8_d1", "k3_pll8_d2" }
	};
	static const char *cci[] = {
		"k3_245m", "k3_409m", "k3_614m", "k3_819m",
		"k3_pll7_d3", "k3_pll2_d3", "k3_1228m", "k3_pll7_d2"
	};
	const char *cpu[] = {
		"k3_819m", "k3_491m", "k3_614m", "k3_pll2_d3",
		NULL, "k3_1228m", "k3_pll2_d2", NULL
	};
	char name[K3_CLOCK_NAME_SIZE];
	struct k3_clk c;
	u_int i;

	c = (struct k3_clk){ .reg = APMU_CCI550_CLK_CTRL, .mux_mask = 7,
	    .div_shift = 8, .div_width = 2, .fc = APMU_CORE_FC, .system = true };
	k3_clock_register(sc, CLK_APMU_CCI550, "k3_cci550", cci, nitems(cci),
	    c, 0);
	/* Only inputs 0 through 3 pass through the cluster divider. */
	c.div_shift = 3;
	c.div_width = 3;
	c.div_inputs = APMU_CPU_DIV_INPUTS;
	for (i = 0; i < nitems(clusters); i++) {
		c.reg = clusters[i].reg;
		cpu[4] = clusters[i].half;
		cpu[7] = clusters[i].direct;
		/* C1 can share C0's direct PLL output. */
		if (c.reg == APMU_CPU_C1_CLK_CTRL &&
		    (SYSCON_READ_4(sc->syscon.syscon, c.reg) &
		    APMU_CPU_C1_PLL3) != 0)
			cpu[7] = clusters[0].direct;
		snprintf(name, sizeof(name), "k3_cpu_c%u", i);
		k3_clock_register(sc, CLK_APMU_CPU_C0_CORE + i, name, cpu,
		    nitems(cpu), c, 0);
	}
}

static void
k3_bus_clocks(struct k3_ccu *sc)
{
	static const struct {
		const char *name, *parent;
		u_int bit;
	} d1p[] = {
		{ "k3_d1p_1228m", "k3_1228m", 31 },
		{ "k3_d1p_819m", "k3_819m", 30 },
		{ "k3_d1p_614m", "k3_614m", 29 },
		{ "k3_d1p_491m", "k3_491m", 28 },
		{ "k3_d1p_409m", "k3_409m", 27 },
		{ "k3_d1p_307m", "k3_307m", 26 },
		{ "k3_d1p_245m", "k3_245m", 22 }
	};
	static const char *top[] = {
		"k3_307m", "k3_409m", "k3_pll3_d4", "k3_pll6_d5",
		"k3_pll7_d4", "k3_pll6_d4", "k3_pll7_d3", "k3_pll6_d3"
	};
	static const char *ucie[] = {
		"k3_307m", "k3_409m", "k3_pll3_d4", "k3_pll6_d5",
		"k3_pll7_d4", "k3_pll6_d4"
	};
	static const char *rcpu[] = {
		"k3_pll1_audio", "k3_307m", "k3_491m", "k3_409m"
	};
	struct k3_clk c;
	u_int i, idx;

	for (i = 0; i < nitems(d1p); i++)
		k3_clock(sc, CLK_APMU_D1P_1228P8 + i, d1p[i].name,
		    d1p[i].parent, GATE(APMU_D1P_GATE_CTRL, d1p[i].bit), 0);

	c = GATE(APMU_TOP_DCLK_CTRL, 1);
	c.mux_shift = 2;
	c.mux_mask = 7;
	c.div_shift = 5;
	c.div_width = 3;
	c.fc = 1U << 8;
	k3_clock_register(sc, CLK_APMU_TOP_DCLK, "k3_top_dclk", top,
	    nitems(top), c, KEEP);
	c = GATE(APMU_UCIE_CTRL, 0);
	c.mux_shift = 4;
	c.mux_mask = 7;
	idx = (SYSCON_READ_4(sc->syscon.syscon, c.reg) >> c.mux_shift) &
	    c.mux_mask;
	if (idx < nitems(ucie))
		k3_clock_register(sc, CLK_APMU_UCIE, "k3_ucie", ucie,
		    nitems(ucie), c, 0);
	k3_clock(sc, CLK_APMU_UCIE_SBCLK, "k3_ucie_sb", "k3_axi",
	    GATE(APMU_UCIE_CTRL, 8), 0);
	c = GATE(APMU_RCPU_CLK_CTRL, 12);
	c.mux_shift = 7;
	c.mux_mask = 7;
	c.div_shift = 4;
	c.div_width = 3;
	c.fc = 1U << 15;
	idx = (SYSCON_READ_4(sc->syscon.syscon, c.reg) >> c.mux_shift) &
	    c.mux_mask;
	if (idx < nitems(rcpu))
		k3_clock_register(sc, CLK_APMU_RCPU, "k3_rcpu", rcpu,
		    nitems(rcpu), c, KEEP);
}

static void
k3_espi_clocks(struct k3_ccu *sc)
{
	static const char *sources[] = {
		"k3_pll2_20m", "k3_pll2_25m", "k3_pll2_33m",
		"k3_pll2_50m", "k3_pll2_66m"
	};
	const char *parents[] = { NULL, "k3_espi_src" };
	struct k3_clk c;
	clk_t ext;
	uint32_t v;
	int index;

	k3_clock(sc, CLK_APMU_ESPI_MCLK, "k3_espi_bus", "k3_axi",
	    GATE(APMU_ESPI_CLK_CTRL, 1), 0);
	c = (struct k3_clk){ .reg = APMU_ESPI_CLK_CTRL,
	    .mux_shift = 4, .mux_mask = 7,
	    .busy_mask = APMU_ESPI_INTERNAL | APMU_ESPI_SCLK_GATE };
	v = SYSCON_READ_4(sc->syscon.syscon, c.reg);
	index = (v >> c.mux_shift) & c.mux_mask;
	if (index < nitems(sources))
		k3_clock_register(sc, CLK_APMU_ESPI_SCLK_SRC, "k3_espi_src",
		    sources, nitems(sources), c, 0);
	else
		parents[1] = NULL;

	/* The external serial clock is optional and has no fixed rate. */
	ext = NULL;
	if (ofw_bus_find_string_index(ofw_bus_get_node(sc->syscon.dev),
	    "clock-names", "external_clk", &index) == 0 &&
	    clk_get_by_ofw_index(sc->syscon.dev, 0, index, &ext) == 0)
		parents[0] = clk_get_name(ext);
	if (parents[(v & APMU_ESPI_INTERNAL) != 0] != NULL) {
		c = (struct k3_clk){ .reg = APMU_ESPI_CLK_CTRL,
		    .gate = APMU_ESPI_SCLK_GATE };
		c.mux_shift = 7;
		c.mux_mask = 1;
		k3_clock_register(sc, CLK_APMU_ESPI_SCLK, "k3_espi", parents,
		    nitems(parents), c, 0);
	}
	if (ext != NULL)
		clk_release(ext);
}

static void
k3_camera_clocks(struct k3_ccu *sc)
{
	static const char *phy[] = { "k3_102m", "k3_51m_ap" };
	static const char *csi[] = {
		"k3_491m", "k3_409m", "k3_614m", "k3_819m",
		"k3_pll2_d2", "k3_pll2_d3", "k3_pll2_d4", "k3_1228m"
	};
	static const char *isp[] = {
		"k3_409m", "k3_491m", "k3_614m", "k3_245m"
	};
	static const char *sc2[] = {
		"k3_307m", "k3_614m", "k3_491m", "k3_pll2_d4"
	};
	static const char *sensor[] = {
		"k3_cam_src1", "k3_cam_src2", "k3_cam_src3", "k3_cam_src4"
	};
	struct k3_clk c;
	char name[K3_CLOCK_NAME_SIZE];
	u_int i, shift;

	c = GATE(APMU_CCIC_CTRL, 5);
	c.mux_shift = 7;
	c.mux_mask = 1;
	k3_clock_register(sc, CLK_APMU_CCIC1PHY, "k3_ccic1phy", phy,
	    nitems(phy), c, 0);
	c.reg = APMU_CSI_CCIC2_CTRL;
	k3_clock_register(sc, CLK_APMU_CCIC2PHY, "k3_ccic2phy", phy,
	    nitems(phy), c, 0);
	c.gate = 1U << 30;
	c.mux_shift = 31;
	k3_clock_register(sc, CLK_APMU_CCIC3PHY, "k3_ccic3phy", phy,
	    nitems(phy), c, 0);

	c = GATE(APMU_CSI_CCIC2_CTRL, 4);
	c.div_shift = 20;
	c.div_width = 3;
	c.fc = 1U << 15;
	c.mux_shift = 16;
	c.mux_mask = 7;
	k3_clock_register(sc, CLK_APMU_CSI, "k3_csi", csi, nitems(csi), c, 0);
	/* CCIC's two-bit selector can only reach the first four CSI inputs. */
	c = GATE(APMU_CCIC_CTRL, 4);
	c.div_shift = 18;
	c.div_width = 3;
	c.fc = 1U << 15;
	c.mux_shift = 23;
	c.mux_mask = 3;
	k3_clock_register(sc, CLK_APMU_CCIC_4X, "k3_ccic_4x", csi,
	    c.mux_mask + 1, c, 0);
	c = GATE(APMU_CCIC_CTRL, 3);
	c.div_shift = 10;
	c.div_width = 3;
	c.fc = 1U << 16;
	c.mux_shift = 8;
	c.mux_mask = 3;
	k3_clock_register(sc, CLK_APMU_SC2_HCLK, "k3_sc2_hclk", sc2,
	    nitems(sc2), c, 0);
	c = GATE(APMU_ISP_CTRL, 17);
	c.div_shift = 18;
	c.div_width = 3;
	c.fc = 1U << 23;
	c.mux_shift = 21;
	c.mux_mask = 3;
	k3_clock_register(sc, CLK_APMU_ISP_BUS, "k3_isp_bus", isp,
	    nitems(isp), c, 0);

	k3_clock(sc, CLK_APMU_CAM_SRC1, sensor[0], "k3_409m", FACTOR(1, 15), 0);
	k3_clock(sc, CLK_APMU_CAM_SRC2, sensor[1], "k3_pll2_d5",
	    FACTOR(1, 25), 0);
	k3_clock(sc, CLK_APMU_CAM_SRC3, sensor[2], "k3_pll2_d6",
	    FACTOR(1, 20), 0);
	k3_clock(sc, CLK_APMU_CAM_SRC4, sensor[3], "k3_409m", FACTOR(1, 16), 0);
	for (i = 0; i < APMU_ISIM_PORTS; i++) {
		shift = i * APMU_ISIM_STRIDE;
		c = GATE(APMU_ISIM_VCLK_CTRL, shift);
		c.mux_shift = shift + 1;
		c.mux_mask = 3;
		c.div_shift = shift + 3;
		c.div_width = 4;
		snprintf(name, sizeof(name), "k3_isim%u", i);
		k3_clock_register(sc, CLK_APMU_ISIM_VCLK0 + i, name,
		    sensor, nitems(sensor), c, 0);
	}
}

static void
k3_apmu(struct k3_ccu *sc, const char *osc)
{
	static const uint16_t pcie[] = {
		K3_PCIE_A, K3_PCIE_B, K3_PCIE_C, K3_PCIE_D, K3_PCIE_E
	};
	static const uint8_t usb[] = { 1, 4, 8, 12, 16 };
	static const uint16_t emac[] = {
		K3_APMU_EMAC0_CLK_RES_CTRL, K3_APMU_EMAC1_CLK_RES_CTRL,
		K3_APMU_EMAC2_CLK_RES_CTRL
	};
	const char *ptp[] = { osc, "k3_125m" };
	static const char *axi[] = { "k3_307m", "k3_409m" };
	static const char *ufs[] = {
		"k3_491m", "k3_409m", "k3_pll2_d6", "k3_pll2_d5"
	};
	static const char *sd01[] = {
		"k3_409m", "k3_614m", "k3_pll2_d8", "k3_pll2_d5",
		NULL, NULL, "k3_pll1_dx"
	};
	static const char *sd2[] = {
		"k3_409m", "k3_614m", "k3_pll2_d8", "k3_819m",
		NULL, NULL, "k3_pll1_dx"
	};
	static const struct {
		uint16_t reg;
		const char **parents;
	} sd[] = {
		{ APMU_SDH0_CLK_RES_CTRL, sd01 },
		{ APMU_SDH1_CLK_RES_CTRL, sd01 },
		{ APMU_SDH2_CLK_RES_CTRL, sd2 },
	};
	static const char *video[] = {
		"k3_614m", "k3_491m", "k3_819m", "k3_409m",
		"k3_1228m", "k3_pll2_d3", "k3_pll2_d4", "k3_pll2_d5"
	};
	struct k3_clk c;
	char name[K3_CLOCK_NAME_SIZE];
	u_int i, reg, idx, offset;

#define	SOURCE(r, s, mask)	\
	((SYSCON_READ_4(sc->syscon.syscon, (r)) >> (s)) & (mask))
	c = (struct k3_clk){ .reg = K3_APMU_ACLK_CLK_CTRL, .mux_mask = 1,
	    .div_shift = 1, .div_width = 2, .fc = K3_APMU_ACLK_FC,
	    .system = true };
	k3_clock_register(sc, CLK_APMU_AXICLK, "k3_axi", axi, nitems(axi),
	    c, 0);
	k3_core_clocks(sc);
	k3_camera_clocks(sc);
	k3_espi_clocks(sc);
	k3_bus_clocks(sc);
	for (i = 0; i < nitems(pcie); i++) {
		reg = pcie[i];
		snprintf(name, sizeof(name), "k3_pcie%u_dbi", i);
		k3_clock(sc, CLK_APMU_PCIE_PORTA_DBI + i, name, "k3_axi",
		    GATE(reg, 0), 0);
		snprintf(name, sizeof(name), "k3_pcie%u_mstr", i);
		k3_clock(sc, CLK_APMU_PCIE_PORTA_MSTE + 2 * i, name,
		    "k3_pll2_d6", GATE(reg, 2), 0);
		snprintf(name, sizeof(name), "k3_pcie%u_slv", i);
		k3_clock(sc, CLK_APMU_PCIE_PORTA_SLV + 2 * i, name,
		    "k3_pll2_d6", GATE(reg, 1), 0);
	}
	for (i = 0; i < nitems(usb); i++) {
		snprintf(name, sizeof(name), "k3_usb%u_bus", i);
		k3_clock(sc, CLK_APMU_USB2_BUS + i, name, "k3_axi",
		    GATE(0x5c, usb[i]), 0);
	}
	{
		static const char *aes[] = { "k3_204m", "k3_102m" };

		c = GATE(APMU_AES_CLK_RES_CTRL, 5);
		c.mux_shift = 6;
		c.mux_mask = 1;
		c.reset_mask = APMU_AES_WTM_RESET_N;
		k3_clock_register(sc, CLK_APMU_AES_WTM, "k3_aes_wtm", aes,
		    nitems(aes), c, 0);
	}
	{
		static const char *qspi[] = {
			"k3_409m", "k3_pll2_d8", "k3_307m", "k3_245m",
			NULL, "k3_pll1_dx", "k3_491m", NULL
		};
		uint32_t boot;

		/* Firmware may still be executing from the flash window. */
		boot = SYSCON_READ_4(sc->syscon.syscon, APMU_QSPI_CLK_RES_CTRL);
		c = GATE(APMU_QSPI_CLK_RES_CTRL, 4);
		c.mux_shift = 6;
		c.mux_mask = APMU_QSPI_SOURCE_MASK;
		c.div_shift = 9;
		c.div_width = 3;
		c.fc = APMU_QSPI_FC;
		idx = (boot >> c.mux_shift) & c.mux_mask;
		if (idx < nitems(qspi) && qspi[idx] != NULL)
			k3_clock_register(sc, CLK_APMU_QSPI, "k3_qspi", qspi,
			    nitems(qspi), c, (boot & c.gate) != 0 ? KEEP : 0);
		c = GATE(APMU_QSPI_CLK_RES_CTRL, 3);
		k3_clock(sc, CLK_APMU_QSPI_BUS, "k3_qspi_bus", "k3_axi",
		    c, (boot & c.gate) != 0 ? KEEP : 0);
	}
	k3_clock(sc, CLK_APMU_DMA, "k3_dma", "k3_axi",
	    GATE(APMU_DMA_CLK_RES_CTRL, 3), 0);
	k3_clock(sc, CLK_APMU_DTC, "k3_dtc", "k3_axi",
	    GATE(APMU_DTC_CLK_RES_CTRL, 3), 0);
	k3_clock(sc, CLK_APMU_MC_AHB, "k3_mc_ahb", "k3_axi",
	    GATE(APMU_PMUA_MC_CTRL, 1), 0);
	c = GATE(APMU_UFS_CLK_RES_CTRL, 1);
	c.mux_shift = 2;
	c.mux_mask = APMU_UFS_SOURCE_MASK;
	c.div_shift = 5;
	c.div_width = 3;
	c.fc = APMU_UFS_FC;
	c.reset_mask = APMU_UFS_RESET_N;
	idx = SOURCE(c.reg, c.mux_shift, c.mux_mask);
	if (idx < nitems(ufs))
		k3_clock_register(sc, CLK_APMU_UFS_ACLK, "k3_ufs_axi", ufs,
		    nitems(ufs), c, 0);
	k3_clock(sc, CLK_APMU_UFS_REFCLK, "k3_ufs_ref", "k3_pll1_d64",
	    FACTOR(1, 2), 0);
	k3_clock(sc, CLK_APMU_SDH_AXI, "k3_sdh_axi", "k3_axi",
	    GATE(APMU_SDH0_CLK_RES_CTRL, 3), 0);
	CTASSERT(nitems(sd01) == nitems(sd2));
	for (i = 0; i < nitems(sd); i++) {
		c = GATE(sd[i].reg, 4);
		c.mux_shift = 5;
		c.mux_mask = APMU_SDH_SOURCE_MASK;
		c.div_shift = 8;
		c.div_width = 3;
		c.fc = APMU_SDH_FC;
		idx = SOURCE(c.reg, c.mux_shift, c.mux_mask);
		if (idx >= nitems(sd01) || sd[i].parents[idx] == NULL)
			continue;
		snprintf(name, sizeof(name), "k3_sdh%u", i);
		k3_clock_register(sc, CLK_APMU_SDH0 + i, name,
		    sd[i].parents, nitems(sd01), c, 0);
	}
	for (i = 0; i < nitems(emac); i++) {
		reg = emac[i];
		offset = i * (CLK_APMU_EMAC1_BUS - CLK_APMU_EMAC0_BUS);
		snprintf(name, sizeof(name), "k3_eth%u_bus", i);
		c = (struct k3_clk){ .reg = reg, .gate = APMU_EMAC_BUS_GATE };
		k3_clock(sc, CLK_APMU_EMAC0_BUS + offset, name, "k3_axi", c, 0);
		c = GATE(reg, 14);
		c.inverted = true;
		snprintf(name, sizeof(name), "k3_eth%u_ref", i);
		k3_clock(sc, CLK_APMU_EMAC0_REF + offset, name, "k3_25m", c, 0);
		snprintf(name, sizeof(name), "k3_eth%u_ptp", i);
		/* A running MAC uses the reference rate to scale timestamps. */
		c = (struct k3_clk){ .reg = reg, .mux_mask = 1,
		    .mux_shift = APMU_EMAC_PTP_SHIFT,
		    .busy_mask = APMU_EMAC_BUS_GATE };
		k3_clock_register(sc, CLK_APMU_EMAC0_1588 + offset, name,
		    ptp, nitems(ptp), c, 0);
		snprintf(name, sizeof(name), "k3_eth%u_tx", i);
		k3_clock(sc, CLK_APMU_EMAC0_RGMII_TX + offset, name, "k3_125m",
		    GATE(reg, 8), 0);
	}
	/* The VPU and GPU selectors have the same input order. */
	c = GATE(APMU_VPU_CLK_RES_CTRL, 3);
	c.mux_shift = 10;
	c.mux_mask = 7;
	c.div_shift = 13;
	c.div_width = 3;
	c.fc = 1U << 21;
	k3_clock_register(sc, CLK_APMU_VPU, "k3_vpu", video,
	    nitems(video), c, 0);
	idx = SOURCE(0xcc, 18, 7);
	c = GATE(0xcc, 4);
	c.div_shift = 12;
	c.div_width = 3;
	k3_clock(sc, CLK_APMU_GPU, "k3_gpu", video[idx], c, 0);
#undef SOURCE
}

static void
k3_dciu(struct k3_ccu *sc)
{

	k3_clock(sc, CLK_DCIU_HDMA, "k3_hdma", "k3_axi", GATE(0x234, 0), KEEP);
	k3_clock(sc, CLK_DCIU_DMA350, "k3_dma350", "k3_axi", GATE(0x238, 0), 0);
	k3_clock(sc, CLK_DCIU_C2_TCM_PIPE, "k3_c2_tcm", "k3_axi",
	    GATE(0x244, 0), 0);
	k3_clock(sc, CLK_DCIU_C3_TCM_PIPE, "k3_c3_tcm", "k3_axi",
	    GATE(0x248, 0), 0);
}

static int
k3_attach(device_t dev, enum k3_unit u)
{
	static const char *const inputs[] = {
		"osc", "vctcxo_1m", "vctcxo_3m", "vctcxo_24m"
	};
	static const char *const upstream[] = {
		NULL, "k3_pll1_d8", "k3_apb", "k3_307m", "k3_axi"
	};
	static const u_int span[] = { K3_PLL8_REG + 2 * sizeof(uint32_t),
	    K3_MPMU_I2S_CTRL + sizeof(uint32_t),
	    APBC_SSPA5_CLK_RST + sizeof(uint32_t), 0x400, 0x24c };
	struct k3_ccu *sc = device_get_softc(dev);
	clk_t clk[4] = {}, parent;
	const char *ext[4] = {};
	int error, i;

	if (upstream[u] != NULL) {
		error = clk_get_by_name(dev, upstream[u], &parent);
		if (error != 0)
			return (error);
		clk_release(parent);
	}
	if (u == K3_PLL) {
		error = clk_get_by_ofw_index(dev, 0, 0, &clk[3]);
		if (error != 0)
			return (error);
		ext[3] = clk_get_name(clk[3]);
	} else if (u != K3_DCIU) {
		for (i = 0; i < nitems(inputs); i++) {
			error = clk_get_by_ofw_name(dev, 0, inputs[i], &clk[i]);
			if (error != 0)
				goto out;
			ext[i] = clk_get_name(clk[i]);
		}
	}
	if (bus_get_resource_count(dev, SYS_RES_MEMORY, 0) < span[u]) {
		error = ENXIO;
		goto out;
	}
	sc->unit = u;
	error = syscon_generic_attach(dev);
	if (error != 0)
		goto out;
	sc->domain = clkdom_create(dev);
	switch (u) {
	case K3_PLL:
		k3_plls(sc, ext[3]);
		break;
	case K3_MPMU:
		k3_mpmu(sc, ext);
		break;
	case K3_APBC:
		k3_apbc(sc, ext);
		break;
	case K3_APMU:
		k3_apmu(sc, ext[3]);
		k3_power_attach(dev, sc->syscon.syscon);
		break;
	case K3_DCIU:
		k3_dciu(sc);
		break;
	}
	error = clkdom_finit(sc->domain);
	if (error == 0 && u != K3_PLL)
		hwreset_register_ofw_provider(dev);
out:
	for (i = 0; i < nitems(clk); i++)
		if (clk[i] != NULL)
			clk_release(clk[i]);
	return (error);
}

static int
k3_detach(device_t dev)
{

	return (EBUSY);
}

/* Attach parents before consumers, irrespective of FDT order. */
#define	K3_UNIT(n, u, compat, desc, pass)				\
static int								\
n##_probe(device_t dev)							\
{									\
	if (!ofw_bus_status_okay(dev) ||					\
	    !ofw_bus_is_compatible(dev, "spacemit,k3-" compat))		\
		return (ENXIO);						\
	device_set_desc(dev, "SpacemiT K3 " desc);			\
	return (BUS_PROBE_DEFAULT);					\
}									\
static int								\
n##_attach(device_t dev)						\
{									\
	return (k3_attach(dev, u));					\
}									\
static device_method_t n##_methods[] = {					\
	DEVMETHOD(device_probe, n##_probe),				\
	DEVMETHOD(device_attach, n##_attach),				\
	DEVMETHOD(device_detach, k3_detach),				\
	DEVMETHOD(syscon_device_lock, k3_syscon_lock),		\
	DEVMETHOD(syscon_device_unlock, k3_syscon_unlock),	\
	DEVMETHOD(hwreset_assert, k3_reset_assert),			\
	DEVMETHOD(hwreset_is_asserted, k3_reset_status),			\
	DEVMETHOD_END							\
};									\
DEFINE_CLASS_1(n, n##_driver, n##_methods, sizeof(struct k3_ccu),	\
    syscon_generic_driver);						\
EARLY_DRIVER_MODULE(n, simplebus, n##_driver, 0, 0, pass)

K3_UNIT(k3pll, K3_PLL, "pll", "PLL controller",
    BUS_PASS_BUS + BUS_PASS_ORDER_LATE);
K3_UNIT(k3mpmu, K3_MPMU, "syscon-mpmu", "main power controller",
    BUS_PASS_BUS + BUS_PASS_ORDER_LAST);
K3_UNIT(k3apbc, K3_APBC, "syscon-apbc", "APB clock controller",
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_FIRST);
K3_UNIT(k3apmu, K3_APMU, "syscon-apmu", "application power controller",
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_EARLY);
K3_UNIT(k3dciu, K3_DCIU, "syscon-dciu", "DMA clock controller",
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_MIDDLE);
