/*
 * Copyright (c) 2026 Bojan Novković <bnovkov@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Generic clock routines for the SpacemiT K1 SoC.
 *
 * Written using SpacemiT's K1 Chip Product Documentation,
 * Section 9., "Top System (1/2)", available at
 * https://www.spacemit.com/community/document/
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/mutex.h>

#include <machine/bus.h>
#include <sys/rman.h>
#include <machine/resource.h>

#include <dev/fdt/simplebus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/clk.h>

#include <dev/hwreset/hwreset.h>

#include <dev/syscon/syscon.h>

#include "k1_clk.h"
#include "syscon_if.h"
#include "clkdev_if.h"
#include "hwreset_if.h"

#define K1_CLK_FCREQ_TIMEOUT_US	5000
#define K1_HZ_PER_MHZ		1000000

#define DEVICE_LOCK(_clk)				\
	CLKDEV_DEVICE_LOCK(clknode_get_device(_clk))
#define DEVICE_UNLOCK(_clk)				\
	CLKDEV_DEVICE_UNLOCK(clknode_get_device(_clk))

#define READ4(sc, reg)		bus_read_4((sc)->syscon.mem_res, (reg))
#define WRITE4(sc, reg, val)	bus_write_4((sc)->syscon.mem_res, (reg), (val))

static int
k1_clk_register(struct clkdom *clkdom,
    const struct k1_clk_def *clkdef, clknode_class_t class)
{
	struct k1_clk_def *sc;
	struct clknode *clk;

	clk = clknode_create(clkdom, class,
	    &clkdef->clkdef);
	if (clk == NULL)
		return (1);

	sc = clknode_get_softc(clk);
	*sc = *clkdef;
	clknode_register(clkdom, clk);

	return (0);
}

static void
k1_clkdev_lock(device_t dev)
{

	SYSCON_DEVICE_LOCK(dev);
}

static void
k1_clkdev_unlock(device_t dev)
{

	SYSCON_DEVICE_UNLOCK(dev);
}

int
k1_clk_attach(device_t dev)
{
	struct k1_clkdev_softc *sc;
	clknode_class_t class;
	struct clknode *clk;
	int error, i;

	sc = device_get_softc(dev);
	sc->clkdom = clkdom_create(dev);
	if (sc->clkdom == NULL)
		return (ENOMEM);
	error = syscon_generic_attach(dev);
	if (error != 0)
		return (error);

	class = sc->clknode_class != NULL ?
	    sc->clknode_class : &k1_clknode_class;
	for (i = 0; i < sc->nclks; i++) {
		error = k1_clk_register(sc->clkdom, &sc->clks[i], class);
		if (error != 0) {
			device_printf(dev, "Failed to register clock '%s'\n",
			    sc->clks[i].clkdef.name);
			(void)DEVICE_DETACH(dev);
			return (error);
		}
	}

	error = clkdom_finit(sc->clkdom);
	if (error != 0) {
		device_printf(dev, "clkdom_finit() returned %d\n", error);
		(void)DEVICE_DETACH(dev);
		return (error);
	}

	/* Keep the parent path enabled as well as the critical gate. */
	clkdom_xlock(sc->clkdom);
	for (i = 0; i < sc->nclks; i++) {
		if ((sc->clks[i].clkdef.flags & CLK_NODE_CANNOT_STOP) == 0)
			continue;
		clk = clknode_find_by_id(sc->clkdom, sc->clks[i].clkdef.id);
		error = clk != NULL ? clknode_enable(clk) : ENOENT;
		if (error != 0)
			device_printf(dev, "cannot enable %s: %d\n",
			    sc->clks[i].clkdef.name, error);
	}
	clkdom_unlock(sc->clkdom);
	if (sc->resets != NULL)
		hwreset_register_ofw_provider(dev);
	if (bootverbose)
		clkdom_dump(sc->clkdom);

	return (0);
}

static int
k1_clkdev_reset_assert(device_t dev, intptr_t id, bool assert)
{
	struct k1_clkdev_softc *sc;
	const struct k1_reset_def *rdef;
	uint32_t val;

	sc = device_get_softc(dev);

	if (id < 0 || id >= sc->nresets)
		return (EINVAL);
	rdef = &sc->resets[id];
	if (rdef->mask == 0)
		return (EINVAL);

	val = assert == rdef->active_high ? rdef->mask : 0;
	return (SYSCON_MODIFY_4(sc->syscon.syscon, rdef->reg,
	    rdef->mask, val));
}

static int
k1_clkdev_reset_status(device_t dev, intptr_t id, bool *asserted)
{
	struct k1_clkdev_softc *sc = device_get_softc(dev);
	const struct k1_reset_def *rdef;
	uint32_t val;

	if (id < 0 || id >= sc->nresets || sc->resets[id].mask == 0)
		return (EINVAL);
	rdef = &sc->resets[id];
	val = SYSCON_READ_4(sc->syscon.syscon, rdef->reg);
	*asserted = ((val & rdef->mask) != 0) == rdef->active_high;
	return (0);
}

static device_method_t k1_clkdev_methods[] = {
	/* clkdev interface */
	DEVMETHOD(clkdev_device_lock,	k1_clkdev_lock),
	DEVMETHOD(clkdev_device_unlock,	k1_clkdev_unlock),

	/* Reset interface */
	DEVMETHOD(hwreset_assert,	k1_clkdev_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	k1_clkdev_reset_status),

	DEVMETHOD_END
};
DEFINE_CLASS_1(k1_clkdev, k1_clkdev_driver, k1_clkdev_methods,
    sizeof(struct k1_clkdev_softc), syscon_generic_driver);

int
k1_clk_set_gate(struct clknode *clk, bool enable)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *clk_sc;
	uint32_t reg;

	sc = device_get_softc(clknode_get_device(clk));
	clk_sc = clknode_get_softc(clk);
	if (clk_sc->gate_mask == 0)
		return (0);

	DEVICE_LOCK(clk);
	reg = READ4(sc, clk_sc->reg);
	if (enable)
		reg |= clk_sc->gate_mask;
	else
		reg &= ~clk_sc->gate_mask;
	WRITE4(sc, clk_sc->reg, reg);
	DEVICE_UNLOCK(clk);

	return (0);
}

static int
k1_clk_recalc_freq(struct clknode *clk, uint64_t *freq)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *def;
	uint32_t val;

	def = clknode_get_softc(clk);
	if (def->div_nbits == 0)
		return (0);

	sc = device_get_softc(clknode_get_device(clk));
	DEVICE_LOCK(clk);
	val = READ4(sc, def->reg);
	DEVICE_UNLOCK(clk);
	val = (val >> def->div_shift) & ((1U << def->div_nbits) - 1);
	*freq /= val + 1;
	return (0);
}

static bool
k1_clk_rounding_check(uint64_t curfreq, uint64_t req, int flags)
{
	switch (CLK_SET_ROUND(flags)) {
	case CLK_SET_ROUND_DOWN:
		return curfreq <= req;
	case CLK_SET_ROUND_UP:
		return curfreq >= req;
	case CLK_SET_ROUND_EXACT:
		/* CLK_SET_ROUND_EXACT is enforced in 'k1_clk_set_freq'. */
	case CLK_SET_ROUND_ANY:
	default:
		return true;
	}
}

/*
 * Find the closest matching rate given the requested frequency 'req' and
 * rounding mode in 'flags' by going through all possible combinations of
 * frequency divisor values and parent clock rates.
 */
static uint64_t
k1_clk_find_best_rate(struct clknode *clk, struct k1_clk_def *sc, uint64_t req,
    int flags, int *parentp, uint32_t *divp)
{
	uint64_t best_match, best_delta, p_freq, candidate_freq;
	uint32_t i, divmax, best_div;
	struct clknode *p_clk;
	const char **p_names;
	int best_parent;
	int p_idx;

	best_div = 1;
	best_match = 0;
	best_parent = 0;
	best_delta = UINT64_MAX;
	p_names = clknode_get_parent_names(clk);
	for (p_idx = 0; p_idx != clknode_get_parents_num(clk); p_idx++) {
		p_clk = clknode_find_by_name(p_names[p_idx]);
		if (p_clk == NULL || clknode_get_freq(p_clk, &p_freq) != 0)
			continue;

		divmax = 1 << sc->div_nbits;
		for (i = 1; i <= divmax; i++) {
			candidate_freq = p_freq / i;
			/* Some CPU OPP rates are specified in whole MHz. */
			if (sc->cpu && req % K1_HZ_PER_MHZ == 0 &&
			    candidate_freq / K1_HZ_PER_MHZ == req / K1_HZ_PER_MHZ) {
				*parentp = p_idx;
				*divp = i;
				return (candidate_freq);
			}
			if (clk_freq_diff(req, candidate_freq) < best_delta &&
			    k1_clk_rounding_check(candidate_freq, req, flags)) {
				best_match = candidate_freq;
				best_parent = p_idx;
				best_delta = clk_freq_diff(req, candidate_freq);
				best_div = i;
			}
		}
	}

	*parentp = best_parent;
	*divp = best_div;

	return (best_match);
}

/*
 * Certain clocks must perform a "frequency change request" after
 * reparenting or changing the clock's frequency divisor. This is done
 * by setting the appropriate FC bit in the clock's configuration
 * register and waiting until the hardware clears it, indicating
 * that the clock's divisor or parent index was successfully updated.
 */
static int
k1_clk_send_fc_req(struct clknode *clk)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *clk_sc;
	uint32_t val;
	int retries;

	sc = device_get_softc(clknode_get_device(clk));
	clk_sc = clknode_get_softc(clk);

	if (clk_sc->fc_mask == 0)
		return (0);

	retries = K1_CLK_FCREQ_TIMEOUT_US;
	val = READ4(sc, clk_sc->reg);
	val |= clk_sc->fc_mask;
	WRITE4(sc, clk_sc->reg, val);
	while (retries-- > 0) {
		DELAY(1);
		val = READ4(sc, clk_sc->reg);
		if ((val & clk_sc->fc_mask) == 0)
			break;
	}
	if ((val & clk_sc->fc_mask) != 0) {
		/* The FC bit is still set, something went wrong. */
		return (ENXIO);
	}

	return (0);
}

static int
k1_clk_set_mux(struct clknode *clk, int idx)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *def;
	struct clknode *parent;
	uint32_t old, mask;
	int error;

	sc = device_get_softc(clknode_get_device(clk));
	def = clknode_get_softc(clk);
	if (def->read_only || def->mux_nbits == 0)
		return (EOPNOTSUPP);

	/* Keep the source running until both the mux and the FC acknowledge. */
	parent = NULL;
	if (def->cpu) {
		parent = clknode_get_parent(clk);
		error = clknode_enable(parent);
		if (error != 0)
			return (error);
	}

	mask = ((1U << def->mux_nbits) - 1) << def->mux_shift;
	DEVICE_LOCK(clk);
	old = READ4(sc, def->reg);
	WRITE4(sc, def->reg, (old & ~mask) | (idx << def->mux_shift));
	error = k1_clk_send_fc_req(clk);
	if (error != 0) {
		WRITE4(sc, def->reg, old);
		(void)k1_clk_send_fc_req(clk);
	}
	DEVICE_UNLOCK(clk);
	if (parent != NULL) {
		if (error != 0)
			clknode_disable(parent);
		else {
			if (def->held_parent != NULL)
				clknode_disable(def->held_parent);
			def->held_parent = parent;
		}
	}
	return (error);
}

static int
k1_clk_set_freq(struct clknode *clk, uint64_t fparent, uint64_t *fout,
    int flags, int *stop)
{
	uint32_t best_div, div_mask;
	int best_parent;
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *clk_sc;
	uint64_t best_match;
	uint32_t val;
	device_t dev;
	int error;
	bool reparent;

	dev = clknode_get_device(clk);
	sc = device_get_softc(clknode_get_device(clk));
	clk_sc = clknode_get_softc(clk);

	if (clk_sc->read_only) {
		*stop = 1;
		return (fparent == *fout ? 0 : ERANGE);
	}
	best_match = k1_clk_find_best_rate(clk, clk_sc, *fout, flags,
	    &best_parent, &best_div);
	*stop = 1;
	if (best_match == 0 ||
	    (best_match != *fout &&
		CLK_SET_ROUND(flags) == CLK_SET_ROUND_EXACT))
		return (ERANGE);

	*fout = best_match;
	if ((flags & CLK_SET_DRYRUN) != 0)
		return (0);

	/* Changing the parent calls back into k1_clk_recalc_freq(). */
	reparent = clk_sc->mux_nbits != 0 &&
	    clknode_get_parent_idx(clk) != best_parent;
	if (reparent) {
		error = clknode_set_parent_by_idx(clk, best_parent);
		if (error != 0)
			return (error);
	}

	DEVICE_LOCK(clk);
	if (clk_sc->div_nbits != 0) {
		div_mask = (1 << clk_sc->div_nbits) - 1;
		val = READ4(sc, clk_sc->reg);
		val &= ~(div_mask << clk_sc->div_shift);

		/* The final divisor value is calculated as 'div_value' + 1. */
		val |= (best_div - 1) << clk_sc->div_shift;
		WRITE4(sc, clk_sc->reg, val);

		if (k1_clk_send_fc_req(clk) != 0) {
			device_printf(dev,
			    "%s: failed div frequency change request for '%s'\n",
			    __func__, clk_sc->clkdef.name);
			DEVICE_UNLOCK(clk);
			return (ENXIO);
		}
	}
	DEVICE_UNLOCK(clk);

	return (0);
}

static int
k1_clk_init(struct clknode *clk, device_t dev)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *clk_sc;
	uint32_t val, mux_mask;
	int pidx;

	sc = device_get_softc(clknode_get_device(clk));
	clk_sc = clknode_get_softc(clk);

	if (clk_sc->mux_nbits == 0) {
		clknode_init_parent_idx(clk, 0);
		return (0);
	}
	DEVICE_LOCK(clk);
	val = READ4(sc, clk_sc->reg);
	DEVICE_UNLOCK(clk);
	mux_mask = (1 << clk_sc->mux_nbits) - 1;
	pidx = (val >> clk_sc->mux_shift) & mux_mask;

	clknode_init_parent_idx(clk, pidx);

	return (0);
}

static clknode_method_t k1_clknode_methods[] = {
	CLKNODEMETHOD(clknode_init,		k1_clk_init),
	CLKNODEMETHOD(clknode_set_mux,		k1_clk_set_mux),
	CLKNODEMETHOD(clknode_recalc_freq,	k1_clk_recalc_freq),
	CLKNODEMETHOD(clknode_set_gate,		k1_clk_set_gate),
	CLKNODEMETHOD(clknode_set_freq,		k1_clk_set_freq),
	CLKNODEMETHOD_END
};

DEFINE_CLASS_1(k1_clknode, k1_clknode_class,
    k1_clknode_methods, sizeof(struct k1_clk_def), clknode_class);
