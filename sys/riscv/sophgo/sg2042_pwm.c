/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/pwm/pwmbus.h>
#include <dev/pwm/pwmc.h>
#include "pwmbus_if.h"

#define	NCHANNELS	4
#define	POLARITY	0x40
#define	PWMSTART	0x44
#define	OUTPUT_EN	0xd0
#define	HIGH(n)		((n) * 8)
#define	PERIOD(n)	((n) * 8 + 4)

struct sgpwm_softc {
	struct resource	*regs;
	struct mtx	lock;
	hwreset_t	reset;
	clk_t		clk;
	uint64_t	rate;
	uint32_t	period[NCHANNELS];
	uint32_t	duty[NCHANNELS];
	bool		has_start;
};

static int
sgpwm_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-pwm"))
		device_set_desc(dev, "SOPHGO SG2044 PWM controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-pwm"))
		device_set_desc(dev, "SOPHGO SG2042 PWM controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgpwm_attach(device_t dev)
{
	struct sgpwm_softc *sc = device_get_softc(dev);
	int rid = 0, error, i;

	error = clk_get_by_ofw_name(dev, 0, "apb", &sc->clk);
	if (error != 0)
		return (error);
	if ((error = clk_enable(sc->clk)) != 0 ||
	    (error = clk_get_freq(sc->clk, &sc->rate)) != 0)
		goto fail;
	if (sc->rate == 0 || sc->rate > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0 || (error = hwreset_deassert(sc->reset)) != 0)
		goto fail;
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL) {
		error = ENXIO;
		goto fail;
	}
	sc->has_start = ofw_bus_is_compatible(dev, "sophgo,sg2044-pwm");
	if (sc->has_start && rman_get_size(sc->regs) < OUTPUT_EN + 4) {
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		error = EINVAL;
		goto fail;
	}
	mtx_init(&sc->lock, "SOPHGO PWM", NULL, MTX_DEF);
	for (i = 0; i < NCHANNELS; i++) {
		sc->period[i] = bus_read_4(sc->regs, PERIOD(i));
		sc->duty[i] = bus_read_4(sc->regs, HIGH(i));
	}
	if (device_add_child(dev, "pwmbus", DEVICE_UNIT_ANY) == NULL) {
		mtx_destroy(&sc->lock);
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		error = ENXIO;
		goto fail;
	}
	OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)), dev);
	bus_attach_children(dev);
	return (0);
fail:
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	clk_release(sc->clk);
	return (error);
}

static bool
sgpwm_running(struct sgpwm_softc *sc, u_int n)
{

	if (sc->has_start)
		return ((bus_read_4(sc->regs, PWMSTART) & (1U << n)) != 0);
	return (bus_read_4(sc->regs, PERIOD(n)) != 0);
}

static void
sgpwm_apply(struct sgpwm_softc *sc, u_int n, bool enable)
{
	uint32_t start, mask, oe;

	if (sc->has_start) {
		mask = 1U << n;
		start = bus_read_4(sc->regs, PWMSTART) & ~mask;
		bus_write_4(sc->regs, PWMSTART, start);
		if (!enable)
			return;
		bus_write_4(sc->regs, PERIOD(n), sc->period[n]);
		bus_write_4(sc->regs, HIGH(n), sc->duty[n]);
		oe = bus_read_4(sc->regs, OUTPUT_EN);
		bus_write_4(sc->regs, OUTPUT_EN, oe | mask);
		bus_write_4(sc->regs, PWMSTART, start | mask);
		return;
	}
	bus_write_4(sc->regs, PERIOD(n), enable ? sc->period[n] : 0);
	bus_write_4(sc->regs, HIGH(n), enable ? sc->duty[n] : 0);
}

static int
sgpwm_config(device_t dev, u_int n, u_int period, u_int duty)
{
	struct sgpwm_softc *sc = device_get_softc(dev);
	uint64_t p;

	if (n >= NCHANNELS || duty > period)
		return (EINVAL);
	p = period * sc->rate / 1000000000;
	if (p == 0 || p > UINT32_MAX)
		return (ERANGE);
	mtx_lock(&sc->lock);
	sc->period[n] = p;
	sc->duty[n] = duty * sc->rate / 1000000000;
	if (sgpwm_running(sc, n))
		sgpwm_apply(sc, n, true);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgpwm_get_config(device_t dev, u_int n, u_int *period, u_int *duty)
{
	struct sgpwm_softc *sc = device_get_softc(dev);
	uint32_t p, d;

	if (n >= NCHANNELS)
		return (EINVAL);
	mtx_lock(&sc->lock);
	p = bus_read_4(sc->regs, PERIOD(n));
	d = bus_read_4(sc->regs, HIGH(n));
	if (!sgpwm_running(sc, n)) {
		p = sc->period[n];
		d = sc->duty[n];
	}
	mtx_unlock(&sc->lock);
	*period = howmany(p * 1000000000ULL, sc->rate);
	*duty = howmany(MIN(p, d) * 1000000000ULL, sc->rate);
	return (0);
}

static int
sgpwm_enable(device_t dev, u_int n, bool enable)
{
	struct sgpwm_softc *sc = device_get_softc(dev);

	if (n >= NCHANNELS)
		return (EINVAL);
	mtx_lock(&sc->lock);
	if (enable && sc->period[n] == 0) {
		mtx_unlock(&sc->lock);
		return (EINVAL);
	}
	sgpwm_apply(sc, n, enable);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgpwm_is_enabled(device_t dev, u_int n, bool *enabled)
{
	struct sgpwm_softc *sc = device_get_softc(dev);

	if (n >= NCHANNELS)
		return (EINVAL);
	mtx_lock(&sc->lock);
	*enabled = sgpwm_running(sc, n);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgpwm_set_flags(device_t dev, u_int n, uint32_t flags)
{
	struct sgpwm_softc *sc = device_get_softc(dev);
	uint32_t pol;

	if (n >= NCHANNELS || (flags & ~PWM_POLARITY_INVERTED) != 0)
		return (EINVAL);
	if (!sc->has_start)
		return (flags == 0 ? 0 : EOPNOTSUPP);
	mtx_lock(&sc->lock);
	pol = bus_read_4(sc->regs, POLARITY) & ~(1U << n);
	if (flags & PWM_POLARITY_INVERTED)
		pol |= 1U << n;
	bus_write_4(sc->regs, POLARITY, pol);
	if (sgpwm_running(sc, n))
		sgpwm_apply(sc, n, true);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgpwm_get_flags(device_t dev, u_int n, uint32_t *flags)
{
	struct sgpwm_softc *sc = device_get_softc(dev);

	if (n >= NCHANNELS)
		return (EINVAL);
	*flags = 0;
	if (sc->has_start && (bus_read_4(sc->regs, POLARITY) & (1U << n)))
		*flags = PWM_POLARITY_INVERTED;
	return (0);
}

static int
sgpwm_count(device_t dev, u_int *count)
{
	*count = NCHANNELS;
	return (0);
}

static phandle_t
sgpwm_node(device_t bus, device_t child)
{
	return (ofw_bus_get_node(bus));
}

static device_method_t sgpwm_methods[] = {
	DEVMETHOD(device_probe,			sgpwm_probe),
	DEVMETHOD(device_attach,		sgpwm_attach),
	DEVMETHOD(ofw_bus_get_node,		sgpwm_node),
	DEVMETHOD(pwmbus_channel_count,		sgpwm_count),
	DEVMETHOD(pwmbus_channel_config,	sgpwm_config),
	DEVMETHOD(pwmbus_channel_get_config,	sgpwm_get_config),
	DEVMETHOD(pwmbus_channel_set_flags,	sgpwm_set_flags),
	DEVMETHOD(pwmbus_channel_get_flags,	sgpwm_get_flags),
	DEVMETHOD(pwmbus_channel_enable,		sgpwm_enable),
	DEVMETHOD(pwmbus_channel_is_enabled,	sgpwm_is_enabled),
	DEVMETHOD_END
};

static driver_t sgpwm_driver = {
	"pwm", sgpwm_methods, sizeof(struct sgpwm_softc)
};
EARLY_DRIVER_MODULE(sgpwm, simplebus, sgpwm_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_MIDDLE);
