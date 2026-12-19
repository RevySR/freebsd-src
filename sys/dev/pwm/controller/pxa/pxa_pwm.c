/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "pwmbus_if.h"

#define	PXA_PWM_CR		0x00
#define	PXA_PWM_DCR		0x04
#define	PXA_PWM_PCR		0x08
#define	PXA_PWM_CR_SD		(1U << 6)
#define	PXA_PWM_DCR_FULL_DUTY	(1U << 10)
#define	PXA_PWM_PRESCALE_DIV	1024
#define	PXA_PWM_PRESCALE_MAX	63
#define	PXA_PWM_NS_PER_SEC	1000000000ULL

static struct ofw_compat_data pxa_pwm_compat[] = {
	{ "spacemit,k3-pwm", 1 },
	{ "marvell,pxa910-pwm", 1 },
	{ NULL, 0 }
};

struct pxa_pwm_softc {
	device_t dev;
	device_t busdev;
	clk_t bus_clk;
	clk_t func_clk;
	hwreset_t reset;
	struct resource *res;
	uint64_t clk_freq;
	u_int period;
	u_int duty;
	bool enabled;
};

#define	PXA_PWM_READ(sc, reg)	bus_read_4((sc)->res, (reg))
#define	PXA_PWM_WRITE(sc, reg, val)	bus_write_4((sc)->res, (reg), (val))

static phandle_t
pxa_pwm_get_node(device_t bus, device_t child)
{

	return (ofw_bus_get_node(bus));
}

static int
pxa_pwm_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_search_compatible(dev, pxa_pwm_compat)->ocd_data)
		return (ENXIO);
	device_set_desc(dev, "PXA910 PWM controller");
	return (BUS_PROBE_DEFAULT);
}

static int
pxa_pwm_write_config(struct pxa_pwm_softc *sc, u_int period, u_int duty)
{
	uint64_t cycles, duty_cycles, period_cycles, prescale, pv;
	uint32_t dc;
	bool temporary;
	int error;

	if (period == 0 || duty > period)
		return (EINVAL);
	cycles = sc->clk_freq * period / PXA_PWM_NS_PER_SEC;
	period_cycles = MAX(cycles, 1);
	prescale = (period_cycles - 1) / PXA_PWM_PRESCALE_DIV;
	if (prescale > PXA_PWM_PRESCALE_MAX)
		return (ERANGE);
	pv = period_cycles / (prescale + 1) - 1;
	if (pv > UINT32_MAX)
		return (ERANGE);
	if (duty == period)
		dc = PXA_PWM_DCR_FULL_DUTY;
	else {
		duty_cycles = (pv + 1) * duty / period;
		if (duty_cycles > UINT32_MAX)
			return (ERANGE);
		dc = duty_cycles;
	}
	temporary = !sc->enabled;
	if (temporary) {
		error = clk_enable(sc->func_clk);
		if (error != 0)
			return (error);
	}
	PXA_PWM_WRITE(sc, PXA_PWM_CR, (uint32_t)prescale | PXA_PWM_CR_SD);
	PXA_PWM_WRITE(sc, PXA_PWM_DCR, dc);
	PXA_PWM_WRITE(sc, PXA_PWM_PCR, (uint32_t)pv);
	fence();
	if (temporary)
		(void)clk_disable(sc->func_clk);
	sc->period = period;
	sc->duty = duty;
	return (0);
}

static int
pxa_pwm_attach(device_t dev)
{
	struct pxa_pwm_softc *sc = device_get_softc(dev);
	phandle_t node;
	uint64_t rate;
	int error;

	sc->dev = dev;
	error = clk_get_by_ofw_name(dev, 0, "bus", &sc->bus_clk);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "func", &sc->func_clk);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->bus_clk);
	if (error != 0)
		goto fail;
	error = clk_get_freq(sc->func_clk, &rate);
	if (error != 0 || rate == 0 || rate > UINT32_MAX) {
		error = error != 0 ? error : ERANGE;
		goto fail;
	}
	sc->clk_freq = rate;
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = hwreset_deassert(sc->reset);
	if (error != 0)
		goto fail;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL) {
		error = ENXIO;
		goto fail;
	}
	node = ofw_bus_get_node(dev);
	OF_device_register_xref(OF_xref_from_node(node), dev);
	sc->busdev = device_add_child(dev, "pwmbus", DEVICE_UNIT_ANY);
	if (sc->busdev == NULL) {
		error = ENXIO;
		goto fail;
	}
	bus_attach_children(dev);
	return (0);

fail:
	if (sc->res != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->res);
	if (sc->enabled)
		(void)clk_disable(sc->func_clk);
	if (sc->reset != NULL) {
		(void)hwreset_assert(sc->reset);
		hwreset_release(sc->reset);
	}
	if (sc->bus_clk != NULL) {
		(void)clk_disable(sc->bus_clk);
		clk_release(sc->bus_clk);
	}
	if (sc->func_clk != NULL)
		clk_release(sc->func_clk);
	return (error);
}

static int
pxa_pwm_detach(device_t dev)
{
	struct pxa_pwm_softc *sc = device_get_softc(dev);
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	if (sc->res != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->res);
	if (sc->reset != NULL) {
		(void)hwreset_assert(sc->reset);
		hwreset_release(sc->reset);
	}
	if (sc->bus_clk != NULL) {
		(void)clk_disable(sc->bus_clk);
		clk_release(sc->bus_clk);
	}
	if (sc->func_clk != NULL)
		clk_release(sc->func_clk);
	return (0);
}

static int
pxa_pwm_channel_count(device_t dev, u_int *count)
{

	*count = 1;
	return (0);
}

static int
pxa_pwm_channel_config(device_t dev, u_int channel, u_int period, u_int duty)
{

	return (pxa_pwm_write_config(device_get_softc(dev), period, duty));
}

static int
pxa_pwm_channel_get_config(device_t dev, u_int channel, u_int *period,
    u_int *duty)
{
	struct pxa_pwm_softc *sc = device_get_softc(dev);

	*period = sc->period;
	*duty = sc->duty;
	return (0);
}

static int
pxa_pwm_channel_enable(device_t dev, u_int channel, bool enable)
{
	struct pxa_pwm_softc *sc = device_get_softc(dev);
	int error;

	if (enable == sc->enabled)
		return (0);
	if (enable)
		error = clk_enable(sc->func_clk);
	else
		error = clk_disable(sc->func_clk);
	if (error == 0)
		sc->enabled = enable;
	return (error);
}

static int
pxa_pwm_channel_is_enabled(device_t dev, u_int channel, bool *enabled)
{

	*enabled = ((struct pxa_pwm_softc *)device_get_softc(dev))->enabled;
	return (0);
}

static device_method_t pxa_pwm_methods[] = {
	DEVMETHOD(device_probe, pxa_pwm_probe),
	DEVMETHOD(device_attach, pxa_pwm_attach),
	DEVMETHOD(device_detach, pxa_pwm_detach),
	DEVMETHOD(ofw_bus_get_node, pxa_pwm_get_node),
	DEVMETHOD(pwmbus_channel_count, pxa_pwm_channel_count),
	DEVMETHOD(pwmbus_channel_config, pxa_pwm_channel_config),
	DEVMETHOD(pwmbus_channel_get_config, pxa_pwm_channel_get_config),
	DEVMETHOD(pwmbus_channel_enable, pxa_pwm_channel_enable),
	DEVMETHOD(pwmbus_channel_is_enabled, pxa_pwm_channel_is_enabled),
	DEVMETHOD_END
};

static driver_t pxa_pwm_driver = {
	"pwm", pxa_pwm_methods, sizeof(struct pxa_pwm_softc)
};

DRIVER_MODULE(pxa_pwm, simplebus, pxa_pwm_driver, 0, 0);
SIMPLEBUS_PNP_INFO(pxa_pwm_compat);
