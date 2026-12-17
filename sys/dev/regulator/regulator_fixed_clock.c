/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_platform.h"
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <dev/clk/clk.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/regulator/regulator.h>
#include "regdev_if.h"

struct regclk_node {
	clk_t clock;
	bool enabled;
};

static int
regclk_enable(struct regnode *reg, bool enable, int *delay)
{
	struct regclk_node *sc = regnode_get_softc(reg);
	struct regnode_std_param *param = regnode_get_stdparam(reg);
	int error;

	*delay = 0;
	if (sc->enabled == enable || (!enable && param->always_on))
		return (0);
	error = enable ? clk_enable(sc->clock) : clk_disable(sc->clock);
	if (error == 0) {
		sc->enabled = enable;
		if (enable)
			*delay = param->enable_delay;
	}
	return (error);
}

static int
regclk_stop(struct regnode *reg, int *delay)
{
	return (regclk_enable(reg, false, delay));
}

static int
regclk_status(struct regnode *reg, int *status)
{
	struct regclk_node *sc = regnode_get_softc(reg);

	*status = sc->enabled ? REGULATOR_STATUS_ENABLED : 0;
	return (0);
}

static int
regclk_voltage(struct regnode *reg, int *voltage)
{
	*voltage = regnode_get_stdparam(reg)->min_uvolt;
	return (0);
}

static regnode_method_t regclk_node_methods[] = {
	REGNODEMETHOD(regnode_enable,		regclk_enable),
	REGNODEMETHOD(regnode_stop,		regclk_stop),
	REGNODEMETHOD(regnode_status,		regclk_status),
	REGNODEMETHOD(regnode_get_voltage,	regclk_voltage),
	REGNODEMETHOD(regnode_check_voltage,	regnode_method_check_voltage),
	REGNODEMETHOD_END
};
DEFINE_CLASS_1(regclk_node, regclk_node_class, regclk_node_methods,
    sizeof(struct regclk_node), regnode_class);

static int
regclk_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "regulator-fixed-clock"))
		return (ENXIO);
	device_set_desc(dev, "Clock-controlled fixed regulator");
	return (BUS_PROBE_DEFAULT);
}

static int
regclk_attach(device_t dev)
{
	struct regnode_init_def def = { .id = 1 };
	struct regclk_node *sc;
	struct regnode *reg;
	phandle_t node = ofw_bus_get_node(dev);
	clk_t clock;
	int error;

	error = clk_get_by_ofw_index(dev, node, 0, &clock);
	if (error != 0)
		return (error);
	error = regulator_parse_ofw_stdparam(dev, node, &def);
	if (error != 0)
		goto fail;
	if (def.std_param.min_uvolt != def.std_param.max_uvolt) {
		error = EINVAL;
		goto fail;
	}
	OF_getencprop(node, "startup-delay-us", &def.std_param.enable_delay,
	    sizeof(def.std_param.enable_delay));
	reg = regnode_create(dev, &regclk_node_class, &def);
	if (reg == NULL) {
		error = ENXIO;
		goto fail;
	}
	sc = regnode_get_softc(reg);
	sc->clock = clock;
	if (regnode_register(reg) == NULL) {
		error = ENXIO;
		goto fail;
	}
	OF_prop_free(def.name);
	OF_prop_free(def.parent_name);
	return (0);
fail:
	OF_prop_free(def.name);
	OF_prop_free(def.parent_name);
	clk_release(clock);
	return (error);
}

static int
regclk_detach(device_t dev)
{
	return (EBUSY);
}

static device_method_t regclk_methods[] = {
	DEVMETHOD(device_probe,		regclk_probe),
	DEVMETHOD(device_attach,	regclk_attach),
	DEVMETHOD(device_detach,	regclk_detach),
	DEVMETHOD(regdev_map,		regdev_default_ofw_map),
	DEVMETHOD_END
};

static driver_t regclk_driver = { "regclk", regclk_methods, 0 };
EARLY_DRIVER_MODULE(regclk, ofwbus, regclk_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_EARLY);
EARLY_DRIVER_MODULE(regclk, simplebus, regclk_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_EARLY);
