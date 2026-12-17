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
#include <sys/sx.h>

#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>
#include <dev/ichiic/ig4_reg.h>
#include <dev/ichiic/ig4_var.h>

struct dw_iic_softc {
	ig4iic_softc_t	base;
	clk_t		ref;
	hwreset_t	reset;
};

static phandle_t
dw_iic_node(device_t bus, device_t child)
{
	return (ofw_bus_get_node(bus));
}

static int
dw_iic_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "snps,designware-i2c"))
		return (ENXIO);
	device_set_desc(dev, "Synopsys DesignWare I2C controller");
	return (BUS_PROBE_DEFAULT);
}

static int
dw_iic_detach(device_t dev)
{
	struct dw_iic_softc *dw = device_get_softc(dev);
	ig4iic_softc_t *sc = &dw->base;
	int error;

	if (sc->platform_attached) {
		error = ig4iic_detach(sc);
		if (error != 0)
			return (error);
		device_delete_children(dev);
		sc->platform_attached = false;
	}
	if (sc->intr_res != NULL)
		bus_release_resource(dev, SYS_RES_IRQ, sc->intr_rid, sc->intr_res);
	if (sc->regs_res != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, sc->regs_rid,
		    sc->regs_res);
	if (dw->reset != NULL)
		hwreset_release(dw->reset);
	if (dw->ref != NULL)
		clk_release(dw->ref);
	return (0);
}

static int
dw_iic_attach(device_t dev)
{
	struct dw_iic_softc *dw = device_get_softc(dev);
	ig4iic_softc_t *sc = &dw->base;
	phandle_t node = ofw_bus_get_node(dev);
	uint64_t rate;
	uint32_t speed;
	int error;

	sc->dev = dev;
	sc->version = IG4_DW;
	if (OF_getencprop(node, "clock-frequency", &speed, sizeof(speed)) <= 0)
		speed = 100000;
	if (speed != 100000 && speed != 400000)
		return (EINVAL);
	sc->dw_speed = speed == 100000 ? IG4_CTL_SPEED_STD : IG4_CTL_SPEED_FAST;

	error = clk_get_by_ofw_index(dev, 0, 0, &dw->ref);
	if (error != 0)
		return (error);
	if ((error = clk_enable(dw->ref)) != 0 ||
	    (error = clk_get_freq(dw->ref, &rate)) != 0)
		goto fail;
	sc->dw_hw.ic_clock_rate = howmany(rate, 1000000);
	if (sc->dw_hw.ic_clock_rate == 0) {
		error = EINVAL;
		goto fail;
	}
	if (OF_hasprop(node, "resets")) {
		error = hwreset_get_by_ofw_idx(dev, 0, 0, &dw->reset);
		if (error != 0 || (error = hwreset_deassert(dw->reset)) != 0)
			goto fail;
	}
	error = ENXIO;
	sc->regs_res = bus_alloc_resource_any(dev, SYS_RES_MEMORY,
	    &sc->regs_rid, RF_ACTIVE);
	if (sc->regs_res == NULL ||
	    bus_read_4(sc->regs_res, IG4_REG_COMP_TYPE) != IG4_COMP_TYPE)
		goto fail;
	sc->intr_res = bus_alloc_resource_any(dev, SYS_RES_IRQ, &sc->intr_rid,
	    RF_ACTIVE);
	if (sc->intr_res == NULL)
		goto fail;
	sc->platform_attached = true;
	error = ig4iic_attach(sc);
	if (error == 0)
		return (0);
fail:
	dw_iic_detach(dev);
	return (error);
}

static int
dw_iic_suspend(device_t dev)
{
	return (ig4iic_suspend(device_get_softc(dev)));
}

static int
dw_iic_resume(device_t dev)
{
	return (ig4iic_resume(device_get_softc(dev)));
}

static device_method_t dw_iic_methods[] = {
	DEVMETHOD(device_probe,		dw_iic_probe),
	DEVMETHOD(device_attach,	dw_iic_attach),
	DEVMETHOD(device_detach,	dw_iic_detach),
	DEVMETHOD(device_suspend,	dw_iic_suspend),
	DEVMETHOD(device_resume,	dw_iic_resume),
	DEVMETHOD(ofw_bus_get_node,	dw_iic_node),
	DEVMETHOD(iicbus_transfer,	ig4iic_transfer),
	DEVMETHOD(iicbus_reset,		ig4iic_reset),
	DEVMETHOD(iicbus_callback,	ig4iic_callback),
	DEVMETHOD_END
};

static driver_t dw_iic_driver = {
	"dw_iic", dw_iic_methods, sizeof(struct dw_iic_softc)
};
DRIVER_MODULE(dw_iic, simplebus, dw_iic_driver, 0, 0);
DRIVER_MODULE(ofw_iicbus, dw_iic, ofw_iicbus_driver, 0, 0);
