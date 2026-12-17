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

#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include "hwreset_if.h"

struct sgrst_softc {
	struct resource *regs;
	struct mtx lock;
};

static int
sgrst_assert(device_t dev, intptr_t id, bool assert)
{
	struct sgrst_softc *sc = device_get_softc(dev);
	uint32_t mask, reg, v;

	if (id < 0 || id / 32 >= rman_get_size(sc->regs) / 4)
		return (EINVAL);
	reg = id / 32 * 4;
	mask = 1U << (id % 32);
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->regs, reg);
	bus_write_4(sc->regs, reg, assert ? v & ~mask : v | mask);
	fence();
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgrst_status(device_t dev, intptr_t id, bool *asserted)
{
	struct sgrst_softc *sc = device_get_softc(dev);

	if (id < 0 || id / 32 >= rman_get_size(sc->regs) / 4)
		return (EINVAL);
	*asserted = (bus_read_4(sc->regs, id / 32 * 4) &
	    (1U << (id % 32))) == 0;
	return (0);
}

static int
sgrst_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-reset"))
		device_set_desc(dev, "SOPHGO SG2044 reset controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-reset"))
		device_set_desc(dev, "SOPHGO SG2042 reset controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgrst_attach(device_t dev)
{
	struct sgrst_softc *sc = device_get_softc(dev);
	int rid = 0;

	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL)
		return (ENXIO);
	mtx_init(&sc->lock, "SOPHGO reset", NULL, MTX_DEF);
	hwreset_register_ofw_provider(dev);
	return (0);
}

static device_method_t sgrst_methods[] = {
	DEVMETHOD(device_probe,		sgrst_probe),
	DEVMETHOD(device_attach,	sgrst_attach),
	DEVMETHOD(hwreset_assert,	sgrst_assert),
	DEVMETHOD(hwreset_is_asserted,	sgrst_status),
	DEVMETHOD_END
};

static driver_t sgrst_driver = {
	"sgrst", sgrst_methods, sizeof(struct sgrst_softc)
};
EARLY_DRIVER_MODULE(sgrst, simplebus, sgrst_driver, 0, 0,
    BUS_PASS_BUS + BUS_PASS_ORDER_LATE);
