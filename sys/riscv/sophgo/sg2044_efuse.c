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

#include <dev/clk/clk.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "nvmem_if.h"

#define	EFUSE_SIZE	0x400
#define	EFUSE_MODE	0x00
#define	 MODE_MASK	0x03
#define	 MODE_READ	0x02
#define	 BOOT_DONE	0x80
#define	EFUSE_ADDR	0x04
#define	EFUSE_DATA	0x0c

struct sgefuse_softc {
	struct resource	*regs;
	struct mtx	lock;
	clk_t		clks[2];
};

static int
sgefuse_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2044-efuse"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2044 eFuse controller");
	return (BUS_PROBE_DEFAULT);
}

static int
sgefuse_attach(device_t dev)
{
	struct sgefuse_softc *sc = device_get_softc(dev);
	static const char *const names[] = { "core", "apb" };
	int error, i, rid;

	for (i = 0; i < nitems(names); i++) {
		error = clk_get_by_ofw_name(dev, 0, names[i], &sc->clks[i]);
		if (error != 0)
			goto fail;
		error = clk_enable(sc->clks[i]);
		if (error != 0) {
			clk_release(sc->clks[i]);
			goto fail;
		}
	}
	rid = 0;
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL) {
		error = ENXIO;
		goto fail;
	}
	mtx_init(&sc->lock, "SG2044 eFuse", NULL, MTX_DEF);
	OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)), dev);
	return (0);
fail:
	while (i > 0)
		clk_release(sc->clks[--i]);
	return (error);
}

static int
sgefuse_wait(struct sgefuse_softc *sc)
{
	u_int i;

	for (i = 0; i < 10000; i++) {
		if ((bus_read_4(sc->regs, EFUSE_MODE) &
		    (BOOT_DONE | MODE_MASK)) == BOOT_DONE)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

/* A byte-addressed NVMEM cell may straddle several 32-bit words. */
static int
sgefuse_read(device_t dev, uint32_t offset, uint32_t size, uint8_t *buf)
{
	struct sgefuse_softc *sc = device_get_softc(dev);
	uint32_t mode, word;
	u_int skip, n;
	int error;

	if (offset > EFUSE_SIZE || size > EFUSE_SIZE - offset)
		return (EINVAL);
	if (size == 0)
		return (0);

	mtx_lock(&sc->lock);
	error = sgefuse_wait(sc);
	while (size != 0 && error == 0) {
		bus_write_4(sc->regs, EFUSE_ADDR, offset / 4);
		mode = bus_read_4(sc->regs, EFUSE_MODE);
		bus_write_4(sc->regs, EFUSE_MODE, (mode & ~MODE_MASK) |
		    MODE_READ);
		error = sgefuse_wait(sc);
		if (error != 0)
			break;
		word = bus_read_4(sc->regs, EFUSE_DATA);
		skip = offset % 4;
		n = MIN(4 - skip, size);
		memcpy(buf, (uint8_t *)&word + skip, n);
		offset += n;
		buf += n;
		size -= n;
	}
	mtx_unlock(&sc->lock);
	return (error);
}

static device_method_t sgefuse_methods[] = {
	DEVMETHOD(device_probe,		sgefuse_probe),
	DEVMETHOD(device_attach,	sgefuse_attach),
	DEVMETHOD(nvmem_read,		sgefuse_read),
	DEVMETHOD_END
};

static driver_t sgefuse_driver = {
	"sgefuse", sgefuse_methods, sizeof(struct sgefuse_softc)
};
DRIVER_MODULE(sg2044_efuse, simplebus, sgefuse_driver, 0, 0);
