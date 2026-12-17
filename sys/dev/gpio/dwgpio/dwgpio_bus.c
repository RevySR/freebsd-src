/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2019 Ruslan Bukin <br@bsdpad.com>
 *
 * This software was developed by SRI International and the University of
 * Cambridge Computer Laboratory (Department of Computer Science and
 * Technology) under DARPA contract HR0011-18-C-0016 ("ECATS"), as part of the
 * DARPA SSITH research programme.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#include "opt_clk.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>

#ifdef DEV_CLK
#include <dev/clk/clk.h>
#endif
#include <dev/fdt/simplebus.h>
#include <dev/fdt/fdt_common.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "dwgpio_if.h"

struct dwgpiobus_softc {
	device_t		dev;
	struct resource		*res[1];
#ifdef DEV_CLK
	clk_t			clocks[2];
#endif
};

static struct resource_spec dwgpio_spec[] = {
	{ SYS_RES_MEMORY,	0,	RF_ACTIVE },
	{ -1, 0 }
};

static int
dwgpiobus_probe(device_t dev)
{

	if (!ofw_bus_is_compatible(dev, "snps,dw-apb-gpio"))
		return (ENXIO);

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	device_set_desc(dev, "Synopsys® DesignWare® APB GPIO BUS");

	return (BUS_PROBE_DEFAULT);
}

static void
dwgpiobus_release(struct dwgpiobus_softc *sc)
{
#ifdef DEV_CLK
	int i;

	for (i = nitems(sc->clocks) - 1; i >= 0; i--)
		if (sc->clocks[i] != NULL)
			clk_release(sc->clocks[i]);
#endif
	bus_release_resources(sc->dev, dwgpio_spec, sc->res);
}

static int
dwgpiobus_attach(device_t dev)
{
	struct dwgpiobus_softc *sc;
	phandle_t node;
#ifdef DEV_CLK
	static const char *const names[] = { "bus", "db" };
	int i, index;
#endif
	int rv;

	sc = device_get_softc(dev);
	sc->dev = dev;

	node = ofw_bus_get_node(dev);
	if (node == -1)
		return (ENXIO);

	if (bus_alloc_resources(dev, dwgpio_spec, sc->res)) {
		device_printf(dev, "Could not allocate resources.\n");
		return (ENXIO);
	}

#ifdef DEV_CLK
	/* Older bindings do not specify either clock. */
	for (i = 0; i < nitems(names); i++) {
		if (ofw_bus_find_string_index(node, "clock-names", names[i],
		    &index) != 0)
			continue;
		rv = clk_get_by_ofw_index(dev, node, index, &sc->clocks[i]);
		if (rv == 0)
			rv = clk_enable(sc->clocks[i]);
		if (rv != 0)
			goto fail;
	}
#endif
	rv = simplebus_attach_impl(dev, SB_FLAG_NO_RANGES, node);
	if (rv != 0)
		goto fail;

	bus_attach_children(dev);
	return (0);
fail:
	dwgpiobus_release(sc);
	return (rv);
}

static int
dwgpiobus_detach(device_t dev)
{
	int rv;

	rv = simplebus_detach(dev);
	if (rv != 0)
		return (rv);
	dwgpiobus_release(device_get_softc(dev));

	return (0);
}

static int
dwgpiobus_write(device_t dev, bus_size_t offset, int val)
{
	struct dwgpiobus_softc *sc;

	sc = device_get_softc(dev);

	bus_write_4(sc->res[0], offset, val);

	return (0);
};

static int
dwgpiobus_read(device_t dev, bus_size_t offset)
{
	struct dwgpiobus_softc *sc;
	int val;

	sc = device_get_softc(dev);

	val = bus_read_4(sc->res[0], offset);

	return (val);
};

static device_method_t dwgpiobus_methods[] = {
	DEVMETHOD(device_probe,		dwgpiobus_probe),
	DEVMETHOD(device_attach,	dwgpiobus_attach),
	DEVMETHOD(device_detach,	dwgpiobus_detach),

	DEVMETHOD(dwgpio_write,		dwgpiobus_write),
	DEVMETHOD(dwgpio_read,		dwgpiobus_read),

	DEVMETHOD_END
};

DEFINE_CLASS_1(dwgpiobus, dwgpiobus_driver, dwgpiobus_methods,
    sizeof(struct dwgpiobus_softc), simplebus_driver);

EARLY_DRIVER_MODULE(dwgpiobus, simplebus, dwgpiobus_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_MIDDLE);
MODULE_VERSION(dwgpiobus, 1);
