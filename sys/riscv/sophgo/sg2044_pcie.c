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
#include <sys/proc.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <machine/intr.h>

#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pci_host_generic.h>
#include <dev/pci/pci_host_generic_fdt.h>

#include "pcib_if.h"
#include "pic_if.h"

#define	DBI_LINK	0x72c
#define	 LINK_UP	(1U << 4)
#define	 LINK_TRAINING	(1U << 29)
#define	DBI_MISC	0x8bc
#define	 RO_WRITE	(1U << 0)
#define	DBI_PCIE_CAP	0x70
#define	APP_INT_STATUS	0xc48
#define	APP_INT_ENABLE	0xca0
#define	 INT_MSI	(1U << 5)
#define	 INT_INTX	(0xfU << 1)

/* Unrolled outbound address translation unit. */
#define	ATU_CTRL1	0x00
#define	 ATU_CFG0	4
#define	 ATU_CFG1	5
#define	 ATU_MEM	0
#define	 ATU_IO		2
#define	 ATU_LARGE	(1U << 13)
#define	ATU_CTRL2	0x04
#define	 ATU_ENABLE	(1U << 31)
#define	ATU_BASE_LO	0x08
#define	ATU_BASE_HI	0x0c
#define	ATU_LIMIT_LO	0x10
#define	ATU_TARGET_LO	0x14
#define	ATU_TARGET_HI	0x18
#define	ATU_LIMIT_HI	0x20
#define	ATU_STRIDE	0x200

struct sg44pcie_softc {
	struct generic_pcie_fdt_softc	host;
	struct resource			*dbi;
	struct resource			*atu;
	struct resource			*cfg;
	struct resource			*app;
	struct resource			*irq;
	struct intr_irqsrc		pins[4];
	void				*cookie;
	struct mtx			lock;
	clk_t				clk;
};

static int
sg44pcie_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2044-pcie"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2044 PCIe host bridge");
	return (BUS_PROBE_DEFAULT);
}

static int
sg44pcie_window(struct sg44pcie_softc *sc, u_int index, u_int type,
    uint64_t cpu, uint64_t pci, uint64_t size)
{
	struct resource *atu = sc->atu;
	uint64_t limit;
	u_int i, reg;

	if (size == 0 || cpu > UINT64_MAX - (size - 1) ||
	    pci > UINT64_MAX - (size - 1))
		return (EINVAL);
	limit = cpu + size - 1;
	reg = index * ATU_STRIDE;
	bus_write_4(atu, reg + ATU_CTRL2, 0);
	bus_write_4(atu, reg + ATU_BASE_LO, (uint32_t)cpu);
	bus_write_4(atu, reg + ATU_BASE_HI, cpu >> 32);
	bus_write_4(atu, reg + ATU_LIMIT_LO, (uint32_t)limit);
	bus_write_4(atu, reg + ATU_LIMIT_HI, limit >> 32);
	bus_write_4(atu, reg + ATU_TARGET_LO, (uint32_t)pci);
	bus_write_4(atu, reg + ATU_TARGET_HI, pci >> 32);
	bus_write_4(atu, reg + ATU_CTRL1, type | ATU_LARGE);
	fence();
	bus_write_4(atu, reg + ATU_CTRL2, ATU_ENABLE);
	for (i = 0; i < 100; i++) {
		if ((bus_read_4(atu, reg + ATU_CTRL2) & ATU_ENABLE) != 0)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

static int
sg44pcie_setup(struct sg44pcie_softc *sc, phandle_t node)
{
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct pcie_range *r;
	pcell_t domain, buses[2];
	uint32_t misc, val;
	u_int index, type;
	int error, i;

	if (OF_getencprop(node, "linux,pci-domain", &domain, sizeof(domain)) ==
	    sizeof(domain))
		core->ecam = domain;
	if (OF_getencprop(node, "bus-range", buses, sizeof(buses)) ==
	    sizeof(buses)) {
		if (buses[0] >= buses[1] || buses[1] > PCI_BUSMAX)
			return (EINVAL);
		core->bus_start = buses[0];
		core->bus_end = buses[1];
	}

	/*
	 * Retain the firmware's inbound RAM windows and link configuration.
	 * Use the same outbound slots for I/O and low and high memory.
	 */
	for (i = 0; i < core->nranges; i++) {
		r = &core->ranges[i];
		if (r->res == NULL)
			return (ENXIO);
		if (FLAG_TYPE(r->flags) == FLAG_TYPE_IO) {
			index = 1;
			type = ATU_IO;
		} else {
			index = r->pci_base > UINT32_MAX ? 4 : 3;
			type = ATU_MEM;
		}
		error = sg44pcie_window(sc, index, type, r->phys_base,
		    r->pci_base, r->size);
		if (error != 0)
			return (error);
	}
	misc = bus_read_4(sc->dbi, DBI_MISC);
	bus_write_4(sc->dbi, DBI_MISC, misc | RO_WRITE);
	val = bus_read_4(sc->dbi, DBI_PCIE_CAP + PCIER_LINK_CAP);
	bus_write_4(sc->dbi, DBI_PCIE_CAP + PCIER_LINK_CAP,
	    val & ~PCIEM_LINK_CAP_ASPM);
	bus_write_4(sc->dbi, DBI_MISC, misc);
	val = bus_read_4(sc->app, APP_INT_ENABLE);
	bus_write_4(sc->app, APP_INT_ENABLE, (val & ~INT_INTX) | INT_MSI);
	fence();
	return (0);
}

/* The target BDF and access share a single 4 KiB aperture per port. */
static uint32_t
sg44pcie_config(device_t dev, u_int bus, u_int slot, u_int func, u_int reg,
    int width, bool write, uint32_t value)
{
	struct sg44pcie_softc *sc = device_get_softc(dev);
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct resource *res;
	uint32_t data, link, bdf, type;

	if (bus < core->bus_start || bus > core->bus_end ||
	    slot > PCI_SLOTMAX || func > PCI_FUNCMAX || reg > PCIE_REGMAX ||
	    (width != 1 && width != 2 && width != 4) ||
	    (reg & (width - 1)) != 0 ||
	    (bus == core->bus_start && (slot != 0 || func != 0)) ||
	    (bus == core->bus_start + 1 && slot != 0))
		return (~0U);

	data = ~0U;
	mtx_lock_spin(&sc->lock);
	if (bus == core->bus_start)
		res = sc->dbi;
	else {
		link = bus_read_4(sc->dbi, DBI_LINK);
		if ((link & (LINK_UP | LINK_TRAINING)) != LINK_UP)
			goto out;
		bdf = (bus << 24) | (slot << 19) | (func << 16);
		type = bus == core->bus_start + 1 ? ATU_CFG0 : ATU_CFG1;
		if (sg44pcie_window(sc, 0, type, rman_get_start(sc->cfg),
		    bdf, PCIE_REGMAX + 1) != 0)
			goto out;
		res = sc->cfg;
	}
	fence();
	switch (width) {
	case 1:
		if (write)
			bus_write_1(res, reg, value);
		else
			data = bus_read_1(res, reg);
		break;
	case 2:
		if (write)
			bus_write_2(res, reg, value);
		else
			data = bus_read_2(res, reg);
		break;
	case 4:
		if (write)
			bus_write_4(res, reg, value);
		else
			data = bus_read_4(res, reg);
		break;
	}
out:
	fence();
	mtx_unlock_spin(&sc->lock);
	return (data);
}

static uint32_t
sg44pcie_read_config(device_t dev, u_int bus, u_int slot, u_int func,
    u_int reg, int width)
{

	return (sg44pcie_config(dev, bus, slot, func, reg, width, false, 0));
}

static void
sg44pcie_write_config(device_t dev, u_int bus, u_int slot, u_int func,
    u_int reg, uint32_t value, int width)
{

	sg44pcie_config(dev, bus, slot, func, reg, width, true, value);
}

static void
sg44pcie_intx_mask(device_t dev, struct intr_irqsrc *isrc, bool mask)
{
	struct sg44pcie_softc *sc = device_get_softc(dev);
	uint32_t bit, enable;

	bit = 1U << (1 + (isrc - sc->pins));
	mtx_lock_spin(&sc->lock);
	enable = bus_read_4(sc->app, APP_INT_ENABLE);
	bus_write_4(sc->app, APP_INT_ENABLE,
	    mask ? enable & ~bit : enable | bit);
	fence();
	mtx_unlock_spin(&sc->lock);
}

static void
sg44pcie_enable(device_t dev, struct intr_irqsrc *isrc)
{

	sg44pcie_intx_mask(dev, isrc, false);
}

static void
sg44pcie_disable(device_t dev, struct intr_irqsrc *isrc)
{

	sg44pcie_intx_mask(dev, isrc, true);
}

static void
sg44pcie_post_filter(device_t dev, struct intr_irqsrc *isrc)
{

	/* The parent PLIC completes the shared level interrupt. */
	fence();
}

static int
sg44pcie_intr(void *arg)
{
	struct sg44pcie_softc *sc = arg;
	uint32_t pending;
	u_int pin;

	pending = (bus_read_4(sc->app, APP_INT_STATUS) >> 5) &
	    (bus_read_4(sc->app, APP_INT_ENABLE) >> 1) & 0xf;
	while (pending != 0) {
		pin = ffs(pending) - 1;
		pending &= ~(1U << pin);
		if (intr_isrc_dispatch(&sc->pins[pin], curthread->td_intr_frame))
			sg44pcie_disable(sc->host.base.dev, &sc->pins[pin]);
	}
	return (FILTER_HANDLED);
}

static int
sg44pcie_map_intr(device_t dev, struct intr_map_data *data,
    struct intr_irqsrc **isrc)
{
	struct sg44pcie_softc *sc = device_get_softc(dev);
	struct intr_map_data_fdt *fdt;

	if (data->type != INTR_MAP_DATA_FDT)
		return (EINVAL);
	fdt = (struct intr_map_data_fdt *)data;
	if (fdt->ncells != 1 || fdt->cells[0] >= nitems(sc->pins))
		return (EINVAL);
	*isrc = &sc->pins[fdt->cells[0]];
	return (0);
}

static int
sg44pcie_intx_attach(device_t dev)
{
	struct sg44pcie_softc *sc = device_get_softc(dev);
	phandle_t intc, parent;
	pcell_t *cells;
	int error, irq, ncells, rid;
	u_int i;

	intc = ofw_bus_find_child(ofw_bus_get_node(dev), "interrupt-controller");
	if (intc <= 0)
		return (ENXIO);
	error = ofw_bus_intr_by_rid(dev, intc, 0, &parent, &ncells, &cells);
	if (error != 0)
		return (error);
	irq = ofw_bus_map_intr(dev, parent, ncells, cells);
	OF_prop_free(cells);
	if (irq <= 0)
		return (ENXIO);
	rid = 0;
	error = bus_set_resource(dev, SYS_RES_IRQ, rid, irq, 1);
	if (error != 0)
		goto unmap;
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid, RF_ACTIVE);
	if (sc->irq == NULL) {
		error = ENXIO;
		goto delete;
	}
	for (i = 0; i < nitems(sc->pins); i++) {
		error = intr_isrc_register(&sc->pins[i], dev, 0, "%s,INT%c",
		    device_get_nameunit(dev), 'A' + i);
		if (error != 0)
			goto fail;
	}
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_MISC | INTR_MPSAFE,
	    sg44pcie_intr, NULL, sc, &sc->cookie);
	if (error != 0)
		goto fail;
	if (intr_pic_register(dev, OF_xref_from_node(intc)) != NULL)
		return (0);
	bus_teardown_intr(dev, sc->irq, sc->cookie);
	error = ENXIO;
fail:
	while (i > 0)
		intr_isrc_deregister(&sc->pins[--i]);
	bus_release_resource(dev, SYS_RES_IRQ, rid, sc->irq);
delete:
	bus_delete_resource(dev, SYS_RES_IRQ, rid);
unmap:
	intr_unmap_irq(irq);
	return (error);
}

static int
sg44pcie_attach(device_t dev)
{
	struct sg44pcie_softc *sc = device_get_softc(dev);
	struct resource **regs[] = { &sc->dbi, &sc->atu, &sc->cfg, &sc->app };
	static const char *names[] = { "dbi", "atu", "config", "app" };
	phandle_t node;
	device_t child;
	int error, i, rid;

	node = ofw_bus_get_node(dev);
	error = clk_get_by_ofw_name(dev, node, "core", &sc->clk);
	if (error != 0)
		return (error);
	error = clk_enable(sc->clk);
	if (error != 0) {
		clk_release(sc->clk);
		return (error);
	}

	mtx_init(&sc->lock, "SG2044 PCIe", NULL, MTX_SPIN);
	for (i = 0; i < nitems(regs); i++) {
		error = ofw_bus_find_string_index(node, "reg-names", names[i],
		    &rid);
		if (error != 0)
			goto fail;
		*regs[i] = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid,
		    RF_ACTIVE);
		if (*regs[i] == NULL) {
			error = ENXIO;
			goto fail;
		}
	}
	error = EINVAL;
	if (rman_get_size(sc->cfg) <= PCIE_REGMAX ||
	    rman_get_size(sc->dbi) <= PCIE_REGMAX ||
	    rman_get_size(sc->app) < APP_INT_ENABLE + 4 ||
	    rman_get_size(sc->atu) < 5 * ATU_STRIDE ||
	    (rman_get_start(sc->cfg) & PCIE_REGMAX) != 0)
		goto fail;
	sc->host.base.quirks = PCIE_CUSTOM_CONFIG_SPACE_QUIRK;
	error = pci_host_generic_setup_fdt(dev);
	if (error != 0)
		goto fail;
	error = sg44pcie_setup(sc, node);
	if (error != 0)
		goto destroy;
	child = device_add_child(dev, "pci", DEVICE_UNIT_ANY);
	if (child == NULL) {
		error = ENXIO;
		goto destroy;
	}
	/* A registered interrupt controller remains attached for system life. */
	error = sg44pcie_intx_attach(dev);
	if (error != 0) {
		device_delete_child(dev, child);
		goto destroy;
	}
	bus_attach_children(dev);
	return (0);
destroy:
	pci_host_generic_destroy_fdt(dev);
fail:
	while (i > 0) {
		i--;
		bus_release_resource(dev, SYS_RES_MEMORY,
		    rman_get_rid(*regs[i]), *regs[i]);
	}
	mtx_destroy(&sc->lock);
	clk_disable(sc->clk);
	clk_release(sc->clk);
	return (error);
}

static device_method_t sg44pcie_methods[] = {
	DEVMETHOD(device_probe,		sg44pcie_probe),
	DEVMETHOD(device_attach,	sg44pcie_attach),
	DEVMETHOD(device_shutdown,	bus_generic_shutdown),
	DEVMETHOD(pcib_read_config,	sg44pcie_read_config),
	DEVMETHOD(pcib_write_config,	sg44pcie_write_config),
	DEVMETHOD(pic_enable_intr,	sg44pcie_enable),
	DEVMETHOD(pic_disable_intr,	sg44pcie_disable),
	DEVMETHOD(pic_post_filter,	sg44pcie_post_filter),
	DEVMETHOD(pic_pre_ithread,	sg44pcie_disable),
	DEVMETHOD(pic_post_ithread,	sg44pcie_enable),
	DEVMETHOD(pic_map_intr,		sg44pcie_map_intr),
	DEVMETHOD_END
};

DEFINE_CLASS_1(pcib, sg44pcie_driver, sg44pcie_methods,
    sizeof(struct sg44pcie_softc), generic_pcie_fdt_driver);
DRIVER_MODULE(sg2044_pcie, simplebus, sg44pcie_driver, 0, 0);
