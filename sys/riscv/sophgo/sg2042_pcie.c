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
#include <machine/md_var.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_pci.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pci_host_generic.h>
#include <dev/pci/pci_host_generic_fdt.h>

#include "pcib_if.h"

/* Cadence PCIe local management, root port and address translation. */
#define	LM_LINK			0x100000
#define	 LM_LINK_UP		(1U << 0)
#define	LM_ID			0x100044
#define	LM_BAR_CFG		0x100300
#define	 LM_PREFETCH_EN		(1U << 17)
#define	 LM_PREFETCH_64		(1U << 18)
#define	 LM_IO_EN		(1U << 19)
#define	 LM_IO_32		(1U << 20)
#define	RP_BASE			0x200000
#define	RP_CAP_OFFSET		0xc0
#define	RP_PCIE_CAP		(RP_BASE + RP_CAP_OFFSET)
#define	OB_REGION(n)		(0x400000 + 0x20 * (n))
#define	OB_PCI_LO(n)		(OB_REGION(n) + 0x00)
#define	OB_PCI_HI(n)		(OB_REGION(n) + 0x04)
#define	OB_DESC0(n)		(OB_REGION(n) + 0x08)
#define	 OB_MEM			0x02
#define	 OB_IO			0x06
#define	 OB_CFG0		0x0a
#define	 OB_CFG1		0x0b
#define	 OB_USE_RID		(1U << 23)
#define	OB_DESC1(n)		(OB_REGION(n) + 0x0c)
#define	OB_CPU_LO(n)		(OB_REGION(n) + 0x18)
#define	OB_CPU_HI(n)		(OB_REGION(n) + 0x1c)
#define	IB_NO_BAR_LO		0x400810
#define	IB_NO_BAR_HI		0x400814
#define	IB_MIN_BITS		8
#define	IB_MAX_BITS		64
#define	AT_LINKDOWN		0x400824
#define	ADDR_BITS(n)		((n) - 1)

struct sgpcie_softc {
	struct generic_pcie_fdt_softc	host;
	struct resource			*regs;
	struct resource			*cfg;
	struct mtx			lock;
};

static int
sgpcie_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2042-pcie-host"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2042 PCIe host bridge");
	return (BUS_PROBE_DEFAULT);
}

static void
sgpcie_window(struct resource *regs, u_int n, uint64_t cpu, uint64_t pci,
    u_int bits, uint32_t type, u_int bus)
{
	bus_write_4(regs, OB_PCI_LO(n), (uint32_t)pci | ADDR_BITS(bits));
	bus_write_4(regs, OB_PCI_HI(n), pci >> 32);
	bus_write_4(regs, OB_DESC1(n), bus);
	bus_write_4(regs, OB_CPU_LO(n), (uint32_t)cpu | ADDR_BITS(bits));
	bus_write_4(regs, OB_CPU_HI(n), cpu >> 32);
	bus_write_4(regs, OB_DESC0(n), OB_USE_RID | type);
}

/*
 * The no-BAR window passes PCI addresses through to the system bus.
 * Accept one identity mapping covering RAM.  A translated or partial
 * mapping would also require a different DMA tag for the endpoints.
 */
static int
sgpcie_dma_bits(phandle_t node, pcell_t *nbits)
{
	struct {
		pcell_t flags;
		pcell_t pci_hi, pci_lo;
		pcell_t cpu_hi, cpu_lo;
		pcell_t size_hi, size_lo;
	} range;
	uint64_t size;
	pcell_t space;
	int len;

	len = OF_getproplen(node, "dma-ranges");
	if (len > 0) {
		if (len != sizeof(range) || OF_getencprop(node, "dma-ranges",
		    (pcell_t *)&range, sizeof(range)) != sizeof(range))
			return (EINVAL);
		space = range.flags & OFW_PCI_PHYS_HI_SPACEMASK;
		if (space != OFW_PCI_PHYS_HI_SPACE_MEM32 &&
		    space != OFW_PCI_PHYS_HI_SPACE_MEM64)
			return (EINVAL);
		if (range.pci_hi != 0 || range.pci_lo != 0 ||
		    range.cpu_hi != 0 || range.cpu_lo != 0)
			return (EOPNOTSUPP);
		size = ((uint64_t)range.size_hi << 32) | range.size_lo;
		if (size == 0 || !powerof2(size))
			return (EINVAL);
		if (space == OFW_PCI_PHYS_HI_SPACE_MEM32 &&
		    size - 1 > BUS_SPACE_MAXADDR_32BIT)
			return (EINVAL);
		if (size < ptoa((vm_paddr_t)Maxmem))
			return (ERANGE);
		*nbits = flsll(size) - 1;
	} else if (OF_getencprop(node, "cdns,no-bar-match-nbits", nbits,
	    sizeof(*nbits)) != sizeof(*nbits))
		return (EINVAL);
	if (*nbits < IB_MIN_BITS || *nbits > IB_MAX_BITS)
		return (EINVAL);
	return (0);
}

static int
sgpcie_init(struct sgpcie_softc *sc)
{
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct resource *regs = sc->regs;
	struct pcie_range *range;
	pcell_t id, buses[2], nbits;
	phandle_t node;
	uint32_t val;
	int error, i;

	node = ofw_bus_get_node(core->dev);
	if (OF_getencprop(node, "bus-range", buses, sizeof(buses)) ==
	    sizeof(buses)) {
		if (buses[0] >= buses[1] || buses[1] > PCI_BUSMAX)
			return (EINVAL);
		core->bus_start = buses[0];
		core->bus_end = buses[1];
	}
	if (OF_getencprop(node, "linux,pci-domain", &id, sizeof(id)) ==
	    sizeof(id))
		core->ecam = id;
	error = sgpcie_dma_bits(node, &nbits);
	if (error != 0)
		return (error);
	for (i = 0; i < core->nranges; i++) {
		range = &core->ranges[i];
		if (range->res == NULL || range->size < 256 ||
		    !powerof2(range->size) ||
		    ((range->phys_base | range->pci_base) & (range->size - 1)))
			return (EINVAL);
	}

	/* Forward I/O and 64-bit prefetchable memory through the root port. */
	bus_write_4(regs, LM_BAR_CFG, LM_PREFETCH_EN | LM_PREFETCH_64 |
	    LM_IO_EN | LM_IO_32);
	if (OF_getencprop(node, "vendor-id", &id, sizeof(id)) == sizeof(id))
		bus_write_4(regs, LM_ID, id | (id << 16));
	if (OF_getencprop(node, "device-id", &id, sizeof(id)) == sizeof(id)) {
		val = bus_read_4(regs, RP_BASE + PCIR_VENDOR);
		bus_write_4(regs, RP_BASE + PCIR_VENDOR,
		    (val & 0xffff) | (id << 16));
	}
	bus_write_4(regs, RP_BASE + PCIR_REVID,
	    (PCIC_BRIDGE << 24) | (PCIS_BRIDGE_PCI << 16));

	/* Suppress ASPM advertisement and disable completion timeouts. */
	val = bus_read_4(regs, RP_PCIE_CAP + PCIER_LINK_CAP);
	bus_write_4(regs, RP_PCIE_CAP + PCIER_LINK_CAP,
	    val & ~PCIEM_LINK_CAP_ASPM);
	val = bus_read_4(regs, RP_PCIE_CAP + PCIER_DEVICE_CTL2);
	bus_write_4(regs, RP_PCIE_CAP + PCIER_DEVICE_CTL2,
	    (val & 0xffff) | PCIEM_CTL2_COMP_TIMO_DISABLE);

	/* Configuration cycles share region zero. */
	sgpcie_window(regs, 0, rman_get_start(sc->cfg), 0, 12, OB_CFG0,
	    core->bus_start);
	for (i = 0; i < core->nranges; i++) {
		range = &core->ranges[i];
		sgpcie_window(regs, i + 1, range->phys_base, range->pci_base,
		    flsll(range->size) - 1,
		    FLAG_TYPE(range->flags) == FLAG_TYPE_IO ? OB_IO : OB_MEM,
		    core->bus_start);
	}

	/* Inbound DMA and MSI messages use the system physical address. */
	bus_write_4(regs, IB_NO_BAR_HI, 0);
	bus_write_4(regs, IB_NO_BAR_LO, ADDR_BITS(nbits));
	fence();
	return (0);
}

static void
sgpcie_free(struct sgpcie_softc *sc)
{
	device_t dev = sc->host.base.dev;

	if (sc->cfg != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY,
		    rman_get_rid(sc->cfg), sc->cfg);
	if (sc->regs != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY,
		    rman_get_rid(sc->regs), sc->regs);
	mtx_destroy(&sc->lock);
}

static int
sgpcie_attach(device_t dev)
{
	struct sgpcie_softc *sc;
	phandle_t node;
	int error, reg, cfg;

	sc = device_get_softc(dev);
	node = ofw_bus_get_node(dev);
	if (ofw_bus_find_string_index(node, "reg-names", "reg", &reg) ||
	    ofw_bus_find_string_index(node, "reg-names", "cfg", &cfg))
		return (EINVAL);
	sc->host.base.dev = dev;
	mtx_init(&sc->lock, "SG2042 PCIe config", NULL, MTX_SPIN);
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &reg, RF_ACTIVE);
	sc->cfg = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &cfg, RF_ACTIVE);
	error = ENXIO;
	if (sc->regs == NULL || sc->cfg == NULL ||
	    (rman_get_start(sc->cfg) & PCIE_REGMAX) != 0 ||
	    rman_get_size(sc->regs) < AT_LINKDOWN + 4 ||
	    rman_get_size(sc->cfg) < PCIE_REGMAX + 1)
		goto fail;

	sc->host.base.quirks = PCIE_CUSTOM_CONFIG_SPACE_QUIRK;
	error = pci_host_generic_setup_fdt(dev);
	if (error != 0)
		goto fail;
	error = sgpcie_init(sc);
	if (error != 0) {
		pci_host_generic_destroy_fdt(dev);
		goto fail;
	}
	if (device_add_child(dev, "pci", DEVICE_UNIT_ANY) == NULL) {
		pci_host_generic_destroy_fdt(dev);
		error = ENXIO;
		goto fail;
	}
	bus_attach_children(dev);
	return (0);
fail:
	sgpcie_free(sc);
	return (error);
}

static int
sgpcie_detach(device_t dev)
{
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	pci_host_generic_destroy_fdt(dev);
	sgpcie_free(device_get_softc(dev));
	return (0);
}

/*
 * Downstream configuration cycles use one shared 4 KB window.  Serialize
 * retargeting it and the access itself, including subword writes.
 */
static uint32_t
sgpcie_config(device_t dev, u_int bus, u_int slot, u_int func, u_int reg,
    int bytes, bool write, uint32_t val)
{
	struct sgpcie_softc *sc = device_get_softc(dev);
	struct generic_pcie_core_softc *core = &sc->host.base;
	uint32_t mask, shift, data, off;

	if (bus < core->bus_start || bus > core->bus_end ||
	    slot > PCI_SLOTMAX || func > PCI_FUNCMAX || reg > PCIE_REGMAX ||
	    (bytes != 1 && bytes != 2 && bytes != 4) ||
	    (reg & (bytes - 1)) != 0)
		return (~0U);
	data = ~0U;
	mtx_lock_spin(&sc->lock);
	if (bus == core->bus_start) {
		if (slot != 0 || func != 0)
			goto done;
		/* Root port configuration registers require 32-bit accesses. */
		off = reg & ~3U;
		shift = (reg & 3) * 8;
		mask = UINT32_MAX >> (32 - bytes * 8);
		if (write) {
			if (bytes != 4) {
				data = bus_read_4(sc->regs, off);
				/* Do not replay write-one-to-clear status bits. */
				if (off == PCIR_COMMAND ||
				    off == (PCIR_SECSTAT_1 & ~3) ||
				    off == RP_CAP_OFFSET + PCIER_DEVICE_CTL ||
				    off == RP_CAP_OFFSET + PCIER_LINK_CTL ||
				    off == RP_CAP_OFFSET + PCIER_SLOT_CTL)
					data &= 0xffff;
				val = (data & ~(mask << shift)) |
				    ((val & mask) << shift);
			}
			bus_write_4(sc->regs, off, val);
		} else
			data = (bus_read_4(sc->regs, off) >> shift) & mask;
		goto done;
	}
	if ((bus_read_4(sc->regs, LM_LINK) & LM_LINK_UP) == 0)
		goto done;
	bus_write_4(sc->regs, AT_LINKDOWN, 0);
	bus_write_4(sc->regs, OB_PCI_LO(0),
	    PCIE_ADDR_OFFSET(bus, slot, func, 0) | ADDR_BITS(12));
	bus_write_4(sc->regs, OB_DESC0(0), OB_USE_RID |
	    (bus == core->bus_start + 1 ? OB_CFG0 : OB_CFG1));
	fence();
	if (write) {
		switch (bytes) {
		case 1:
			bus_write_1(sc->cfg, reg, val);
			break;
		case 2:
			bus_write_2(sc->cfg, reg, val);
			break;
		case 4:
			bus_write_4(sc->cfg, reg, val);
			break;
		}
	} else {
		switch (bytes) {
		case 1:
			data = bus_read_1(sc->cfg, reg);
			break;
		case 2:
			data = bus_read_2(sc->cfg, reg);
			break;
		case 4:
			data = bus_read_4(sc->cfg, reg);
			break;
		}
	}
done:
	fence();
	mtx_unlock_spin(&sc->lock);
	return (data);
}

static uint32_t
sgpcie_read_config(device_t dev, u_int bus, u_int slot, u_int func, u_int reg,
    int bytes)
{
	return (sgpcie_config(dev, bus, slot, func, reg, bytes, false, 0));
}

static void
sgpcie_write_config(device_t dev, u_int bus, u_int slot, u_int func, u_int reg,
    uint32_t val, int bytes)
{
	sgpcie_config(dev, bus, slot, func, reg, bytes, true, val);
}

static u_int
sgpcie_intr_caps(device_t dev)
{

	/* The SG2042 controller routes one MSI message per function. */
	return (PCIB_INTR_MSI);
}

/* Keep port service interrupts out of the shared endpoint MSI bank. */
static int
sgpcie_request_feature(device_t pcib, device_t child, enum pci_feature feature)
{

	return (EOPNOTSUPP);
}

static device_method_t sgpcie_methods[] = {
	DEVMETHOD(device_probe,		sgpcie_probe),
	DEVMETHOD(device_attach,	sgpcie_attach),
	DEVMETHOD(device_detach,	sgpcie_detach),
	DEVMETHOD(device_shutdown,	bus_generic_shutdown),
	DEVMETHOD(pcib_intr_caps,		sgpcie_intr_caps),
	DEVMETHOD(pcib_request_feature,	sgpcie_request_feature),
	DEVMETHOD(pcib_read_config,	sgpcie_read_config),
	DEVMETHOD(pcib_write_config,	sgpcie_write_config),
	DEVMETHOD_END
};

DEFINE_CLASS_1(pcib, sgpcie_driver, sgpcie_methods, sizeof(struct sgpcie_softc),
    generic_pcie_fdt_driver);
DRIVER_MODULE(sg2042_pcie, simplebus, sgpcie_driver, 0, 0);
