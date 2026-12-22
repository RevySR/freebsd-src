/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* The K1 root ports deliver DesignWare MSI vectors over one PLIC line. */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/interrupt.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rman.h>

#include <vm/vm.h>
#include <vm/pmap.h>
#include <machine/bus.h>
#include <machine/intr.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_pci.h>
#include <dev/ofw/ofwpci.h>
#include <dev/phy/phy.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pci_dw.h>
#include <dev/pci/pci_host_generic.h>
#include <dev/pci/pci_host_generic_fdt.h>
#include <dev/regulator/regulator.h>

#include "msi_if.h"
#include "pcib_if.h"
#include "pic_if.h"
#include "spacemit_pcie.h"

#define	K1_IRQ_GATE		0x00
#define	 IRQ_ENABLE		(1U << 0)
#define	K1_IRQ_ENABLE		0x14
#define	 IRQ_MSI		(1U << 11)
#define	K1_MSI_COUNT		(sizeof(uint32_t) * NBBY)
#define	K1_COMBO_PORT		0x3cc
/* The parent bus describes 64-bit child, parent and size fields. */
struct k1_dma_range {
	pcell_t bus_hi, bus_lo;
	pcell_t phys_hi, phys_lo;
	pcell_t size_hi, size_lo;
};

struct k1_vector {
	struct intr_irqsrc isrc;
	device_t owner;
	u_int id;
};

struct k1pcie_softc {
	struct k3pcie_softc port;
	struct resource *irq;
	void *cookie;
	void *doorbell;
	bus_dma_tag_t dmat;
	phandle_t xref;
	uint32_t mask;
	struct k1_vector vec[K1_MSI_COUNT];
};

static int
k1pic_intr(void *arg)
{
	struct k1pcie_softc *sc = arg;
	struct resource *dbi = sc->port.dbi;
	uint32_t pending;
	int bit;

	mtx_lock_spin(&sc->port.lock);
	pending = sc->port.suspended ? 0 :
	    bus_read_4(dbi, DW_MSI_INTR0_STATUS) & ~sc->mask;
	mtx_unlock_spin(&sc->port.lock);
	if (pending == 0)
		return (FILTER_STRAY);
	while (pending != 0) {
		bit = ffs(pending) - 1;
		pending &= ~(1U << bit);
		bus_write_4(dbi, DW_MSI_INTR0_STATUS, 1U << bit);
		fence();
		intr_isrc_dispatch(&sc->vec[bit].isrc, curthread->td_intr_frame);
	}
	return (FILTER_HANDLED);
}

static void
k1pic_mask(device_t dev, struct intr_irqsrc *isrc, bool mask)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	struct k1_vector *v = (struct k1_vector *)isrc;

	mtx_lock_spin(&sc->port.lock);
	if (mask)
		sc->mask |= 1U << v->id;
	else
		sc->mask &= ~(1U << v->id);
	if (!sc->port.suspended)
		bus_write_4(sc->port.dbi, DW_MSI_INTR0_MASK, sc->mask);
	fence();
	mtx_unlock_spin(&sc->port.lock);
}

static void
k1pic_enable(device_t dev, struct intr_irqsrc *isrc)
{

	k1pic_mask(dev, isrc, false);
}

static void
k1pic_disable(device_t dev, struct intr_irqsrc *isrc)
{

	k1pic_mask(dev, isrc, true);
}

static void
k1pic_post_filter(device_t dev, struct intr_irqsrc *isrc)
{

	fence();
}

static int
k1msi_alloc(device_t dev, device_t child, int count, int maxcount,
    device_t *pic, struct intr_irqsrc **srcs)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	int i, j;

	if (count < 1 || count > K1_MSI_COUNT || !powerof2(count))
		return (EINVAL);
	mtx_lock_spin(&sc->port.lock);
	for (i = 0; i + count <= K1_MSI_COUNT; i += count) {
		for (j = 0; j < count; j++)
			if (sc->vec[i + j].owner != NULL)
				break;
		if (j == count)
			break;
	}
	if (i + count > K1_MSI_COUNT) {
		mtx_unlock_spin(&sc->port.lock);
		return (ENOSPC);
	}
	for (j = 0; j < count; j++) {
		sc->vec[i + j].owner = child;
		srcs[j] = &sc->vec[i + j].isrc;
	}
	mtx_unlock_spin(&sc->port.lock);
	*pic = dev;
	return (0);
}

static int
k1msi_release(device_t dev, device_t child, int count, struct intr_irqsrc **srcs)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	struct k1_vector *v;
	int i;

	mtx_lock_spin(&sc->port.lock);
	for (i = 0; i < count; i++) {
		v = (struct k1_vector *)srcs[i];
		if (v->owner != child) {
			mtx_unlock_spin(&sc->port.lock);
			return (EINVAL);
		}
	}
	for (i = 0; i < count; i++) {
		v = (struct k1_vector *)srcs[i];
		v->owner = NULL;
		bus_write_4(sc->port.dbi, DW_MSI_INTR0_STATUS, 1U << v->id);
	}
	mtx_unlock_spin(&sc->port.lock);
	return (0);
}

static int
k1msi_alloc_msix(device_t dev, device_t child, device_t *pic,
    struct intr_irqsrc **src)
{

	return (k1msi_alloc(dev, child, 1, 1, pic, src));
}

static int
k1msi_release_msix(device_t dev, device_t child, struct intr_irqsrc *src)
{

	return (k1msi_release(dev, child, 1, &src));
}

static int
k1msi_map(device_t dev, device_t child, struct intr_irqsrc *isrc,
    uint64_t *addr, uint32_t *data)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	struct k1_vector *v = (struct k1_vector *)isrc;

	if (v->owner != child)
		return (EINVAL);
	*addr = vtophys(sc->doorbell);
	*data = v->id;
	return (0);
}

static int
k1pcie_alloc_msi(device_t dev, device_t child, int count, int maxcount,
    int *irqs)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (intr_alloc_msi(dev, child, sc->xref, count, maxcount, irqs));
}

static int
k1pcie_release_msi(device_t dev, device_t child, int count, int *irqs)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (intr_release_msi(dev, child, sc->xref, count, irqs));
}

static int
k1pcie_alloc_msix(device_t dev, device_t child, int *irq)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (intr_alloc_msix(dev, child, sc->xref, irq));
}

static int
k1pcie_release_msix(device_t dev, device_t child, int irq)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (intr_release_msix(dev, child, sc->xref, irq));
}

static int
k1pcie_map_msi(device_t dev, device_t child, int irq, uint64_t *addr,
    uint32_t *data)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (intr_map_msi(dev, child, sc->xref, irq, addr, data));
}

static bus_dma_tag_t
k1pcie_dma_tag(device_t dev, device_t child)
{
	struct k1pcie_softc *sc = device_get_softc(dev);

	return (sc->dmat);
}

/* The K1 fabric remaps high memory around each port's outbound windows. */
static int
k1pcie_dma(device_t dev)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	phandle_t bus = OF_parent(ofw_bus_get_node(dev));
	struct k1_dma_range *ranges;
	int count, error;
	bus_addr_t limit;

	count = OF_getencprop_alloc_multi(bus, "dma-ranges", sizeof(*ranges),
	    (void **)&ranges);
	if (count <= 0)
		return (ENXIO);
	/* Use the identity window. Other windows need address translation. */
	limit = 0;
	for (int i = 0; i < count; i++) {
		if (ranges[i].bus_hi == 0 && ranges[i].bus_lo == 0 &&
		    ranges[i].phys_hi == 0 && ranges[i].phys_lo == 0 &&
		    ranges[i].size_hi == 0 && ranges[i].size_lo >= PAGE_SIZE) {
			limit = ranges[i].size_lo - 1;
			break;
		}
	}
	OF_prop_free(ranges);
	if (limit == 0)
		return (EINVAL);
	error = bus_dma_tag_create(sc->port.host.base.dmat, 1, 0, limit,
	    BUS_SPACE_MAXADDR, NULL, NULL, BUS_SPACE_MAXSIZE,
	    BUS_SPACE_UNRESTRICTED, BUS_SPACE_MAXSIZE, 0, NULL, NULL, &sc->dmat);
	if (error != 0)
		return (error);
	/* Reserve a naturally aligned target address for incoming MSI writes. */
	sc->doorbell = contigmalloc(PAGE_SIZE, M_DEVBUF, M_WAITOK | M_ZERO,
	    0, limit, PAGE_SIZE, 0);
	return (sc->doorbell != NULL ? 0 : ENOMEM);
}

static void
k1pcie_msi_init(device_t dev)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	struct resource *dbi = sc->port.dbi;
	bus_addr_t addr = vtophys(sc->doorbell);

	bus_write_4(dbi, DW_MSI_ADDR_LO, (uint32_t)addr);
	bus_write_4(dbi, DW_MSI_ADDR_HI, addr >> 32);
	bus_write_4(dbi, DW_MSI_INTR0_MASK, sc->mask);
	bus_write_4(dbi, DW_MSI_INTR0_STATUS, UINT32_MAX);
	bus_write_4(dbi, DW_MSI_INTR0_ENABLE, UINT32_MAX);
	bus_write_4(sc->port.link, K1_IRQ_ENABLE, IRQ_MSI);
	bus_write_4(sc->port.link, K1_IRQ_GATE, IRQ_ENABLE);
	fence();
}

static int
k1pcie_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k1-pcie"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 PCIe host bridge");
	return (BUS_PROBE_DEFAULT);
}

static int
k1pcie_attach(device_t dev)
{
	struct k1pcie_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t args[2];
	int error, i, rid;

	if (OF_getencprop(node, "spacemit,apmu", args, sizeof(args)) !=
	    sizeof(args))
		return (EINVAL);
	sc->port.k1 = true;
	sc->port.width = args[1] == K1_COMBO_PORT ? 1 : 2;
	sc->xref = OF_xref_from_node(node);
	sc->mask = UINT32_MAX;
	error = spacemit_pcie_attach(dev);
	if (error != 0)
		return (error);
	i = 0;
	if (rman_get_size(sc->port.link) < K1_IRQ_ENABLE + sizeof(uint32_t)) {
		error = ENXIO;
		goto fail;
	}
	error = k1pcie_dma(dev);
	if (error != 0)
		goto fail;
	error = ofw_bus_find_string_index(node, "interrupt-names", "msi", &rid);
	if (error != 0)
		goto fail;
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid, RF_ACTIVE);
	if (sc->irq == NULL) {
		error = ENXIO;
		goto fail;
	}
	for (i = 0; i < K1_MSI_COUNT; i++) {
		sc->vec[i].id = i;
		error = intr_isrc_register(&sc->vec[i].isrc, dev, 0, "%s,%d",
		    device_get_nameunit(dev), i);
		if (error != 0)
			goto fail;
	}
	bus_write_4(sc->port.link, K1_IRQ_GATE, 0);
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_MISC | INTR_MPSAFE,
	    k1pic_intr, NULL, sc, &sc->cookie);
	if (error != 0)
		goto fail;
	error = intr_msi_register(dev, sc->xref);
	if (error != 0)
		goto fail;
	sc->port.restore_msi = k1pcie_msi_init;
	k1pcie_msi_init(dev);
	bus_attach_children(dev);
	return (0);
fail:
	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	while (i > 0)
		intr_isrc_deregister(&sc->vec[--i].isrc);
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->doorbell != NULL)
		contigfree(sc->doorbell, PAGE_SIZE, M_DEVBUF);
	if (sc->dmat != NULL)
		bus_dma_tag_destroy(sc->dmat);
	spacemit_pcie_detach(dev);
	return (error);
}

static int
k1pcie_detach(device_t dev)
{

	/* The MSI domain is referenced by the interrupt framework. */
	return (EBUSY);
}

static device_method_t k1pcie_methods[] = {
	DEVMETHOD(device_probe,		k1pcie_probe),
	DEVMETHOD(device_attach,	k1pcie_attach),
	DEVMETHOD(device_detach,	k1pcie_detach),
	DEVMETHOD(bus_get_dma_tag,	k1pcie_dma_tag),
	DEVMETHOD(pcib_alloc_msi,	k1pcie_alloc_msi),
	DEVMETHOD(pcib_alloc_msix,	k1pcie_alloc_msix),
	DEVMETHOD(pcib_release_msi,	k1pcie_release_msi),
	DEVMETHOD(pcib_release_msix,	k1pcie_release_msix),
	DEVMETHOD(pcib_map_msi,		k1pcie_map_msi),
	DEVMETHOD(msi_alloc_msi,	k1msi_alloc),
	DEVMETHOD(msi_alloc_msix,	k1msi_alloc_msix),
	DEVMETHOD(msi_release_msi,	k1msi_release),
	DEVMETHOD(msi_release_msix,	k1msi_release_msix),
	DEVMETHOD(msi_map_msi,		k1msi_map),
	DEVMETHOD(pic_enable_intr,	k1pic_enable),
	DEVMETHOD(pic_disable_intr,	k1pic_disable),
	DEVMETHOD(pic_pre_ithread,	k1pic_disable),
	DEVMETHOD(pic_post_ithread,	k1pic_enable),
	DEVMETHOD(pic_post_filter,	k1pic_post_filter),
	DEVMETHOD_END
};

DEFINE_CLASS_1(pcib, k1pcie_driver, k1pcie_methods,
    sizeof(struct k1pcie_softc), k3pcie_driver);
DRIVER_MODULE(k1_pcie, simplebus, k1pcie_driver, 0, 0);
