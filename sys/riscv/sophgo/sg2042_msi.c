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
#include <sys/sysctl.h>

#include <machine/bus.h>
#include <machine/intr.h>
#include <machine/plic.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dt-bindings/interrupt-controller/irq.h>

#include "msi_if.h"

#define	SGMSI_GROUP_SIZE	32
#define	SGMSI_MAX_GROUPS	16

struct sgmsi_softc {
	struct resource		*clr;
	struct resource		*doorbell;
	struct intr_irqsrc	*src[SGMSI_GROUP_SIZE * SGMSI_MAX_GROUPS];
	u_int			first;
	u_int			count;
	uint32_t		free[SGMSI_MAX_GROUPS];
	bool			indexed;
	u_int			exhausted;
};

static void
sgmsi_ack(void *arg, u_int irq)
{
	struct sgmsi_softc *sc = arg;

	if (sc->indexed)
		bus_write_4(sc->clr, 4 * (irq - sc->first), 0);
	else
		bus_write_4(sc->clr, 0, 1U << (irq - sc->first));
	fence();
}

static int
sgmsi_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-msi"))
		device_set_desc(dev, "SOPHGO SG2044 MSI controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-msi"))
		device_set_desc(dev, "SOPHGO SG2042 MSI controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgmsi_available(SYSCTL_HANDLER_ARGS)
{
	struct sgmsi_softc *sc = arg1;
	u_int i;
	int available;

	available = 0;
	for (i = 0; i < howmany(sc->count, SGMSI_GROUP_SIZE); i++)
		available += bitcount32(atomic_load_32(&sc->free[i]));
	return (sysctl_handle_int(oidp, &available, 0, req));
}

static int
sgmsi_attach(device_t dev)
{
	struct sgmsi_softc *sc;
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid_list *tree;
	device_t plic;
	phandle_t node;
	pcell_t range[4];
	u_int i, groups, bits;
	int clr, bell, error;

	sc = device_get_softc(dev);
	node = ofw_bus_get_node(dev);
	if (OF_getproplen(node, "msi-ranges") != sizeof(range) ||
	    OF_getencprop(node, "msi-ranges", range, sizeof(range)) !=
	    sizeof(range) || range[2] != IRQ_TYPE_EDGE_RISING ||
	    range[3] == 0 || range[3] > nitems(sc->src))
		return (EINVAL);
	plic = OF_device_from_xref(range[0]);
	if (plic == NULL || !ofw_bus_is_compatible(plic, "thead,c900-plic"))
		return (ENXIO);
	if (ofw_bus_find_string_index(node, "reg-names", "clr", &clr) ||
	    ofw_bus_find_string_index(node, "reg-names", "doorbell", &bell))
		return (EINVAL);
	sc->first = range[1];
	sc->count = range[3];
	sc->indexed = ofw_bus_is_compatible(dev, "sophgo,sg2044-msi");
	groups = howmany(sc->count, SGMSI_GROUP_SIZE);
	if (!sc->indexed && groups != 1)
		return (EINVAL);
	for (i = 0; i < groups; i++) {
		bits = min(SGMSI_GROUP_SIZE, sc->count - i * SGMSI_GROUP_SIZE);
		sc->free[i] = UINT32_MAX >> (SGMSI_GROUP_SIZE - bits);
	}
	sc->clr = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &clr, RF_ACTIVE);
	if (sc->clr == NULL)
		return (ENXIO);
	sc->doorbell = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &bell, 0);
	error = ENXIO;
	if (sc->doorbell == NULL || rman_get_size(sc->doorbell) < 4 * groups ||
	    rman_get_size(sc->clr) < (sc->indexed ? 4 * sc->count : 4))
		goto fail;
	error = plic_claim_msi(plic, sc->first, sc->count, sc->src,
	    sgmsi_ack, sc);
	if (error != 0)
		goto fail;
	if (sc->indexed) {
		for (i = 0; i < sc->count; i++)
			bus_write_4(sc->clr, 4 * i, 0);
	} else
		bus_write_4(sc->clr, 0, sc->free[0]);
	fence();
	error = intr_msi_register(dev, OF_xref_from_node(node));
	if (error == 0) {
		ctx = device_get_sysctl_ctx(dev);
		tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
		SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "vectors", CTLFLAG_RD,
		    &sc->count, 0, "Total MSI vectors");
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "available",
		    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, 0,
		    sgmsi_available, "I", "Available MSI vectors");
		SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "exhausted", CTLFLAG_RD,
		    &sc->exhausted, 0, "Allocation failures due to exhaustion");
		return (0);
	}
	plic_unclaim_msi(sc->count, sc->src);
fail:
	if (sc->doorbell != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, bell, sc->doorbell);
	bus_release_resource(dev, SYS_RES_MEMORY, clr, sc->clr);
	return (error);
}

/*
 * SG2044 uses one doorbell per group of 32 consecutive vector numbers.
 * A multi-message MSI allocation must fit in a single group and start
 * at an index aligned to the number of messages.
 */
static int
sgmsi_alloc(device_t dev, device_t child, int count, int maxcount,
    device_t *pic, struct intr_irqsrc **src)
{
	struct sgmsi_softc *sc;
	uint32_t avail, mask;
	u_int bit, group, i, idx;

	sc = device_get_softc(dev);
	if (count < 1 || count > SGMSI_GROUP_SIZE || !powerof2(count))
		return (EINVAL);
	if (!sc->indexed && count != 1)
		return (ENOSPC);
	mask = UINT32_MAX >> (SGMSI_GROUP_SIZE - count);
	for (group = 0; group < howmany(sc->count, SGMSI_GROUP_SIZE); group++) {
		for (;;) {
			avail = atomic_load_32(&sc->free[group]);
			for (bit = 0; bit < SGMSI_GROUP_SIZE; bit += count)
				if (((avail >> bit) & mask) == mask)
					break;
			if (bit == SGMSI_GROUP_SIZE)
				break;
			if (!atomic_cmpset_32(&sc->free[group], avail,
			    avail & ~(mask << bit)))
				continue;
			idx = group * SGMSI_GROUP_SIZE + bit;
			for (i = 0; i < count; i++)
				src[i] = sc->src[idx + i];
			*pic = src[0]->isrc_dev;
			return (0);
		}
	}
	if (count == 1)
		atomic_add_int(&sc->exhausted, 1);
	return (ENOSPC);
}

static int
sgmsi_release(device_t dev, device_t child, int count, struct intr_irqsrc **src)
{
	struct sgmsi_softc *sc;
	uint32_t mask;
	u_int first, i;

	sc = device_get_softc(dev);
	if (count < 1 || count > SGMSI_GROUP_SIZE || !powerof2(count))
		return (EINVAL);
	for (first = 0; first < sc->count; first++)
		if (sc->src[first] == src[0])
			break;
	if (first + count > sc->count || first % count != 0)
		return (EINVAL);
	for (i = 0; i < count; i++)
		if (src[i] != sc->src[first + i])
			return (EINVAL);
	for (i = 0; i < count; i++)
		sgmsi_ack(sc, sc->first + first + i);
	mask = UINT32_MAX >> (SGMSI_GROUP_SIZE - count);
	atomic_set_32(&sc->free[first / SGMSI_GROUP_SIZE],
	    mask << (first % SGMSI_GROUP_SIZE));
	return (0);
}

static int
sgmsi_alloc_msix(device_t dev, device_t child, device_t *pic,
    struct intr_irqsrc **src)
{
	struct sgmsi_softc *sc = device_get_softc(dev);

	if (!sc->indexed)
		return (ENODEV);
	return (sgmsi_alloc(dev, child, 1, 1, pic, src));
}

static int
sgmsi_release_msix(device_t dev, device_t child, struct intr_irqsrc *src)
{

	return (sgmsi_release(dev, child, 1, &src));
}

static int
sgmsi_map(device_t dev, device_t child, struct intr_irqsrc *src,
    uint64_t *addr, uint32_t *data)
{
	struct sgmsi_softc *sc;
	u_int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->count; i++) {
		if (sc->src[i] == src) {
			*addr = rman_get_start(sc->doorbell);
			if (sc->indexed) {
				*addr += 4 * (i / SGMSI_GROUP_SIZE);
				*data = i % SGMSI_GROUP_SIZE;
			} else
				*data = 1U << i;
			return (0);
		}
	}
	return (EINVAL);
}

static device_method_t sgmsi_methods[] = {
	DEVMETHOD(device_probe,		sgmsi_probe),
	DEVMETHOD(device_attach,	sgmsi_attach),
	DEVMETHOD(msi_alloc_msi,	sgmsi_alloc),
	DEVMETHOD(msi_release_msi,	sgmsi_release),
	DEVMETHOD(msi_alloc_msix,	sgmsi_alloc_msix),
	DEVMETHOD(msi_release_msix,	sgmsi_release_msix),
	DEVMETHOD(msi_map_msi,		sgmsi_map),
	DEVMETHOD_END
};

static driver_t sgmsi_driver = {
	"sgmsi", sgmsi_methods, sizeof(struct sgmsi_softc)
};
EARLY_DRIVER_MODULE(sgmsi, simplebus, sgmsi_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_LATE);
