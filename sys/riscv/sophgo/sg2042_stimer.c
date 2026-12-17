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
#include <sys/pcpu.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <machine/bus.h>
#include <machine/intr.h>
#include <machine/riscvreg.h>
#include <machine/thead.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#define	SXSTATUS_CLINTEE	(1UL << 17)
#define	COMPARE_STRIDE		8
#define	HARTS_PER_TIMER		4

struct sgstimer_cmp {
	struct resource	*regs;
	bus_size_t	offset;
	uint64_t	events;
};

static struct sgstimer_cmp compares[MAXCPU];

bool
sg2042_set_timecmp(uint64_t deadline)
{
	struct sgstimer_cmp *cmp;
	u_int hart;

	hart = PCPU_GET(hart);
	if (hart >= nitems(compares))
		return (false);
	cmp = &compares[hart];
	if (cmp->regs == NULL || (csr_read(0x5c0) & SXSTATUS_CLINTEE) == 0)
		return (false);

	/*
	 * The compare must not expire halfway through the update. Only
	 * the current hart can access its own supervisor timer page.
	 */
	bus_write_4(cmp->regs, cmp->offset, UINT32_MAX);
	bus_write_4(cmp->regs, cmp->offset + 4, deadline >> 32);
	bus_write_4(cmp->regs, cmp->offset, (uint32_t)deadline);
	(void)bus_read_4(cmp->regs, cmp->offset);
	if (deadline != UINT64_MAX)
		cmp->events++;
	return (true);
}

static int
sgstimer_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) ||
	    (!ofw_bus_is_compatible(dev, "sophgo,sg2042-aclint-stimer") &&
	    !ofw_bus_is_compatible(dev, "sophgo,sg2042-aclint-sstimer")))
		return (ENXIO);
	if ((csr_read(0x5c0) & SXSTATUS_CLINTEE) == 0)
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2042 supervisor timer");
	return (BUS_PROBE_DEFAULT);
}

static int
sgstimer_attach(device_t dev)
{
	struct resource *res;
	struct sgstimer_cmp *cmp;
	phandle_t node, intc;
	pcell_t cells[2 * HARTS_PER_TIMER], ids[HARTS_PER_TIMER];
	char name[24];
	int i, j, len, n, rid = 0;

	node = ofw_bus_get_node(dev);
	len = OF_getproplen(node, "interrupts-extended");
	if (len <= 0 || len > sizeof(cells) || len % (2 * sizeof(pcell_t)) ||
	    OF_getencprop(node, "interrupts-extended", cells, len) != len)
		return (EINVAL);
	n = len / (2 * sizeof(pcell_t));
	for (i = 0; i < n; i++) {
		intc = OF_node_from_xref(cells[2 * i]);
		if (cells[2 * i + 1] != IRQ_TIMER_SUPERVISOR ||
		    !ofw_bus_node_is_compatible(intc, "riscv,cpu-intc") ||
		    OF_getencprop(OF_parent(intc), "reg", &ids[i],
		    sizeof(ids[i])) != sizeof(ids[i]) || ids[i] >= MAXCPU ||
		    compares[ids[i]].regs != NULL)
			return (EINVAL);
		for (j = 0; j < i; j++)
			if (ids[i] == ids[j])
				return (EINVAL);
	}
	res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (res == NULL)
		return (ENXIO);
	if (rman_get_size(res) < n * COMPARE_STRIDE) {
		bus_release_resource(dev, SYS_RES_MEMORY, rid, res);
		return (EINVAL);
	}
	for (i = 0; i < n; i++) {
		cmp = &compares[ids[i]];
		cmp->offset = i * COMPARE_STRIDE;
		cmp->regs = res;
		snprintf(name, sizeof(name), "hart%u_events", ids[i]);
		SYSCTL_ADD_U64(device_get_sysctl_ctx(dev),
		    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
		    name, CTLFLAG_RD, &cmp->events, 0, "Programmed events");
	}
	return (0);
}

static device_method_t sgstimer_methods[] = {
	DEVMETHOD(device_probe,		sgstimer_probe),
	DEVMETHOD(device_attach,	sgstimer_attach),
	DEVMETHOD_END
};

static driver_t sgstimer_driver = {
	"sgstimer", sgstimer_methods, 0
};
EARLY_DRIVER_MODULE(sgstimer, simplebus, sgstimer_driver, 0, 0,
    BUS_PASS_TIMER + BUS_PASS_ORDER_EARLY);
