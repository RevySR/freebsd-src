/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/cpuset.h>
#include <sys/pcpu.h>
#include <sys/smp.h>

#include <vm/vm.h>
#include <vm/vm_param.h>
#include <vm/vm_page.h>
#include <vm/vm_phys.h>

#include <machine/machdep.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_cpu.h>

/* No allocator is available until after the VM domains have been registered. */
static struct mem_affinity ranges[VM_PHYSSEG_MAX + 1];
static int locality[MAXMEMDOM * MAXMEMDOM];
static int hart_domain[MAXCPU];
static bool bad_cpu;
static int ndom;

static bool
read_cpu(u_int id, phandle_t node, u_int cells, pcell_t *reg)
{
	pcell_t domain, hart;

	if (cells < 1 || cells > 2 || (cells == 2 && reg[0] != 0))
		goto bad;
	hart = reg[cells - 1];
	if (hart >= MAXCPU || hart_domain[hart] != -1 ||
	    OF_getencprop(node, "numa-node-id", &domain, sizeof(domain)) !=
	    sizeof(domain) || domain >= ndom)
		goto bad;
	hart_domain[hart] = domain;
	return (true);
bad:
	bad_cpu = true;
	return (false);
}

static bool
read_distances(void)
{
	static pcell_t matrix[3 * MAXMEMDOM * MAXMEMDOM];
	phandle_t node;
	u_int from, to, dist;
	int i, j, len;

	memset(locality, 0, sizeof(locality));
	node = OF_finddevice("/distance-map");
	if (node == -1 || !ofw_bus_node_status_okay(node))
		goto defaults;
	if (!ofw_bus_node_is_compatible(node, "numa-distance-map-v1"))
		return (false);
	len = OF_getproplen(node, "distance-matrix");
	if (len <= 0 || len > sizeof(matrix) || len % (3 * sizeof(pcell_t)) ||
	    OF_getencprop(node, "distance-matrix", matrix, len) != len)
		return (false);
	for (i = 0; i < len / sizeof(pcell_t); i += 3) {
		from = matrix[i];
		to = matrix[i + 1];
		dist = matrix[i + 2];
		if (from >= ndom || to >= ndom || dist > INT_MAX ||
		    (from == to ? dist != 10 : dist <= 10))
			return (false);
		if (locality[from * ndom + to] != 0)
			return (false);
		locality[from * ndom + to] = dist;
	}

defaults:
	/* Only infer a reverse distance if firmware omitted that entry. */
	for (i = 0; i < ndom; i++) {
		for (j = 0; j < ndom; j++) {
			if (locality[i * ndom + j] != 0)
				continue;
			dist = locality[j * ndom + i];
			locality[i * ndom + j] = dist != 0 ? dist :
			    (i == j ? 10 : 20);
		}
	}
	return (true);
}

/*
 * Keep the firmware's available memory map authoritative. Use the DT only
 * to subdivide it at domain boundaries. A hole in the DT must never give
 * the VM a segment with no owner.
 */
static bool
read_memory(void)
{
	static struct mem_affinity ram[VM_PHYSSEG_MAX];
	static pcell_t reg[4 * VM_PHYSSEG_MAX];
	bool used[MAXMEMDOM] = {};
	phandle_t root, node;
	pcell_t ac, sc, domain;
	vm_paddr_t pa, size, end;
	char type[16];
	int i, j, n, nr, len;

	root = OF_finddevice("/");
	if (OF_getencprop(root, "#address-cells", &ac, sizeof(ac)) !=
	    sizeof(ac) || OF_getencprop(root, "#size-cells", &sc,
	    sizeof(sc)) != sizeof(sc) || ac != 2 || sc != 2)
		return (false);
	n = 0;
	for (node = OF_child(root); node > 0; node = OF_peer(node)) {
		if (OF_getprop(node, "device_type", type, sizeof(type)) !=
		    sizeof("memory") || memcmp(type, "memory", sizeof("memory")) ||
		    !ofw_bus_node_status_okay(node))
			continue;
		if (OF_getencprop(node, "numa-node-id", &domain,
		    sizeof(domain)) != sizeof(domain) || domain >= MAXMEMDOM)
			return (false);
		len = OF_getproplen(node, "reg");
		if (len <= 0 || len > sizeof(reg) || len % (4 * sizeof(*reg)) ||
		    OF_getencprop(node, "reg", reg, len) != len)
			return (false);
		for (i = 0; i < len / sizeof(*reg); i += 4) {
			pa = ((uint64_t)reg[i] << 32) | reg[i + 1];
			size = ((uint64_t)reg[i + 2] << 32) | reg[i + 3];
			if (n == nitems(ram) || size == 0 || pa + size < pa ||
			    ((pa | size) & PAGE_MASK) != 0)
				return (false);
			for (j = n; j > 0 && ram[j - 1].start > pa; j--)
				ram[j] = ram[j - 1];
			ram[j] = (struct mem_affinity){ pa, pa + size, domain };
			n++;
		}
	}
	for (i = 1; i < n; i++)
		if (ram[i].start < ram[i - 1].end)
			return (false);

	nr = j = 0;
	for (i = 0; phys_avail[i + 1] != 0; i += 2) {
		pa = phys_avail[i];
		while (pa < phys_avail[i + 1]) {
			while (j < n && ram[j].end <= pa)
				j++;
			if (j == n || ram[j].start > pa || nr == VM_PHYSSEG_MAX)
				return (false);
			end = MIN(ram[j].end, phys_avail[i + 1]);
			domain = ram[j].domain;
			used[domain] = true;
			ndom = MAX(ndom, (int)domain + 1);
			ranges[nr++] = (struct mem_affinity){ pa, end, domain };
			pa = end;
		}
	}
	for (i = 0; i < ndom; i++)
		if (!used[i])
			return (false);
	return (ndom > 1);
}

void
riscv_numa_init(void)
{
	u_int hart;

	hart = PCPU_GET(hart);
	if (!read_memory())
		return;
	memset(hart_domain, -1, sizeof(hart_domain));
	if (ofw_cpu_early_foreach(read_cpu, true) <= 0 || bad_cpu ||
	    hart >= MAXCPU || hart_domain[hart] < 0 || !read_distances())
		return;
	vm_phys_register_domains(ndom, ranges, locality);
	if (vm_ndomains > 1)
		PCPU_SET(domain, hart_domain[hart]);
}

int
riscv_hart_domain(u_int hart)
{

	if (vm_ndomains <= 1 || hart >= MAXCPU || hart_domain[hart] < 0)
		return (0);
	return (hart_domain[hart]);
}
