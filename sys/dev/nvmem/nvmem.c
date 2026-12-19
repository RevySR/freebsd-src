/*-
 * Copyright 2018 Emmanuel Vadot <manu@FreeBSD.org>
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

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mutex.h>

#include <dev/fdt/fdt_common.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "nvmem.h"
#include "nvmem_if.h"

/* Cell arguments follow the phandle and do not count as cells. */
static int
nvmem_get_cell_node(phandle_t node, int idx, phandle_t *cell, uint32_t *arg)
{
	pcell_t *list, nargs;
	phandle_t target;
	int n, i, error;

	if (idx < 0)
		return (EINVAL);
	n = OF_getencprop_alloc_multi(node, "nvmem-cells", sizeof(*list),
	    (void **)&list);
	if (n <= 0)
		return (ENOENT);
	error = EINVAL;
	for (i = 0; i < n; i += 1 + nargs) {
		target = OF_node_from_xref(list[i]);
		if (target <= 0 || target == list[i])
			break;
		nargs = 0;
		if (OF_hasprop(target, "#nvmem-cell-cells") &&
		    OF_getencprop(target, "#nvmem-cell-cells", &nargs,
		    sizeof(nargs)) != sizeof(nargs))
			break;
		if (nargs > n - i - 1)
			break;
		if (idx-- != 0)
			continue;
		if (nargs > 1 || (nargs != 0 && arg == NULL))
			break;
		*cell = target;
		if (arg != NULL)
			*arg = nargs == 1 ? list[i + 1] : 0;
		error = 0;
		break;
	}
	OF_prop_free(list);
	return (error);
}

static int
nvmem_onie_cell(phandle_t cell, uint32_t arg, void *buf, size_t *size)
{
	device_t dev;
	char name[64];
	int n;

	dev = OF_device_from_xref(OF_xref_from_node(OF_parent(OF_parent(cell))));
	if (dev == NULL)
		return (ENODEV);
	n = OF_getprop(cell, "name", name, sizeof(name));
	if (n < 2 || n > sizeof(name) || name[n - 1] != '\0')
		return (EINVAL);
	return (nvmem_onie_read(dev, name, arg, buf, size));
}

/*
 * Find the nvmem provider of the idx-th cell of the nvmem-cells property of
 * node and the offset and size of the cell in it.  Unlike nvmem_read_cell_*()
 * this does not need nvmem-cell-names and it does not read the cell, for the
 * consumers that have to read and decode it themselves.
 */
int
nvmem_cell_get_by_ofw_idx(phandle_t node, int idx, device_t *provider,
    uint32_t *offset, uint32_t *size)
{
	phandle_t cell;
	uint32_t reg[2];
	device_t dev;
	int error;

	error = nvmem_get_cell_node(node, idx, &cell, NULL);
	if (error != 0)
		return (error);
	if (!OF_hasprop(cell, "reg"))
		return (ENOENT);
	if (OF_getencprop(cell, "reg", reg, sizeof(reg)) != sizeof(reg))
		return (EINVAL);

	/* The cells are the children of the nvmem provider. */
	dev = OF_device_from_xref(OF_xref_from_node(OF_parent(cell)));
	if (dev == NULL)
		return (ENODEV);

	*provider = dev;
	*offset = reg[0];
	*size = reg[1];

	return (0);
}

int
nvmem_cell_get_by_ofw_name(phandle_t node, const char *name, device_t *provider,
    uint32_t *offset, uint32_t *size)
{
	int error, idx;

	error = ofw_bus_find_string_index(node, "nvmem-cell-names", name, &idx);
	if (error != 0)
		return (error);

	return (nvmem_cell_get_by_ofw_idx(node, idx, provider, offset, size));
}

int
nvmem_get_cell_len(phandle_t node, const char *name)
{
	phandle_t cell_node;
	size_t len = 0;
	uint32_t reg[2], arg;
	int rv, idx;

	rv = ofw_bus_find_string_index(node, "nvmem-cell-names", name, &idx);
	if (rv != 0)
		return (rv);

	rv = nvmem_get_cell_node(node, idx, &cell_node, &arg);
	if (rv != 0)
		return (rv);
	if (ofw_bus_node_is_compatible(OF_parent(cell_node), "onie,tlv-layout")) {
		rv = nvmem_onie_cell(cell_node, arg, NULL, &len);
		return (rv == 0 ? (int)len : rv);
	}

	if (OF_getencprop(cell_node, "reg", reg, sizeof(reg)) != sizeof(reg)) {
		if (bootverbose)
			printf("nvmem_get_cell_len: Cannot parse reg property of cell %s\n",
			    name);
		return (ENOENT);
	}

	return (reg[1]);
}

int
nvmem_read_cell_by_idx(phandle_t node, int idx, void *cell, size_t buflen)
{
	phandle_t cell_node;
	device_t provider;
	uint32_t reg[2], arg;
	int rv;

	rv = nvmem_get_cell_node(node, idx, &cell_node, &arg);
	if (rv != 0)
		return (rv);
	if (ofw_bus_node_is_compatible(OF_parent(cell_node), "onie,tlv-layout"))
		return (nvmem_onie_cell(cell_node, arg, cell, &buflen));

	/* Validate the reg property */
	if (OF_getencprop(cell_node, "reg", reg, sizeof(reg)) != sizeof(reg)) {
		if (bootverbose)
			printf("nvmem_get_cell_by_name: Cannot parse reg property of cell %d\n",
			    idx);
		return (ENOENT);
	}

	if (buflen != reg[1])
		return (EINVAL);

	provider = OF_device_from_xref(OF_xref_from_node(OF_parent(cell_node)));
	if (provider == NULL) {
		if (bootverbose)
			printf("nvmem_get_cell_by_idx: Cannot find the nvmem device\n");
		return (ENXIO);
	}

	rv = NVMEM_READ(provider, reg[0], reg[1], cell);
	if (rv != 0) {
		return (rv);
	}

	return (0);
}

int
nvmem_read_cell_by_name(phandle_t node, const char *name, void *cell, size_t buflen)
{
	int rv, idx;

	rv = ofw_bus_find_string_index(node, "nvmem-cell-names", name, &idx);
	if (rv != 0)
		return (rv);

	return (nvmem_read_cell_by_idx(node, idx, cell, buflen));
}

int
nvmem_write_cell_by_idx(phandle_t node, int idx, void *cell, size_t buflen)
{
	phandle_t cell_node, prov_node;
	device_t provider;
	uint32_t reg[2];
	int rv;

	rv = nvmem_get_cell_node(node, idx, &cell_node, NULL);
	if (rv != 0)
		return (rv);

	prov_node = OF_parent(cell_node);
	if (OF_hasprop(prov_node, "read-only"))
		return (ENXIO);

	/* Validate the reg property */
	if (OF_getencprop(cell_node, "reg", reg, sizeof(reg)) != sizeof(reg)) {
		if (bootverbose)
			printf("nvmem_get_cell_by_idx: Cannot parse reg property of cell %d\n",
			    idx);
		return (ENXIO);
	}

	if (buflen != reg[1])
		return (EINVAL);

	provider = OF_device_from_xref(OF_xref_from_node(prov_node));
	if (provider == NULL) {
		if (bootverbose)
			printf("nvmem_get_cell_by_idx: Cannot find the nvmem device\n");
		return (ENXIO);
	}

	rv = NVMEM_WRITE(provider, reg[0], reg[1], cell);
	if (rv != 0) {
		return (rv);
	}

	return (0);
}

int
nvmem_write_cell_by_name(phandle_t node, const char *name, void *cell, size_t buflen)
{
	int rv, idx;

	rv = ofw_bus_find_string_index(node, "nvmem-cell-names", name, &idx);
	if (rv != 0)
		return (rv);

	return (nvmem_write_cell_by_idx(node, idx, cell, buflen));
}
