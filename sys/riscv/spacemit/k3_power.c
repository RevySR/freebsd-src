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
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/syscon/syscon.h>

#include "syscon_if.h"
#include "k3_power.h"

#define	APMU_POWER_STATUS	0xf0
#define	APMU_AUDIO_CONTROL	0x378
#define	 HW_SEQUENCE		(1U << 4)
#define	 AUTO_ON		(1U << 0)
#define	 AUDIO_SLEEP1		(1U << 2)
#define	 AUDIO_SLEEP2		(1U << 3)
#define	 AUDIO_ISO_N		(1U << 1)
#define	K3_POWER_ON_DELAY_US	300
#define	K3_POWER_OFF_DELAY_US	15
#define	K3_POWER_AUDIO_DELAY_US	20
#define	K3_POWER_POLL_COUNT	2000
#define	K3_POWER_POLL_US	5
#define	K3_POWER_FDT_CELLS	1

/* Indexed by the K3 power-domains specifier. */
static const struct k3_island {
	const char *name;
	uint16_t control;
	uint16_t status;
} islands[] = {
	{ "vpu",   0x0a8, 1U << 9 },
	{ "gpu",   0x0d0, 1U << 8 },
	{ "audio", APMU_AUDIO_CONTROL, 1U << 3 },
	{ "lcd0",  0x380, 1U << 12 },
	{ "lcd1",  0x3f4, 1U << 15 },
};

struct k3_power {
	struct syscon *apmu;
	const struct k3_island *island;
	struct sx lock;
	u_int refs;
	bool inherited;
};

static bool
k3_power_on(struct k3_power *pd)
{

	return ((SYSCON_READ_4(pd->apmu, APMU_POWER_STATUS) &
	    pd->island->status) != 0);
}

static int
k3_power_set(struct k3_power *pd, bool on)
{
	const struct k3_island *d = pd->island;
	uint32_t mask, old;
	int error, i;

	if (d->control == APMU_AUDIO_CONTROL) {
		/* The audio domain uses software sequencing and stays on. */
		if (!on)
			return (EBUSY);
		mask = AUDIO_SLEEP1 | AUDIO_SLEEP2 | AUDIO_ISO_N;
	} else
		mask = HW_SEQUENCE | AUTO_ON;
	old = SYSCON_READ_4(pd->apmu, d->control) & mask;
	if (d->control != APMU_AUDIO_CONTROL) {
		error = SYSCON_MODIFY_4(pd->apmu, d->control, mask, on ? mask : 0);
		if (error != 0)
			return (error);
		DELAY(on ? K3_POWER_ON_DELAY_US : K3_POWER_OFF_DELAY_US);
	} else {
		error = SYSCON_MODIFY_4(pd->apmu, d->control, 0, AUDIO_SLEEP1);
		if (error != 0)
			return (error);
		DELAY(K3_POWER_AUDIO_DELAY_US);
		error = SYSCON_MODIFY_4(pd->apmu, d->control, 0, AUDIO_SLEEP2);
		if (error != 0)
			goto restore;
		DELAY(K3_POWER_AUDIO_DELAY_US);
		error = SYSCON_MODIFY_4(pd->apmu, d->control, 0, AUDIO_ISO_N);
		if (error != 0)
			goto restore;
		DELAY(K3_POWER_OFF_DELAY_US);
	}
	for (i = 0; i < K3_POWER_POLL_COUNT; i++) {
		if (k3_power_on(pd) == on)
			return (0);
		DELAY(K3_POWER_POLL_US);
	}
	error = ETIMEDOUT;
restore:
	SYSCON_MODIFY_4(pd->apmu, d->control, mask, old);
	return (error);
}

static int
k3_power_status(SYSCTL_HANDLER_ARGS)
{
	struct k3_power *pd = arg1;
	int value;

	sx_slock(&pd->lock);
	value = k3_power_on(pd);
	sx_sunlock(&pd->lock);
	return (sysctl_handle_int(oidp, &value, 0, req));
}

static struct k3_power domains[nitems(islands)];

void
k3_power_attach(device_t dev, struct syscon *apmu)
{
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid *tree;
	struct k3_power *pd;
	u_int i;

	ctx = device_get_sysctl_ctx(dev);
	tree = SYSCTL_ADD_NODE(ctx, SYSCTL_CHILDREN(device_get_sysctl_tree(dev)),
	    OID_AUTO, "power", CTLFLAG_RD | CTLFLAG_MPSAFE, NULL,
	    "Power domain status");
	for (i = 0; i < nitems(islands); i++) {
		pd = &domains[i];
		pd->apmu = apmu;
		pd->island = &islands[i];
		sx_init(&pd->lock, "K3 power domain");
		pd->inherited = k3_power_on(pd);
		SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(tree), OID_AUTO,
		    islands[i].name, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE,
		    pd, 0, k3_power_status, "I", "Power domain on");
	}
}

int
k3_power_get(device_t consumer, int index, struct k3_power **out)
{
	struct k3_power *pd;
	phandle_t xref;
	pcell_t *cells;
	int error, n;

	*out = NULL;
	error = ofw_bus_parse_xref_list_alloc(ofw_bus_get_node(consumer),
	    "power-domains", "#power-domain-cells", index, &xref, &n, &cells);
	if (error != 0)
		return (error);
	if (n != K3_POWER_FDT_CELLS || cells[0] >= nitems(domains)) {
		OF_prop_free(cells);
		return (EINVAL);
	}
	pd = &domains[cells[0]];
	OF_prop_free(cells);
	if (pd->apmu == NULL || pd->apmu->pdev != OF_device_from_xref(xref))
		return (ENXIO);
	sx_xlock(&pd->lock);
	if (pd->refs == 0 && !k3_power_on(pd))
		error = k3_power_set(pd, true);
	if (error == 0) {
		pd->refs++;
		*out = pd;
	}
	sx_xunlock(&pd->lock);
	return (error);
}

int
k3_power_put(struct k3_power *pd)
{
	int error = 0;

	sx_xlock(&pd->lock);
	if (pd->refs == 0)
		error = EINVAL;
	else if (pd->refs == 1 && !pd->inherited &&
	    pd->island->control != APMU_AUDIO_CONTROL)
		error = k3_power_set(pd, false);
	if (error == 0)
		pd->refs--;
	sx_xunlock(&pd->lock);
	return (error);
}
