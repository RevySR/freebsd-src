/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/devctl.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/queue.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_thermal.h>

#include "fdt_thermal_if.h"

static MALLOC_DEFINE(M_FDTTHERMAL, "fdt_thermal", "FDT cooling maps");

enum trip_type { TRIP_ACTIVE, TRIP_PASSIVE, TRIP_HOT };

struct fdt_thermal_map {
	SLIST_ENTRY(fdt_thermal_map) link;
	enum trip_type type;
	int temperature;
	int hysteresis;
	u_int low;
	u_int high;
	u_int target;
	bool active;
};

struct fdt_thermal_zone {
	SLIST_ENTRY(fdt_thermal_zone) link;
	SLIST_HEAD(, fdt_thermal_map) maps;
	phandle_t sensor_xref;
	u_int channel;
	u_int normal_ms;
	u_int passive_ms;
	int sample;
	char name[64];
};

void
fdt_thermal_unbind(struct fdt_thermal *tc)
{
	struct fdt_thermal_zone *z;
	struct fdt_thermal_map *m;

	while ((z = SLIST_FIRST(&tc->zones)) != NULL) {
		SLIST_REMOVE_HEAD(&tc->zones, link);
		while ((m = SLIST_FIRST(&z->maps)) != NULL) {
			SLIST_REMOVE_HEAD(&z->maps, link);
			free(m, M_FDTTHERMAL);
		}
		free(z, M_FDTTHERMAL);
	}
	memset(tc, 0, sizeof(*tc));
}

static int
thermal_add_map(struct fdt_thermal_zone *z, phandle_t trip, uint32_t low,
    uint32_t high, u_int maxstate)
{
	struct fdt_thermal_map *m;
	enum trip_type kind;
	pcell_t temp, hyst;
	char type[16] = {};

	if (low == UINT32_MAX)
		low = 0;
	if (high == UINT32_MAX)
		high = maxstate;
	if (low > high || high > maxstate ||
	    OF_getencprop(trip, "temperature", &temp, sizeof(temp)) !=
	    sizeof(temp) || OF_getencprop(trip, "hysteresis", &hyst,
	    sizeof(hyst)) != sizeof(hyst) || hyst > INT_MAX ||
	    (int64_t)(int32_t)temp - hyst < INT_MIN ||
	    OF_getprop(trip, "type", type, sizeof(type) - 1) <= 0)
		return (EINVAL);
	if (strcmp(type, "active") == 0)
		kind = TRIP_ACTIVE;
	else if (strcmp(type, "passive") == 0)
		kind = TRIP_PASSIVE;
	else if (strcmp(type, "hot") == 0)
		kind = TRIP_HOT;
	else
		return (EOPNOTSUPP);

	m = malloc(sizeof(*m), M_FDTTHERMAL, M_WAITOK | M_ZERO);
	m->temperature = (int32_t)temp;
	m->hysteresis = hyst;
	m->type = kind;
	m->low = low;
	m->high = high;
	SLIST_INSERT_HEAD(&z->maps, m, link);
	return (0);
}

/* Each device in a cooling-device list supplies its own #cooling-cells. */
static int
thermal_get_limits(phandle_t map, phandle_t self, pcell_t *low, pcell_t *high)
{
	phandle_t xref;
	pcell_t *cells;
	int error, i, ncells;

	for (i = 0; ; i++) {
		error = ofw_bus_parse_xref_list_alloc(map, "cooling-device",
		    "#cooling-cells", i, &xref, &ncells, &cells);
		if (error != 0)
			return (error);
		if (xref == self)
			break;
		OF_prop_free(cells);
	}
	if (ncells != 2) {
		OF_prop_free(cells);
		return (EINVAL);
	}
	*low = cells[0];
	*high = cells[1];
	OF_prop_free(cells);
	return (0);
}

static int
thermal_get_sensor(phandle_t zone, struct fdt_thermal_zone *z)
{
	pcell_t *cells;
	int count, error, ncells;

	error = ofw_bus_parse_xref_list_get_length(zone, "thermal-sensors",
	    "#thermal-sensor-cells", &count);
	if (error != 0 || count != 1)
		return (EINVAL);
	error = ofw_bus_parse_xref_list_alloc(zone, "thermal-sensors",
	    "#thermal-sensor-cells", 0, &z->sensor_xref, &ncells, &cells);
	if (error != 0)
		return (error);
	if (ncells == 1)
		z->channel = cells[0];
	else if (ncells != 0)
		error = EINVAL;
	OF_prop_free(cells);
	return (error);
}

/* Bind maps to one polled cooler. Each zone has one sensor. */
int
fdt_thermal_bind(struct fdt_thermal *tc, device_t dev, u_int maxstate)
{
	struct fdt_thermal_zone *z;
	phandle_t root, zone, maps, map, trip, ref, self;
	pcell_t low, high, delay;
	int error;

	memset(tc, 0, sizeof(*tc));
	root = OF_finddevice("/thermal-zones");
	if (root <= 0)
		return (ENXIO);
	self = OF_xref_from_node(ofw_bus_get_node(dev));
	SLIST_INIT(&tc->zones);
	tc->interval = UINT_MAX;
	for (zone = OF_child(root); zone > 0; zone = OF_peer(zone)) {
		if (!ofw_bus_node_status_okay(zone))
			continue;
		maps = ofw_bus_find_child(zone, "cooling-maps");
		if (maps <= 0)
			continue;
		z = NULL;
		for (map = OF_child(maps); map > 0; map = OF_peer(map)) {
			if (!ofw_bus_node_status_okay(map))
				continue;
			error = thermal_get_limits(map, self, &low, &high);
			if (error == ENOENT)
				continue;
			if (error != 0)
				goto fail;
			error = EINVAL;
			if (OF_getencprop(map, "trip", &ref, sizeof(ref)) !=
			    sizeof(ref))
				goto fail;
			trip = OF_node_from_xref(ref);
			if (trip <= 0 || OF_parent(trip) !=
			    ofw_bus_find_child(zone, "trips"))
				goto fail;
			if (z == NULL) {
				z = malloc(sizeof(*z), M_FDTTHERMAL,
				    M_WAITOK | M_ZERO);
				SLIST_INIT(&z->maps);
				SLIST_INSERT_HEAD(&tc->zones, z, link);
				OF_getprop(zone, "name", z->name,
				    sizeof(z->name) - 1);
				if (thermal_get_sensor(zone, z) != 0)
					goto fail;
				if (OF_getencprop(zone, "polling-delay",
				    &delay, sizeof(delay)) != sizeof(delay) ||
				    delay == 0)
					goto fail;
				z->normal_ms = delay;
				tc->interval = MIN(tc->interval, delay);
				if (OF_getencprop(zone, "polling-delay-passive",
				    &delay, sizeof(delay)) != sizeof(delay) ||
				    delay == 0)
					delay = z->normal_ms;
				z->passive_ms = delay;
			}
			error = thermal_add_map(z, trip, low, high, maxstate);
			if (error != 0)
				goto fail;
			tc->maps++;
		}
	}
	if (tc->maps != 0)
		return (0);
	error = ENXIO;
fail:
	fdt_thermal_unbind(tc);
	return (error);
}

/* A sensor can attach after its cooling devices, or detach between polls. */
static int
thermal_sample(struct fdt_thermal_zone *z)
{
	device_t sensor;
	int error;

	bus_topo_lock();
	sensor = OF_device_from_xref(z->sensor_xref);
	if (sensor == NULL || !device_is_attached(sensor) ||
	    device_is_suspended(sensor)) {
		bus_topo_unlock();
		return (ENXIO);
	}
	device_busy(sensor);
	bus_topo_unlock();

	error = FDT_THERMAL_GET_TEMPERATURE(sensor, z->channel, &z->sample);
	device_unbusy(sensor);
	return (error);
}

static void
thermal_update(struct fdt_thermal_zone *z, struct fdt_thermal_map *m)
{
	char data[64];
	bool active;

	active = z->sample >= m->temperature -
	    (m->active ? m->hysteresis : 0);
	if (m->type == TRIP_HOT && active != m->active) {
		snprintf(data, sizeof(data), "temperature=%d threshold=%d",
		    z->sample, m->temperature);
		devctl_notify("THERMAL", z->name, active ? "HOT" : "NORMAL",
		    data);
	}
	m->active = active;
	if (!active)
		m->target = 0;
	else if (m->type != TRIP_PASSIVE)
		m->target = m->high;
	else if (z->sample >= m->temperature) {
		m->target = MAX(m->target, m->low);
		if (m->target < m->high)
			m->target++;
	} else if (m->target > m->low)
		m->target--;
}

int
fdt_thermal_poll(struct fdt_thermal *tc, u_int *target)
{
	struct fdt_thermal_zone *z;
	struct fdt_thermal_map *m;
	bool passive;
	int error;

	/* Do not partially update hysteresis state after a sensor failure. */
	SLIST_FOREACH(z, &tc->zones, link) {
		error = thermal_sample(z);
		if (error != 0)
			return (error);
	}
	*target = tc->active = tc->hot = 0;
	tc->interval = UINT_MAX;
	SLIST_FOREACH(z, &tc->zones, link) {
		passive = false;
		SLIST_FOREACH(m, &z->maps, link) {
			thermal_update(z, m);
			if (!m->active)
				continue;
			tc->active++;
			if (m->type == TRIP_HOT)
				tc->hot++;
			if (m->type == TRIP_PASSIVE)
				passive = true;
			*target = MAX(*target, m->target);
		}
		tc->interval = MIN(tc->interval, passive ? z->passive_ms :
		    z->normal_ms);
	}
	return (0);
}
