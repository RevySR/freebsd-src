#-
# SPDX-License-Identifier: BSD-2-Clause
#
# Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
#

#include <sys/bus.h>

INTERFACE fdt_thermal;

# Read one sensor channel in millidegrees Celsius.  This method may sleep.
METHOD int get_temperature {
	device_t	dev;
	u_int		channel;
	int		*temperature;
};
