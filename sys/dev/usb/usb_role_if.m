#-
# SPDX-License-Identifier: BSD-2-Clause
#
# Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
#

#include <sys/bus.h>

INTERFACE usb_role;

HEADER {
	enum usb_port_role {
		USB_PORT_NONE,	/* No partner, use the controller default. */
		USB_PORT_HOST,
		USB_PORT_DEVICE,
		USB_PORT_OFF,	/* Stop the controller for teardown. */
	};
}

# The connector driver holds the bus topology lock during role changes.
METHOD int set {
	device_t		controller;
	enum usb_port_role	role;
};
