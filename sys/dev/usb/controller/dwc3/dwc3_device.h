/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _DWC3_DEVICE_H_
#define	_DWC3_DEVICE_H_

struct dwc3_device;

int	dwc3_device_attach(device_t, struct resource *, enum usb_dev_speed,
	    struct dwc3_device **);
int	dwc3_device_detach(struct dwc3_device *);

#endif
