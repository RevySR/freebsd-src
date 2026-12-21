/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_K3_PHY_H_
#define	_SPACEMIT_K3_PHY_H_

struct resource;
struct syscon;

#define	K3_PHY_POWER	0x40
#define	K3_PHY_ADAPT	0x140

int	k3_phy_calibrate(device_t dev, struct syscon *spare);

void	k3_phy_init_pcie(struct resource *r, bus_size_t base, u_int width);
void	k3_phy_init_usb3(struct resource *r, bus_size_t base);
int	k3_phy_wait_pll(struct resource *r, bus_size_t base);

#endif /* _SPACEMIT_K3_PHY_H_ */
