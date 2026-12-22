/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_PCIE_H_
#define	_SPACEMIT_PCIE_H_

#include "k3_pcie.h"

#define	SPACEMIT_PCIE_CLOCKS	3

struct k3pcie_softc {
	struct generic_pcie_fdt_softc host;
	bool k1;
	void (*restore_msi)(device_t);
	struct resource *dbi;
	struct resource *dbi2;
	struct resource *atu;
	struct resource *cfg;
	struct resource *link;
	struct mtx lock;
	struct syscon *apmu;
	regulator_t supply;
	clk_t clks[SPACEMIT_PCIE_CLOCKS];
	hwreset_t resets[SPACEMIT_PCIE_CLOCKS];
	phy_t phys[K3_PHY_GROUPS];
	u_int nphys;
	u_int phys_on;
	u_int clocks_on;
	u_int port;
	u_int width;
	u_int speed;
	bool started;
	bool supply_on;
	bool suspended;
	bool had_link;
};

DECLARE_CLASS(k3pcie_driver);
int spacemit_pcie_attach(device_t dev);
int spacemit_pcie_detach(device_t dev);

#endif
