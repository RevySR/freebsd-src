/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _IF_EQOS_FDT_H_
#define	_IF_EQOS_FDT_H_

#include <dev/clk/clk.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/hwreset/hwreset.h>

struct eqos_fdt_resources {
	clk_t mac;
	clk_t ptp;
	clk_t tx;
	hwreset_t reset;
	gpio_pin_t phy_reset;
	bool mac_on;
	bool ptp_on;
	bool tx_on;
	bool reset_deasserted;
};

struct eqos_softc;
int eqos_fdt_get_resources(device_t, struct eqos_softc *,
    struct eqos_fdt_resources *);
int eqos_fdt_reset_phy(device_t, struct eqos_fdt_resources *, phandle_t);
void eqos_fdt_release(struct eqos_fdt_resources *);

#endif
