/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_platform.h"
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/socket.h>
#include <sys/taskqueue.h>
#include <machine/bus.h>

#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/eqos/if_eqos_var.h>
#include <dev/eqos/if_eqos_fdt.h>

int
eqos_fdt_reset_phy(device_t dev, struct eqos_fdt_resources *res, phandle_t phy)
{
	pcell_t delay;
	int error;

	if (!OF_hasprop(phy, "reset-gpios"))
		return (0);
	error = gpio_pin_get_by_ofw_property(dev, phy, "reset-gpios",
	    &res->phy_reset);
	if (error != 0)
		return (error);
	if ((error = gpio_pin_set_active(res->phy_reset, true)) != 0 ||
	    (error = gpio_pin_setflags(res->phy_reset, GPIO_PIN_OUTPUT)) != 0)
		return (error);
	if (OF_getencprop(phy, "reset-assert-us", &delay, sizeof(delay)) ==
	    sizeof(delay))
		DELAY(delay);
	error = gpio_pin_set_active(res->phy_reset, false);
	if (error == 0 && OF_getencprop(phy, "reset-deassert-us", &delay,
	    sizeof(delay)) == sizeof(delay))
		DELAY(delay);
	return (error);
}

int
eqos_fdt_get_resources(device_t dev, struct eqos_softc *sc,
    struct eqos_fdt_resources *res)
{
	phandle_t node = ofw_bus_get_node(dev);
	phandle_t ref, axi;
	pcell_t blen[7];
	uint64_t freq;
	int error, i, len;

	sc->tso = OF_hasprop(node, "snps,tso");
	sc->aal = OF_hasprop(node, "snps,aal");
	OF_getencprop(node, "snps,txpbl", &sc->txpbl, sizeof(pcell_t));
	OF_getencprop(node, "snps,rxpbl", &sc->rxpbl, sizeof(pcell_t));
	if (OF_getencprop(node, "snps,axi-config", &ref, sizeof(ref)) > 0) {
		axi = OF_node_from_xref(ref);
		if (axi <= 0 || axi == ref)
			return (EINVAL);
		len = OF_getproplen(axi, "snps,blen");
		if (len > 0) {
			if (len > sizeof(blen) || len % sizeof(*blen) != 0 ||
			    OF_getencprop(axi, "snps,blen", blen, len) != len)
				return (EINVAL);
			for (i = 0; i < len / sizeof(*blen); i++) {
				if (blen[i] == 0)
					continue;
				if (!powerof2(blen[i]) || blen[i] < 4 ||
				    blen[i] > 256)
					return (EINVAL);
				sc->bursts |= blen[i] >> 1;
			}
		}
		OF_getencprop(axi, "snps,wr_osr_lmt", &sc->axi_wr_limit,
		    sizeof(pcell_t));
		OF_getencprop(axi, "snps,rd_osr_lmt", &sc->axi_rd_limit,
		    sizeof(pcell_t));
	}

	error = clk_get_by_ofw_name(dev, node, "stmmaceth", &res->mac);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, node, "ptp_ref", &res->ptp);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, node, "tx", &res->tx);
	if (error != 0)
		goto fail;
	error = hwreset_get_by_ofw_name(dev, node, "stmmaceth", &res->reset);
	if (error != 0)
		goto fail;
	error = clk_enable(res->mac);
	if (error != 0)
		goto fail;
	res->mac_on = true;
	error = clk_enable(res->ptp);
	if (error != 0)
		goto fail;
	res->ptp_on = true;
	error = clk_enable(res->tx);
	if (error != 0)
		goto fail;
	res->tx_on = true;
	error = clk_get_freq(res->mac, &freq);
	if (error != 0)
		goto fail;
	if (freq == 0 || freq > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	sc->csr_clock = freq;
	if (clk_get_freq(res->ptp, &freq) == 0 && freq <= UINT32_MAX)
		sc->ptp_clock = freq;
	return (0);
fail:
	eqos_fdt_release(res);
	return (error);
}

void
eqos_fdt_release(struct eqos_fdt_resources *res)
{

	if (res->phy_reset != NULL) {
		gpio_pin_release(res->phy_reset);
		res->phy_reset = NULL;
	}
	if (res->reset_deasserted) {
		(void)hwreset_assert(res->reset);
		res->reset_deasserted = false;
	}
	if (res->tx_on) {
		(void)clk_disable(res->tx);
		res->tx_on = false;
	}
	if (res->ptp_on) {
		(void)clk_disable(res->ptp);
		res->ptp_on = false;
	}
	if (res->mac_on) {
		(void)clk_disable(res->mac);
		res->mac_on = false;
	}
	if (res->reset != NULL) {
		hwreset_release(res->reset);
		res->reset = NULL;
	}
	if (res->tx != NULL) {
		clk_release(res->tx);
		res->tx = NULL;
	}
	if (res->ptp != NULL) {
		clk_release(res->ptp);
		res->ptp = NULL;
	}
	if (res->mac != NULL) {
		clk_release(res->mac);
		res->mac = NULL;
	}
}
