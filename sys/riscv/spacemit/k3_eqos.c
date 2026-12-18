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

#include <machine/bus.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/mii/mii_fdt.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/eqos/if_eqos_var.h>
#include <dev/eqos/if_eqos_fdt.h>
#include <dev/fdt/fdt_common.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/syscon/syscon.h>

#include "if_eqos_if.h"
#include "syscon_if.h"
#include "k3_ccu.h"

#define	EMAC_MODE		(3U << 3)
#define	EMAC_RGMII		(1U << 3)
#define	EMAC_LPI_IRQ		(1U << 9)
#define	EMAC_WAKE_IRQ		(1U << 12)
#define	DLINE_MASK		0xff31ff31U
#define	DLINE_RX		(1U << 0)
#define	DLINE_TX		(1U << 16)
#define	K3_EQOS_CTL_MAX	0x3f8
#define	K3_EQOS_REG_BYTES	sizeof(uint32_t)
#define	K3_EQOS_MAX_PHY_ADDR	32
#define	K3_EQOS_TX_FIFO_MIN	2048
#define	K3_EQOS_RX_FIFO_MIN	2048
#define	K3_EQOS_TX_FIFO_MAX_UNITS	512
#define	K3_EQOS_RX_FIFO_MAX_UNITS	1024
#define	K3_EQOS_PLATFORM_VERSION	0x54
#define	K3_EQOS_DMA_BASE_BITS	32
#define	K3_EQOS_DMA_EXT_BITS	8
#define	K3_EQOS_MDIO_100MHZ	100000000
#define	K3_EQOS_MDIO_150MHZ	150000000
#define	K3_EQOS_MDIO_250MHZ	250000000
#define	K3_EQOS_MDIO_300MHZ	300000000

struct k3mac_softc {
	struct eqos_softc base;
	struct eqos_fdt_resources res;
};

static int
k3mac_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-dwmac"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 Gigabit Ethernet");
	return (BUS_PROBE_DEFAULT);
}

static int
k3mac_init(device_t dev)
{
	struct k3mac_softc *mac = device_get_softc(dev);
	struct eqos_softc *sc = &mac->base;
	struct syscon *apmu;
	pcell_t ctl[3], addr, ref;
	phandle_t node, phy;
	uint32_t width, tx, rx;
	int error;

	node = ofw_bus_get_node(dev);
	if (OF_getencprop(node, "spacemit,apmu", ctl, sizeof(ctl)) !=
	    sizeof(ctl) || ctl[1] > K3_EQOS_CTL_MAX ||
	    ctl[2] != ctl[1] + K3_EQOS_REG_BYTES ||
	    (ctl[1] & (K3_EQOS_REG_BYTES - 1)) != 0)
		return (EINVAL);
	error = syscon_get_by_ofw_node(dev, OF_node_from_xref(ctl[0]), &apmu);
	if (error != 0)
		return (error);
	if (OF_getencprop(node, "phy-handle", &ref, sizeof(ref)) != sizeof(ref))
		return (ENXIO);
	phy = OF_node_from_xref(ref);
	if (OF_getencprop(phy, "reg", &addr, sizeof(addr)) != sizeof(addr) ||
	    addr >= K3_EQOS_MAX_PHY_ADDR)
		return (EINVAL);
	if (mii_fdt_get_contype(node) != MII_CONTYPE_RGMII_ID)
		return (ENXIO);
	if (OF_getencprop(node, "tx-fifo-depth", &tx, sizeof(tx)) !=
	    sizeof(tx) || OF_getencprop(node, "rx-fifo-depth", &rx,
	    sizeof(rx)) != sizeof(rx) || tx < K3_EQOS_TX_FIFO_MIN ||
	    rx < K3_EQOS_RX_FIFO_MIN ||
	    tx > K3_EQOS_TX_FIFO_MAX_UNITS * GMAC_MTL_FIFO_UNIT ||
	    rx > K3_EQOS_RX_FIFO_MAX_UNITS * GMAC_MTL_FIFO_UNIT)
		return (EINVAL);
	sc->txfifo = tx / GMAC_MTL_FIFO_UNIT;
	sc->rxfifo = rx / GMAC_MTL_FIFO_UNIT;
	sc->phy_addr = addr;
	sc->mii_flags = MIIF_RX_DELAY | MIIF_TX_DELAY;
	sc->platform_version = K3_EQOS_PLATFORM_VERSION;
	if (fdt_get_macaddr(node, sc->mac) != 0)
		memset(sc->mac, 0, sizeof(sc->mac));

	/* The MDIO divider depends on a stable AXI clock. */
	if ((SYSCON_READ_4(apmu, K3_APMU_ACLK_CLK_CTRL) & K3_APMU_ACLK_FC) != 0)
		return (ENXIO);
	if (OF_hasprop(node, "pinctrl-0")) {
		error = fdt_pinctrl_configure_by_name(dev, "default");
		if (error != 0)
			return (error);
	}
	error = eqos_fdt_get_resources(dev, sc, &mac->res);
	if (error != 0)
		return (error);
	if (sc->csr_clock < K3_EQOS_MDIO_100MHZ)
		sc->csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_60_100;
	else if (sc->csr_clock < K3_EQOS_MDIO_150MHZ)
		sc->csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_100_150;
	else if (sc->csr_clock < K3_EQOS_MDIO_250MHZ)
		sc->csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_150_250;
	else if (sc->csr_clock <= K3_EQOS_MDIO_300MHZ)
		sc->csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_250_300;
	else
		sc->csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_300_500;

	/* Select RGMII with both delays supplied by the external PHY. */
	error = hwreset_assert(mac->res.reset);
	if (error != 0)
		return (error);
	error = SYSCON_MODIFY_4(apmu, ctl[1], EMAC_MODE | EMAC_LPI_IRQ |
	    EMAC_WAKE_IRQ, EMAC_RGMII);
	if (error == 0)
		error = SYSCON_MODIFY_4(apmu, ctl[2], DLINE_MASK,
		    DLINE_RX | DLINE_TX);
	if (error == 0)
		error = hwreset_deassert(mac->res.reset);
	if (error != 0)
		return (error);
	mac->res.reset_deasserted = true;
	error = eqos_fdt_reset_phy(dev, &mac->res, phy);
	if (error != 0)
		return (error);

	/* K3 DRAM starts above the 32-bit DMA aperture. */
	width = bus_read_4(sc->res[EQOS_RES_MEM], GMAC_MAC_HW_FEATURE(1));
	width = (width & GMAC_MAC_HW_FEATURE1_ADDR64_MASK) >>
	    GMAC_MAC_HW_FEATURE1_ADDR64_SHIFT;
	if (width != 1 && width != 2)
		return (ENXIO);
	sc->dma_limit = (1ULL << (K3_EQOS_DMA_BASE_BITS +
	    K3_EQOS_DMA_EXT_BITS * width)) - 1;
	return (0);
}

static int
k3mac_attach(device_t dev)
{
	struct k3mac_softc *sc = device_get_softc(dev);
	int error;

	error = eqos_attach(dev);
	if (error != 0)
		eqos_fdt_release(&sc->res);
	return (error);
}

static int
k3mac_detach(device_t dev)
{
	struct k3mac_softc *sc = device_get_softc(dev);
	int error;

	error = eqos_detach(dev);
	if (error == 0)
		eqos_fdt_release(&sc->res);
	return (error);
}

static device_method_t k3mac_methods[] = {
	DEVMETHOD(device_probe,		k3mac_probe),
	DEVMETHOD(device_attach,	k3mac_attach),
	DEVMETHOD(device_detach,	k3mac_detach),
	DEVMETHOD(if_eqos_init,		k3mac_init),
	DEVMETHOD_END
};

DEFINE_CLASS_1(eqos, k3mac_driver, k3mac_methods, sizeof(struct k3mac_softc),
    eqos_driver);
DRIVER_MODULE(k3_eqos, simplebus, k3mac_driver, 0, 0);
