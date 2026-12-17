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
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/socket.h>
#include <sys/taskqueue.h>
#include <machine/bus.h>

#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <dev/fdt/fdt_common.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/eqos/if_eqos_fdt.h>
#include <dev/eqos/if_eqos_var.h>
#include "if_eqos_if.h"

struct sgmac_softc {
	struct eqos_softc base;
	struct eqos_fdt_resources res;
	struct task speed_task;
	uint32_t tx_rate;
};

static int
sgmac_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-dwmac"))
		device_set_desc(dev, "SOPHGO SG2044 Gigabit Ethernet");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-dwmac"))
		device_set_desc(dev, "SOPHGO SG2042 Gigabit Ethernet");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static void
sgmac_set_tx_clock(void *arg, int pending)
{
	struct sgmac_softc *sc = arg;
	uint32_t rate;

	rate = atomic_load_acq_32(&sc->tx_rate);
	if (clk_set_freq(sc->res.tx, rate, CLK_SET_ROUND_EXACT) != 0)
		device_printf(sc->base.dev, "cannot set TX clock to %u Hz\n", rate);
}

static int
sgmac_set_speed(device_t dev, int speed)
{
	struct sgmac_softc *sc = device_get_softc(dev);
	uint32_t rate;

	switch (speed) {
	case IFM_1000_T:
		rate = 125000000;
		break;
	case IFM_100_TX:
		rate = 25000000;
		break;
	case IFM_10_T:
		rate = 2500000;
		break;
	default:
		return (EINVAL);
	}
	/* MII status changes run under the network mutex. */
	atomic_store_rel_32(&sc->tx_rate, rate);
	taskqueue_enqueue(taskqueue_thread, &sc->speed_task);
	return (0);
}

static void
sgmac_addr(struct sgmac_softc *sc, phandle_t node)
{
	uint8_t *addr = sc->base.mac;
	struct resource *res = sc->base.res[EQOS_RES_MEM];

	if (fdt_get_macaddr(node, addr) == 0)
		return;

	le32enc(addr, bus_read_4(res, GMAC_MAC_ADDRESS0_LOW));
	le16enc(addr + 4, bus_read_4(res, GMAC_MAC_ADDRESS0_HIGH));
	if (ETHER_IS_ZERO(addr) || ETHER_IS_MULTICAST(addr)) {
		arc4rand(addr, ETHER_ADDR_LEN, 0);
		addr[0] = (addr[0] & 0xfe) | 0x02;
	}
}

static int
sgmac_queue_count(phandle_t node, const char *refname, const char *prop,
    u_int *count)
{
	phandle_t ref, queues;
	pcell_t n;

	*count = 1;
	if (!OF_hasprop(node, refname))
		return (0);
	if (OF_getencprop(node, refname, &ref, sizeof(ref)) != sizeof(ref))
		return (EINVAL);
	queues = OF_node_from_xref(ref);
	if (queues <= 0 || OF_getencprop(queues, prop, &n, sizeof(n)) !=
	    sizeof(n) || n == 0 || n > EQOS_MAX_QUEUES)
		return (EINVAL);
	*count = n;
	return (0);
}

static int
sgmac_init(device_t dev)
{
	struct sgmac_softc *sc = device_get_softc(dev);
	phandle_t node, ref, phy;
	uint64_t freq;
	pcell_t addr;
	u_int rx, tx;
	int error;

	node = ofw_bus_get_node(dev);
	if (OF_getencprop(node, "phy-handle", &ref, sizeof(ref)) != sizeof(ref))
		return (ENXIO);
	phy = OF_node_from_xref(ref);
	if (OF_getencprop(phy, "reg", &addr, sizeof(addr)) != sizeof(addr) ||
	    addr >= 32)
		return (EINVAL);
	sc->base.phy_addr = addr;
	/* Only SG2042 inserts the RX delay in the MAC. */
	sc->base.mii_flags = MIIF_TX_DELAY;
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-dwmac")) {
		sc->base.mii_flags |= MIIF_RX_DELAY;
		sc->base.platform_version = 0x53;
	} else
		sc->base.platform_version = 0x50;
	sc->base.no_hash = true;
	error = sgmac_queue_count(node, "snps,mtl-rx-config",
	    "snps,rx-queues-to-use", &rx);
	if (error != 0)
		return (error);
	error = sgmac_queue_count(node, "snps,mtl-tx-config",
	    "snps,tx-queues-to-use", &tx);
	if (error != 0)
		return (error);
	/* Each channel has one receive and one transmit ring. */
	sc->base.nqueues = MIN(rx, tx);
	error = eqos_fdt_get_resources(dev, &sc->base, &sc->res);
	if (error != 0)
		return (error);
	freq = sc->base.csr_clock;
	if (freq >= 250000000 && freq < 300000000)
		sc->base.csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_250_300;
	else if (freq >= 150000000 && freq < 250000000)
		sc->base.csr_clock_range = GMAC_MAC_MDIO_ADDRESS_CR_150_250;
	else
		return (ERANGE);
	error = hwreset_deassert(sc->res.reset);
	if (error != 0)
		return (error);
	sc->res.reset_deasserted = true;
	sgmac_addr(sc, node);
	return (eqos_fdt_reset_phy(dev, &sc->res, phy));
}

static void
sgmac_release(struct sgmac_softc *sc)
{

	taskqueue_drain(taskqueue_thread, &sc->speed_task);
	eqos_fdt_release(&sc->res);
}

static int
sgmac_attach(device_t dev)
{
	struct sgmac_softc *sc = device_get_softc(dev);
	int error;

	TASK_INIT(&sc->speed_task, 0, sgmac_set_tx_clock, sc);
	error = eqos_attach(dev);
	if (error != 0)
		sgmac_release(sc);
	return (error);
}

static int
sgmac_detach(device_t dev)
{
	int error;

	error = eqos_detach(dev);
	if (error == 0)
		sgmac_release(device_get_softc(dev));
	return (error);
}

static device_method_t sgmac_methods[] = {
	DEVMETHOD(device_probe,		sgmac_probe),
	DEVMETHOD(device_attach,	sgmac_attach),
	DEVMETHOD(device_detach,	sgmac_detach),
	DEVMETHOD(if_eqos_init,		sgmac_init),
	DEVMETHOD(if_eqos_set_speed,	sgmac_set_speed),
	DEVMETHOD_END
};

DEFINE_CLASS_1(eqos, sgmac_driver, sgmac_methods, sizeof(struct sgmac_softc),
    eqos_driver);
DRIVER_MODULE(sgmac, simplebus, sgmac_driver, 0, 0);
