/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K3 shared PCIe and USB3 PHY. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/phy/phy.h>
#include <dev/syscon/syscon.h>
#include <dt-bindings/phy/phy.h>

#include "k3_pcie.h"
#include "k3_phy.h"
#include "phydev_if.h"
#include "syscon_if.h"

#define	APMU_USB		0x5c
#define	 USB_BCD_CLOCKS		((1U << 8) | (1U << 12) | (1U << 16))
#define	GROUP_STRIDE		0x100000
#define	K3_COMBO_ARGS	2

struct k3combo_softc {
	struct resource	*res;
	struct syscon	*apmu;
	uint32_t	matrix;
	uint32_t	groups;
};

static int
k3combo_matrix(device_t dev, struct k3combo_softc *sc)
{
	static const u_int ports[] = {
		K3_PCIE_A, K3_PCIE_B, K3_PCIE_C, K3_PCIE_D, K3_PCIE_E
	};
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t args[K3_COMBO_ARGS];
	u_int i;
	int error;

	if (OF_getproplen(node, "spacemit,apmu") != sizeof(args) ||
	    OF_getencprop(node, "spacemit,apmu", args, sizeof(args)) !=
	    sizeof(args) || (args[1] & ~K3_MATRIX_MASK) != 0)
		return (EINVAL);
	error = syscon_get_by_ofw_node(dev, OF_node_from_xref(args[0]),
	    &sc->apmu);
	if (error != 0)
		return (error);
	sc->matrix = args[1];
	if ((SYSCON_READ_4(sc->apmu, K3_LANE_MATRIX) & K3_MATRIX_MASK) ==
	    sc->matrix)
		return (0);

	/* Changing the matrix also reroutes lanes used by other ports. */
	for (i = 0; i < nitems(ports); i++)
		if ((SYSCON_READ_4(sc->apmu, ports[i]) & K3_APMU_LTSSM) != 0)
			return (EBUSY);
	if ((SYSCON_READ_4(sc->apmu, APMU_USB) & USB_BCD_CLOCKS) != 0)
		return (EBUSY);
	error = SYSCON_MODIFY_4(sc->apmu, K3_LANE_MATRIX, K3_MATRIX_MASK,
	    sc->matrix);
	if (error != 0)
		return (error);
	if ((SYSCON_READ_4(sc->apmu, K3_LANE_MATRIX) & K3_MATRIX_MASK) !=
	    sc->matrix)
		return (EIO);
	return (0);
}

static int
k3combo_enable(struct phynode *node, bool enable)
{
	struct k3combo_softc *sc = device_get_softc(phynode_get_device(node));
	u_int group = phynode_get_id(node);
	bus_size_t base = group * GROUP_STRIDE;
	u_int port;

	if (!enable)
		return (0);
	port = k3_phy_port(sc->matrix, group);
	if (port == 0)
		k3_phy_init_usb3(sc->res, base);
	else if ((SYSCON_READ_4(sc->apmu, port) & K3_APMU_LTSSM) == 0)
		k3_phy_init_pcie(sc->res, base, k3_phy_width(group));
	if (k3_phy_wait_pll(sc->res, base) == 0)
		return (0);
	device_printf(phynode_get_device(node), "PHY %u PLL did not lock\n",
	    group);
	return (ETIMEDOUT);
}

static int
k3combo_set_mode(struct phynode *node, phy_mode_t mode, phy_submode_t speed)
{
	struct k3combo_softc *sc = device_get_softc(phynode_get_device(node));

	/* USB ports B, C and D have fixed roles and fixed lane routing. */
	if (k3_phy_port(sc->matrix, phynode_get_id(node)) != 0 ||
	    mode != PHY_MODE_USB_HOST)
		return (EOPNOTSUPP);
	if (speed != PHY_SUBMODE_USB_FS && speed != PHY_SUBMODE_USB_HS &&
	    speed != PHY_SUBMODE_USB_SS)
		return (EINVAL);
	return (0);
}

static phynode_method_t k3combo_node_methods[] = {
	PHYNODEMETHOD(phynode_enable,	k3combo_enable),
	PHYNODEMETHOD(phynode_set_mode,	k3combo_set_mode),
	PHYNODEMETHOD_END
};
DEFINE_CLASS_1(k3combo_node, k3combo_node_class, k3combo_node_methods, 0,
    phynode_class);

static int
k3combo_map(device_t dev, phandle_t xref, int ncells, pcell_t *cells,
    intptr_t *id)
{
	struct k3combo_softc *sc = device_get_softc(dev);
	u_int type;

	if (ncells != 2 || cells[0] >= K3_PHY_GROUPS ||
	    (sc->groups & (1U << cells[0])) == 0)
		return (EINVAL);
	type = k3_phy_port(sc->matrix, cells[0]) == 0 ?
	    PHY_TYPE_USB3 : PHY_TYPE_PCIE;
	if (cells[1] != type)
		return (EINVAL);
	*id = cells[0];
	return (0);
}

static int
k3combo_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-combo-phy"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 PCIe and USB3 combo PHY");
	return (BUS_PROBE_DEFAULT);
}

static int
k3combo_attach(device_t dev)
{
	struct k3combo_softc *sc = device_get_softc(dev);
	struct phynode_init_def def = {};
	struct syscon *spare;
	struct phynode *phy;
	u_int i;
	int error;

	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL)
		return (ENXIO);
	if (rman_get_size(sc->res) < K3_PHY_GROUPS * GROUP_STRIDE) {
		error = ENXIO;
		goto fail;
	}
	if ((error = k3combo_matrix(dev, sc)) != 0 ||
	    (error = syscon_get_by_ofw_property(dev, 0, "spacemit,apb-spare",
	    &spare)) != 0 || (error = k3_phy_calibrate(dev, spare)) != 0)
		goto fail;

	def.ofw_node = ofw_bus_get_node(dev);
	for (i = 0; i < K3_PHY_GROUPS; i++) {
		def.id = i;
		phy = phynode_create(dev, &k3combo_node_class, &def);
		if (phy == NULL || phynode_register(phy) == NULL) {
			device_printf(dev, "cannot register PHY %u\n", i);
			continue;
		}
		sc->groups |= 1U << i;
	}
	if (sc->groups != 0)
		return (0);
	error = ENXIO;
fail:
	bus_release_resource(dev, sc->res);
	return (error);
}

static device_method_t k3combo_methods[] = {
	DEVMETHOD(device_probe,		k3combo_probe),
	DEVMETHOD(device_attach,	k3combo_attach),
	DEVMETHOD(phydev_map,		k3combo_map),
	DEVMETHOD_END
};
static driver_t k3combo_driver = {
	"k3combo", k3combo_methods, sizeof(struct k3combo_softc)
};
EARLY_DRIVER_MODULE(k3combo, simplebus, k3combo_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LATE);
