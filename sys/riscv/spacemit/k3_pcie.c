/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <machine/intr.h>
#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_pci.h>
#include <dev/ofw/ofwpci.h>
#include <dev/phy/phy.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pci_dw.h>
#include <dev/pci/pci_host_generic.h>
#include <dev/pci/pci_host_generic_fdt.h>
#include <dev/regulator/regulator.h>
#include <dev/syscon/syscon.h>
#include <dt-bindings/phy/phy.h>

#include "spacemit_pcie.h"
#include "pcib_if.h"
#include "syscon_if.h"

#define	K3_APMU_CLOCKS		0x3f
#define	K3_APMU_AUX_POWER	(1U << 9)
#define	K3_PORT_CONTROL		0x04
#define	 K3_SOFT_RESET		(1U << 0)
#define	 K3_PERST_OUTPUT	(1U << 24)
#define	 K3_PERST_N		(1U << 25)
#define	 K3_IGNORE_PERST	(1U << 31)
#define	K3_LINK_STATUS		0x04
#define	 K3_LINK_UP		((1U << 1) | (1U << 12))
#define	 K3_LTSSM_STATE(v)	(((v) >> 6) & 0x3f)
#define	 K3_LTSSM_L0		0x11
#define	K3_PORT_DLL_ENABLE	(1U << 5)
#define	K3_PORT_FAST_LINK	(1U << 7)
#define	K3_GEN3_EQ_CONTROL	0x8a8
#define	 K3_PRESET_MASK		(0xffffU << 8)
#define	 K3_PRESET_7		(1U << 15)
#define	K3_COHERENCY_CTRL3	0x8e8
#define	 K3_AWCACHE_MASK	(0xfU << 11)
#define	K3_PCIE_CAP		0x70
#define	K3_LINK_CAP_L1		(2U << 10)
#define	K1_ROOT_ID		0x0001201f
#define	K1_DEVICE_TYPE_RC	(1U << 31)
#define	K1_RC_PERST		(1U << 12)
#define	K1_IGNORE_PERST		(1U << 2)
#define	K1_PCIE_LANES		2
#define	K1_PCIE_GEN2		2
#define	K3_ROOT_ID		0x0002201f
#define	K3_PCIE_PHY_SPEC_CELLS	3
#define	K3_PCIE_PHY_SPEC_XREF	0
#define	K3_PCIE_PHY_SPEC_GROUP	1
#define	K3_PCIE_PHY_SPEC_TYPE	2
#define	K3_PCIE_APMU_ARGS	2
#define	K3_PCIE_MAX_LANES	8
#define	K3_PCIE_GEN3		3
#define	K3_PCIE_NEXT_BUS	1
#define	K3_PCIE_BDF_BUS_SHIFT	24
#define	K3_PCIE_BDF_SLOT_SHIFT	19
#define	K3_PCIE_BDF_FUNC_SHIFT	16
#define	K3_PCIE_IATU_POLL_COUNT	100
#define	K3_PCIE_IATU_POLL_US	1
#define	K3_PCIE_RESET_DELAY_US	2000
#define	K3_PCIE_PERST_DELAY_US	100000
#define	K3_PCIE_TRAIN_POLL_COUNT	1000
#define	K3_PCIE_TRAIN_POLL_US	1000

static char *const k3pcie_names[] = { "dbi", "mstr", "slv" };

CTASSERT(nitems(k3pcie_names) == SPACEMIT_PCIE_CLOCKS);

static int
k3pcie_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-pcie"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 PCIe host bridge");
	return (BUS_PROBE_DEFAULT);
}

static int
k3pcie_get_phys(device_t dev, phandle_t child)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	pcell_t spec[K3_PCIE_PHY_SPEC_CELLS * K3_PHY_GROUPS];
	uint32_t matrix, mask;
	u_int group, i, lanes;
	int error, len;

	len = OF_getproplen(child, "phys");
	if (len <= 0 || len > sizeof(spec) ||
	    len % (K3_PCIE_PHY_SPEC_CELLS * sizeof(pcell_t)) != 0 ||
	    OF_getencprop(child, "phys", spec, len) != len)
		return (EINVAL);
	matrix = SYSCON_READ_4(sc->apmu, K3_LANE_MATRIX);
	lanes = mask = 0;
	sc->nphys = len / (K3_PCIE_PHY_SPEC_CELLS * sizeof(pcell_t));
	for (i = 0; i < sc->nphys; i++) {
		group = spec[K3_PCIE_PHY_SPEC_CELLS * i + K3_PCIE_PHY_SPEC_GROUP];
		if (spec[K3_PCIE_PHY_SPEC_CELLS * i + K3_PCIE_PHY_SPEC_XREF] !=
		    spec[K3_PCIE_PHY_SPEC_XREF] ||
		    spec[K3_PCIE_PHY_SPEC_CELLS * i + K3_PCIE_PHY_SPEC_TYPE] !=
		    PHY_TYPE_PCIE ||
		    group >= K3_PHY_GROUPS || (mask & (1U << group)) != 0 ||
		    k3_phy_port(matrix, group) != sc->port)
			return (EINVAL);
		mask |= 1U << group;
		lanes += k3_phy_width(group);
	}
	if (lanes != sc->width)
		return (EINVAL);
	for (i = 0; i < sc->nphys; i++) {
		error = phy_get_by_ofw_idx(dev, child, i, &sc->phys[i]);
		if (error != 0)
			return (error);
	}
	return (0);
}

static int
k3pcie_resources(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	phandle_t child;
	pcell_t args[K3_PCIE_APMU_ARGS];
	int error, i;

	if (OF_getproplen(node, "spacemit,apmu") != sizeof(args) ||
	    OF_getencprop(node, "spacemit,apmu", args, sizeof(args)) !=
	    sizeof(args))
		return (EINVAL);
	error = syscon_get_by_ofw_node(dev, OF_node_from_xref(args[0]),
	    &sc->apmu);
	if (error != 0)
		return (error);
	sc->port = args[1];
	if (sc->port == 0)
		return (EINVAL);
	if ((!sc->k1 || OF_hasprop(node, "num-lanes")) &&
	    OF_getencprop(node, "num-lanes", &sc->width, sizeof(sc->width)) !=
	    sizeof(sc->width))
		return (EINVAL);
	if (sc->width == 0 || !powerof2(sc->width) ||
	    sc->width > (sc->k1 ? K1_PCIE_LANES : K3_PCIE_MAX_LANES))
		return (EINVAL);
	sc->speed = sc->k1 ? K1_PCIE_GEN2 : K3_PCIE_GEN3;
	if (OF_hasprop(node, "max-link-speed") &&
	    (OF_getencprop(node, "max-link-speed", &sc->speed,
	    sizeof(sc->speed)) != sizeof(sc->speed) ||
	    sc->speed == 0 ||
	    sc->speed > (sc->k1 ? K1_PCIE_GEN2 : K3_PCIE_GEN3)))
		return (EINVAL);

	for (child = OF_child(node); child > 0; child = OF_peer(child))
		if (ofw_bus_node_status_okay(child) &&
		    ofw_bus_node_is_compatible(child, "pciclass,0604"))
			break;
	if (child <= 0)
		return (ENXIO);
	if (sc->k1) {
		sc->nphys = 1;
		error = phy_get_by_ofw_idx(dev, child, 0, &sc->phys[0]);
	} else
		error = k3pcie_get_phys(dev, child);
	if (error != 0)
		return (error);
	error = regulator_get_by_ofw_property(dev, child, "vpcie3v3-supply",
	    &sc->supply);
	if (error != 0)
		return (error);
	for (i = 0; i < nitems(k3pcie_names); i++) {
		error = clk_get_by_ofw_name(dev, node, k3pcie_names[i],
		    &sc->clks[i]);
		if (error != 0)
			return (error);
		error = hwreset_get_by_ofw_name(dev, node, k3pcie_names[i],
		    &sc->resets[i]);
		if (error != 0)
			return (error);
	}
	if (OF_hasprop(node, "pinctrl-0"))
		return (fdt_pinctrl_configure_by_name(dev, "default"));
	return (0);
}

static int
k3pcie_power_down(struct k3pcie_softc *sc)
{
	int error, i;

	if (sc->k1)
		error = SYSCON_MODIFY_4(sc->apmu, sc->port, 0, K1_RC_PERST);
	else
		error = SYSCON_MODIFY_4(sc->apmu, sc->port + K3_PORT_CONTROL,
		    K3_PERST_N, K3_PERST_OUTPUT | K3_IGNORE_PERST);
	if (error != 0)
		return (error);
	error = SYSCON_MODIFY_4(sc->apmu, sc->port, K3_APMU_LTSSM,
	    K3_APMU_HOLD_PHY);
	if (error != 0)
		return (error);
	(void)SYSCON_READ_4(sc->apmu, sc->port);
	while (sc->phys_on != 0) {
		error = phy_disable(sc->phys[sc->phys_on - 1]);
		if (error != 0)
			return (error);
		sc->phys_on--;
	}
	for (i = nitems(sc->resets) - 1; i >= 0; i--) {
		error = hwreset_assert(sc->resets[i]);
		if (error != 0)
			return (error);
	}
	while (sc->clocks_on != 0) {
		error = clk_disable(sc->clks[sc->clocks_on - 1]);
		if (error != 0)
			return (error);
		sc->clocks_on--;
	}
	sc->started = false;
	return (0);
}

static void
k3pcie_release(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	struct resource *regs[] = {
		sc->dbi2, sc->link, sc->cfg, sc->atu, sc->dbi
	};
	int i;

	for (i = sc->nphys; i > 0; i--)
		if (sc->phys[i - 1] != NULL)
			phy_release(sc->phys[i - 1]);
	for (i = nitems(sc->clks) - 1; i >= 0; i--) {
		if (sc->resets[i] != NULL)
			hwreset_release(sc->resets[i]);
		if (sc->clks[i] != NULL)
			clk_release(sc->clks[i]);
	}
	if (sc->supply != NULL)
		regulator_release(sc->supply);
	for (i = 0; i < nitems(regs); i++)
		if (regs[i] != NULL)
			bus_release_resource(dev, regs[i]);
	mtx_destroy(&sc->lock);
}

static bool
k3pcie_link_up(struct k3pcie_softc *sc)
{
	uint32_t link;

	link = bus_read_4(sc->link, K3_LINK_STATUS);
	return ((link & K3_LINK_UP) == K3_LINK_UP);
}

static int
k3pcie_power_up(struct k3pcie_softc *sc)
{
	uint32_t reg, ctl, mask;
	u_int i;
	int error;

	sc->started = false;
	/* A parked port has no DBI clock. Inspect the APMU first. */
	reg = SYSCON_READ_4(sc->apmu, sc->port);
	mask = K3_APMU_CLOCKS | K3_APMU_LTSSM | K3_APMU_HOLD_PHY;
	ctl = sc->port + K3_PORT_CONTROL;
	if ((reg & mask) != (K3_APMU_CLOCKS | K3_APMU_LTSSM) ||
	    !k3pcie_link_up(sc)) {
		error = SYSCON_MODIFY_4(sc->apmu, sc->port, K3_APMU_LTSSM,
		    K3_APMU_HOLD_PHY);
		if (error != 0)
			return (error);
		sc->started = true;
		error = SYSCON_MODIFY_4(sc->apmu, ctl, 0, K3_SOFT_RESET);
		if (error != 0)
			return (error);
		(void)SYSCON_READ_4(sc->apmu, ctl);
		DELAY(K3_PCIE_RESET_DELAY_US);
		error = SYSCON_MODIFY_4(sc->apmu, ctl, K3_SOFT_RESET, 0);
		if (error != 0)
			return (error);
	}
	while (sc->clocks_on < nitems(sc->clks)) {
		error = clk_enable(sc->clks[sc->clocks_on]);
		if (error != 0)
			return (error);
		sc->clocks_on++;
	}
	for (i = 0; i < nitems(sc->resets); i++)
		if ((error = hwreset_deassert(sc->resets[i])) != 0)
			return (error);
	if (sc->k1 && sc->started) {
		error = SYSCON_MODIFY_4(sc->apmu, ctl, 0, K1_IGNORE_PERST);
		if (error != 0)
			return (error);
		error = SYSCON_MODIFY_4(sc->apmu, sc->port, 0, K1_RC_PERST);
		if (error != 0)
			return (error);
		(void)SYSCON_READ_4(sc->apmu, sc->port);
		DELAY(K3_PCIE_PERST_DELAY_US);
	}
	error = SYSCON_MODIFY_4(sc->apmu, sc->port, K3_APMU_HOLD_PHY,
	    K3_APMU_AUX_POWER | (sc->k1 ? K1_DEVICE_TYPE_RC : 0));
	if (error != 0)
		return (error);
	reg = SYSCON_READ_4(sc->apmu, sc->port);
	if ((reg & (K3_APMU_CLOCKS | K3_APMU_HOLD_PHY)) != K3_APMU_CLOCKS)
		return (EIO);
	/* Avoid restarting the PLL of an active firmware link. */
	if (sc->k1 && !sc->started)
		return (0);
	while (sc->phys_on < sc->nphys) {
		error = phy_enable(sc->phys[sc->phys_on]);
		if (error != 0)
			return (error);
		sc->phys_on++;
	}

	if (sc->started && !sc->k1) {
		/* Keep PERST# asserted for T_PVPERL after power stabilizes. */
		error = SYSCON_MODIFY_4(sc->apmu, ctl, K3_PERST_N,
		    K3_IGNORE_PERST | K3_PERST_OUTPUT);
		if (error != 0)
			return (error);
		(void)SYSCON_READ_4(sc->apmu, ctl);
		DELAY(K3_PCIE_PERST_DELAY_US);
	}
	return (0);
}

/*
 * Region zero selects the BDF for the shared configuration aperture. The
 * remaining regions translate the host bridge's I/O and memory ranges.
 */
static int
k3pcie_window(struct k3pcie_softc *sc, u_int index, uint32_t type,
    uint64_t base, uint64_t target, uint64_t size)
{
	struct resource *atu = sc->atu;
	bus_size_t off = index * DW_IATU_UR_STEP;
	uint64_t limit;
	int i;

	if (size == 0 || ((base | target | size) & PCIE_REGMAX) != 0 ||
	    size - 1 > UINT64_MAX - base || size - 1 > UINT64_MAX - target)
		return (EINVAL);
	limit = base + size - 1;
	if ((base >> 32) != (limit >> 32))
		return (ERANGE);

	bus_write_4(atu, off + IATU_UR_CTRL2, 0);
	bus_write_4(atu, off + IATU_UR_LWR_BASE_ADDR, base);
	bus_write_4(atu, off + IATU_UR_UPPER_BASE_ADDR, base >> 32);
	bus_write_4(atu, off + IATU_UR_LIMIT_ADDR, limit);
	bus_write_4(atu, off + IATU_UR_LWR_TARGET_ADDR, target);
	bus_write_4(atu, off + IATU_UR_UPPER_TARGET_ADDR, target >> 32);
	bus_write_4(atu, off + IATU_UR_CTRL1, type);
	fence();
	bus_write_4(atu, off + IATU_UR_CTRL2, IATU_CTRL2_REGION_EN);
	for (i = 0; i < K3_PCIE_IATU_POLL_COUNT; i++) {
		if ((bus_read_4(atu, off + IATU_UR_CTRL2) &
		    IATU_CTRL2_REGION_EN) != 0)
			return (0);
		DELAY(K3_PCIE_IATU_POLL_US);
	}
	bus_write_4(atu, off + IATU_UR_CTRL2, 0);
	return (ETIMEDOUT);
}

static int
k3pcie_setup_windows(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct pcie_range *range;
	uint32_t type;
	int i, error;

	if (core->nranges == 0 || rman_get_size(sc->atu) <
	    (core->nranges + 1) * DW_IATU_UR_STEP)
		return (ENXIO);
	for (i = 0; i < core->nranges; i++) {
		range = &core->ranges[i];
		if (range->res == NULL)
			return (ENXIO);
		type = FLAG_TYPE(range->flags) == FLAG_TYPE_IO ?
		    IATU_CTRL1_TYPE_IO : IATU_CTRL1_TYPE_MEM;
		error = k3pcie_window(sc, i + 1, type, range->phys_base,
		    range->pci_base, range->size);
		if (error != 0) {
			device_printf(dev, "cannot map outbound region %d: %d\n",
			    i + 1, error);
			return (error);
		}
	}
	return (0);
}

static uint32_t
k3pcie_config(device_t dev, u_int bus, u_int slot, u_int func, u_int reg,
    int width, bool write, uint32_t value)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct resource *res;
	uint32_t data, bdf, type;

	if (bus < core->bus_start || bus > core->bus_end ||
	    slot > PCI_SLOTMAX || func > PCI_FUNCMAX || reg > PCIE_REGMAX ||
	    (width != 1 && width != 2 && width != 4) ||
	    (reg & (width - 1)) != 0 ||
	    (bus == core->bus_start && (slot != 0 || func != 0)) ||
	    (bus == core->bus_start + K3_PCIE_NEXT_BUS && slot != 0))
		return (~0U);

	data = ~0U;
	mtx_lock_spin(&sc->lock);
	if (sc->suspended)
		goto out;
	if (bus == core->bus_start)
		res = sc->dbi;
	else {
		if (!k3pcie_link_up(sc))
			goto out;
		bdf = (bus << K3_PCIE_BDF_BUS_SHIFT) |
		    (slot << K3_PCIE_BDF_SLOT_SHIFT) |
		    (func << K3_PCIE_BDF_FUNC_SHIFT);
		type = bus == core->bus_start + K3_PCIE_NEXT_BUS ? IATU_CTRL1_TYPE_CFG0 :
		    IATU_CTRL1_TYPE_CFG1;
		if (k3pcie_window(sc, 0, type, rman_get_start(sc->cfg), bdf,
		    rman_get_size(sc->cfg)) != 0)
			goto out;
		res = sc->cfg;
	}
	fence();
	switch (width) {
	case 1:
		if (write)
			bus_write_1(res, reg, value);
		else
			data = bus_read_1(res, reg);
		break;
	case 2:
		if (write)
			bus_write_2(res, reg, value);
		else
			data = bus_read_2(res, reg);
		break;
	case 4:
		if (write)
			bus_write_4(res, reg, value);
		else
			data = bus_read_4(res, reg);
		break;
	}
out:
	fence();
	mtx_unlock_spin(&sc->lock);
	return (data);
}

static uint32_t
k3pcie_read_config(device_t dev, u_int bus, u_int slot, u_int func,
    u_int reg, int width)
{

	return (k3pcie_config(dev, bus, slot, func, reg, width, false, 0));
}

static void
k3pcie_write_config(device_t dev, u_int bus, u_int slot, u_int func,
    u_int reg, uint32_t value, int width)
{

	k3pcie_config(dev, bus, slot, func, reg, width, true, value);
}

static u_int
k3pcie_intr_caps(device_t dev)
{

	return (PCIB_INTR_MSI | PCIB_INTR_MSIX);
}

static int
k3pcie_setup_root(struct k3pcie_softc *sc)
{
	struct generic_pcie_core_softc *core = &sc->host.base;
	struct resource *dbi = sc->dbi;
	uint32_t misc, val, mode;
	uint16_t ctl;

	if ((bus_read_1(dbi, PCIR_HDRTYPE) & PCIM_HDRTYPE) !=
	    PCIM_HDRTYPE_BRIDGE ||
	    bus_read_1(dbi, K3_PCIE_CAP + PCICAP_ID) != PCIY_EXPRESS)
		return (ENXIO);

	misc = bus_read_4(dbi, DW_MISC_CONTROL_1);
	bus_write_4(dbi, DW_MISC_CONTROL_1, misc | DBI_RO_WR_EN);
	fence();
	if (sc->started) {
		bus_write_4(dbi, PCIR_VENDOR,
		    sc->k1 ? K1_ROOT_ID : K3_ROOT_ID);
		bus_write_2(dbi, PCIR_SUBCLASS,
		    (PCIC_BRIDGE << 8) | PCIS_BRIDGE_PCI);
		if (sc->dbi2 != NULL) {
			bus_write_4(sc->dbi2, PCIR_BAR(0), 0);
			bus_write_4(sc->dbi2, PCIR_BAR(1), 0);
		}

		/* Link mode is encoded, while the Gen2 lane count is literal. */
		mode = 2 * sc->width - 1;
		val = bus_read_4(dbi, DW_PORT_LINK_CTRL);
		val &= ~(PORT_LINK_CAPABLE(~0) | K3_PORT_FAST_LINK);
		val |= PORT_LINK_CAPABLE(mode) | K3_PORT_DLL_ENABLE;
		bus_write_4(dbi, DW_PORT_LINK_CTRL, val);
		val = bus_read_4(dbi, DW_GEN2_CTRL);
		val &= ~GEN2_CTRL_NUM_OF_LANES(~0);
		val |= GEN2_CTRL_NUM_OF_LANES(sc->width);
		bus_write_4(dbi, DW_GEN2_CTRL, val);
		if (!sc->k1) {
			val = bus_read_4(dbi, K3_GEN3_EQ_CONTROL);
			bus_write_4(dbi, K3_GEN3_EQ_CONTROL,
			    (val & ~K3_PRESET_MASK) | K3_PRESET_7);
		}
	}
	/* Do not advertise ASPM L1 on these root ports. */
	val = bus_read_4(dbi, K3_PCIE_CAP + PCIER_LINK_CAP);
	val &= ~K3_LINK_CAP_L1;
	if (sc->started) {
		val &= ~(PCIEM_LINK_CAP_MAX_SPEED | PCIEM_LINK_CAP_MAX_WIDTH);
		val |= (sc->width << 4) | sc->speed;
	}
	bus_write_4(dbi, K3_PCIE_CAP + PCIER_LINK_CAP, val);
	if (!sc->k1) {
		/* Writes to IMSIC files require the cacheable AXI attribute. */
		val = bus_read_4(dbi, K3_COHERENCY_CTRL3);
		bus_write_4(dbi, K3_COHERENCY_CTRL3, val | K3_AWCACHE_MASK);
	}
	fence();
	bus_write_4(dbi, DW_MISC_CONTROL_1, misc);

	ctl = bus_read_2(dbi, K3_PCIE_CAP + PCIER_LINK_CTL);
	if ((ctl & PCIEM_LINK_CTL_ASPMC_L1) != 0)
		bus_write_2(dbi, K3_PCIE_CAP + PCIER_LINK_CTL,
		    ctl & ~PCIEM_LINK_CTL_ASPMC_L1);
	if (!sc->started)
		return (0);
	ctl = bus_read_2(dbi, K3_PCIE_CAP + PCIER_LINK_CTL2);
	ctl = (ctl & ~PCIEM_LINK_CAP_MAX_SPEED) | sc->speed;
	bus_write_2(dbi, K3_PCIE_CAP + PCIER_LINK_CTL2, ctl);
	bus_write_1(dbi, PCIR_PRIBUS_1, core->bus_start);
	bus_write_1(dbi, PCIR_SECBUS_1, core->bus_start + K3_PCIE_NEXT_BUS);
	bus_write_1(dbi, PCIR_SUBBUS_1, core->bus_end);
	bus_write_1(dbi, PCIR_CACHELNSZ, CACHE_LINE_SIZE / 4);
	/* On resume pcib restores decoding after restoring its windows. */
	if (!sc->suspended)
		bus_write_2(dbi, PCIR_COMMAND,
		    PCIM_CMD_PORTEN | PCIM_CMD_MEMEN | PCIM_CMD_BUSMASTEREN);
	fence();
	return (0);
}

static int
k3pcie_train(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	uint32_t val;
	int error, i;

	if (sc->k1)
		error = SYSCON_MODIFY_4(sc->apmu, sc->port, K1_RC_PERST, 0);
	else
		error = SYSCON_MODIFY_4(sc->apmu, sc->port + K3_PORT_CONTROL,
		    0, K3_PERST_N | K3_PERST_OUTPUT);
	if (error != 0)
		return (error);
	fence();
	error = SYSCON_MODIFY_4(sc->apmu, sc->port, K3_APMU_HOLD_PHY,
	    K3_APMU_LTSSM);
	if (error != 0)
		return (error);
	val = bus_read_4(sc->dbi, DW_GEN2_CTRL);
	bus_write_4(sc->dbi, DW_GEN2_CTRL, val | DIRECT_SPEED_CHANGE);
	fence();

	/* The system timecounter is not running during bus enumeration. */
	for (i = 0; i < K3_PCIE_TRAIN_POLL_COUNT; i++) {
		val = bus_read_4(sc->link, K3_LINK_STATUS);
		if ((val & K3_LINK_UP) == K3_LINK_UP &&
		    (sc->k1 || K3_LTSSM_STATE(val) == K3_LTSSM_L0)) {
			/* Allow the endpoint to accept configuration requests. */
			DELAY(K3_PCIE_PERST_DELAY_US);
			return (0);
		}
		DELAY(K3_PCIE_TRAIN_POLL_US);
	}
	/* An empty slot has a root bridge but no configuration target. */
	device_printf(dev, "link down (LTSSM %#x)\n", K3_LTSSM_STATE(val));
	return (sc->had_link ? ETIMEDOUT : 0);
}

static int
k3pcie_start(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	int error;

	error = k3pcie_power_up(sc);
	if (error == 0)
		error = k3pcie_setup_root(sc);
	if (error == 0)
		error = k3pcie_setup_windows(dev);
	if (error == 0 && sc->started)
		error = k3pcie_train(dev);
	return (error);
}

static int
k3pcie_resume(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	int error;

	if (!sc->suspended)
		return (0);
	error = k3pcie_start(dev);
	if (error != 0) {
		k3pcie_power_down(sc);
		return (error);
	}
	if (sc->restore_msi != NULL)
		sc->restore_msi(dev);
	mtx_lock_spin(&sc->lock);
	sc->suspended = false;
	mtx_unlock_spin(&sc->lock);
	return (bus_generic_resume(dev));
}

static int
k3pcie_suspend(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	int error;

	if (sc->suspended)
		return (0);
	sc->had_link = k3pcie_link_up(sc);
	error = bus_generic_suspend(dev);
	if (error != 0)
		return (error);

	/* Drain configuration accesses before gating the DBI clock. */
	mtx_lock_spin(&sc->lock);
	sc->suspended = true;
	mtx_unlock_spin(&sc->lock);
	error = k3pcie_power_down(sc);
	if (error != 0 && k3pcie_resume(dev) != 0)
		device_printf(dev, "cannot restore port after failed suspend\n");
	return (error);
}

int
spacemit_pcie_detach(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	int error;

	error = device_delete_children(dev);
	if (error != 0)
		return (error);
	if (!sc->suspended && (sc->started || sc->phys_on != 0 ||
	    sc->clocks_on != 0)) {
		error = k3pcie_power_down(sc);
		if (error != 0)
			return (error);
	}
	if (sc->supply_on) {
		error = regulator_disable(sc->supply);
		if (error != 0)
			return (error);
		sc->supply_on = false;
	}
	pci_host_generic_destroy_fdt(dev);
	k3pcie_release(dev);
	return (0);
}

int
spacemit_pcie_attach(device_t dev)
{
	struct k3pcie_softc *sc = device_get_softc(dev);
	struct resource **regs[] = {
		&sc->dbi, &sc->atu, &sc->cfg, &sc->link, &sc->dbi2
	};
	static const char *names[] = { "dbi", "atu", "config", "link", "dbi2" };
	phandle_t node;
	pcell_t cells, domain, buses[2];
	int i, error, rid, len;

	node = ofw_bus_get_node(dev);
	/* Each range contains three PCI, two parent and two size cells. */
	len = OF_getproplen(node, "ranges");
	if (OF_getencprop(node, "#address-cells", &cells, sizeof(cells)) !=
	    sizeof(cells) || cells != 3 ||
	    OF_getencprop(OF_parent(node), "#address-cells", &cells,
	    sizeof(cells)) != sizeof(cells) || cells != 2 ||
	    OF_getencprop(node, "#size-cells", &cells, sizeof(cells)) !=
	    sizeof(cells) || cells != 2 ||
	    len <= 0 || len % (7 * sizeof(pcell_t)) != 0 ||
	    len / (7 * sizeof(pcell_t)) > MAX_RANGES_TUPLES)
		return (EINVAL);
	mtx_init(&sc->lock, "K3 PCIe", NULL, MTX_SPIN);
	for (i = 0; i < nitems(regs); i++) {
		if (sc->k1 && regs[i] == &sc->dbi2)
			continue;
		error = ofw_bus_find_string_index(node, "reg-names", names[i],
		    &rid);
		if (error != 0)
			goto fail;
		*regs[i] = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid,
		    RF_ACTIVE);
		if (*regs[i] == NULL) {
			error = ENXIO;
			goto fail;
		}
	}
	error = EINVAL;
	if (rman_get_size(sc->dbi) <= PCIE_REGMAX ||
	    (!sc->k1 && rman_get_size(sc->dbi2) < PCIR_BAR(1) + 4) ||
	    rman_get_size(sc->cfg) <= PCIE_REGMAX ||
	    (rman_get_start(sc->cfg) & PCIE_REGMAX) != 0 ||
	    rman_get_size(sc->atu) < DW_IATU_UR_STEP ||
	    rman_get_size(sc->link) < K3_LINK_STATUS + 4)
		goto fail;

	error = k3pcie_resources(dev);
	if (error != 0) {
		device_printf(dev, "cannot acquire port resources: %d\n", error);
		goto fail;
	}
	sc->host.base.quirks = PCIE_CUSTOM_CONFIG_SPACE_QUIRK;
	error = pci_host_generic_setup_fdt(dev);
	if (error != 0)
		goto fail;
	if (OF_getencprop(node, "linux,pci-domain", &domain, sizeof(domain)) ==
	    sizeof(domain))
		sc->host.base.ecam = domain;
	if (OF_getencprop(node, "bus-range", buses, sizeof(buses)) ==
	    sizeof(buses)) {
		if (buses[0] >= buses[1] || buses[1] > PCI_BUSMAX) {
			error = EINVAL;
			goto destroy;
		}
		sc->host.base.bus_start = buses[0];
		sc->host.base.bus_end = buses[1];
	}
	error = regulator_enable(sc->supply);
	if (error == 0)
		sc->supply_on = true;
	if (error == 0)
		error = k3pcie_start(dev);
	if (error != 0) {
		device_printf(dev, "cannot initialize port: %d\n", error);
		goto destroy;
	}
	if (device_add_child(dev, "pci", DEVICE_UNIT_ANY) == NULL) {
		error = ENXIO;
		goto destroy;
	}
	return (0);
destroy:
	if (sc->started || sc->phys_on != 0 || sc->clocks_on != 0)
		k3pcie_power_down(sc);
	if (sc->supply_on) {
		(void)regulator_disable(sc->supply);
		sc->supply_on = false;
	}
	pci_host_generic_destroy_fdt(dev);
fail:
	k3pcie_release(dev);
	return (error);
}

static int
k3pcie_attach(device_t dev)
{
	int error;

	error = spacemit_pcie_attach(dev);
	if (error == 0)
		bus_attach_children(dev);
	return (error);
}

static device_method_t k3pcie_methods[] = {
	DEVMETHOD(device_probe,		k3pcie_probe),
	DEVMETHOD(device_attach,	k3pcie_attach),
	DEVMETHOD(device_detach,	spacemit_pcie_detach),
	DEVMETHOD(device_suspend,	k3pcie_suspend),
	DEVMETHOD(device_resume,	k3pcie_resume),
	DEVMETHOD(device_shutdown,	bus_generic_shutdown),
	DEVMETHOD(pcib_intr_caps,	k3pcie_intr_caps),
	DEVMETHOD(pcib_read_config,	k3pcie_read_config),
	DEVMETHOD(pcib_write_config,	k3pcie_write_config),
	DEVMETHOD_END
};

DEFINE_CLASS_1(pcib, k3pcie_driver, k3pcie_methods,
    sizeof(struct k3pcie_softc), generic_pcie_fdt_driver);
DRIVER_MODULE(k3_pcie, simplebus, k3pcie_driver, 0, 0);
