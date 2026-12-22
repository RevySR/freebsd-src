/*
 * Copyright (c) 2026 Bojan Novković <bnovkov@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <sys/types.h>
#include <sys/taskqueue.h>
#include <sys/module.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_subr.h>
#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>

#include <dev/hwreset/hwreset.h>
#include <dev/phy/phy.h>
#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmcreg.h>

#include <dev/sdhci/sdhci.h>
#include <dev/sdhci/sdhci_fdt.h>

#include "mmcbr_if.h"
#include "sdhci_if.h"

#include "opt_mmccam.h"
#include "opt_soc.h"

#define	K1_LEGACY_CTRL		0x10c
#define	 K1_GEN_PAD_CLK_ON	(1U << 6)
#define	K1_MMC_CTRL		0x114
#define	 K1_MMC_HS400		(1U << 9)
#define	 K1_MMC_HS200		(1U << 10)
#define	 K1_MMC_CARD_MODE	(1U << 12)
#define	K1_TX_CFG		0x11c
#define	 K1_TX_INT_CLK_SEL	(1U << 30)
#define	K1_PHY_CTRL		0x160
#define	 K1_PHY_FUNC_EN		(1U << 0)
#define	 K1_PHY_PLL_LOCK	(1U << 1)
#define	K1_PHY_PADCFG		0x178
#define	 K1_PHY_DRIVE_MASK	0x7U
#define	 K1_PHY_DRIVE_DEFAULT	0x4U
#define	 K1_RX_BIAS_CTRL	(1U << 5)

static struct ofw_compat_data compat_data[] = {
	{ "spacemit,k1-sdhci", 1 },
	{ NULL, 0 }
};

static int
sdhci_fdt_spacemit_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	if (ofw_bus_has_prop(dev, "no-sd") &&
	    (!ofw_bus_has_prop(dev, "non-removable") ||
	    ofw_bus_has_prop(dev, "no-mmc")))
		return (ENXIO);

	device_set_desc(dev, "SpacemiT K1 SDHCI controller");

	return (BUS_PROBE_DEFAULT);
}

static void
sdhci_fdt_spacemit_reset(device_t dev, struct sdhci_slot *slot, uint8_t mask)
{
	struct sdhci_fdt_softc *sc;
	struct resource *res;
	uint32_t val;

	sdhci_generic_reset(dev, slot, mask);
	if ((mask & SDHCI_RESET_ALL) == 0)
		return;
	sc = device_get_softc(dev);
	res = sc->mem_res[slot->num];
	if ((bus_read_1(res, SDHCI_SOFTWARE_RESET) & mask) != 0)
		return;

	/* Restore the eMMC PHY and legacy timing after a full reset. */
	if ((slot->opt & SDHCI_SLOT_EMBEDDED) != 0) {
		val = bus_read_4(res, K1_PHY_CTRL);
		bus_write_4(res, K1_PHY_CTRL, val | K1_PHY_FUNC_EN |
		    K1_PHY_PLL_LOCK);
		val = bus_read_4(res, K1_PHY_PADCFG);
		val &= ~K1_PHY_DRIVE_MASK;
		bus_write_4(res, K1_PHY_PADCFG, val | K1_PHY_DRIVE_DEFAULT |
		    K1_RX_BIAS_CTRL);
		val = bus_read_4(res, K1_MMC_CTRL);
		val &= ~(K1_MMC_HS200 | K1_MMC_HS400);
		bus_write_4(res, K1_MMC_CTRL, val | K1_MMC_CARD_MODE);
	}
	val = bus_read_4(res, K1_TX_CFG);
	bus_write_4(res, K1_TX_CFG, val | K1_TX_INT_CLK_SEL);
	val = bus_read_4(res, K1_LEGACY_CTRL);
	bus_write_4(res, K1_LEGACY_CTRL, val | K1_GEN_PAD_CLK_ON);
}

static void
sdhci_fdt_spacemit_release(struct sdhci_fdt_softc *sc)
{

	if (sc->clk_core != NULL)
		clk_release(sc->clk_core);
	if (sc->clk_ahb != NULL)
		clk_release(sc->clk_ahb);
}

static int
sdhci_fdt_spacemit_attach(device_t dev)
{
	struct sdhci_fdt_softc *sc;
	struct sdhci_slot *slot;
	hwreset_array_t resets;
	uint64_t freq;
	int error;

	sc = device_get_softc(dev);
	sc->quirks = SDHCI_QUIRK_PRESET_VALUE_BROKEN |
	    SDHCI_QUIRK_BROKEN_TIMEOUT_VAL | SDHCI_QUIRK_DATA_TIMEOUT_USES_SDCLK;

	error = clk_get_by_ofw_name(dev, 0, "core", &sc->clk_ahb);
	if (error != 0)
		return (error);
	error = clk_get_by_ofw_name(dev, 0, "io", &sc->clk_core);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->clk_ahb);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->clk_core);
	if (error != 0)
		goto fail;

	error = hwreset_array_get_ofw(dev, 0, &resets);
	if (error != 0)
		goto fail;
	error = hwreset_array_deassert(resets);
	hwreset_array_release(resets);
	if (error != 0)
		goto fail;

	/* Let SDHCI divide the input clock without taking the clock lock. */
	error = clk_get_freq(sc->clk_core, &freq);
	if (error != 0)
		goto fail;
	if (freq == 0 || freq > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	slot = &sc->slots[0];
	slot->max_clk = freq;
	OF_getencprop(ofw_bus_get_node(dev), "max-frequency",
	    &slot->host_max_clk, sizeof(slot->host_max_clk));
	slot->opt |= SDHCI_MAX_CLK_FIXED;
	if (ofw_bus_has_prop(dev, "no-sd")) {
		/* eMMC has no mechanical write-protect switch. */
		sc->wp_disabled = true;
		slot->opt |= SDHCI_SLOT_EMBEDDED | SDHCI_NON_REMOVABLE;
		if (slot->host_max_clk == 0 ||
		    slot->host_max_clk > MMC_TYPE_HS_52_MAX)
			slot->host_max_clk = MMC_TYPE_HS_52_MAX;
		sc->quirks |= SDHCI_QUIRK_BROKEN_MMC_HS200 |
		    SDHCI_QUIRK_WAIT_WHILE_BUSY;
	}

	error = sdhci_fdt_attach(dev);
	if (error == 0)
		return (0);
fail:
	sdhci_fdt_spacemit_release(sc);
	return (error);
}

static int
sdhci_fdt_spacemit_detach(device_t dev)
{
	int error;

	error = sdhci_fdt_detach(dev);
	if (error == 0)
		sdhci_fdt_spacemit_release(device_get_softc(dev));
	return (error);
}

static device_method_t sdhci_fdt_spacemit_methods[] = {
	/* device_if */
	DEVMETHOD(device_probe,		sdhci_fdt_spacemit_probe),
	DEVMETHOD(device_attach,	sdhci_fdt_spacemit_attach),
	DEVMETHOD(device_detach,	sdhci_fdt_spacemit_detach),
	DEVMETHOD(sdhci_reset,		sdhci_fdt_spacemit_reset),
	DEVMETHOD_END
};
extern driver_t sdhci_fdt_driver;

DEFINE_CLASS_1(sdhci_spacemit, sdhci_fdt_spacemit_driver, sdhci_fdt_spacemit_methods,
    sizeof(struct sdhci_fdt_softc), sdhci_fdt_driver);
DRIVER_MODULE(sdhci_spacemit, simplebus, sdhci_fdt_spacemit_driver, NULL, NULL);

#ifndef MMCCAM
MMC_DECLARE_BRIDGE(sdhci_fdt_spacemit);
#endif
