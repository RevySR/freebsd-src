/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/taskqueue.h>
#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#include <dev/phy/phy.h>
#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmcreg.h>
#include <dev/mmc/mmc_fdt_helpers.h>
#include <dev/sdhci/sdhci.h>
#include <dev/sdhci/sdhci_fdt.h>
#include "mmcbr_if.h"
#include "sdhci_if.h"

#define	PHY_CFG			0x300
#define	 PHY_RESET_N		(1U << 0)
#define	 PHY_PWRGOOD		(1U << 1)
#define	 PHY_DRIVE_MASK		(0xffU << 16)
#define	 PHY_DRIVE_SG2042	((9U << 16) | (8U << 20))
#define	PHY_CMD_PAD		0x304
#define	PHY_DATA_PAD		0x306
#define	PHY_CLK_PAD		0x308
#define	PHY_STROBE_PAD		0x30a
#define	PHY_RESET_PAD		0x30c
#define	 PAD_RX_3V3		2
#define	 PAD_PULL_UP		(1U << 3)
#define	 PAD_PULL_DOWN		(2U << 3)
#define	 PAD_SLEW_SG2042	((3U << 5) | (2U << 9))
#define	PHY_CLK_DELAY		0x31d
#define	 DELAY_FIXED		(1U << 0)
#define	 DELAY_UPDATE		(1U << 4)
#define	PHY_CLK_CODE		0x31e
#define	 CLK_DELAY_STEPS	10	/* 70 ps per step */
#define	PHY_SAMPLE_DELAY	0x320
#define	 SAMPLE_BYPASS		(1U << 1)
#define	PHY_TUNING_DELAY	0x321
#define	 TUNING_INPUT		(2U << 2)

/* A DesignWare ADMA transfer descriptor cannot span 128 MiB. */
#define	DWCMSHC_ADMA_BOUNDARY	(128U * 1024 * 1024)

#define	SGMMC_CLOCK_POLLS	100
#define	SGMMC_CLOCK_POLL_US	100
#define	SGMMC_STARTUP_US	1000

struct sgmmc_softc {
	struct sdhci_fdt_softc fdt;
	struct mmc_helper helper;
	clk_t clocks[3];
	u_int clocks_on;
};

static int
sgmmc_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-dwcmshc"))
		device_set_desc(dev, "SOPHGO SG2044 DesignWare SDHCI controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-dwcmshc"))
		device_set_desc(dev, "SOPHGO SG2042 DesignWare SDHCI controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static void
sgmmc_reset(device_t dev, struct sdhci_slot *slot, uint8_t mask)
{
	struct sgmmc_softc *sc = device_get_softc(dev);
	struct resource *res = sc->fdt.mem_res[slot->num];
	uint32_t cfg;
	uint16_t pad;
	int i;

	sdhci_generic_reset(dev, slot, mask);
	if ((mask & SDHCI_RESET_ALL) == 0)
		return;

	cfg = bus_read_4(res, PHY_CFG) & ~(PHY_RESET_N | PHY_DRIVE_MASK);
	cfg |= PHY_PWRGOOD | PHY_DRIVE_SG2042;
	bus_write_4(res, PHY_CFG, cfg);
	pad = PAD_RX_3V3 | PAD_SLEW_SG2042;
	bus_write_2(res, PHY_CMD_PAD, pad | PAD_PULL_UP);
	bus_write_2(res, PHY_DATA_PAD, pad | PAD_PULL_UP);
	bus_write_2(res, PHY_RESET_PAD, pad | PAD_PULL_UP);
	bus_write_2(res, PHY_CLK_PAD, pad);
	bus_write_2(res, PHY_STROBE_PAD, pad | PAD_PULL_DOWN);

	/* Latch the output delay while UPDATE is set. */
	bus_write_1(res, PHY_CLK_DELAY, DELAY_FIXED);
	bus_write_1(res, PHY_CLK_DELAY, DELAY_FIXED | DELAY_UPDATE);
	bus_write_1(res, PHY_CLK_CODE, CLK_DELAY_STEPS);
	bus_write_1(res, PHY_CLK_DELAY, DELAY_FIXED);
	bus_write_1(res, PHY_SAMPLE_DELAY, SAMPLE_BYPASS);
	bus_write_1(res, PHY_TUNING_DELAY, TUNING_INPUT);
	bus_write_4(res, PHY_CFG, cfg | PHY_RESET_N);

	/*
	 * A full reset clears the internal clock. The host registers must
	 * remain accessible while SDCLK to an empty socket is stopped.
	 */
	bus_write_2(res, SDHCI_CLOCK_CONTROL, SDHCI_CLOCK_INT_EN);
	for (i = 0; i < SGMMC_CLOCK_POLLS; i++) {
		if ((bus_read_2(res, SDHCI_CLOCK_CONTROL) &
		    SDHCI_CLOCK_INT_STABLE) != 0)
			return;
		DELAY(SGMMC_CLOCK_POLL_US);
	}
	device_printf(dev, "internal clock did not stabilize\n");
}

static void
sgmmc_write_1(device_t dev, struct sdhci_slot *slot, bus_size_t off,
    uint8_t value)
{
	struct sgmmc_softc *sc = device_get_softc(dev);
	struct resource *res = sc->fdt.mem_res[slot->num];
	uint16_t clock;

	bus_write_1(res, off, value);
	if (off != SDHCI_POWER_CONTROL || (value & SDHCI_POWER_ON) == 0 ||
	    slot->clock == 0)
		return;

	/* Power cycling the socket clears SDCLK. Supply startup clocks. */
	clock = bus_read_2(res, SDHCI_CLOCK_CONTROL);
	if ((clock & SDHCI_CLOCK_INT_STABLE) != 0) {
		bus_write_2(res, SDHCI_CLOCK_CONTROL,
		    clock | SDHCI_CLOCK_CARD_EN);
		DELAY(SGMMC_STARTUP_US);
	}
}

static void
sgmmc_release(struct sgmmc_softc *sc)
{
	int i;

	if (sc->helper.vqmmc_supply != NULL)
		regulator_release(sc->helper.vqmmc_supply);
	if (sc->helper.vmmc_supply != NULL)
		regulator_release(sc->helper.vmmc_supply);
	while (sc->clocks_on != 0) {
		(void)clk_disable(sc->clocks[sc->clocks_on - 1]);
		sc->clocks_on--;
	}
	for (i = nitems(sc->clocks) - 1; i >= 0; i--)
		if (sc->clocks[i] != NULL)
			clk_release(sc->clocks[i]);
}

static int
sgmmc_attach(device_t dev)
{
	static const char *const names[] = { "core", "bus", "timer" };
	struct sgmmc_softc *sc = device_get_softc(dev);
	struct sdhci_slot *slot = &sc->fdt.slots[0];
	phandle_t node = ofw_bus_get_node(dev);
	uint64_t freq;
	int i, error;

	for (i = 0; i < nitems(names); i++) {
		error = clk_get_by_ofw_name(dev, node, names[i], &sc->clocks[i]);
		if (error != 0)
			goto fail;
		error = clk_enable(sc->clocks[i]);
		if (error != 0)
			goto fail;
		sc->clocks_on++;
	}
	error = clk_get_freq(sc->clocks[0], &freq);
	if (error != 0)
		goto fail;
	if (freq == 0 || freq > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}

	/* The capability register does not reflect the core clock. */
	sc->fdt.max_clk = freq;
	slot->opt |= SDHCI_MAX_CLK_FIXED;
	slot->use_adma64 = true;
	slot->adma_boundary = DWCMSHC_ADMA_BOUNDARY;
	if (OF_hasprop(node, "non-removable")) {
		sc->fdt.quirks |= SDHCI_QUIRK_ALL_SLOTS_NON_REMOVABLE;
		slot->host.caps |= MMC_CAP_MMC_EXT_CSD_WIDTH;
	}
	error = mmc_fdt_parse(dev, node, &sc->helper, &slot->host);
	if (error == 0)
		error = sdhci_fdt_attach(dev);
	if (error == 0)
		return (0);
fail:
	sgmmc_release(sc);
	return (error);
}

static int
sgmmc_detach(device_t dev)
{
	int error;

	error = sdhci_fdt_detach(dev);
	if (error == 0)
		sgmmc_release(device_get_softc(dev));
	return (error);
}

static device_method_t sgmmc_methods[] = {
	DEVMETHOD(device_probe,		sgmmc_probe),
	DEVMETHOD(device_attach,	sgmmc_attach),
	DEVMETHOD(device_detach,	sgmmc_detach),
	DEVMETHOD(sdhci_write_1,		sgmmc_write_1),
	DEVMETHOD(sdhci_reset,		sgmmc_reset),
	DEVMETHOD_END
};

extern driver_t sdhci_fdt_driver;
DEFINE_CLASS_1(sdhci_sg2042, sgmmc_driver, sgmmc_methods,
    sizeof(struct sgmmc_softc), sdhci_fdt_driver);
DRIVER_MODULE(sdhci_sg2042, simplebus, sgmmc_driver, 0, 0);
