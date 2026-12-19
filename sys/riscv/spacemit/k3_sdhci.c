/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_mmccam.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>
#include <machine/atomic.h>
#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/phy/phy.h>
#include <dev/regulator/regulator.h>
#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmcreg.h>
#include <dev/mmc/mmc_fdt_helpers.h>
#include <dev/sdhci/sdhci.h>
#include <dev/sdhci/sdhci_fdt.h>
#include "mmcbr_if.h"
#include "sdhci_if.h"
#include "k3_pinctrl.h"

#define	SD_LEGACY	0x10c
#define	 PAD_CLOCK	(1U << 6)
#define	SD_TX_CONFIG	0x11c
#define	 INTERNAL_CLOCK	(1U << 30)
#define	K3_SD_REG_BYTES	sizeof(uint32_t)
#define	K3_SD_SIGNAL_UV	3300000
#define	K3_SD_MAX_CLOCK_HZ	50000000
#define	K3_SD_RX_DLINE_REG	0x130
#define	K3_SD_RX_DLINE_SHIFT	16
#define	K3_SD_RX_DLINE_MASK	(UINT8_MAX << K3_SD_RX_DLINE_SHIFT)
#define	K3_SD_RX_DLINE_MIN	0
#define	K3_SD_RX_DLINE_MAX	UINT8_MAX
#define	K3_SD_TUNING_WINDOW_MIN	50
#define	K3_SD_CD_IRQ_RESOURCE	1

struct k3sd_softc {
	struct sdhci_fdt_softc fdt;
	struct mmc_helper helper;
	clk_t clks[2];
	hwreset_t rst[2];
	device_t pinctrl;
	phandle_t pins;
	u_int present;
	u_int clocks_on;
	u_int resets_deasserted;
};

static int
k3sd_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-sdhci") ||
	    !ofw_bus_has_prop(dev, "no-mmc") ||
	    !ofw_bus_has_prop(dev, "cd-gpios"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 SD host controller");
	return (BUS_PROBE_DEFAULT);
}

static void
k3sd_reset(device_t dev, struct sdhci_slot *slot, uint8_t mask)
{
	struct k3sd_softc *sc = device_get_softc(dev);
	struct resource *r = sc->fdt.mem_res[slot->num];

	sdhci_generic_reset(dev, slot, mask);
	if ((mask & SDHCI_RESET_ALL) == 0 ||
	    (bus_read_1(r, SDHCI_SOFTWARE_RESET) & mask) != 0)
		return;
	/* SD uses the internal transmit clock and bypasses the eMMC PHY. */
	bus_write_4(r, SD_TX_CONFIG,
	    bus_read_4(r, SD_TX_CONFIG) | INTERNAL_CLOCK);
	bus_write_4(r, SD_LEGACY, bus_read_4(r, SD_LEGACY) | PAD_CLOCK);
	fence();
}

static int
k3sd_signal_voltage(regulator_t supply)
{
	int error, status, uv;

	if (supply == NULL)
		return (0);
	error = regulator_status(supply, &status);
	if (error != 0)
		return (error);
	if ((status & REGULATOR_STATUS_ENABLED) == 0)
		return (ENXIO);
	error = regulator_get_voltage(supply, &uv);
	if (error != 0 || uv == K3_SD_SIGNAL_UV)
		return (error);
	error = regulator_set_voltage(supply, K3_SD_SIGNAL_UV,
	    K3_SD_SIGNAL_UV);
	if (error != 0)
		return (error);
	error = regulator_get_voltage(supply, &uv);
	if (error != 0)
		return (error);
	return (uv == K3_SD_SIGNAL_UV ? 0 : EIO);
}

/* The four data pins may be shared.  Wait for debounced card detect. */
static void
k3sd_card_change(device_t dev, bool present)
{
	struct k3sd_softc *sc = device_get_softc(dev);

	if (present) {
		if (sc->helper.cd_disabled || k3pin_mmc1_is_jtag(sc->pinctrl) ||
		    !mmc_fdt_gpio_get_present(&sc->helper))
			return;
		if (k3sd_signal_voltage(sc->helper.vqmmc_supply) != 0) {
			device_printf(dev, "cannot establish 3.3 V signalling\n");
			return;
		}
		if (FDT_PINCTRL_CONFIGURE(sc->pinctrl, sc->pins) != 0) {
			device_printf(dev, "cannot configure SD pins\n");
			return;
		}
	}
	atomic_store_rel_int(&sc->present, present);
	sdhci_handle_card_present(&sc->fdt.slots[0], present);
}

static bool
k3sd_present(device_t dev, struct sdhci_slot *slot __unused)
{
	struct k3sd_softc *sc = device_get_softc(dev);

	return (atomic_load_acq_int(&sc->present) != 0);
}

static uint32_t
k3sd_read_4(device_t dev, struct sdhci_slot *slot, bus_size_t off)
{
	struct k3sd_softc *sc = device_get_softc(dev);
	uint32_t val;

	val = bus_read_4(sc->fdt.mem_res[slot->num], off);
	/* Limit the SD interface to four data lines and 3.3 V signalling. */
	if (off == SDHCI_CAPABILITIES)
		val &= ~(SDHCI_CAN_DO_8BITBUS | SDHCI_CAN_VDD_180);
	return (val);
}

static void
k3sd_set_uhs_timing(device_t dev, struct sdhci_slot *slot)
{
	struct k3sd_softc *sc = device_get_softc(dev);
	struct resource *r = sc->fdt.mem_res[slot->num];

	if (slot->host.ios.timing <= bus_timing_uhs_sdr50)
		bus_write_4(r, SD_TX_CONFIG,
		    bus_read_4(r, SD_TX_CONFIG) | INTERNAL_CLOCK);
	else
		bus_write_4(r, SD_TX_CONFIG,
		    bus_read_4(r, SD_TX_CONFIG) & ~INTERNAL_CLOCK);
	sdhci_generic_set_uhs_timing(dev, slot);
}

static void
k3sd_set_rx_delay(struct resource *r, u_int delay)
{
	uint32_t v;

	v = bus_read_4(r, K3_SD_RX_DLINE_REG);
	v = (v & ~K3_SD_RX_DLINE_MASK) |
	    (delay << K3_SD_RX_DLINE_SHIFT);
	bus_write_4(r, K3_SD_RX_DLINE_REG, v);
	fence();
}

static int
k3sd_tune(device_t brdev, device_t reqdev, bool hs400)
{
	struct sdhci_slot *slot;
	struct k3sd_softc *sc;
	struct resource *r;
	u_int current, best_len, best_start, len, start;
	int error;

	slot = device_get_ivars(reqdev);
	sc = device_get_softc(brdev);
	r = sc->fdt.mem_res[slot->num];
	if (slot->host.ios.timing != bus_timing_uhs_sdr50 &&
	    slot->host.ios.timing != bus_timing_uhs_sdr104)
		return (sdhci_generic_tune(brdev, reqdev, hs400));

	current = best_len = best_start = len = start = 0;
	for (current = K3_SD_RX_DLINE_MIN;
	    current <= K3_SD_RX_DLINE_MAX; current++) {
		k3sd_set_rx_delay(r, current);
		error = sdhci_generic_tune(brdev, reqdev, hs400);
		if (error == 0) {
			if (len == 0)
				start = current;
			len++;
		} else {
			if (len > best_len) {
				best_len = len;
				best_start = start;
			}
			len = 0;
		}
	}
	if (len > best_len) {
		best_len = len;
		best_start = start;
	}
	if (best_len < K3_SD_TUNING_WINDOW_MIN)
		return (EIO);
	k3sd_set_rx_delay(r, best_start + best_len / 2);
	return (sdhci_generic_tune(brdev, reqdev, hs400));
}

static void
k3sd_release(struct k3sd_softc *sc)
{
	int i;

	for (i = sc->resets_deasserted; i > 0; i--)
		(void)hwreset_assert(sc->rst[i - 1]);
	sc->resets_deasserted = 0;
	while (sc->clocks_on != 0) {
		(void)clk_disable(sc->clks[sc->clocks_on - 1]);
		sc->clocks_on--;
	}
	if (sc->helper.vqmmc_supply != NULL)
		regulator_release(sc->helper.vqmmc_supply);
	if (sc->helper.vmmc_supply != NULL)
		regulator_release(sc->helper.vmmc_supply);
	for (i = nitems(sc->clks) - 1; i >= 0; i--) {
		if (sc->rst[i] != NULL)
			hwreset_release(sc->rst[i]);
		if (sc->clks[i] != NULL)
			clk_release(sc->clks[i]);
	}
}

static int
k3sd_attach(device_t dev)
{
	static const char *const clocks[] = { "core", "io" };
	static char *resets[] = { "axi", "sdh" };
	struct k3sd_softc *sc = device_get_softc(dev);
	struct sdhci_slot *slot = &sc->fdt.slots[0];
	phandle_t node = ofw_bus_get_node(dev);
	char prop[24];
	uint64_t freq;
	int error, i;

	error = ofw_bus_find_string_index(node, "pinctrl-names", "default", &i);
	if (error != 0)
		return (error);
	snprintf(prop, sizeof(prop), "pinctrl-%d", i);
	if (OF_getencprop(node, prop, &sc->pins, sizeof(sc->pins)) !=
	    sizeof(sc->pins))
		return (EINVAL);
	sc->pinctrl = OF_device_from_xref(sc->pins);
	if (sc->pinctrl == NULL ||
	    !ofw_bus_is_compatible(sc->pinctrl, "spacemit,k3-pinctrl"))
		return (ENXIO);
	if (bus_get_resource_count(dev, SYS_RES_MEMORY, 0) <
	    SD_TX_CONFIG + K3_SD_REG_BYTES)
		return (ENXIO);
	error = mmc_fdt_parse(dev, node, &sc->helper, &slot->host);
	if (error != 0)
		goto fail;
	if (OF_hasprop(node, "vqmmc-supply") &&
	    sc->helper.vqmmc_supply == NULL) {
		error = ENXIO;
		goto fail;
	}
	if (k3pin_mmc1_is_jtag(sc->pinctrl)) {
		device_printf(dev, "SD data pins reserved for JTAG\n");
	} else if (sc->helper.vqmmc_supply != NULL) {
		/* regulator_status() reports the state of this consumer. */
		error = regulator_enable(sc->helper.vqmmc_supply);
		if (error != 0)
			goto fail;
	}
	for (i = 0; i < nitems(clocks); i++) {
		error = clk_get_by_ofw_name(dev, node, clocks[i], &sc->clks[i]);
		if (error != 0)
			goto fail;
		error = clk_enable(sc->clks[i]);
		if (error != 0)
			goto fail;
		sc->clocks_on++;
		error = hwreset_get_by_ofw_name(dev, node, resets[i], &sc->rst[i]);
		if (error != 0)
			goto fail;
		error = hwreset_deassert(sc->rst[i]);
		if (error != 0)
			goto fail;
		sc->resets_deasserted++;
	}
	error = clk_get_freq(sc->clks[1], &freq);
	if (error != 0)
		goto fail;
	if (freq == 0 || freq > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	/* Let SDHCI divide the actual input rate for identification and HS. */
	slot->max_clk = freq;
	/* K3 RAM starts above the 32-bit SDMA address window. */
	slot->require_adma64 = true;
	sc->fdt.quirks |= SDHCI_QUIRK_PRESET_VALUE_BROKEN |
	    SDHCI_QUIRK_BROKEN_TIMEOUT_VAL | SDHCI_QUIRK_DATA_TIMEOUT_USES_SDCLK;
	slot->opt |= SDHCI_MAX_CLK_FIXED;
	slot->host_max_clk = slot->host.f_max == 0 ? K3_SD_MAX_CLOCK_HZ :
	    MIN(slot->host.f_max, K3_SD_MAX_CLOCK_HZ);
	sc->helper.cd_irid = K3_SD_CD_IRQ_RESOURCE;
	error = sdhci_fdt_attach(dev);
	if (error != 0)
		goto fail;
	error = mmc_fdt_gpio_setup(dev, node, &sc->helper, k3sd_card_change);
	if (error == 0) {
		if (sc->helper.cd_pin != NULL && !sc->helper.cd_disabled)
			return (0);
		mmc_fdt_gpio_teardown(&sc->helper);
		error = ENXIO;
	}
	sdhci_fdt_detach(dev);
fail:
	k3sd_release(sc);
	return (error);
}

static int
k3sd_detach(device_t dev)
{
	struct k3sd_softc *sc = device_get_softc(dev);
	struct sdhci_slot *slot = &sc->fdt.slots[0];
	int error;

	mtx_lock(&slot->mtx);
	error = slot->curcmd != NULL ? EBUSY : 0;
	mtx_unlock(&slot->mtx);
	if (error != 0)
		return (error);
	error = bus_detach_children(dev);
	if (error != 0)
		return (error);
	mmc_fdt_gpio_teardown(&sc->helper);
	error = sdhci_fdt_detach(dev);
	if (error == 0)
		k3sd_release(sc);
	return (error);
}

static device_method_t k3sd_methods[] = {
	DEVMETHOD(device_probe,		k3sd_probe),
	DEVMETHOD(device_attach,	k3sd_attach),
	DEVMETHOD(device_detach,	k3sd_detach),
	DEVMETHOD(sdhci_read_4,		k3sd_read_4),
	DEVMETHOD(sdhci_set_uhs_timing,	k3sd_set_uhs_timing),
	DEVMETHOD(mmcbr_tune,		k3sd_tune),
	DEVMETHOD(mmcbr_retune,		sdhci_generic_retune),
	DEVMETHOD(sdhci_reset,		k3sd_reset),
	DEVMETHOD(sdhci_get_card_present, k3sd_present),
	DEVMETHOD_END
};
extern driver_t sdhci_fdt_driver;
DEFINE_CLASS_1(sdhci_k3, k3sd_driver, k3sd_methods,
    sizeof(struct k3sd_softc), sdhci_fdt_driver);
DRIVER_MODULE(sdhci_k3, simplebus, k3sd_driver, 0, 0);
