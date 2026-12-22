/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* ChipIdea USB 2.0 host port on SpacemiT K1. */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/condvar.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/phy/phy.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usb_core.h>
#include <dev/usb/usb_busdma.h>
#include <dev/usb/usb_process.h>
#include <dev/usb/usb_util.h>
#include <dev/usb/usb_controller.h>
#include <dev/usb/usb_bus.h>
#include <dev/usb/controller/ehci.h>
#include <dev/usb/controller/ehcireg.h>
#include <dev/usb/controller/generic_ehci.h>

#define	K1_CI_CAP_OFFSET	0x100
#define	K1_CI_HCC_LPM		(1U << 17)

struct k1ehci_softc {
	ehci_softc_t sc;
	clk_t clk;
	hwreset_t reset;
	phy_t phy;
	bool phy_on;
};

static uint32_t
k1ehci_mode_offset(ehci_softc_t *sc)
{

	return ((EREAD4(sc, EHCI_HCCPARAMS) & K1_CI_HCC_LPM) ?
	    EHCI_USBMODE_LPM : EHCI_USBMODE_NOLPM);
}

static void
k1ehci_post_reset(ehci_softc_t *sc)
{
	uint32_t off, v;

	off = k1ehci_mode_offset(sc);
	v = EOREAD4(sc, off);
	EOWRITE4(sc, off, (v & ~EHCI_UM_CM) | EHCI_UM_CM_HOST | EHCI_UM_SDIS);
}

static int
k1ehci_probe(device_t dev)
{
	char mode[sizeof("host")];

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k1-usb2") ||
	    OF_getprop(ofw_bus_get_node(dev), "dr_mode", mode, sizeof(mode)) !=
	    sizeof(mode) || memcmp(mode, "host", sizeof(mode)) != 0)
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 USB 2.0 host controller");
	return (BUS_PROBE_DEFAULT);
}

static void
k1ehci_release(struct k1ehci_softc *k1)
{

	if (k1->phy_on)
		phy_disable(k1->phy);
	if (k1->phy != NULL)
		phy_release(k1->phy);
	if (k1->reset != NULL)
		hwreset_release(k1->reset);
	if (k1->clk != NULL)
		clk_release(k1->clk);
}

static int
k1ehci_detach(device_t dev)
{
	int error;

	error = generic_ehci_detach(dev);
	if (error == 0)
		k1ehci_release(device_get_softc(dev));
	return (error);
}

static int
k1ehci_attach(device_t dev)
{
	struct k1ehci_softc *k1 = device_get_softc(dev);
	ehci_softc_t *sc = &k1->sc;
	struct resource *res;
	int error;

	error = clk_get_by_ofw_index(dev, 0, 0, &k1->clk);
	if (error != 0)
		return (error);
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &k1->reset);
	if (error != 0)
		goto fail;
	error = phy_get_by_ofw_name(dev, 0, "usb-phy", &k1->phy);
	if (error != 0 || (error = clk_enable(k1->clk)) != 0 ||
	    (error = hwreset_deassert(k1->reset)) != 0 ||
	    (error = phy_enable(k1->phy)) != 0)
		goto fail;
	k1->phy_on = true;
	sc->sc_bus.parent = dev;
	sc->sc_bus.devices = sc->sc_devices;
	sc->sc_bus.devices_max = EHCI_MAX_DEVICES;
	sc->sc_bus.dma_bits = 32;
	sc->sc_bus.usbrev = USB_REV_2_0;
	if (usb_bus_mem_alloc_all(&sc->sc_bus, USB_GET_DMA_TAG(dev),
	    &ehci_iterate_hw_softc)) {
		error = ENOMEM;
		goto fail;
	}
	error = ENXIO;
	res = sc->sc_io_res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0,
	    RF_ACTIVE);
	if (res == NULL || rman_get_size(res) < 2 * K1_CI_CAP_OFFSET)
		goto cleanup;
	sc->sc_io_tag = rman_get_bustag(res);
	sc->sc_io_size = rman_get_size(res) - K1_CI_CAP_OFFSET;
	if (bus_space_subregion(sc->sc_io_tag, rman_get_bushandle(res),
	    K1_CI_CAP_OFFSET, sc->sc_io_size, &sc->sc_io_hdl) != 0)
		goto cleanup;
	sc->sc_irq_res = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	if (sc->sc_irq_res == NULL)
		goto cleanup;
	sc->sc_bus.bdev = device_add_child(dev, "usbus", DEVICE_UNIT_ANY);
	if (sc->sc_bus.bdev == NULL)
		goto cleanup;
	device_set_ivars(sc->sc_bus.bdev, &sc->sc_bus);
	strlcpy(sc->sc_vendor, "SpacemiT", sizeof(sc->sc_vendor));
	sc->sc_flags = EHCI_SCFLG_TT | EHCI_SCFLG_NORESTERM;
	sc->sc_vendor_post_reset = k1ehci_post_reset;
	sc->sc_vendor_get_port_speed = ehci_get_port_speed_portsc;
	/*
	 * A ChipIdea core in idle mode cannot report host-controller halt.
	 * Reset the idle core to select host mode before EHCI initialization.
	 */
	sc->sc_offs = EHCI_CAPLENGTH(EREAD4(sc, EHCI_CAPLEN_HCIVERSION));
	if ((EOREAD4(sc, k1ehci_mode_offset(sc)) & EHCI_UM_CM) ==
	    EHCI_UM_CM_IDLE) {
		if (ehci_reset(sc) != USB_ERR_NORMAL_COMPLETION) {
			error = ENXIO;
			goto cleanup;
		}
		sc->sc_flags |= EHCI_SCFLG_DONTRESET;
	}
	error = bus_setup_intr(dev, sc->sc_irq_res, INTR_TYPE_BIO | INTR_MPSAFE,
	    NULL, (driver_intr_t *)ehci_interrupt, sc, &sc->sc_intr_hdl);
	if (error != 0)
		goto cleanup;
	if (ehci_init(sc) != USB_ERR_NORMAL_COMPLETION) {
		error = ENXIO;
		goto cleanup;
	}
	sc->sc_flags |= EHCI_SCFLG_DONEINIT;
	error = device_probe_and_attach(sc->sc_bus.bdev);
	if (error == 0)
		return (0);
cleanup:
	generic_ehci_detach(dev);
fail:
	k1ehci_release(k1);
	return (error);
}

static device_method_t k1ehci_methods[] = {
	DEVMETHOD(device_probe,		k1ehci_probe),
	DEVMETHOD(device_attach,	k1ehci_attach),
	DEVMETHOD(device_detach,	k1ehci_detach),
	DEVMETHOD_END
};

DEFINE_CLASS_1(ehci, k1ehci_driver, k1ehci_methods,
    sizeof(struct k1ehci_softc), generic_ehci_driver);
DRIVER_MODULE(k1_ehci, simplebus, k1ehci_driver, 0, 0);
