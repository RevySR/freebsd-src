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
#include <sys/rman.h>
#include <sys/sx.h>
#include <sys/time.h>
#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/spibus/spi.h>
#include <dev/spibus/spibusvar.h>
#include "spibus_if.h"

#define	SSI_CTRLR0	0x00
#define	 SSI_DFS	0xf
#define	 SSI_DFS32_SHIFT	16
#define	 SSI_MODE_SHIFT	6
#define	SSI_SSIENR	0x08
#define	SSI_SER		0x10
#define	SSI_BAUDR	0x14
#define	SSI_TXFTLR	0x18
#define	SSI_TXFLR	0x20
#define	SSI_RXFLR	0x24
#define	SSI_SR		0x28
#define	 SSI_BUSY	(1U << 0)
#define	SSI_IMR		0x2c
#define	SSI_RISR	0x34
#define	 SSI_TX_OVER	(1U << 1)
#define	 SSI_RX_UNDER	(1U << 2)
#define	 SSI_RX_OVER	(1U << 3)
#define	 SSI_MASTER_ERR	(1U << 5)
#define	SSI_ICR		0x48
#define	SSI_DMACR	0x4c
#define	SSI_DR		0x60

struct sgspi_softc {
	struct resource *regs;
	struct sx lock;
	clk_t clk;
	hwreset_t reset;
	uint64_t rate;
	uint32_t ncs;
	uint32_t depth;
	uint32_t frame;
	bool clk_on, reset_deasserted;
};

static int
sgspi_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2042-spi"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2042 DesignWare APB SSI");
	return (BUS_PROBE_DEFAULT);
}

static uint8_t
sgspi_byte(const uint8_t *p, uint32_t len, uint32_t off)
{

	return (p != NULL && off < len ? p[off] : 0xff);
}

static int
sgspi_io(struct sgspi_softc *sc, struct spi_command *cmd, uint32_t cs,
    uint32_t div)
{
	struct resource *r = sc->regs;
	sbintime_t limit, deadline;
	uint32_t sent, done, prefix, length, count, off, status;
	uint8_t *rx, data;
	bool started;

	prefix = MAX(cmd->tx_cmd_sz, cmd->rx_cmd_sz);
	length = MAX(cmd->tx_data_sz, cmd->rx_data_sz);
	if (length > UINT32_MAX - prefix)
		return (EINVAL);
	length += prefix;
	if (length == 0)
		return (0);

	/* Allow one frame time plus one millisecond without progress. */
	limit = SBT_1MS + howmany(8 * SBT_1S * div, sc->rate);
	deadline = sbinuptime() + limit;
	sent = done = 0;
	started = false;
	while (done < length) {
		status = bus_read_4(r, SSI_RISR);
		if (status & (SSI_TX_OVER | SSI_RX_UNDER | SSI_RX_OVER |
		    SSI_MASTER_ERR))
			return (EIO);
		count = bus_read_4(r, SSI_RXFLR);
		if (count > sent - done)
			return (EIO);
		if (count != 0)
			deadline = sbinuptime() + limit;
		while (count-- != 0) {
			data = bus_read_4(r, SSI_DR);
			if (done < prefix) {
				rx = cmd->rx_cmd;
				if (rx != NULL && done < cmd->rx_cmd_sz)
					rx[done] = data;
			} else {
				rx = cmd->rx_data;
				off = done - prefix;
				if (rx != NULL && off < cmd->rx_data_sz)
					rx[off] = data;
			}
			done++;
		}

		/* Native chip select drops if the transmit FIFO runs dry. */
		if (sent != 0 && sent < length && bus_read_4(r, SSI_TXFLR) == 0 &&
		    (bus_read_4(r, SSI_SR) & SSI_BUSY) == 0)
			return (EIO);
		/* Every outstanding frame will consume one receive FIFO slot. */
		while (sent < length && sent - done < sc->depth) {
			if (sent < prefix)
				data = sgspi_byte(cmd->tx_cmd, cmd->tx_cmd_sz,
				    sent);
			else
				data = sgspi_byte(cmd->tx_data, cmd->tx_data_sz,
				    sent - prefix);
			bus_write_4(r, SSI_DR, data);
			sent++;
		}
		if (!started) {
			bus_write_4(r, SSI_SER, 1U << cs);
			started = true;
		}
		if (sbinuptime() >= deadline)
			return (ETIMEDOUT);
	}
	while (bus_read_4(r, SSI_SR) & SSI_BUSY)
		if (sbinuptime() >= deadline)
			return (ETIMEDOUT);
	return (0);
}

static int
sgspi_transfer(device_t dev, device_t child, struct spi_command *cmd)
{
	struct sgspi_softc *sc = device_get_softc(dev);
	struct resource *r = sc->regs;
	uint64_t div;
	uint32_t cs, hz, mode;
	int error;

	if (spibus_get_cs(child, &cs) != 0 || cs >= sc->ncs ||
	    spibus_get_clock(child, &hz) != 0 || hz == 0 ||
	    spibus_get_mode(child, &mode) != 0 ||
	    mode > SPIBUS_MODE_CPOL_CPHA || cmd == NULL)
		return (EINVAL);
	if (cmd->flags & SPI_FLAG_KEEP_CS)
		return (EOPNOTSUPP);
	div = roundup2(howmany(sc->rate, (uint64_t)hz), 2);
	if (div > 0xfffe)
		return (ERANGE);
	if (cmd->flags & SPI_FLAG_NO_SLEEP) {
		if (!sx_try_xlock(&sc->lock))
			return (EBUSY);
	} else
		sx_xlock(&sc->lock);
	bus_write_4(r, SSI_CTRLR0, sc->frame | (mode << SSI_MODE_SHIFT));
	bus_write_4(r, SSI_BAUDR, div);
	bus_write_4(r, SSI_SSIENR, 1);
	error = sgspi_io(sc, cmd, cs, div);
	bus_write_4(r, SSI_SSIENR, 0);
	bus_write_4(r, SSI_SER, 0);
	(void)bus_read_4(r, SSI_ICR);
	sx_xunlock(&sc->lock);
	return (error);
}

static void
sgspi_release(device_t dev)
{
	struct sgspi_softc *sc = device_get_softc(dev);

	if (sc->reset_deasserted) {
		(void)hwreset_assert(sc->reset);
		sc->reset_deasserted = false;
	}
	if (sc->clk_on) {
		(void)clk_disable(sc->clk);
		sc->clk_on = false;
	}
	if (sc->regs != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->regs);
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->clk != NULL)
		clk_release(sc->clk);
}

static int
sgspi_attach(device_t dev)
{
	struct sgspi_softc *sc = device_get_softc(dev);
	struct resource *r;
	phandle_t node;
	int error, rid = 0;

	node = ofw_bus_get_node(dev);
	if (OF_getencprop(node, "num-cs", &sc->ncs, sizeof(sc->ncs)) !=
	    sizeof(sc->ncs) || sc->ncs == 0 || sc->ncs > 32)
		return (EINVAL);
	error = clk_get_by_ofw_index(dev, 0, 0, &sc->clk);
	if (error != 0)
		return (error);
	error = clk_enable(sc->clk);
	if (error != 0)
		goto fail;
	sc->clk_on = true;
	error = clk_get_freq(sc->clk, &sc->rate);
	if (error != 0)
		goto fail;
	if (sc->rate == 0 || sc->rate > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = hwreset_deassert(sc->reset);
	if (error != 0)
		goto fail;
	sc->reset_deasserted = true;
	error = ENXIO;
	r = sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid,
	    RF_ACTIVE);
	if (r == NULL)
		goto fail;
	bus_write_4(r, SSI_SSIENR, 0);
	bus_write_4(r, SSI_SER, 0);
	bus_write_4(r, SSI_IMR, 0);
	bus_write_4(r, SSI_DMACR, 0);
	(void)bus_read_4(r, SSI_ICR);

	/* The APB variant with 32-bit frames moves DFS to bits 20:16. */
	bus_write_4(r, SSI_CTRLR0, 7);
	sc->frame = (bus_read_4(r, SSI_CTRLR0) & SSI_DFS) == 7 ? 7 :
	    7U << SSI_DFS32_SHIFT;
	bus_write_4(r, SSI_CTRLR0, sc->frame);
	if (bus_read_4(r, SSI_CTRLR0) != sc->frame)
		goto fail;
	for (sc->depth = 1; sc->depth < 256; sc->depth++) {
		bus_write_4(r, SSI_TXFTLR, sc->depth);
		if (bus_read_4(r, SSI_TXFTLR) != sc->depth)
			break;
	}
	bus_write_4(r, SSI_TXFTLR, 0);
	if (sc->depth < 2)
		goto fail;
	if (device_add_child(dev, "spibus", DEVICE_UNIT_ANY) == NULL)
		goto fail;
	sx_init(&sc->lock, "SG2042 APB SSI");
	bus_attach_children(dev);
	return (0);
fail:
	sgspi_release(dev);
	return (error);
}

static int
sgspi_detach(device_t dev)
{
	struct sgspi_softc *sc = device_get_softc(dev);
	int error;

	error = device_delete_children(dev);
	if (error != 0)
		return (error);
	sx_destroy(&sc->lock);
	sgspi_release(dev);
	return (0);
}

static phandle_t
sgspi_node(device_t bus, device_t child)
{

	return (ofw_bus_get_node(bus));
}

static device_method_t sgspi_methods[] = {
	DEVMETHOD(device_probe,		sgspi_probe),
	DEVMETHOD(device_attach,	sgspi_attach),
	DEVMETHOD(device_detach,	sgspi_detach),
	DEVMETHOD(spibus_transfer,	sgspi_transfer),
	DEVMETHOD(ofw_bus_get_node,	sgspi_node),
	DEVMETHOD_END
};

static driver_t sgspi_driver = {
	"sgspi", sgspi_methods, sizeof(struct sgspi_softc)
};
DRIVER_MODULE(sgspi, simplebus, sgspi_driver, 0, 0);
DRIVER_MODULE(ofw_spibus, sgspi, ofw_spibus_driver, 0, 0);
