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
#include <dev/flash/mx25lreg.h>
#include "spibus_if.h"

#define	FMC_CTRL	0x00
#define	 CTRL_DIV	0x7ffU
#define	 CTRL_MODE	(3U << 12)
#define	 CTRL_RESET	(1U << 21)
#define	FMC_CE		0x04
#define	FMC_MAP		0x0c
#define	FMC_XFER	0x10
#define	 XFER_RX	(1U << 0)
#define	 XFER_TX	(1U << 1)
#define	 XFER_DUAL	(1U << 4)
#define	 XFER_QUAD	(2U << 4)
#define	 XFER_ADDR(n)	((n) << 8)
#define	 XFER_CMD	(1U << 11)
#define	 XFER_FIFO8	(3U << 12)
#define	 XFER_GO	(1U << 15)
#define	FMC_LEN		0x14
#define	FMC_DATA	0x18
#define	FMC_COUNT	0x20
#define	FMC_STATUS	0x28
#define	 STATUS_DONE	(1U << 0)
#define	 STATUS_RX	(1U << 2)
#define	FMC_OPT		0x30
#define	 OPT_NO_FLUSH	(1U << 1)
#define	FMC_FIFO_SIZE	8
#define	SFDP_ADDR_BYTES	3

struct sgflash_softc {
	struct resource *regs;
	struct sx lock;
	clk_t clk;
	hwreset_t reset;
	uint64_t rate;
	bool sg2044;
};

static int
sgflash_wait(struct resource *r, uint32_t reg, uint32_t mask, uint32_t val)
{
	sbintime_t deadline;

	deadline = sbinuptime() + SBT_1S;
	do {
		if ((bus_read_4(r, reg) & mask) == val)
			return (0);
		DELAY(1);
	} while (sbinuptime() < deadline);
	return (ETIMEDOUT);
}

/*
 * Only the data phase changes width for 1-1-2 and 1-1-4 operations.
 * The flash driver owns opcode selection and the chip's quad-enable bit.
 */
static int
sgflash_width(device_t child, uint8_t opcode, uint32_t *flags)
{
	const char *prop;
	pcell_t width;
	phandle_t node;
	u_int need;

	*flags = 0;
	prop = "spi-rx-bus-width";
	switch (opcode) {
	case CMD_READ_DUAL_OUTPUT:
	case CMD_READ_4B_DUAL_OUTPUT:
		need = 2;
		break;
	case CMD_QUAD_PROGRAM_3B:
	case CMD_QUAD_PAGE_PROGRAM:
		prop = "spi-tx-bus-width";
		/* FALLTHROUGH */
	case CMD_READ_QUAD_OUTPUT:
	case CMD_READ_4B_QUAD_OUTPUT:
		need = 4;
		break;
	default:
		return (0);
	}
	node = ofw_bus_get_node(child);
	if (node <= 0 || OF_getencprop(node, prop, &width, sizeof(width)) !=
	    sizeof(width) || (width != 2 && width != 4) || need > width)
		return (EOPNOTSUPP);
	*flags = need == 2 ? XFER_DUAL : XFER_QUAD;
	return (0);
}

/* One transfer consists of an opcode, optional address and a data phase. */
static int
sgflash_xfer(struct resource *r, const uint8_t *cmd, uint32_t ncmd,
    uint8_t *buf, uint32_t len, bool read, uint32_t width)
{
	uint32_t xfer, n, i;
	int error;

	xfer = XFER_CMD | XFER_ADDR(ncmd - 1) | width;
	if (len != 0)
		xfer |= read ? XFER_RX : XFER_TX | XFER_FIFO8;
	bus_write_4(r, FMC_COUNT, 0);
	for (i = 0; i < ncmd; i++)
		bus_write_1(r, FMC_DATA, cmd[i]);
	bus_write_4(r, FMC_LEN, len);
	bus_write_4(r, FMC_STATUS, 0);
	bus_write_4(r, FMC_XFER, xfer | XFER_GO);
	if (read) {
		error = sgflash_wait(r, FMC_STATUS, STATUS_RX, STATUS_RX);
		if (error != 0)
			return (error);
	}
	while (len != 0) {
		n = MIN(len, FMC_FIFO_SIZE);
		error = sgflash_wait(r, FMC_COUNT, 0xf, read ? n : 0);
		if (error != 0)
			return (error);
		for (i = 0; i < n; i++) {
			if (read)
				*buf++ = bus_read_1(r, FMC_DATA);
			else
				bus_write_1(r, FMC_DATA, *buf++);
		}
		len -= n;
	}
	return (sgflash_wait(r, FMC_STATUS, STATUS_DONE, STATUS_DONE));
}

/* SPI register reads return data in the command buffer after the opcode. */
static int
sgflash_read_reg(struct resource *r, struct spi_command *cmd)
{
	uint8_t *rx = cmd->rx_cmd;
	uint32_t i, n = cmd->tx_cmd_sz;
	int error;

	if (rx == NULL || n < 2 || cmd->rx_cmd_sz < n)
		return (EINVAL);
	bus_write_4(r, FMC_COUNT, 0);
	bus_write_1(r, FMC_DATA, *(uint8_t *)cmd->tx_cmd);
	for (i = 1; i < n; i++)
		bus_write_1(r, FMC_DATA, 0xff);
	bus_write_4(r, FMC_STATUS, 0);
	bus_write_4(r, FMC_LEN, n - 1);
	bus_write_4(r, FMC_XFER, XFER_CMD | XFER_RX | XFER_TX | XFER_GO);
	error = sgflash_wait(r, FMC_STATUS, STATUS_DONE, STATUS_DONE);
	if (error == 0)
		for (i = 1; i < n; i++)
			rx[i] = bus_read_1(r, FMC_DATA);
	return (error);
}

static int
sgflash_read(struct resource *r, struct spi_command *cmd, uint32_t width)
{
	uint8_t header[FMC_FIFO_SIZE], *dst;
	uint32_t i, n, addr, addrlen, length;
	int error;

	memcpy(header, cmd->tx_cmd, cmd->tx_cmd_sz);
	addrlen = cmd->tx_cmd_sz - 1 - (header[0] != CMD_READ);
	if (header[0] == CMD_READ_SFDP && addrlen != SFDP_ADDR_BYTES)
		return (EINVAL);
	if ((addrlen != 3 && addrlen != 4) || cmd->rx_data == NULL)
		return (EINVAL);
	addr = 0;
	for (i = 1; i <= addrlen; i++)
		addr = (addr << 8) | header[i];

	dst = cmd->rx_data;
	length = cmd->rx_data_sz;
	if (length == 0 ||
	    (uint64_t)addr + length > (1ULL << (addrlen * NBBY)))
		return (EINVAL);
	while (length != 0) {
		/* The transfer count register is 16 bits wide. */
		n = MIN(length, 32768);
		if (n < FMC_FIFO_SIZE)
			width &= ~XFER_FIFO8;
		for (i = 0; i < addrlen; i++)
			header[addrlen - i] = addr >> (i * NBBY);
		error = sgflash_xfer(r, header, cmd->tx_cmd_sz, dst, n,
		    true, width);
		if (error != 0)
			return (error);
		addr += n;
		dst += n;
		length -= n;
	}
	return (0);
}

static bool
sgflash_supports_op(device_t dev, device_t child, uint8_t opcode, u_int width)
{
	uint32_t bits;

	if (opcode == CMD_READ_SFDP)
		return (width == 1);
	if (sgflash_width(child, opcode, &bits) != 0)
		return (false);
	return ((width == 2 && bits == XFER_DUAL) ||
	    (width == 4 && bits == XFER_QUAD));
}

static int
sgflash_transfer(device_t dev, device_t child, struct spi_command *cmd)
{
	struct sgflash_softc *sc = device_get_softc(dev);
	struct resource *r = sc->regs;
	uint64_t div;
	uint32_t v, cs, clock, mode, width;
	int error;

	if (spibus_get_cs(child, &cs) != 0 || cs != 0 ||
	    spibus_get_clock(child, &clock) != 0 || clock == 0 ||
	    spibus_get_mode(child, &mode) != 0 || mode != SPIBUS_MODE_NONE ||
	    cmd == NULL || cmd->tx_cmd == NULL ||
	    cmd->tx_cmd_sz == 0 || cmd->tx_cmd_sz > FMC_FIFO_SIZE)
		return (EINVAL);
	error = sgflash_width(child, *(uint8_t *)cmd->tx_cmd, &width);
	if (error != 0)
		return (error);
	div = howmany(sc->rate, 2ULL * clock);
	if (div == 0 || div > CTRL_DIV + 1)
		return (ERANGE);

	if (cmd->flags & SPI_FLAG_KEEP_CS)
		return (EOPNOTSUPP);
	if (cmd->flags & SPI_FLAG_NO_SLEEP) {
		if (!sx_try_xlock(&sc->lock))
			return (EBUSY);
	} else
		sx_xlock(&sc->lock);
	error = sgflash_wait(r, FMC_XFER, XFER_GO, 0);
	if (error != 0) {
		sx_xunlock(&sc->lock);
		return (error);
	}
	v = bus_read_4(r, FMC_CTRL) & ~(CTRL_DIV | CTRL_MODE);
	bus_write_4(r, FMC_CTRL, v | (div - 1));
	switch (*(uint8_t *)cmd->tx_cmd) {
	case CMD_READ_IDENT:
	case CMD_READ_STATUS:
		if (sc->sg2044)
			bus_write_4(r, FMC_OPT, OPT_NO_FLUSH);
		error = sgflash_read_reg(r, cmd);
		break;
	case CMD_READ_DUAL_OUTPUT:
	case CMD_READ_4B_DUAL_OUTPUT:
	case CMD_READ_QUAD_OUTPUT:
	case CMD_READ_4B_QUAD_OUTPUT:
	case CMD_READ:
	case CMD_READ_SFDP:
	case CMD_FAST_READ_4B:
	case CMD_FAST_READ:
		if (sc->sg2044)
			width |= XFER_FIFO8;
		error = sgflash_read(r, cmd, width);
		break;
	case CMD_QUAD_PROGRAM_3B:
	case CMD_QUAD_PAGE_PROGRAM:
	case CMD_PAGE_PROGRAM_4B:
	case CMD_PAGE_PROGRAM:
		if (cmd->tx_data_sz == 0 || cmd->tx_data_sz > UINT16_MAX ||
		    cmd->tx_data == NULL) {
			error = EINVAL;
			break;
		}
		error = sgflash_xfer(r, cmd->tx_cmd, cmd->tx_cmd_sz,
		    cmd->tx_data, cmd->tx_data_sz, false, width);
		break;
	case CMD_WRITE_ENABLE:
	case CMD_WRITE_DISABLE:
	case CMD_BLOCK_4K_ERASE_4B:
	case CMD_BLOCK_4K_ERASE:
	case CMD_BLOCK_32K_ERASE:
	case CMD_SECTOR_ERASE:
	case CMD_ENTER_4B_MODE:
	case CMD_EXIT_4B_MODE:
		error = sgflash_xfer(r, cmd->tx_cmd, cmd->tx_cmd_sz, NULL,
		    0, false, 0);
		break;
	default:
		error = EOPNOTSUPP;
	}
	if (error == ETIMEDOUT)
		bus_write_4(r, FMC_CTRL, v | CTRL_RESET);
	bus_write_4(r, FMC_COUNT, 0);
	sx_xunlock(&sc->lock);
	return (error);
}

static int
sgflash_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-spifmc-nor"))
		device_set_desc(dev, "SOPHGO SG2044 SPI NOR controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-spifmc-nor"))
		device_set_desc(dev, "SOPHGO SG2042 SPI NOR controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgflash_attach(device_t dev)
{
	struct sgflash_softc *sc = device_get_softc(dev);
	int error, rid = 0;
	uint32_t v;

	sc->sg2044 = ofw_bus_is_compatible(dev, "sophgo,sg2044-spifmc-nor");
	error = clk_get_by_ofw_index(dev, 0, 0, &sc->clk);
	if (error != 0)
		return (error);
	if ((error = clk_enable(sc->clk)) != 0 ||
	    (error = clk_get_freq(sc->clk, &sc->rate)) != 0)
		goto fail;
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0 || (error = hwreset_deassert(sc->reset)) != 0)
		goto fail;
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL) {
		error = ENXIO;
		goto fail;
	}
	sx_init(&sc->lock, "SOPHGO SPI NOR");
	bus_write_4(sc->regs, FMC_MAP, 0);
	v = bus_read_4(sc->regs, FMC_CTRL);
	bus_write_4(sc->regs, FMC_CTRL, v | CTRL_RESET);
	bus_write_4(sc->regs, FMC_CE, 0);
	if (device_add_child(dev, "spibus", DEVICE_UNIT_ANY) == NULL) {
		sx_destroy(&sc->lock);
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		error = ENXIO;
		goto fail;
	}
	bus_attach_children(dev);
	return (0);
fail:
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	clk_release(sc->clk);
	return (error);
}

static phandle_t
sgflash_node(device_t bus, device_t child)
{
	return (ofw_bus_get_node(bus));
}

static device_method_t sgflash_methods[] = {
	DEVMETHOD(device_probe,		sgflash_probe),
	DEVMETHOD(device_attach,	sgflash_attach),
	DEVMETHOD(spibus_supports_op,	sgflash_supports_op),
	DEVMETHOD(spibus_transfer,	sgflash_transfer),
	DEVMETHOD(ofw_bus_get_node,	sgflash_node),
	DEVMETHOD_END
};

static driver_t sgflash_driver = {
	"sgflash", sgflash_methods, sizeof(struct sgflash_softc)
};
DRIVER_MODULE(sgflash, simplebus, sgflash_driver, 0, 0);
DRIVER_MODULE(ofw_spibus, sgflash, ofw_spibus_driver, 0, 0);
