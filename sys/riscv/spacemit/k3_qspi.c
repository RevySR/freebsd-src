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
#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/flash/mx25lreg.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/spibus/spi.h>
#include <dev/spibus/spibusvar.h>

#include "spibus_if.h"

#define	QSPI_MCR		0x000
#define	 MCR_RESERVED		(0xfU << 16)
#define	 MCR_DISABLE		(1U << 14)
#define	 MCR_CLEAR_TX		(1U << 11)
#define	 MCR_CLEAR_RX		(1U << 10)
#define	 MCR_ENDIAN		(3U << 2)
#define	 MCR_RESET_BOTH		3U
#define	QSPI_IPCR		0x008
#define	 IPCR_SEQID(id)		((id) << 24)
#define	QSPI_SOCCR		0x024
#define	 SOCCR_SDR		(1U << 3)
#define	QSPI_SFAR		0x100
#define	QSPI_SFACR		0x104
#define	QSPI_SMPR		0x108
#define	QSPI_RBCT		0x110
#define	 RBCT_IP_READ		(1U << 8)
#define	QSPI_TBDR		0x154
#define	QSPI_SR			0x15c
#define	 SR_BUSY		0x7U	/* Controller, IP and AHB access */
#define	QSPI_FR			0x160
#define	 FR_DONE		(1U << 0)
#define	 FR_XIP			(1U << 1)
#define	 FR_ADDR_ERROR		(1U << 6)
#define	 FR_ERRORS		((1U << 4) | FR_ADDR_ERROR | (1U << 7) | \
	    (1U << 11) | (1U << 12) | (1U << 13) | (1U << 14) | \
	    (1U << 15) | (1U << 17) | (1U << 23) | (1U << 26) | (1U << 31))
#define	QSPI_RSER		0x164
#define	QSPI_SPTRCLR		0x16c
#define	 SPTRCLR_BOTH		((1U << 8) | (1U << 0))
#define	QSPI_SFA1AD		0x180
#define	QSPI_SFB2AD		0x18c
#define	QSPI_RBDR		0x200
#define	QSPI_LUTKEY		0x300
#define	 LUT_KEY		0x5af05af0U
#define	QSPI_LCKCR		0x304
#define	 LUT_UNLOCK		2
#define	 LUT_LOCK		1
#define	QSPI_LUT		0x310
#define	 LUT_SEQUENCE		1	/* Leave the boot read sequence intact. */
#define	 LUT_WORDS		4
#define	 LUT_INSN(op, pad, arg)	(((op) << 10) | ((pad) << 8) | (arg))
#define	 LUT_CMD		1
#define	 LUT_ADDR		2
#define	 LUT_DUMMY		3
#define	 LUT_READ		7
#define	 LUT_WRITE		8

#define	QSPI_RX_SIZE		128
#define	QSPI_TX_SIZE		256
#define	QSPI_TX_POP		16	/* Hardware consumes 128 bits at a time. */
#define	QSPI_STATUS_BYTES	3	/* Status registers 1 through 3. */
#define	QSPI_WINDOW_RID		1
#define	QSPI_RATE_LIMIT		104000000
#define	QSPI_TIMEOUT		(100 * SBT_1MS)

struct k3qspi_command {
	uint32_t address;
	uint32_t bytes;
	uint8_t *data;
	uint8_t opcode;
	uint8_t address_bytes;
	uint8_t dummy_bits;
	uint8_t pad;
	bool read;
};

struct k3qspi_softc {
	struct resource *regs;
	struct resource *window;
	clk_t bus_clk;
	clk_t func_clk;
	hwreset_t reset;
	hwreset_t bus_reset;
	struct mtx lock;
	uint32_t base;
	uint32_t size;
	uint64_t rate;
	bool bus_on;
	bool func_on;
	bool bus_deasserted;
	bool deasserted;
};

static struct ofw_compat_data k3qspi_compat[] = {
	{ "spacemit,k3-qspi", 1 },
	{ "spacemit,k1-qspi", 1 },
	{ NULL, 0 }
};

static int
k3qspi_idle(struct resource *r)
{
	sbintime_t end;

	end = sbinuptime() + QSPI_TIMEOUT;
	do {
		if ((bus_read_4(r, QSPI_FR) & FR_XIP) != 0)
			return (EBUSY);
		if ((bus_read_4(r, QSPI_SR) & SR_BUSY) == 0)
			return (0);
		DELAY(1);
	} while (sbinuptime() < end);
	return (ETIMEDOUT);
}

static void
k3qspi_invalidate(struct resource *r)
{
	uint32_t mcr;

	/* Reset both buffer domains for at least one AHB and two SPI clocks. */
	mcr = bus_read_4(r, QSPI_MCR);
	bus_write_4(r, QSPI_MCR, mcr | MCR_RESET_BOTH);
	DELAY(1);
	bus_write_4(r, QSPI_MCR, mcr & ~MCR_RESET_BOTH);
}

static int
k3qspi_address(struct resource *r, bus_size_t offset, uint32_t value)
{
	sbintime_t end;

	end = sbinuptime() + QSPI_TIMEOUT;
	do {
		bus_write_4(r, offset, value);
		if ((bus_read_4(r, QSPI_FR) & FR_ADDR_ERROR) == 0)
			return (0);
		bus_write_4(r, QSPI_FR, FR_ADDR_ERROR);
		DELAY(1);
	} while (sbinuptime() < end);
	return (ETIMEDOUT);
}

static void
k3qspi_lut(struct resource *r, const struct k3qspi_command *cmd)
{
	uint16_t insn[LUT_WORDS * 2] = {};
	uint32_t word;
	u_int count, i;

	/* Each pair of 16-bit instructions shares one LUT word. */
	count = 0;
	insn[count++] = LUT_INSN(LUT_CMD, 0, cmd->opcode);
	if (cmd->address_bytes != 0)
		insn[count++] = LUT_INSN(LUT_ADDR, 0,
		    cmd->address_bytes * CHAR_BIT);
	if (cmd->dummy_bits != 0)
		insn[count++] = LUT_INSN(LUT_DUMMY, 0, cmd->dummy_bits);
	if (cmd->bytes != 0)
		insn[count++] = LUT_INSN(cmd->read ? LUT_READ : LUT_WRITE,
		    cmd->pad, 0);
	bus_write_4(r, QSPI_LUTKEY, LUT_KEY);
	bus_write_4(r, QSPI_LCKCR, LUT_UNLOCK);
	for (i = 0; i < LUT_WORDS; i++) {
		word = insn[2 * i] | ((uint32_t)insn[2 * i + 1] << 16);
		bus_write_4(r, QSPI_LUT +
		    (LUT_SEQUENCE * LUT_WORDS + i) * sizeof(word), word);
	}
	bus_write_4(r, QSPI_LUTKEY, LUT_KEY);
	bus_write_4(r, QSPI_LCKCR, LUT_LOCK);
}

static int
k3qspi_execute(struct k3qspi_softc *sc, struct k3qspi_command *cmd)
{
	struct resource *r = sc->regs;
	sbintime_t end;
	uint32_t flags, word;
	u_int i;
	int error;

	error = k3qspi_idle(r);
	if (error != 0)
		return (error);
	bus_write_4(r, QSPI_MCR, bus_read_4(r, QSPI_MCR) |
	    MCR_CLEAR_TX | MCR_CLEAR_RX);
	bus_write_4(r, QSPI_SPTRCLR, SPTRCLR_BOTH);
	bus_write_4(r, QSPI_FR, UINT32_MAX);
	error = k3qspi_address(r, QSPI_SFAR, sc->base + cmd->address);
	if (error != 0)
		return (error);
	k3qspi_lut(r, cmd);
	if (!cmd->read) {
		for (i = 0; i < roundup2(cmd->bytes, QSPI_TX_POP);
		    i += sizeof(word)) {
			word = 0;
			if (i < cmd->bytes)
				memcpy(&word, cmd->data + i,
				    MIN(sizeof(word), cmd->bytes - i));
			bus_write_4(r, QSPI_TBDR, word);
		}
	}
	bus_barrier(r, 0, rman_get_size(r), BUS_SPACE_BARRIER_WRITE);
	bus_write_4(r, QSPI_IPCR, IPCR_SEQID(LUT_SEQUENCE) | cmd->bytes);
	end = sbinuptime() + QSPI_TIMEOUT;
	for (;;) {
		flags = bus_read_4(r, QSPI_FR);
		if ((flags & FR_ERRORS) != 0)
			return (EIO);
		if ((flags & FR_DONE) != 0)
			break;
		if (sbinuptime() >= end)
			return (ETIMEDOUT);
		DELAY(1);
	}
	error = k3qspi_idle(r);
	if (error != 0)
		return (error);
	if ((bus_read_4(r, QSPI_FR) & FR_ERRORS) != 0)
		return (EIO);
	if (cmd->read) {
		for (i = 0; i < cmd->bytes; i += sizeof(word)) {
			word = bus_read_4(r, QSPI_RBDR + i);
			memcpy(cmd->data + i, &word,
			    MIN(sizeof(word), cmd->bytes - i));
		}
	}
	k3qspi_invalidate(r);
	return (0);
}

static u_int
k3qspi_width(uint8_t opcode, const char **prop)
{
	*prop = "spi-rx-bus-width";
	switch (opcode) {
	case CMD_READ_DUAL_OUTPUT:
	case CMD_READ_4B_DUAL_OUTPUT:
		return (2);
	case CMD_QUAD_PROGRAM_3B:
	case CMD_QUAD_PAGE_PROGRAM:
		*prop = "spi-tx-bus-width";
		/* FALLTHROUGH */
	case CMD_READ_QUAD_OUTPUT:
	case CMD_READ_4B_QUAD_OUTPUT:
		return (4);
	default:
		return (1);
	}
}

static bool
k3qspi_supports_op(device_t dev, device_t child, uint8_t opcode, u_int width)
{
	const char *prop;
	pcell_t lines;
	phandle_t node;

	if (opcode == CMD_READ_SFDP)
		return (width == 1);
	if (width != k3qspi_width(opcode, &prop) || width == 1)
		return (false);
	node = ofw_bus_get_node(child);
	return (node > 0 && OF_getencprop(node, prop, &lines, sizeof(lines)) ==
	    sizeof(lines) && (lines == 2 || lines == 4) && lines >= width);
}

static int
k3qspi_decode(struct spi_command *cmd, struct k3qspi_command *op)
{
	const uint8_t *tx = cmd->tx_cmd;
	uint32_t header, i;

	memset(op, 0, sizeof(*op));
	op->opcode = tx[0];
	switch (op->opcode) {
	case CMD_READ_IDENT:
	case CMD_READ_STATUS:
		op->read = true;
		if (cmd->rx_data_sz != 0) {
			op->data = cmd->rx_data;
			op->bytes = cmd->rx_data_sz;
		} else if (cmd->rx_cmd != NULL && cmd->rx_cmd_sz > 1) {
			op->data = (uint8_t *)cmd->rx_cmd + 1;
			op->bytes = cmd->rx_cmd_sz - 1;
		}
		if (op->bytes == 0 || op->bytes > QSPI_RX_SIZE ||
		    op->data == NULL)
			return (EINVAL);
		return (0);
	case CMD_WRITE_ENABLE:
	case CMD_WRITE_DISABLE:
	case CMD_ENTER_4B_MODE:
	case CMD_EXIT_4B_MODE:
		return (cmd->tx_cmd_sz == 1 && cmd->tx_data_sz == 0 ?
		    0 : EINVAL);
	case CMD_WRITE_STATUS:
		if (cmd->tx_cmd_sz == 1) {
			op->data = cmd->tx_data;
			op->bytes = cmd->tx_data_sz;
		} else if (cmd->tx_data_sz == 0) {
			op->data = (uint8_t *)cmd->tx_cmd + 1;
			op->bytes = cmd->tx_cmd_sz - 1;
		}
		return (op->bytes == 0 || op->bytes > QSPI_STATUS_BYTES ||
		    op->data == NULL ? EINVAL : 0);
	case CMD_FAST_READ:
	case CMD_FAST_READ_4B:
	case CMD_READ_SFDP:
	case CMD_READ_DUAL_OUTPUT:
	case CMD_READ_4B_DUAL_OUTPUT:
	case CMD_READ_QUAD_OUTPUT:
	case CMD_READ_4B_QUAD_OUTPUT:
		op->dummy_bits = CHAR_BIT;
		/* FALLTHROUGH */
	case CMD_READ:
		op->read = true;
		op->data = cmd->rx_data;
		op->bytes = cmd->rx_data_sz;
		if (op->bytes == 0 || op->data == NULL)
			return (EINVAL);
		break;
	case CMD_PAGE_PROGRAM:
	case CMD_PAGE_PROGRAM_4B:
	case CMD_QUAD_PROGRAM_3B:
	case CMD_QUAD_PAGE_PROGRAM:
		op->data = cmd->tx_data;
		op->bytes = cmd->tx_data_sz;
		if (op->bytes == 0 || op->bytes > QSPI_TX_SIZE ||
		    op->data == NULL)
			return (EINVAL);
		break;
	case CMD_BLOCK_4K_ERASE:
	case CMD_BLOCK_4K_ERASE_4B:
	case CMD_BLOCK_32K_ERASE:
	case CMD_SECTOR_ERASE:
	case CMD_QUAD_SECTOR_ERASE:
		if (cmd->tx_data_sz != 0)
			return (EINVAL);
		break;
	default:
		return (EOPNOTSUPP);
	}
	header = 1 + op->dummy_bits / CHAR_BIT;
	if (cmd->tx_cmd_sz != header + 3 && cmd->tx_cmd_sz != header + 4)
		return (EINVAL);
	op->address_bytes = cmd->tx_cmd_sz - header;
	switch (op->opcode) {
	case CMD_READ_4B_DUAL_OUTPUT:
	case CMD_READ_4B_QUAD_OUTPUT:
	case CMD_FAST_READ_4B:
	case CMD_PAGE_PROGRAM_4B:
	case CMD_QUAD_PAGE_PROGRAM:
	case CMD_BLOCK_4K_ERASE_4B:
	case CMD_QUAD_SECTOR_ERASE:
		if (op->address_bytes != 4)
			return (EINVAL);
		break;
	case CMD_READ_SFDP:
		if (op->address_bytes != 3)
			return (EINVAL);
		break;
	}
	for (i = 0; i < op->address_bytes; i++)
		op->address = (op->address << CHAR_BIT) | tx[i + 1];
	if (op->address_bytes == 3 &&
	    op->bytes > (1U << (3 * CHAR_BIT)) - op->address)
		return (EINVAL);
	/* A page program consumes one write-enable latch. */
	if (!op->read && op->bytes >
	    FLASH_PAGE_SIZE - (op->address % FLASH_PAGE_SIZE))
		return (EINVAL);
	return (0);
}

static int
k3qspi_transfer(device_t dev, device_t child, struct spi_command *cmd)
{
	struct k3qspi_softc *sc = device_get_softc(dev);
	struct k3qspi_command op;
	const char *prop;
	uint32_t cs, hz, mode, remain;
	u_int width;
	int error;

	if (cmd == NULL || cmd->tx_cmd == NULL || cmd->tx_cmd_sz == 0 ||
	    spibus_get_cs(child, &cs) != 0 || cs != 0 ||
	    spibus_get_mode(child, &mode) != 0 || mode != SPIBUS_MODE_NONE ||
	    spibus_get_clock(child, &hz) != 0)
		return (EINVAL);
	if (hz != 0 && hz < sc->rate)
		return (ERANGE);
	if ((cmd->flags & SPI_FLAG_KEEP_CS) != 0)
		return (EOPNOTSUPP);
	error = k3qspi_decode(cmd, &op);
	if (error != 0)
		return (error);
	width = k3qspi_width(op.opcode, &prop);
	if (width > 1 && !k3qspi_supports_op(dev, child, op.opcode, width))
		return (EOPNOTSUPP);
	op.pad = ffs(width) - 1;
	if (op.address >= sc->size || op.bytes > sc->size - op.address)
		return (EINVAL);
	if ((cmd->flags & SPI_FLAG_NO_SLEEP) != 0) {
		if (!mtx_trylock(&sc->lock))
			return (EBUSY);
	} else
		mtx_lock(&sc->lock);
	remain = op.bytes;
	do {
		op.bytes = op.read ? MIN(remain, QSPI_RX_SIZE) : remain;
		error = k3qspi_execute(sc, &op);
		if (error != 0 || remain == op.bytes)
			break;
		remain -= op.bytes;
		op.address += op.bytes;
		op.data += op.bytes;
	} while (remain != 0);
	mtx_unlock(&sc->lock);
	return (error);
}

static int
k3qspi_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    ofw_bus_search_compatible(dev, k3qspi_compat)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 Quad-SPI controller");
	return (BUS_PROBE_DEFAULT);
}

static phandle_t
k3qspi_node(device_t bus, device_t child)
{

	return (ofw_bus_get_node(bus));
}

static void
k3qspi_release(device_t dev)
{
	struct k3qspi_softc *sc = device_get_softc(dev);

	if (sc->deasserted)
		(void)hwreset_assert(sc->reset);
	if (sc->bus_deasserted)
		(void)hwreset_assert(sc->bus_reset);
	if (sc->func_on)
		(void)clk_disable(sc->func_clk);
	if (sc->bus_on)
		(void)clk_disable(sc->bus_clk);
	if (sc->bus_reset != NULL)
		hwreset_release(sc->bus_reset);
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->func_clk != NULL)
		clk_release(sc->func_clk);
	if (sc->bus_clk != NULL)
		clk_release(sc->bus_clk);
	if (sc->window != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, QSPI_WINDOW_RID,
		    sc->window);
	if (sc->regs != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->regs);
}

static int
k3qspi_deassert(hwreset_t reset, bool *changed)
{
	bool asserted;
	int error;

	*changed = false;
	error = hwreset_is_asserted(reset, &asserted);
	if (error != 0 || !asserted)
		return (error);
	error = hwreset_deassert(reset);
	if (error == 0)
		*changed = true;
	return (error);
}

static int
k3qspi_attach(device_t dev)
{
	struct k3qspi_softc *sc = device_get_softc(dev);
	struct resource *r;
	bus_size_t off;
	uint32_t mcr;
	phandle_t node;
	int error;

	r = sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (r == NULL)
		return (ENXIO);
	/* IP commands use the window address, without mapping its contents. */
	sc->window = bus_alloc_resource_any(dev, SYS_RES_MEMORY, QSPI_WINDOW_RID,
	    0);
	if (sc->window == NULL || rman_get_size(r) < QSPI_LUT +
	    (LUT_SEQUENCE + 1) * LUT_WORDS * sizeof(uint32_t) ||
	    rman_get_end(sc->window) >= UINT32_MAX) {
		error = ENXIO;
		goto fail;
	}
	sc->base = rman_get_start(sc->window);
	sc->size = rman_get_size(sc->window);
	error = clk_get_by_ofw_name(dev, 0, "qspi_en", &sc->bus_clk);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "qspi", &sc->func_clk);
	if (error != 0)
		goto fail;
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = hwreset_get_by_ofw_idx(dev, 0, 1, &sc->bus_reset);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->bus_clk);
	if (error != 0)
		goto fail;
	sc->bus_on = true;
	error = clk_enable(sc->func_clk);
	if (error != 0)
		goto fail;
	sc->func_on = true;
	error = clk_get_freq(sc->func_clk, &sc->rate);
	if (error != 0)
		goto fail;
	if (sc->rate == 0 || sc->rate >= QSPI_RATE_LIMIT) {
		error = ERANGE;
		goto fail;
	}
	error = k3qspi_deassert(sc->bus_reset, &sc->bus_deasserted);
	if (error != 0)
		goto fail;
	error = k3qspi_deassert(sc->reset, &sc->deasserted);
	if (error != 0)
		goto fail;
	error = k3qspi_idle(r);
	if (error != 0)
		goto fail;
	node = ofw_bus_get_node(dev);
	if (OF_hasprop(node, "pinctrl-0")) {
		error = fdt_pinctrl_configure_by_name(dev, "default");
		if (error != 0)
			goto fail;
	}
	k3qspi_invalidate(r);
	mcr = bus_read_4(r, QSPI_MCR);
	bus_write_4(r, QSPI_MCR, mcr | MCR_DISABLE);
	bus_write_4(r, QSPI_SMPR, 0);
	bus_write_4(r, QSPI_SOCCR, SOCCR_SDR);
	error = k3qspi_address(r, QSPI_SFAR, sc->base);
	if (error != 0)
		goto fail;
	bus_write_4(r, QSPI_SFACR, 0);
	/* Equal upper boundaries assign the entire window to chip select 0. */
	for (off = QSPI_SFA1AD; off <= QSPI_SFB2AD; off += sizeof(uint32_t))
		bus_write_4(r, off, sc->base + sc->size);
	bus_write_4(r, QSPI_MCR, (mcr & ~MCR_DISABLE) |
	    MCR_RESERVED | MCR_ENDIAN);
	error = k3qspi_address(r, QSPI_RBCT, RBCT_IP_READ);
	if (error != 0)
		goto fail;
	bus_write_4(r, QSPI_RSER, 0);
	bus_write_4(r, QSPI_FR, UINT32_MAX);
	if (device_add_child(dev, "spibus", DEVICE_UNIT_ANY) == NULL) {
		error = ENXIO;
		goto fail;
	}
	mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_DEF);
	bus_attach_children(dev);
	return (0);
fail:
	k3qspi_release(dev);
	return (error);
}

static int
k3qspi_detach(device_t dev)
{
	struct k3qspi_softc *sc = device_get_softc(dev);
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	error = device_delete_children(dev);
	if (error != 0)
		return (error);
	k3qspi_release(dev);
	mtx_destroy(&sc->lock);
	return (0);
}

static device_method_t k3qspi_methods[] = {
	DEVMETHOD(device_probe,		k3qspi_probe),
	DEVMETHOD(device_attach,	k3qspi_attach),
	DEVMETHOD(device_detach,	k3qspi_detach),
	DEVMETHOD(ofw_bus_get_node,	k3qspi_node),
	DEVMETHOD(spibus_transfer,	k3qspi_transfer),
	DEVMETHOD(spibus_supports_op,	k3qspi_supports_op),
	DEVMETHOD_END
};

static driver_t k3qspi_driver = {
	"k3qspi", k3qspi_methods, sizeof(struct k3qspi_softc)
};

DRIVER_MODULE(k3qspi, simplebus, k3qspi_driver, 0, 0);
DRIVER_MODULE(ofw_spibus, k3qspi, ofw_spibus_driver, 0, 0);
MODULE_DEPEND(k3qspi, ofw_spibus, 1, 1, 1);
SIMPLEBUS_PNP_INFO(k3qspi_compat);
