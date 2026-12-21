/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K3 synchronous serial audio controller. */

#include "opt_platform.h"
#include "opt_snd.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/condvar.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/sound/fdt/audio_dai.h>
#include <dev/sound/pcm/sound.h>
#include <dev/xdma/xdma.h>

#include "audio_dai_if.h"

#define	SSCR			0x00
#define	 SSCR_ENABLE		(1U << 0)
#define	 SSCR_PSP		(3U << 1)
#define	 SSCR_BITS(n)		(((n) - 1) << 5)
#define	 SSCR_TRAIL		(1U << 13)
#define	SSFCR			0x04
#define	 SSFCR_TX_THRESHOLD	(0xfU << 0)
#define	 SSFCR_RX_THRESHOLD	(0xfU << 5)
#define	 SSFCR_TX_DMA		(1U << 10)
#define	 SSFCR_RX_DMA		(1U << 11)
#define	SSINTEN			0x08
#define	SSDAT			0x10
#define	SSPSP			0x18
#define	 SSPSP_EARLY_FS		(1U << 3)
#define	 SSPSP_FS_POLARITY	(1U << 4)
#define	 SSPSP_FS_WIDTH(n)	((n) << 12)
#define	SSRWT			0x24
#define	 SSRWT_RX_ONLY		(1U << 0)

/* One FIFO word holds either two I2S samples or one DSP sample. */
#define	K3I2S_WORD		sizeof(uint32_t)
#define	K3I2S_FRAME_BITS	(K3I2S_WORD * NBBY)
#define	K3I2S_BURST_BYTES	32
#define	K3I2S_MIN_PERIOD	2048
#define	K3I2S_MAX_PERIOD	4096
#define	K3I2S_MIN_PERIODS	2
#define	K3I2S_MAX_PERIODS	4
#define	K3I2S_BUFFER_SIZE	(K3I2S_MAX_PERIODS * K3I2S_MAX_PERIOD)

enum k3i2s_clk {
	K3I2S_BUS,
	K3I2S_SYS,
	K3I2S_BIT,
	K3I2S_FUNC,
	K3I2S_DIV,
	K3I2S_COMMON_SYS,
	K3I2S_COMMON_BIT,
	K3I2S_NCLKS
};

static const char * const k3i2s_clocks[K3I2S_NCLKS] = {
	[K3I2S_BUS] = "bus",
	[K3I2S_SYS] = "sysclk",
	[K3I2S_BIT] = "bclk",
	[K3I2S_FUNC] = "func",
	[K3I2S_DIV] = "sysclk_div",
	[K3I2S_COMMON_SYS] = "c_sysclk",
	[K3I2S_COMMON_BIT] = "c_bclk",
};

struct k3i2s_channel {
	struct k3i2s_softc	*sc;
	xdma_controller_t	*dma;
	xdma_channel_t		*xchan;
	struct snd_dbuf		*buf;
	uint32_t		flag;
	uint32_t		pos;
	uint32_t		rate;
};

struct k3i2s_softc {
	device_t		dev;
	struct resource		*mem;
	clk_t			clks[K3I2S_NCLKS];
	hwreset_t		reset;
	bus_dma_tag_t		tag;
	struct mtx		lock;
	struct cv		drain;
	struct k3i2s_channel	tx;
	struct k3i2s_channel	rx;
	driver_intr_t		*intr;
	void			*arg;
	unsigned int		callbacks;
	uint32_t		running;
	uint32_t		pending;
	struct pcmchan_caps	*caps;
	uint32_t		psp;
	uint32_t		mclk;
	uint32_t		rate;
	bool			configuring;
	bool			bus_on;
	bool			clocks_on;
};

static uint32_t k3i2s_stereo[] = { SND_FORMAT(AFMT_S16_LE, 2, 0), 0 };
static uint32_t k3i2s_mono[] = { SND_FORMAT(AFMT_S32_LE, 1, 0), 0 };
static struct pcmchan_caps k3i2s_caps = { 8000, 48000, k3i2s_stereo, 0 };
static struct pcmchan_caps k3dsp_caps = { 8000, 48000, k3i2s_mono, 0 };

static struct k3i2s_channel *
k3i2s_channel(struct k3i2s_softc *sc, int dir)
{

	return (dir == PCMDIR_PLAY ? &sc->tx : &sc->rx);
}

static int
k3i2s_init(device_t dev, uint32_t format)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	struct pcmchan_caps *caps;
	uint32_t psp;

	if (AUDIO_DAI_FORMAT_CLOCK(format) != AUDIO_DAI_CLOCK_CBM_CFM ||
	    AUDIO_DAI_FORMAT_POLARITY(format) != AUDIO_DAI_POLARITY_NB_NF)
		return (EINVAL);

	caps = &k3dsp_caps;
	psp = SSPSP_FS_POLARITY;
	switch (AUDIO_DAI_FORMAT_FORMAT(format)) {
	case AUDIO_DAI_FORMAT_I2S:
		caps = &k3i2s_caps;
		psp |= SSPSP_EARLY_FS | SSPSP_FS_WIDTH(K3I2S_FRAME_BITS / 2);
		break;
	case AUDIO_DAI_FORMAT_DSPA:
		psp |= SSPSP_EARLY_FS | SSPSP_FS_WIDTH(1);
		break;
	case AUDIO_DAI_FORMAT_DSPB:
		psp |= SSPSP_FS_WIDTH(1);
		break;
	default:
		return (EINVAL);
	}
	mtx_lock(&sc->lock);
	if (sc->intr != NULL || sc->configuring) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	sc->psp = psp;
	sc->caps = caps;
	sc->mclk = 0;
	sc->rate = 0;
	mtx_unlock(&sc->lock);
	return (0);
}

static struct pcmchan_caps *
k3i2s_get_caps(device_t dev)
{
	struct k3i2s_softc *sc = device_get_softc(dev);

	return (sc->caps);
}

static uint32_t
k3i2s_set_chanformat(device_t dev, uint32_t format)
{

	return (format == k3i2s_get_caps(dev)->fmtlist[0] ? 0 : EINVAL);
}

static uint32_t
k3i2s_set_chanspeed(device_t dev, uint32_t speed)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	static const uint32_t rates[] = { 8000, 16000, 48000 };
	u_int i;

	mtx_lock(&sc->lock);
	if (sc->running != 0)
		speed = sc->rate;
	mtx_unlock(&sc->lock);
	for (i = 1; i < nitems(rates); i++)
		if (speed <= (rates[i - 1] + rates[i]) / 2)
			break;
	return (rates[i - 1]);
}

static int
k3i2s_set_sysclk(device_t dev, uint32_t rate, int dir)
{
	struct k3i2s_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->lock);
	if (sc->configuring || (sc->running != 0 && sc->mclk != rate)) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	if (sc->mclk != rate) {
		sc->mclk = rate;
		sc->rate = 0;
	}
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3i2s_clock_rate(clk_t clk, uint64_t hz)
{
	uint64_t actual;
	int error;

	error = clk_set_freq(clk, hz, CLK_SET_ROUND_EXACT);
	if (error == 0)
		error = clk_get_freq(clk, &actual);
	if (error != 0)
		return (error);
	return (actual == hz ? 0 : ERANGE);
}

static void
k3i2s_gate(struct k3i2s_softc *sc)
{

	if (sc->clocks_on) {
		clk_disable(sc->clks[K3I2S_FUNC]);
		clk_disable(sc->clks[K3I2S_BIT]);
		clk_disable(sc->clks[K3I2S_SYS]);
		sc->clocks_on = false;
	}
}

/* Only change the common clock tree while this port is idle and in reset. */
static int
k3i2s_configure(struct k3i2s_softc *sc, uint32_t rate)
{
	clk_t *clks = sc->clks;
	uint64_t bitclk;
	int error, i;

	error = hwreset_assert(sc->reset);
	if (error != 0)
		return (error);
	k3i2s_gate(sc);

	if (sc->mclk != 0) {
		if (clks[K3I2S_DIV] != NULL) {
			error = k3i2s_clock_rate(clks[K3I2S_DIV], sc->mclk);
			if (error != 0)
				return (error);
		}
		error = k3i2s_clock_rate(clks[K3I2S_SYS], sc->mclk);
		if (error != 0)
			return (error);
	}

	/* The common bit clock has a fixed divide-by-two input stage. */
	bitclk = rate * K3I2S_FRAME_BITS;
	error = k3i2s_clock_rate(clks[K3I2S_COMMON_SYS], 2 * bitclk);
	if (error == 0)
		error = k3i2s_clock_rate(clks[K3I2S_COMMON_BIT], bitclk);
	if (error == 0)
		error = k3i2s_clock_rate(clks[K3I2S_BIT], bitclk);
	if (error == 0)
		error = k3i2s_clock_rate(clks[K3I2S_FUNC], bitclk);
	if (error != 0)
		return (error);

	for (i = K3I2S_SYS; i <= K3I2S_FUNC; i++) {
		error = clk_enable(clks[i]);
		if (error != 0) {
			while (--i >= K3I2S_SYS)
				clk_disable(clks[i]);
			return (error);
		}
	}
	sc->clocks_on = true;
	error = hwreset_deassert(sc->reset);
	if (error != 0) {
		k3i2s_gate(sc);
		return (error);
	}

	bus_write_4(sc->mem, SSCR, SSCR_TRAIL | SSCR_PSP |
	    SSCR_BITS(K3I2S_FRAME_BITS));
	bus_write_4(sc->mem, SSFCR, SSFCR_TX_THRESHOLD | SSFCR_RX_THRESHOLD);
	bus_write_4(sc->mem, SSINTEN, 0);
	bus_write_4(sc->mem, SSPSP, sc->psp);
	bus_write_4(sc->mem, SSRWT, SSRWT_RX_ONLY);
	return (0);
}

static int
k3i2s_get_dma(device_t dev, int dir, bus_dma_tag_t *tag, unsigned int *size)
{
	struct k3i2s_softc *sc = device_get_softc(dev);

	if (k3i2s_channel(sc, dir)->xchan == NULL)
		return (ENXIO);
	*tag = sc->tag;
	*size = K3I2S_BUFFER_SIZE;
	return (0);
}

static int
k3i2s_prepare_dma(device_t dev, int dir, struct snd_dbuf *b,
    unsigned int blocksize, unsigned int blockcount)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	struct k3i2s_channel *ch = k3i2s_channel(sc, dir);
	int error;

	blocksize = MAX(blocksize, K3I2S_MIN_PERIOD);
	blocksize = MIN(blocksize, K3I2S_MAX_PERIOD);
	blocksize = rounddown2(blocksize, K3I2S_BURST_BYTES);
	if (blockcount == 0)
		blockcount = K3I2S_MAX_PERIODS;
	blockcount = MAX(blockcount, K3I2S_MIN_PERIODS);
	blockcount = MIN(blockcount, K3I2S_MAX_PERIODS);
	error = sndbuf_resize(b, blockcount, blocksize);
	if (error != 0)
		return (error);

	mtx_lock(&sc->lock);
	if (sc->configuring || (sc->running & ch->flag) != 0 ||
	    (sc->running != 0 && sc->rate != b->spd)) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	if (sc->rate != b->spd) {
		sc->configuring = true;
		mtx_unlock(&sc->lock);
		error = k3i2s_configure(sc, b->spd);
		mtx_lock(&sc->lock);
		sc->configuring = false;
		if (error != 0) {
			sc->rate = 0;
			mtx_unlock(&sc->lock);
			return (error);
		}
		sc->rate = b->spd;
	}
	ch->buf = b;
	ch->rate = b->spd;
	ch->pos = 0;
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3i2s_start(struct k3i2s_channel *ch)
{
	struct k3i2s_softc *sc = ch->sc;
	struct snd_dbuf *b = ch->buf;
	struct xdma_request req;
	bus_addr_t fifo;
	bool tx;

	mtx_assert(&sc->lock, MA_OWNED);
	if (sc->intr == NULL || sc->configuring || b == NULL ||
	    sc->rate == 0 || ch->rate != sc->rate)
		return (EBUSY);
	tx = ch == &sc->tx;
	fifo = rman_get_start(sc->mem) + SSDAT;
	req = (struct xdma_request) {
		.operation = XDMA_CYCLIC,
		.req_type = XR_TYPE_PHYS,
		.direction = tx ? XDMA_MEM_TO_DEV : XDMA_DEV_TO_MEM,
		.src_addr = tx ? b->buf_addr : fifo,
		.dst_addr = tx ? fifo : b->buf_addr,
		.src_width = K3I2S_WORD,
		.dst_width = K3I2S_WORD,
		.burst_bytes = K3I2S_BURST_BYTES,
		.block_len = b->blksz,
		.block_num = b->blkcnt,
	};
	if (xdma_request(ch->xchan, &req) != 0)
		return (EIO);
	ch->pos = 0;
	bus_dmamap_sync(b->dmatag, b->dmamap,
	    tx ? BUS_DMASYNC_PREWRITE : BUS_DMASYNC_PREREAD);
	if (xdma_control(ch->xchan, XDMA_CMD_BEGIN) != 0) {
		xdma_control(ch->xchan, XDMA_CMD_TERMINATE);
		bus_dmamap_sync(b->dmatag, b->dmamap,
		    tx ? BUS_DMASYNC_POSTWRITE : BUS_DMASYNC_POSTREAD);
		return (EIO);
	}
	bus_write_4(sc->mem, SSFCR, bus_read_4(sc->mem, SSFCR) |
	    (tx ? SSFCR_TX_DMA : SSFCR_RX_DMA));
	if (sc->running == 0)
		bus_write_4(sc->mem, SSCR, bus_read_4(sc->mem, SSCR) |
		    SSCR_ENABLE);
	sc->running |= ch->flag;
	return (0);
}

static int
k3i2s_stop(struct k3i2s_channel *ch)
{
	struct k3i2s_softc *sc = ch->sc;
	struct snd_dbuf *b = ch->buf;
	bool tx;

	mtx_assert(&sc->lock, MA_OWNED);
	tx = ch == &sc->tx;
	bus_write_4(sc->mem, SSFCR, bus_read_4(sc->mem, SSFCR) &
	    ~(tx ? SSFCR_TX_DMA : SSFCR_RX_DMA));
	if (xdma_control(ch->xchan, XDMA_CMD_TERMINATE) != 0)
		return (EIO);
	sc->running &= ~ch->flag;
	sc->pending &= ~ch->flag;
	if (sc->running == 0)
		bus_write_4(sc->mem, SSCR, bus_read_4(sc->mem, SSCR) &
		    ~SSCR_ENABLE);
	bus_dmamap_sync(b->dmatag, b->dmamap,
	    tx ? BUS_DMASYNC_POSTWRITE : BUS_DMASYNC_POSTREAD);
	return (0);
}

static int
k3i2s_trigger(device_t dev, int go, int dir)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	struct k3i2s_channel *ch = k3i2s_channel(sc, dir);
	int error;

	error = 0;
	mtx_lock(&sc->lock);
	switch (go) {
	case PCMTRIG_START:
		if ((sc->running & ch->flag) == 0)
			error = k3i2s_start(ch);
		break;
	case PCMTRIG_STOP:
	case PCMTRIG_ABORT:
		if ((sc->running & ch->flag) != 0)
			error = k3i2s_stop(ch);
		break;
	}
	mtx_unlock(&sc->lock);
	return (error);
}

static int
k3i2s_period(void *arg, xdma_transfer_status_t *status)
{
	struct k3i2s_channel *ch = arg;
	struct k3i2s_softc *sc = ch->sc;
	driver_intr_t *intr;
	void *cookie;

	mtx_lock(&sc->lock);
	if ((sc->running & ch->flag) == 0) {
		mtx_unlock(&sc->lock);
		return (0);
	}
	if (status->error != 0 || status->transferred != ch->buf->blksz) {
		k3i2s_stop(ch);
		mtx_unlock(&sc->lock);
		device_printf(sc->dev, "%s DMA stopped at byte %u\n",
		    ch == &sc->tx ? "playback" : "capture", ch->pos);
		return (EIO);
	}
	ch->pos += status->transferred;
	if (ch->pos == ch->buf->bufsize)
		ch->pos = 0;
	sc->pending |= ch->flag;
	intr = sc->intr;
	cookie = sc->arg;
	sc->callbacks++;
	mtx_unlock(&sc->lock);

	/* chn_intr() takes the channel lock, which nests outside ours. */
	intr(cookie);

	mtx_lock(&sc->lock);
	if (--sc->callbacks == 0)
		cv_broadcast(&sc->drain);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3i2s_intr(device_t dev, struct snd_dbuf *play, struct snd_dbuf *rec)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	uint32_t mask;

	mtx_lock(&sc->lock);
	mask = sc->pending;
	sc->pending = 0;
	mtx_unlock(&sc->lock);
	return (mask);
}

static uint32_t
k3i2s_get_ptr(device_t dev, int dir)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	uint32_t pos;

	mtx_lock(&sc->lock);
	pos = k3i2s_channel(sc, dir)->pos;
	mtx_unlock(&sc->lock);
	return (pos);
}

static int
k3i2s_setup_intr(device_t dev, driver_intr_t *intr, void *arg)
{
	struct k3i2s_softc *sc = device_get_softc(dev);

	if (intr == NULL)
		return (EINVAL);
	mtx_lock(&sc->lock);
	if (sc->intr != NULL || sc->configuring) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	sc->intr = intr;
	sc->arg = arg;
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3i2s_teardown_intr(device_t dev)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	int error;

	mtx_lock(&sc->lock);
	if (sc->running != 0 || sc->configuring) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	sc->configuring = true;
	while (sc->callbacks != 0)
		cv_wait(&sc->drain, &sc->lock);
	mtx_unlock(&sc->lock);

	/* Other ports may need to change the shared bit clock. */
	error = hwreset_assert(sc->reset);
	if (error == 0)
		k3i2s_gate(sc);

	mtx_lock(&sc->lock);
	sc->configuring = false;
	if (error != 0) {
		mtx_unlock(&sc->lock);
		return (error);
	}
	sc->intr = NULL;
	sc->arg = NULL;
	sc->tx.buf = NULL;
	sc->rx.buf = NULL;
	sc->rate = 0;
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3i2s_alloc_channel(struct k3i2s_softc *sc, struct k3i2s_channel *ch,
    const char *name, uint32_t flag)
{
	phandle_t node;
	int idx;

	node = ofw_bus_get_node(sc->dev);
	if (ofw_bus_find_string_index(node, "dma-names", name, &idx) != 0)
		return (0);

	ch->sc = sc;
	ch->flag = flag;
	ch->dma = xdma_ofw_get(sc->dev, name);
	if (ch->dma == NULL || ch->dma->data == NULL)
		return (ENXIO);
	ch->xchan = xdma_channel_alloc(ch->dma, 0);
	if (ch->xchan == NULL)
		return (ENXIO);
	if (xdma_setup_intr(ch->xchan, 0, k3i2s_period, ch, NULL) != 0)
		return (ENXIO);
	return (0);
}

static int
k3i2s_free_channel(struct k3i2s_channel *ch)
{

	if (ch->xchan != NULL) {
		if (xdma_channel_free(ch->xchan) != 0)
			return (EBUSY);
		ch->xchan = NULL;
	}
	if (ch->dma != NULL) {
		xdma_put(ch->dma);
		ch->dma = NULL;
	}
	return (0);
}

static int
k3i2s_release(struct k3i2s_softc *sc)
{
	int i;

	if (k3i2s_free_channel(&sc->rx) != 0 ||
	    k3i2s_free_channel(&sc->tx) != 0)
		return (EBUSY);
	if (sc->tag != NULL)
		bus_dma_tag_destroy(sc->tag);
	if (sc->bus_on) {
		hwreset_assert(sc->reset);
		k3i2s_gate(sc);
		clk_disable(sc->clks[K3I2S_BUS]);
	}
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	for (i = 0; i < K3I2S_NCLKS; i++) {
		if (sc->clks[i] != NULL)
			clk_release(sc->clks[i]);
	}
	if (sc->mem != NULL)
		bus_release_resource(sc->dev, sc->mem);
	cv_destroy(&sc->drain);
	mtx_destroy(&sc->lock);
	return (0);
}

static int
k3i2s_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-i2s"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 I2S controller");
	return (BUS_PROBE_DEFAULT);
}

static int
k3i2s_attach(device_t dev)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	phandle_t node;
	int error, i, idx;

	sc->dev = dev;
	node = ofw_bus_get_node(dev);
	mtx_init(&sc->lock, "k3i2s", NULL, MTX_DEF);
	cv_init(&sc->drain, "k3i2s");
	sc->mem = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->mem == NULL ||
	    rman_get_size(sc->mem) < SSRWT + sizeof(uint32_t)) {
		error = ENXIO;
		goto fail;
	}
	for (i = 0; i < K3I2S_NCLKS; i++) {
		/* I2S1 uses its own fractional system clock directly. */
		if (i == K3I2S_DIV && ofw_bus_find_string_index(node,
		    "clock-names", k3i2s_clocks[i], &idx) != 0)
			continue;
		error = clk_get_by_ofw_name(dev, node, k3i2s_clocks[i],
		    &sc->clks[i]);
		if (error != 0)
			goto fail;
	}
	error = hwreset_get_by_ofw_idx(dev, node, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->clks[K3I2S_BUS]);
	if (error != 0)
		goto fail;
	sc->bus_on = true;
	error = hwreset_assert(sc->reset);
	if (error != 0)
		goto fail;
	if (OF_hasprop(node, "pinctrl-0")) {
		error = fdt_pinctrl_configure_by_name(dev, "default");
		if (error != 0)
			goto fail;
	}

	error = bus_dma_tag_create(bus_get_dma_tag(dev), K3I2S_WORD, 0,
	    BUS_SPACE_MAXADDR, BUS_SPACE_MAXADDR, NULL, NULL,
	    K3I2S_BUFFER_SIZE, 1, K3I2S_BUFFER_SIZE, 0, NULL, NULL, &sc->tag);
	if (error != 0)
		goto fail;
	error = k3i2s_alloc_channel(sc, &sc->tx, "tx", AUDIO_DAI_PLAY_INTR);
	if (error == 0)
		error = k3i2s_alloc_channel(sc, &sc->rx, "rx", AUDIO_DAI_REC_INTR);
	if (error != 0)
		goto fail;
	if (sc->tx.xchan == NULL && sc->rx.xchan == NULL) {
		error = ENXIO;
		goto fail;
	}
	OF_device_register_xref(OF_xref_from_node(node), dev);
	return (0);

fail:
	k3i2s_release(sc);
	return (error);
}

static int
k3i2s_detach(device_t dev)
{
	struct k3i2s_softc *sc = device_get_softc(dev);
	int error;

	if (sc->intr != NULL || sc->configuring || sc->running != 0)
		return (EBUSY);
	error = k3i2s_release(sc);
	if (error == 0)
		OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)),
		    NULL);
	return (error);
}

static device_method_t k3i2s_methods[] = {
	DEVMETHOD(device_probe,			k3i2s_probe),
	DEVMETHOD(device_attach,		k3i2s_attach),
	DEVMETHOD(device_detach,		k3i2s_detach),

	DEVMETHOD(audio_dai_init,		k3i2s_init),
	DEVMETHOD(audio_dai_get_caps,		k3i2s_get_caps),
	DEVMETHOD(audio_dai_get_dma,		k3i2s_get_dma),
	DEVMETHOD(audio_dai_prepare_dma,	k3i2s_prepare_dma),
	DEVMETHOD(audio_dai_setup_intr,		k3i2s_setup_intr),
	DEVMETHOD(audio_dai_teardown_intr,	k3i2s_teardown_intr),
	DEVMETHOD(audio_dai_set_sysclk,		k3i2s_set_sysclk),
	DEVMETHOD(audio_dai_set_chanformat,	k3i2s_set_chanformat),
	DEVMETHOD(audio_dai_set_chanspeed,	k3i2s_set_chanspeed),
	DEVMETHOD(audio_dai_get_ptr,		k3i2s_get_ptr),
	DEVMETHOD(audio_dai_trigger,		k3i2s_trigger),
	DEVMETHOD(audio_dai_intr,		k3i2s_intr),

	DEVMETHOD_END
};

static driver_t k3i2s_driver = {
	"k3i2s", k3i2s_methods, sizeof(struct k3i2s_softc)
};

DRIVER_MODULE(k3i2s, simplebus, k3i2s_driver, NULL, NULL);
MODULE_VERSION(k3i2s, 1);
