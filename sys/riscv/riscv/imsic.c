/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Ruslan Bukin <br@bsdpad.com>
 * Copyright (c) 2024 Himanshu Chauhan <hchauhan@thechauhan.dev>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/limits.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/proc.h>
#include <sys/rman.h>
#include <sys/smp.h>
#include <sys/mutex.h>
#include <sys/intr.h>

#include <machine/bus.h>
#include <machine/intr.h>
#include <machine/imsic.h>
#include <machine/smp.h>

#include <dev/fdt/fdt_common.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "pic_if.h"
#include "msi_if.h"

#define	IMSIC_MSI_PPN_SHIFT	12	/* Number of bits to shift for PPN. */
#define	IMSIC_PAGE_SHIFT	12	/* Interrupt file page shift. */

#define	IMSIC_EIDELIVERY	0x70
#define	 EIDELIVERY_EN		(1 << 0)
#define	IMSIC_EITHRESHOLD	0x72
#define	 ITHRESHOLD_DIS		0
#define	IMSIC_EIP(n)		(0x80 + ((n / 64) * 2))
#define	IMSIC_EIE(n)		(0xC0 + ((n / 64) * 2))
#define	IMSIC_BIT(n)		(1UL << ((n) % LONG_BIT))

#define	IMSIC_IPI		1	/* Per-hart supervisor IPI identity */
#define	IMSIC_IPI_PRIORITY	20	/* Prefer IMSIC over ACLINT SSWI. */
#define	IMSIC_MAX_MSI		2048	/* Max MSI ID per core (per spec). */
BITSET_DEFINE(msiset, IMSIC_MAX_MSI);
#define	IMSIC_FILL(p)		BIT_FILL(IMSIC_MAX_MSI, p)
#define	IMSIC_ISEMPTY(p)	BIT_EMPTY(IMSIC_MAX_MSI, p)
#define	IMSIC_FFS(p)		BIT_FFS(IMSIC_MAX_MSI, p)
#define	IMSIC_SET(n, p)		BIT_SET(IMSIC_MAX_MSI, n, p)
#define	IMSIC_CLR(n, p)		BIT_CLR(IMSIC_MAX_MSI, n, p)
#define	IMSIC_LOCK(_sc, _cpu)	mtx_lock_spin(&(_sc)->pcpu_data[_cpu].lock)
#define	IMSIC_UNLOCK(_sc, _cpu)	mtx_unlock_spin(&(_sc)->pcpu_data[_cpu].lock)

#define ISRC_TO_IRQ(_isrc)	((struct imsic_irq *)(_isrc))

struct imsic_msi_config {
	u_int lhxs;		/* Low hart index shift */
	u_int lhxw;		/* Low hart index width */
	u_int hhxs;		/* High hart index shift */
	u_int hhxw;		/* High hart index width */
	vm_paddr_t msi_base;	/* Base address for PPN */
	unsigned long msi_sz;	/* Total MSI region size for all harts */
};

#ifdef SMP
struct smp_action {
	int irq;
};
#endif

struct imsic_irq {
	struct intr_irqsrc isrc;
	device_t pci_dev;
	u_int pci_irq;
	struct imsic_vector vector;
};

struct imsic_pcpu {
#ifdef SMP
	bus_size_t file_offset;
	uint32_t pending_ipis;
#endif
	struct mtx lock;
	struct msiset allocated_msis;
	struct imsic_irq *irqs[IMSIC_MAX_MSI];
	uint16_t aplic_irq[IMSIC_MAX_MSI];
};

struct imsic_softc {
	device_t dev;
	struct intr_pic *pic;
	struct resource *mem_res;
#ifdef SMP
	struct imsic_irq ipi;
	bool ipi_active;
#endif
	struct resource *irq_res;
	void *irq_cookie;
	struct imsic_pcpu *pcpu_data;
	struct imsic_msi_config msi_config;
	cpuset_t target_cpus;
	int nr_parent_irqs;
	int ndev;
};

#ifdef SMP
bool riscv_imsic_ipi;
#endif

static inline void
imsic_csr_write(int reg, uint64_t val)
{

	csr_write(siselect, reg);
	csr_write(sireg, val);
}

static inline uint32_t
riscv_cpu_to_hartid(int cpu)
{

	return (pcpu_find(cpu)->pc_hart);
}

static inline int
riscv_hartid_to_cpu(uint32_t hartid)
{
	int cpu;

	CPU_FOREACH(cpu) {
		if (riscv_cpu_to_hartid(cpu) == hartid)
			return (cpu);
	}

	return (-1);
}

static int
fdt_get_hartid(device_t dev, phandle_t imsic, uint32_t *hartid)
{

	/* Check the interrupt controller layout. */
	if (OF_searchencprop(imsic, "#interrupt-cells", hartid,
	    sizeof(*hartid)) == -1) {
		device_printf(dev,
		    "Could not find #interrupt-cells for phandle %u\n", imsic);
		return (-1);
	}

	/*
	 * The parent of the interrupt-controller is the CPU we are
	 * interested in, so search for its hart ID.
	 */
	if (OF_searchencprop(OF_parent(imsic), "reg", (pcell_t *)hartid,
	    sizeof(*hartid)) == -1) {
		device_printf(dev, "Could not find hartid\n");
		return (-1);
	}

	return (0);
}

static int
imsic_intr(void *arg)
{
	struct imsic_softc *sc;
	struct trapframe *tf;
	struct imsic_irq *irq;
	uint16_t aplic_irq;
	u_long msi;
	int cpu;

	cpu = PCPU_GET(cpuid);

	sc = arg;

	while ((msi = csr_swap(stopei, 0))) {
		msi >>= 16;
		if (msi >= IMSIC_MAX_MSI)
			return (FILTER_STRAY);
#ifdef SMP
		if (msi == IMSIC_IPI && sc->ipi_active) {
			uint32_t pending;
			int bit;

			fence();
			pending = atomic_readandclear_32(
			    &sc->pcpu_data[cpu].pending_ipis);
			while ((bit = ffs(pending)) != 0) {
				pending &= ~(1U << (bit - 1));
				intr_ipi_dispatch(bit - 1);
			}
			continue;
		}
#endif

		aplic_irq = sc->pcpu_data[cpu].aplic_irq[msi];
		if (aplic_irq) {
			intr_child_irq_handler(sc->pic, aplic_irq);
			continue;
		}

		/* This IRQ is handled by IMSIC. */
		irq = sc->pcpu_data[cpu].irqs[msi];
		tf = curthread->td_intr_frame;
		if (irq == NULL || intr_isrc_dispatch(&irq->isrc, tf) != 0) {
			device_printf(sc->dev, "Stray irq %lu detected\n", msi);
			return (FILTER_STRAY);
		}
	}

	return (FILTER_HANDLED);
}

/* Keep the indirect register selection local to this update. */
static inline void
imsic_enable_interrupt(int irq)
{
	register_t s;

	s = intr_disable();
	csr_write(siselect, IMSIC_EIE(irq));
	csr_set(sireg, IMSIC_BIT(irq));
	intr_restore(s);
}

static inline void
imsic_disable_interrupt(int irq)
{
	register_t s;

	s = intr_disable();
	csr_write(siselect, IMSIC_EIE(irq));
	csr_clear(sireg, IMSIC_BIT(irq));
	intr_restore(s);
}

#ifdef SMP
static void
smp_imsic_enable_interrupt(void *arg)
{
	struct smp_action *act;

	act = arg;

	imsic_enable_interrupt(act->irq);
}

static void
smp_imsic_disable_interrupt(void *arg)
{
	struct smp_action *act;

	act = arg;

	imsic_disable_interrupt(act->irq);
}
#endif

static int
imsic_enable_irq(device_t dev, int cpu, int irq)
{
#ifdef SMP
	struct smp_action act;
	cpuset_t cpus;
#endif

	/* The target check and the CSR update must run on the same hart. */
	critical_enter();
	if (cpu == PCPU_GET(cpuid)) {
		imsic_enable_interrupt(irq);
		critical_exit();
		return (0);
	}
	critical_exit();
#ifdef SMP
	CPU_ZERO(&cpus);
	CPU_SET(cpu, &cpus);
	act.irq = irq;
	smp_rendezvous_cpus(cpus, NULL, smp_imsic_enable_interrupt,
	    NULL, &act);
#endif
	return (0);
}

static int
imsic_disable_irq(device_t dev, int cpu, int irq)
{
#ifdef SMP
	struct smp_action act;
	cpuset_t cpus;
#endif

	/* The target check and the CSR update must run on the same hart. */
	critical_enter();
	if (cpu == PCPU_GET(cpuid)) {
		imsic_disable_interrupt(irq);
		critical_exit();
		return (0);
	}
	critical_exit();
#ifdef SMP
	CPU_ZERO(&cpus);
	CPU_SET(cpu, &cpus);
	act.irq = irq;
	smp_rendezvous_cpus(cpus, NULL, smp_imsic_disable_interrupt,
	    NULL, &act);
#endif
	return (0);
}

static int
imsic_nr_parent_irqs(device_t dev)
{
	struct imsic_softc *sc;
	phandle_t node;
	pcell_t *cells;
	uint32_t hartid;
	int error;
	int nintr;
	int cpu;
	int rc, i;

	rc = ENXIO;

	sc = device_get_softc(dev);
	node = ofw_bus_get_node(dev);

	sc->nr_parent_irqs = 0;

	nintr = OF_getencprop_alloc_multi(node, "interrupts-extended",
	    sizeof(uint32_t), (void **)&cells);
	if (nintr > 0 && (nintr & 1) != 0)
		goto fail;
	if (nintr < 0) {
		device_printf(dev, "interrupts-extended property not found.\n");
		goto out;
	}

	CPU_ZERO(&sc->target_cpus);

	for (i = 0; i < nintr; i += 2) {
		if (cells[i + 1] != IRQ_EXTERNAL_SUPERVISOR)
			continue;

		error = fdt_get_hartid(dev, OF_node_from_xref(cells[i]),
		    &hartid);
		if (error != 0) {
			device_printf(dev, "Target hartid not found\n");
			goto fail;
		}

		cpu = riscv_hartid_to_cpu(hartid);
		if (cpu == -1) {
			device_printf(dev, "Invalid cpu for hart %d\n",
			    hartid);
			continue;
		}

#ifdef SMP
		/* The order in interrupts-extended selects the interrupt file. */
		sc->pcpu_data[cpu].file_offset = i / 2;
#endif
		CPU_SET(cpu, &sc->target_cpus);
		sc->nr_parent_irqs += 1;
	}

	rc = 0;

fail:
	OF_prop_free(cells);
out:
	return (rc);
}

static int
imsic_parse_fdt_msi_config(device_t dev)
{
	struct imsic_softc *sc;
	phandle_t node;
	pcell_t *buf;
	ssize_t len;
	int error;

	sc = device_get_softc(dev);
	node = ofw_bus_get_node(dev);

	if ((len = OF_getencprop_alloc(node, "riscv,guest-index-bits",
	    (void **)&buf)) < 0)
		sc->msi_config.lhxs = 0;
	else
		sc->msi_config.lhxs = buf[0];

	OF_prop_free(buf);

	if ((len = OF_getencprop_alloc(node, "riscv,hart-index-bits",
	    (void *)&buf)) < 0) {
		sc->msi_config.lhxw = fls(sc->nr_parent_irqs);
		if ((1UL << sc->msi_config.lhxw) < sc->nr_parent_irqs)
			sc->msi_config.lhxw++;
	} else
		sc->msi_config.lhxw = buf[0];

	OF_prop_free(buf);

	if ((len = OF_getencprop_alloc(node, "riscv,group-index-bits",
	    (void *)&buf)) < 0)
		sc->msi_config.hhxw = 0;
	else
		sc->msi_config.hhxw = buf[0];

	OF_prop_free(buf);

	if ((len = OF_getencprop_alloc(node, "riscv,group-index-shift",
	    (void *)&buf)) < 0)
		sc->msi_config.hhxs = 2 * IMSIC_PAGE_SHIFT;
	else
		sc->msi_config.hhxs = buf[0];

	OF_prop_free(buf);

	if (sc->msi_config.hhxs < (2 * IMSIC_PAGE_SHIFT))
		return (ENXIO);

	/* Now find the MSI base. */
	error = fdt_regsize(node, &sc->msi_config.msi_base,
	    &sc->msi_config.msi_sz);

	return (error);
}

#ifdef SMP
static void
imsic_register_ipi(struct imsic_softc *sc)
{
	struct imsic_pcpu *pc;
	bus_size_t stride;
	int cpu, rid;

	/* A single register range must cover every online supervisor file. */
	if (sc->msi_config.hhxw != 0 || sc->msi_config.lhxs > 6 ||
	    !CPU_EQUAL(&sc->target_cpus, &all_cpus))
		return;
	stride = PAGE_SIZE << sc->msi_config.lhxs;
	rid = 0;
	sc->mem_res = bus_alloc_resource_any(sc->dev, SYS_RES_MEMORY, &rid,
	    RF_ACTIVE);
	if (sc->mem_res == NULL)
		return;
	CPU_FOREACH(cpu) {
		pc = &sc->pcpu_data[cpu];
		if (pc->file_offset >= rman_get_size(sc->mem_res) / stride)
			goto fail;
		pc->file_offset *= stride;
	}
	sc->ipi.vector.id = IMSIC_IPI;
	if (intr_isrc_register(&sc->ipi.isrc, sc->dev, INTR_ISRCF_IPI,
	    "%s,ipi", device_get_nameunit(sc->dev)) != 0)
		goto fail;
	if (intr_ipi_pic_register(sc->dev, IMSIC_IPI_PRIORITY) != 0) {
		intr_isrc_deregister(&sc->ipi.isrc);
		goto fail;
	}
	CPU_FOREACH(cpu)
		IMSIC_CLR(IMSIC_IPI, &sc->pcpu_data[cpu].allocated_msis);
	return;

fail:
	bus_release_resource(sc->dev, SYS_RES_MEMORY, rid, sc->mem_res);
	sc->mem_res = NULL;
}

static int
imsic_ipi_setup(device_t dev, u_int ipi, struct intr_irqsrc **isrcp)
{
	struct imsic_softc *sc = device_get_softc(dev);

	CTASSERT(INTR_IPI_COUNT <= 32);
	*isrcp = &sc->ipi.isrc;
	sc->ipi_active = true;
	riscv_imsic_ipi = true;
	return (0);
}

static void
imsic_ipi_send(device_t dev, struct intr_irqsrc *isrc, cpuset_t cpus,
    u_int ipi)
{
	struct imsic_softc *sc = device_get_softc(dev);
	struct imsic_pcpu *pc;
	int cpu;

	MPASS(isrc == &sc->ipi.isrc && ipi < INTR_IPI_COUNT);
	CPU_FOREACH_ISSET(cpu, &cpus) {
		pc = &sc->pcpu_data[cpu];
		atomic_set_32(&pc->pending_ipis, 1U << ipi);
		/* Publish the pending mask before the SETIPNUM write. */
		fence();
		bus_write_4(sc->mem_res, pc->file_offset, IMSIC_IPI);
	}
}
#endif

static int
imsic_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	if (!ofw_bus_is_compatible(dev, "riscv,imsics"))
		return (ENXIO);

	if (!ofw_bus_has_prop(dev, "msi-controller"))
		return (ENXIO);

	device_set_desc(dev, "Incoming MSI Controller");

	return (BUS_PROBE_DEFAULT);
}

static int
imsic_attach(device_t dev)
{
	struct imsic_softc *sc;
	phandle_t node;
	phandle_t xref;
	int i, irq, error, rid;
	u_int id;
	phandle_t iparent;
	pcell_t cell, num_ids;
	device_t root_dev;
	phandle_t root_node;

	sc = device_get_softc(dev);
	node = ofw_bus_get_node(dev);
	sc->dev = dev;

	sc->pcpu_data = mallocarray(mp_maxid + 1, sizeof(struct imsic_pcpu),
	    M_DEVBUF, M_WAITOK | M_ZERO);

	if (imsic_nr_parent_irqs(dev)) {
		device_printf(dev, "Could not parse DTS.\n");
		return (ENXIO);
	}

	error = imsic_parse_fdt_msi_config(dev);
	if (error) {
		device_printf(dev, "Could not read config.\n");
		return (ENXIO);
	}

	/*
	 * Enable interrupt delivery by interrupt file. APLIC will forward the
	 * interrupts to IMSIC as MSI writes.
	 */
	imsic_csr_write(IMSIC_EIDELIVERY, EIDELIVERY_EN);

	/* Receive all interrupts */
	imsic_csr_write(IMSIC_EITHRESHOLD, ITHRESHOLD_DIS);

	/* Only IDs advertised by the interrupt controller are usable. */
	if (OF_getencprop(node, "riscv,num-ids", &num_ids, sizeof(num_ids)) !=
	    sizeof(num_ids))
		num_ids = IMSIC_MAX_MSI - 1;

	CPU_FOREACH(i) {
		mtx_init(&sc->pcpu_data[i].lock, "imsic-pcpu-lock",
		    NULL, MTX_SPIN);
		IMSIC_FILL(&sc->pcpu_data[i].allocated_msis);
		/* MSI ID 0 is not a valid MSI. */
		IMSIC_CLR(0, &sc->pcpu_data[i].allocated_msis);
		for (id = IMSIC_MAX_MSI - 1; id > num_ids; id--)
			IMSIC_CLR(id, &sc->pcpu_data[i].allocated_msis);
	}

	xref = OF_xref_from_node(node);
	sc->pic = intr_pic_register(dev, xref);
	if (sc->pic == NULL) {
		device_printf(dev, "PIC registration unsuccessful\n");
		return (ENXIO);
	}
	intr_msi_register(dev, xref);

	/* Find our parent interrupt controller. */
	root_dev = device_get_parent(dev);
	root_node = ofw_bus_get_node(root_dev);
	iparent = OF_xref_from_node(root_node);
	cell = IRQ_EXTERNAL_SUPERVISOR;
	irq = ofw_bus_map_intr(dev, iparent, 1, &cell);
	error = bus_set_resource(dev, SYS_RES_IRQ, 0, irq, 1);
	if (error != 0) {
		device_printf(dev, "Unable to register IRQ resource\n");
		return (ENXIO);
	}

	rid = 0;
	sc->irq_res = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid,
	    RF_ACTIVE | RF_SHAREABLE);
	if (sc->irq_res == NULL) {
		device_printf(dev, "Unable to alloc IRQ resource\n");
		return (ENXIO);
	}

	/* Setup IRQ handler. */
	error = bus_setup_intr(dev, sc->irq_res, INTR_TYPE_CLK | INTR_MPSAFE,
	    imsic_intr, NULL, sc, &sc->irq_cookie);
	if (error != 0) {
		device_printf(dev, "Unable to setup IRQ resource\n");
		return (ENXIO);
	}

#ifdef SMP
	if (ofw_bus_is_compatible(dev, "spacemit,k3-imsics"))
		imsic_register_ipi(sc);
#endif
	OF_device_register_xref(xref, dev);

	return (0);
}

static int
imsic_find_msi(device_t dev, int cpu, int *msi)
{
	struct imsic_softc *sc;

	sc = device_get_softc(dev);

	IMSIC_LOCK(sc, cpu);
	if (IMSIC_ISEMPTY(&sc->pcpu_data[cpu].allocated_msis)) {
		/* No MSIs left to allocate. */
		IMSIC_UNLOCK(sc, cpu);
		return (ESRCH);
	}
	/* Find free MSI (first bit set). */
	*msi = IMSIC_FFS(&sc->pcpu_data[cpu].allocated_msis) - 1;
	/* Clear the bit to mark as allocated. */
	IMSIC_CLR(*msi, &sc->pcpu_data[cpu].allocated_msis);
	IMSIC_UNLOCK(sc, cpu);

	return (0);
}

static void
imsic_free_msi(struct imsic_softc *sc, int cpu, int msi)
{

	IMSIC_LOCK(sc, cpu);
	sc->pcpu_data[cpu].irqs[msi] = NULL;
	sc->pcpu_data[cpu].aplic_irq[msi] = 0;
	IMSIC_SET(msi, &sc->pcpu_data[cpu].allocated_msis);
	IMSIC_UNLOCK(sc, cpu);
}

int
imsic_reserve_aplic_msi(device_t dev, int cpu, int aplic_irq,
    struct imsic_vector *vector)
{
	struct imsic_softc *sc;
	int error, m;

	sc = device_get_softc(dev);
	if (!CPU_ISSET(cpu, &sc->target_cpus))
		return (EINVAL);
#ifdef SMP
	if (!smp_started && cpu != PCPU_GET(cpuid))
		return (EBUSY);
#endif
	error = imsic_find_msi(dev, cpu, &m);
	if (error != 0)
		return (error);

	vector->cpu = cpu;
	vector->id = m;
	sc->pcpu_data[cpu].aplic_irq[m] = aplic_irq;

	return (0);
}

static int
imsic_alloc_msi(device_t dev, device_t pci_dev, int cpu,
    struct intr_irqsrc **isrc)
{
	struct imsic_softc *sc;
	struct imsic_irq *irq;
	const char *name;
	int error;
	int m;

	sc = device_get_softc(dev);

	error = imsic_find_msi(dev, cpu, &m);
	if (error != 0)
		return (error);

	irq = malloc(sizeof(*irq), M_DEVBUF, M_ZERO | M_WAITOK);
	irq->pci_dev = pci_dev;
	irq->vector.id = m;
	irq->vector.cpu = cpu;

	/* Only independently programmable messages may change CPUs. */
	name = device_get_nameunit(dev);
	error = intr_isrc_register(&irq->isrc, sc->dev,
	    pci_dev == NULL ? INTR_ISRCF_PPI : 0, "%s,%d", name, m);
	if (error != 0) {
		imsic_free_msi(sc, cpu, m);
		free(irq, M_DEVBUF);
		return (error);
	}

	sc->pcpu_data[cpu].irqs[m] = irq;
	if (isrc != NULL)
		*isrc = &irq->isrc;

	return (0);
}

static void
imsic_release_msi(device_t dev, struct imsic_irq *src)
{
	struct imsic_softc *sc;
	struct imsic_irq *irq;
	int error;
	int cpu;
	int m;

	sc = device_get_softc(dev);
	cpu = src->vector.cpu;
	m = src->vector.id;

	irq = sc->pcpu_data[cpu].irqs[m];

	error = intr_isrc_deregister(&irq->isrc);
	if (error) {
		device_printf(dev, "could not deregister irq\n");
		return;
	}

	imsic_free_msi(sc, cpu, m);
	free(irq, M_DEVBUF);
}

static void
imsic_pic_disable_intr(device_t dev, struct intr_irqsrc *isrc)
{
	struct imsic_irq *src;

	src = ISRC_TO_IRQ(isrc);

	imsic_disable_irq(dev, src->vector.cpu, src->vector.id);
}

static void
imsic_pic_enable_intr(device_t dev, struct intr_irqsrc *isrc)
{
	struct imsic_irq *src;

	src = ISRC_TO_IRQ(isrc);
	imsic_enable_irq(dev, src->vector.cpu, src->vector.id);
}

/*
 * STOPEI has already claimed the edge.  Keep the MSI enabled while the
 * interrupt thread runs so that the next edge can schedule it again.
 * Wired sources are handled by the child interrupt controller.
 */
static void
imsic_pic_eoi(device_t dev, struct intr_irqsrc *isrc)
{

}

struct imsic_move {
	struct imsic_vector old;
	struct imsic_vector target;
	bool pending;
};

static void
imsic_move_disable(void *arg)
{
	struct imsic_move *move = arg;
	register_t s;
	u_long mask;

	if (PCPU_GET(cpuid) != move->old.cpu)
		return;
	s = intr_disable();
	imsic_disable_interrupt(move->old.id);
	mask = IMSIC_BIT(move->old.id);
	csr_write(siselect, IMSIC_EIP(move->old.id));
	move->pending = (csr_read(sireg) & mask) != 0;
	if (move->pending)
		csr_clear(sireg, mask);
	atomic_thread_fence_rel();
	intr_restore(s);
}

void
imsic_release_aplic_msi(device_t dev, struct imsic_vector vector)
{
	struct imsic_move move = { .old = vector };
	cpuset_t cpus;

	/* Discard any pending edge after the APLIC source is inactive. */
	fence();
	CPU_SETOF(vector.cpu, &cpus);
	smp_rendezvous_cpus(cpus, NULL, imsic_move_disable, NULL, &move);
	imsic_free_msi(device_get_softc(dev), vector.cpu, vector.id);
}

#ifdef SMP
static void
imsic_move_enable(void *arg)
{
	struct imsic_move *move = arg;
	register_t s;

	if (PCPU_GET(cpuid) != move->target.cpu)
		return;
	s = intr_disable();
	atomic_thread_fence_acq();
	if (move->pending) {
		csr_write(siselect, IMSIC_EIP(move->target.id));
		csr_set(sireg, IMSIC_BIT(move->target.id));
	}
	imsic_enable_interrupt(move->target.id);
	intr_restore(s);
}

static int
imsic_pic_setup_intr(device_t dev, struct intr_irqsrc *isrc,
    struct resource *res, struct intr_map_data *data)
{
	struct imsic_irq *irq = ISRC_TO_IRQ(isrc);

	if (isrc->isrc_handlers == 0) {
		/* PCI remaps the resource IRQ, not the INTRNG source ID. */
		irq->pci_irq = rman_get_start(res);
		CPU_SETOF(irq->vector.cpu, &isrc->isrc_cpu);
	}
	return (0);
}

static int
imsic_pic_bind_intr(device_t dev, struct intr_irqsrc *isrc)
{
	struct imsic_softc *sc = device_get_softc(dev);
	struct imsic_irq *irq = ISRC_TO_IRQ(isrc);
	struct imsic_vector old, target;
	int cpu, error;

	old = irq->vector;
	if (CPU_EMPTY(&isrc->isrc_cpu))
		CPU_SETOF(old.cpu, &isrc->isrc_cpu);
	cpu = CPU_FFS(&isrc->isrc_cpu) - 1;
	if (cpu == old.cpu)
		return (0);
	if (irq->pci_dev == NULL)
		return (EOPNOTSUPP);
	if (!smp_started)
		return (EBUSY);
	if (!CPU_ISSET(cpu, &sc->target_cpus))
		return (EINVAL);

	target.cpu = cpu;
	error = imsic_find_msi(dev, cpu, &target.id);
	if (error != 0)
		return (error);

	/* PCI calls back into imsic_msi_map_msi() for the new message. */
	irq->vector = target;
	error = BUS_REMAP_INTR(device_get_parent(irq->pci_dev),
	    irq->pci_dev, irq->pci_irq);
	if (error != 0) {
		irq->vector = old;
		imsic_free_msi(sc, cpu, target.id);
		return (error);
	}

	sc->pcpu_data[cpu].irqs[target.id] = irq;
	imsic_activate_msi(dev, old, target);
	return (0);
}

static void
imsic_pic_init_secondary(device_t dev, uint32_t rootnum)
{
	struct imsic_softc *sc = device_get_softc(dev);

	/*
	 * Enable interrupt delivery by interrupt file. APLIC will forward the
	 * interrupts to IMSIC as MSI writes.
	 */
	imsic_csr_write(IMSIC_EIDELIVERY, EIDELIVERY_EN);

	/* Receive all interrupts */
	imsic_csr_write(IMSIC_EITHRESHOLD, ITHRESHOLD_DIS);
	if (sc->ipi_active)
		imsic_enable_interrupt(IMSIC_IPI);
}
#endif

/*
 * The APLIC or PCI device now targets a reserved, disabled identity.
 * Transfer any edge still pending in the old file before releasing it.
 */
void
imsic_activate_msi(device_t dev, struct imsic_vector old,
    struct imsic_vector target)
{
#ifdef SMP
	struct imsic_move move;
	cpuset_t cpus;
#endif

	fence();
#ifdef SMP
	if (old.id != 0) {
		MPASS(old.cpu != target.cpu);
		move.old = old;
		move.target = target;
		CPU_SETOF(old.cpu, &cpus);
		CPU_SET(target.cpu, &cpus);
		smp_rendezvous_cpus(cpus, imsic_move_disable,
		    imsic_move_enable, NULL, &move);
		imsic_free_msi(device_get_softc(dev), old.cpu, old.id);
		return;
	}
#endif
	imsic_enable_irq(dev, target.cpu, target.id);
}

static int
imsic_msi_alloc_msi(device_t dev, device_t child, int count, int maxcount,
    device_t *pic, struct intr_irqsrc **isrc)
{
	struct imsic_irq *src;
	int error;
	int cpu;
	int i;
	int j;

	cpu = PCPU_GET(cpuid);

	for (i = 0; i < count; i++) {
		error = imsic_alloc_msi(dev, count == 1 ? child : NULL, cpu,
		    &isrc[i]);
		if (error) {
			for (j = 0; j < i; j++) {
				src = ISRC_TO_IRQ(isrc[j]);
				imsic_release_msi(dev, src);
			}
			return (error);
		}
	}

	return (0);
}

static int
imsic_msi_release_msi(device_t dev, device_t child, int count,
    struct intr_irqsrc **isrc)
{
	struct imsic_irq *src;
	int i;

	for (i = 0; i < count; i++) {
		src = ISRC_TO_IRQ(isrc[i]);
		imsic_release_msi(dev, src);
	}

	return (0);
}

static int
imsic_msi_alloc_msix(device_t dev, device_t child, device_t *pic,
    struct intr_irqsrc **isrc)
{
	int error;
	int cpu;

	cpu = PCPU_GET(cpuid);

	error = imsic_alloc_msi(dev, child, cpu, isrc);
	if (error)
		return (error);

	return (0);
}

static int
imsic_msi_release_msix(device_t dev, device_t child, struct intr_irqsrc *isrc)
{
	struct imsic_irq *src;

	src = ISRC_TO_IRQ(isrc);

	imsic_release_msi(dev, src);

	return (0);
}

static int
imsic_msi_map_msi(device_t dev, device_t child, struct intr_irqsrc *isrc,
    uint64_t *addr, uint32_t *data)
{
	struct imsic_softc *sc;
	struct imsic_irq *irq;
	vm_paddr_t msi_addr;
	uint32_t hartid;

	sc = device_get_softc(dev);
	irq = (struct imsic_irq *)isrc;
	hartid = riscv_cpu_to_hartid(irq->vector.cpu);

	msi_addr = (sc->msi_config.msi_base >> IMSIC_MSI_PPN_SHIFT);
	msi_addr |= ((hartid & ((1 << sc->msi_config.lhxw) - 1))
	    << sc->msi_config.lhxs);
	msi_addr |= (((hartid >> sc->msi_config.lhxw) &
	    ((1 << sc->msi_config.hhxw) - 1)) << sc->msi_config.hhxs);
	msi_addr <<= IMSIC_MSI_PPN_SHIFT;

	*addr = msi_addr;
	*data = irq->vector.id;

	return (0);
}

static device_method_t imsic_methods[] = {
	DEVMETHOD(device_probe,		imsic_probe),
	DEVMETHOD(device_attach,	imsic_attach),

	DEVMETHOD(pic_disable_intr,	imsic_pic_disable_intr),
	DEVMETHOD(pic_enable_intr,	imsic_pic_enable_intr),
	DEVMETHOD(pic_pre_ithread,	imsic_pic_eoi),
	DEVMETHOD(pic_post_ithread,	imsic_pic_eoi),
	DEVMETHOD(pic_post_filter,	imsic_pic_eoi),
#ifdef SMP
	DEVMETHOD(pic_setup_intr,	imsic_pic_setup_intr),
	DEVMETHOD(pic_bind_intr,	imsic_pic_bind_intr),
	DEVMETHOD(pic_ipi_send,		imsic_ipi_send),
	DEVMETHOD(pic_ipi_setup,		imsic_ipi_setup),
	DEVMETHOD(pic_init_secondary,	imsic_pic_init_secondary),
#endif

	/* MSI/MSI-X */
	DEVMETHOD(msi_alloc_msi,	imsic_msi_alloc_msi),
	DEVMETHOD(msi_release_msi,	imsic_msi_release_msi),
	DEVMETHOD(msi_alloc_msix,	imsic_msi_alloc_msix),
	DEVMETHOD(msi_release_msix,	imsic_msi_release_msix),
	DEVMETHOD(msi_map_msi,		imsic_msi_map_msi),

	DEVMETHOD_END
};

DEFINE_CLASS_0(imsic, imsic_driver, imsic_methods, sizeof(struct imsic_softc));
EARLY_DRIVER_MODULE(imsic, intc, imsic_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_EARLY);
