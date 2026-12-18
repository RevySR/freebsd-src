/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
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

/*
 * ACLINT supervisor software interrupt device (SSWI), from the RISC-V ACLINT
 * draft specification.  Each hart has a 32-bit register that raises its
 * supervisor software interrupt when written with 1, which lets the kernel
 * send IPIs without an SBI call.  The register of the hart in the nth
 * interrupts-extended entry is at offset 4 * n, or at the index that
 * riscv,hart-indexes gives for it.
 *
 * A system may have several SSWI devices, each for a group of harts.  They
 * fill in one table of per-CPU registers, and the device that completes it
 * registers as an IPI source.  The vendor variants have the same register
 * interface.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/cpuset.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/pcpu.h>
#include <sys/rman.h>
#include <sys/smp.h>

#include <machine/bus.h>
#include <machine/intr.h>
#include <machine/sbi.h>
#include <machine/smp.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include "pic_if.h"

/* Above sbi_ipi, which registers with priority 0. */
#define	ACLINT_SSWI_IPI_PRIORITY	10

#define	SSWI_WFI	(1u << 31)
CTASSERT(INTR_IPI_COUNT <= 31);

struct aclint_sswi_softc {
	device_t		dev;
	struct resource		*mem_res;
	struct resource		*irq_res;
	void			*ih;
};

/* Shared by all SSWI devices. */
static struct {
	struct resource		*res[MAXCPU];
	bus_size_t		reg[MAXCPU];
	uint32_t		pending_ipis[MAXCPU];
	struct intr_irqsrc	isrc;
	device_t		ipi_dev;
	bool			active;
} aclint_sswi;

static struct ofw_compat_data compat_data[] = {
	{ "riscv,aclint-sswi",		1 },	/* Draft specification */
	{ "mips,p8700-aclint-sswi",	1 },
	{ "nuclei,ux900-aclint-sswi",	1 },
	{ "spacemit,k3-aclint-sswi",	1 },
	{ "thead,c900-aclint-sswi",	1 },
	{ NULL,				0 }
};

static int
aclint_sswi_hartid_to_cpu(int hartid)
{
	int i;

	CPU_FOREACH(i) {
		if (pcpu_find(i)->pc_hart == hartid)
			return (i);
	}

	return (-1);
}

/*
 * The idle loop runs with interrupts disabled.  If the sender has already
 * posted an IPI, skip WFI.  Otherwise mark the hart idle in the same word
 * so a subsequent sender can wake it through SBI.
 */
static void
aclint_sswi_idle(void)
{
	uint32_t *pending;

	pending = &aclint_sswi.pending_ipis[PCPU_GET(cpuid)];
	if (!atomic_cmpset_32(pending, 0, SSWI_WFI))
		return;
	riscv_wfi();
	atomic_clear_32(pending, SSWI_WFI);
}

static void
aclint_sswi_pic_ipi_send(device_t dev, struct intr_irqsrc *isrc,
    cpuset_t cpus, u_int ipi)
{
	uint32_t *pending;
	u_long mask;
	u_int cpu;

	KASSERT(isrc == &aclint_sswi.isrc, ("%s: not the IPI isrc", __func__));
	KASSERT(ipi < INTR_IPI_COUNT,
	    ("%s: not a valid IPI: %u", __func__, ipi));

	mask = 0;

	/* Publish the IPI data before setting any pending bits. */
	atomic_thread_fence_rel();
	CPU_FOREACH_ISSET(cpu, &cpus) {
		pending = &aclint_sswi.pending_ipis[cpu];
		if (atomic_testandset_32(pending, ipi))
			continue;
		/* Order the pending bit before the wakeup. */
		mb();
		if ((atomic_load_32(pending) & SSWI_WFI) != 0)
			mask |= 1ul << pcpu_find(cpu)->pc_hart;
		else
			bus_write_4(aclint_sswi.res[cpu],
			    aclint_sswi.reg[cpu], 1);
	}
	if (mask != 0)
		sbi_send_ipi(&mask);
}

static int
aclint_sswi_pic_ipi_setup(device_t dev, u_int ipi, struct intr_irqsrc **isrcp)
{
	struct pcpu *pc;
	int cpu;

	KASSERT(ipi < INTR_IPI_COUNT,
	    ("%s: not a valid IPI: %u", __func__, ipi));

	/*
	 * Install the idle interlock only when SSWI was selected.  The
	 * SBI send interface uses a single hart mask based at hart 0.
	 */
	if (!aclint_sswi.active) {
		aclint_sswi.active = true;
		CPU_FOREACH(cpu) {
			pc = pcpu_find(cpu);
			if (pc->pc_mvendorid == MVENDORID_SPACEMIT &&
			    pc->pc_marchid == MARCHID_SPACEMIT_A100 &&
			    pc->pc_hart < sizeof(u_long) * NBBY)
				pc->pc_idle_wfi = aclint_sswi_idle;
		}
	}
	*isrcp = &aclint_sswi.isrc;

	return (0);
}

static int
aclint_sswi_intr(void *arg __unused)
{
	uint32_t ipi_bitmap;
	u_int cpu, ipi;
	int bit;

	if (!aclint_sswi.active)
		return (FILTER_STRAY);
	cpu = PCPU_GET(cpuid);

	/* Clear SSIP and the device before consuming the pending bits. */
	csr_clear(sip, SIP_SSIP);
	mb();
	bus_write_4(aclint_sswi.res[cpu], aclint_sswi.reg[cpu], 0);
	mb();

	ipi_bitmap = atomic_readandclear_32(&aclint_sswi.pending_ipis[cpu]);
	atomic_thread_fence_acq();
	ipi_bitmap &= ~SSWI_WFI;
	while ((bit = ffs(ipi_bitmap))) {
		ipi = bit - 1;
		ipi_bitmap &= ~(1u << ipi);
		intr_ipi_dispatch(ipi);
	}

	return (FILTER_HANDLED);
}

/* Enter the register of each CPU of this device in the shared table. */
static int
aclint_sswi_parse(struct aclint_sswi_softc *sc, phandle_t node)
{
	struct resource *res[MAXCPU];
	bus_size_t reg[MAXCPU];
	pcell_t *cells, *indexes;
	phandle_t intc;
	pcell_t hart;
	int cpu, error, i, j, nindexes, nintr;

	nintr = OF_getencprop_alloc_multi(node, "interrupts-extended",
	    sizeof(*cells), (void **)&cells);
	if (nintr <= 0 || (nintr & 1) != 0) {
		device_printf(sc->dev, "invalid interrupts-extended\n");
		OF_prop_free(cells);
		return (ENXIO);
	}
	nindexes = OF_getencprop_alloc_multi(node, "riscv,hart-indexes",
	    sizeof(*indexes), (void **)&indexes);
	if (nindexes != nintr / 2 && OF_hasprop(node, "riscv,hart-indexes")) {
		device_printf(sc->dev,
		    "riscv,hart-indexes does not match interrupts-extended\n");
		OF_prop_free(indexes);
		OF_prop_free(cells);
		return (ENXIO);
	}

	memset(res, 0, sizeof(res));
	error = 0;
	for (i = 0; i < nintr / 2; i++) {
		if (cells[2 * i + 1] != IRQ_SOFTWARE_SUPERVISOR) {
			device_printf(sc->dev, "context %d is not a "
			    "supervisor software interrupt\n", i);
			error = ENXIO;
			break;
		}
		intc = OF_node_from_xref(cells[2 * i]);
		if (OF_getencprop(OF_parent(intc), "reg", &hart,
		    sizeof(hart)) <= 0) {
			device_printf(sc->dev, "no hart ID for context %d\n",
			    i);
			error = ENXIO;
			break;
		}
		cpu = aclint_sswi_hartid_to_cpu(hart);
		if (cpu < 0)
			continue;	/* Hart not used by the kernel */
		if (aclint_sswi.res[cpu] != NULL || res[cpu] != NULL) {
			device_printf(sc->dev, "CPU %d already has an SSWI\n",
			    cpu);
			error = ENXIO;
			break;
		}
		if (indexes != NULL) {
			for (j = 0; j < i; j++) {
				if (indexes[j] == indexes[i])
					break;
			}
			if (j != i) {
				device_printf(sc->dev,
				    "duplicate SSWI index %u\n", indexes[i]);
				error = ENXIO;
				break;
			}
		}
		reg[cpu] = 4 * (bus_size_t)(indexes != NULL ? indexes[i] : i);
		if (reg[cpu] + 4 > rman_get_size(sc->mem_res)) {
			device_printf(sc->dev, "context %d is out of range\n",
			    i);
			error = ENXIO;
			break;
		}
		res[cpu] = sc->mem_res;
	}
	OF_prop_free(indexes);
	OF_prop_free(cells);
	if (error != 0)
		return (error);

	for (cpu = 0; cpu < MAXCPU; cpu++) {
		if (res[cpu] != NULL) {
			aclint_sswi.reg[cpu] = reg[cpu];
			aclint_sswi.res[cpu] = res[cpu];
		}
	}
	return (0);
}

/* Register as an IPI source once every CPU has a register. */
static int
aclint_sswi_setup_ipi(struct aclint_sswi_softc *sc)
{
	phandle_t iparent;
	pcell_t cell;
	int error, irq;

	error = intr_isrc_register(&aclint_sswi.isrc, sc->dev, INTR_ISRCF_IPI,
	    "%s,ipi", device_get_nameunit(sc->dev));
	if (error != 0) {
		device_printf(sc->dev, "cannot register interrupt: %d\n",
		    error);
		return (error);
	}

	/* The supervisor software interrupt of the local hart. */
	iparent = OF_xref_from_node(ofw_bus_get_node(
	    intr_irq_root_device(INTR_ROOT_IRQ)));
	cell = IRQ_SOFTWARE_SUPERVISOR;
	irq = ofw_bus_map_intr(sc->dev, iparent, 1, &cell);
	/* Leave the interrupt resources from interrupts-extended intact. */
	sc->irq_res = bus_alloc_resource(sc->dev, SYS_RES_IRQ, 0, irq, irq, 1,
	    RF_ACTIVE | RF_SHAREABLE);
	if (sc->irq_res == NULL) {
		device_printf(sc->dev, "cannot allocate the IRQ\n");
		error = ENXIO;
		goto unmap;
	}
	error = bus_setup_intr(sc->dev, sc->irq_res, INTR_TYPE_CLK,
	    aclint_sswi_intr, NULL, NULL, &sc->ih);
	if (error != 0) {
		device_printf(sc->dev, "cannot set up the IRQ\n");
		goto release;
	}

	error = intr_ipi_pic_register(sc->dev, ACLINT_SSWI_IPI_PRIORITY);
	if (error != 0) {
		device_printf(sc->dev, "cannot register as IPI source: %d\n",
		    error);
		goto teardown;
	}
	aclint_sswi.ipi_dev = sc->dev;
	return (0);

teardown:
	bus_teardown_intr(sc->dev, sc->irq_res, sc->ih);
release:
	bus_release_resource(sc->dev, sc->irq_res);
unmap:
	intr_unmap_irq(irq);
	intr_isrc_deregister(&aclint_sswi.isrc);
	return (error);
}

static int
aclint_sswi_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);

	device_set_desc(dev, "RISC-V ACLINT SSWI");
	return (BUS_PROBE_DEFAULT);
}

static int
aclint_sswi_attach(device_t dev)
{
	struct aclint_sswi_softc *sc;
	int cpu, error, rid;

	sc = device_get_softc(dev);
	sc->dev = dev;

	rid = 0;
	sc->mem_res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid,
	    RF_ACTIVE);
	if (sc->mem_res == NULL) {
		device_printf(dev, "cannot map registers\n");
		return (ENXIO);
	}

	error = aclint_sswi_parse(sc, ofw_bus_get_node(dev));
	if (error != 0) {
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->mem_res);
		return (error);
	}

	CPU_FOREACH(cpu) {
		if (aclint_sswi.res[cpu] == NULL)
			return (0);	/* Another SSWI covers the rest. */
	}
	if (aclint_sswi.ipi_dev == NULL) {
		error = aclint_sswi_setup_ipi(sc);
		if (error != 0)
			device_printf(dev, "SSWI unavailable for IPIs\n");
	}
	/* The registers are in the shared table now; keep them mapped. */
	return (0);
}

static device_method_t aclint_sswi_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,		aclint_sswi_probe),
	DEVMETHOD(device_attach,	aclint_sswi_attach),

	/* Interrupt controller interface */
	DEVMETHOD(pic_ipi_send,		aclint_sswi_pic_ipi_send),
	DEVMETHOD(pic_ipi_setup,	aclint_sswi_pic_ipi_setup),

	DEVMETHOD_END
};

static driver_t aclint_sswi_driver = {
	"aclint_sswi",
	aclint_sswi_methods,
	sizeof(struct aclint_sswi_softc),
};

/* After the local interrupt controller and sbi_ipi, before the APs start. */
EARLY_DRIVER_MODULE(aclint_sswi, simplebus, aclint_sswi_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_MIDDLE);
