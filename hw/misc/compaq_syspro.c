/*
 * Virtual Silicon: Compaq SystemPro (AMP) & SystemPro/XL / ProLiant TriFlex (SMP)
 *
 * Emulates both generations of Compaq's proprietary EISA multiprocessor silicon
 * validated directly against unmodified Windows NT 4.0 SP6a HALSP.DLL and Compaq
 * SCU hardware definitions (!CPQ0101.CFG, !CPQ1501.CFG, !CPQ1509.CFG, !CPQ5000.CFG):
 *
 *   mode=amp (SysProType=1, 1989 Compaq SystemPro AMP, 2 CPUs):
 *     - Slot 0  (0x0C80..0x0C84): EISA ID "CPQ0101" (0x0E, 0x11, 0x01, 0x01, 0x01)
 *     - Slot 15 (0xFC80..0xFC84): EISA ID "CPQ5900" (0x0E, 0x11, 0x59, 0x00, 0x01)
 *     - Processor Control Ports 0x0C6A (P1) and 0xFC6A (P2):
 *         bit 0 (0x01): RESET/WAKE release
 *         bit 2 (0x04): CACHEON / active
 *         bit 3 (0x08): SLEEP (1 = held asleep, 0 = running)
 *         bit 6 (0x40): PINT (Processor Interrupt / IPI)
 *         bit 7 (0x80): WHOAMI / reset status
 *     - 0xFC68: P2 IPI Interrupt Vector register (programmed to 0x3D by HALSP)
 *     - Asymmetric I/O: P1 owns 8259A PIC + PIT; P2 receives vector [0xFC68]
 *       directly on 0xFC6A bit 6 and signals P1 via ISA IRQ 13 on 0x0C6A bit 6.
 *
 *   mode=smp (SysProType=2, 1992 SystemPro/XL & 1993 ProLiant 4000 TriFlex SMP, 2..4 CPUs):
 *     - Slot 0  (0x0C80..0x0C84): "CPQ1501" (<=2 CPUs) or "CPQ1509" (3..4 CPUs)
 *     - 0x0C67: TriFlex Mode Control (0x20 enables TriFlex SMP mode)
 *     - 0x0C74..0x0C77 + 0x0C71: TriFlex CPU Index / Presence / Remote-CPU I/O Proxy
 *         * 8-bit out 0x0C74 = select target CPU slot (0..7)
 *         * in/out 0x0C71    = CPU presence (<8 if present, 0xFF if absent) & logical ID
 *         * 16-bit out 0x0C75 = select target port; in 0x0C77 = proxy read from target CPU
 *         * 32-bit out 0x0C74 = (data8 << 24) | (port16 << 8) | target_cpu8
 *           (port 0x0C6A data 0x26 wakes target AP at warm-reset 0040:0067;
 *            ports 0x40/0x42/0x43/0x61 proxy to CPU 0's PIT/speaker)
 *     - 0x0CB0..0x0CCE + 0x0CD0: TriFlex Distributed Interrupt Controller
 *         * 0x0CC9 (0x2A), 0x0CB0..0x0CCE (per-IRQ routing), 0x0CC8 (local IPI ack)
 *         * 0x0CD0: 32-bit write (irq << 24) | cpu_mask triggers IRQ 13 (0x3D) on target CPUs
 *     - Per-CPU Local 8259A PIC (0x20/0x21, 0xA0/0xA1) and Local PIT (0x40..0x43) for APs:
 *         * CPU 0 passes through to QEMU's native ISA PIC and PIT
 *         * APs 1..N-1 each have private 8259A IMR/IRR/ISR + 10ms local clock timer (IRQ 0 -> 0x30)
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i386/apic_internal.h"
#include "hw/isa/isa.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "target/i386/cpu.h"

#define TYPE_COMPAQ_SYSPRO "compaq-syspro"
OBJECT_DECLARE_SIMPLE_TYPE(CompaqSysproState, COMPAQ_SYSPRO)

#define SYSPRO_MAX_CPUS 8

typedef struct SysproLocalPic {
    uint16_t imr;           /* bit 0..7 master, 8..15 slave (1 = masked) */
    uint16_t irr;           /* pending IRQs */
    uint16_t isr;           /* in-service IRQs */
    uint8_t base_master;    /* ICW2 master vector base (default 0x30) */
    uint8_t base_slave;     /* ICW2 slave vector base (default 0x38) */
    uint8_t icw_step_m;
    uint8_t icw_step_s;
    bool read_isr_m;
    bool read_isr_s;
    uint16_t pit_reload;
    uint8_t pit_latch_state;
    uint16_t pit_latch_val;
    int64_t pit_load_ns;
    bool pit_active;
    QEMUTimer *pit_timer;
    struct CompaqSysproState *owner;
    unsigned cpu_idx;
} SysproLocalPic;

struct CompaqSysproState {
    ISADevice parent_obj;

    /* Configuration properties */
    char *mode_str;         /* "amp" or "smp" */
    char *model_str;        /* optional: "systempro", "systempro-xl", "proliant-2000", "proliant-4000", "proliant-4500" */
    bool is_smp;            /* false = AMP (Type 1), true = TriFlex SMP (Type 2) */
    uint8_t num_cpus;       /* 2 (AMP) or 2..4 (TriFlex SMP) */
    uint8_t eisa_id2;       /* 0x01 (AMP) or 0x15 (CPQ15xx TriFlex) */
    uint8_t eisa_id3;       /* 0x01=SystemPro/XL, 0x09=ProLiant 4000, 0x19=ProLiant 2000, 0x29=ProLiant 4500 */
    const char *model_name;

    /* EISA IDs & AMP processor control ports */
    MemoryRegion eisa_slot0_io;    /* 0x0C80..0x0C84 */
    MemoryRegion eisa_slot15_io;   /* 0xFC80..0xFC84 */
    MemoryRegion p1_ctrl_io;       /* 0x0C6A */
    MemoryRegion p2_ctrl_io;       /* 0xFC6A */
    MemoryRegion p2_vec_io;        /* 0xFC68 */

    /* TriFlex SMP ports (mode=smp) */
    MemoryRegion triflex_mode_io;  /* 0x0C67 */
    MemoryRegion triflex_cfg6d_io; /* 0x0C6D (ProLiant system board config latch) */
    MemoryRegion triflex_cpuid_io; /* 0x0C70..0x0C71 (0x0C70=WHO_AM_I, 0x0C71=slot ID) */
    MemoryRegion triflex_proxy_io; /* 0x0C74..0x0C77 */
    MemoryRegion triflex_cfg94_io; /* 0x0C94..0x0C98 (ProLiant memory/cache config latches) */
    MemoryRegion triflex_dist_io;  /* 0x0CB0..0x0CCF (per-CPU Distributed Interrupt Controller) */
    MemoryRegion triflex_ipi_io;   /* 0x0CD0..0x0CD3 */

    /* Per-CPU local PIC / PIT overlays for TriFlex SMP (cpu == 0 passes through) */
    MemoryRegion pic_master_overlay; /* 0x0020..0x0021 */
    MemoryRegion pic_slave_overlay;  /* 0x00A0..0x00A1 */
    MemoryRegion pit_overlay;        /* 0x0040..0x0043 */
    MemoryRegionSection orig_pic_m;
    MemoryRegionSection orig_pic_s;
    MemoryRegionSection orig_pit;
    bool overlays_installed;

    qemu_irq irq13;                /* ISA IRQ 13 -> CPU 0 slave 8259A (vector 0x3D) */

    /* AMP state */
    uint8_t p1_ctrl;
    uint8_t p2_ctrl;
    uint8_t p2_ipi_vec;
    bool p2_ipi_in_service;

    /* TriFlex SMP state */
    uint8_t triflex_mode;
    uint8_t cfg_0c6d;
    uint8_t cfg_0c94[5];    /* 0x0C94..0x0C98 */
    uint8_t proxy_cpu;
    uint16_t proxy_port;
    uint8_t logical_id[SYSPRO_MAX_CPUS];
    uint8_t ipi_pending[SYSPRO_MAX_CPUS];
    uint8_t dist_regs[SYSPRO_MAX_CPUS][0x20];
    SysproLocalPic ap_pic[SYSPRO_MAX_CPUS];

    /* Common AP startup tracking */
    bool ap_started[SYSPRO_MAX_CPUS];
    uint64_t ipi_count_to_bsp;
    uint64_t ipi_count_to_ap;
};

static void syspro_inject_ap_vec(unsigned cpu_idx, uint8_t vec)
{
    CPUState *target = qemu_get_cpu(cpu_idx);
    if (!target) {
        return;
    }
    X86CPU *x86 = X86_CPU(target);
    if (!x86->apic_state) {
        return;
    }
    APICCommonState *apic = APIC_COMMON(x86->apic_state);
    if (!(apic->spurious_vec & 0x100U)) {
        apic->spurious_vec = 0x1FFU;
        apic->lvt[APIC_LVT_LINT0] = 0x10700U;
        apic->tpr = 0;
    }
    apic->irr[vec >> 5] |= (1U << (vec & 31));
    apic_poll_irq(apic);
}

static void syspro_clear_ap_isr(unsigned cpu_idx, uint8_t vec)
{
    CPUState *target = qemu_get_cpu(cpu_idx);
    if (!target) {
        return;
    }
    X86CPU *x86 = X86_CPU(target);
    if (!x86->apic_state) {
        return;
    }
    APICCommonState *apic = APIC_COMMON(x86->apic_state);
    apic->isr[vec >> 5] &= ~(1U << (vec & 31));
    apic_poll_irq(apic);
}

static void syspro_wake_ap(CompaqSysproState *s, unsigned target_vcpu)
{
    if (target_vcpu < 1 || target_vcpu >= s->num_cpus || s->ap_started[target_vcpu]) {
        return;
    }
    s->ap_started[target_vcpu] = true;

    uint16_t warm_ip = address_space_lduw_le(&address_space_memory, 0x0467ULL,
                                             MEMTXATTRS_UNSPECIFIED, NULL);
    uint16_t warm_cs = address_space_lduw_le(&address_space_memory, 0x0469ULL,
                                             MEMTXATTRS_UNSPECIFIED, NULL);
    uint32_t phys = ((uint32_t)warm_cs << 4) + (uint32_t)warm_ip;
    uint8_t jmp_far[5] = {
        0xEA,
        (uint8_t)(warm_ip & 0xFF), (uint8_t)(warm_ip >> 8),
        (uint8_t)(warm_cs & 0xFF), (uint8_t)(warm_cs >> 8),
    };
    address_space_write(&address_space_memory, 0x0009E000ULL,
                        MEMTXATTRS_UNSPECIFIED, jmp_far, 5);
    fprintf(stderr, "[syspro-%s] Wake AP vcpu=%u 40:67h=%04x:%04x (phys=0x%05x, SIPI=0x9E)\n",
            s->is_smp ? "smp" : "amp", target_vcpu, warm_cs, warm_ip, phys);

    CPUState *target = qemu_get_cpu(target_vcpu);
    if (target) {
        X86CPU *x86 = X86_CPU(target);
        if (x86->apic_state) {
            APICCommonState *apic = APIC_COMMON(x86->apic_state);
            apic->sipi_vector = 0x9E;
            cpu_interrupt(target, CPU_INTERRUPT_INIT);
            cpu_interrupt(target, CPU_INTERRUPT_SIPI);
        }
    }
}

/* ============================================================================
 * Per-CPU Virtual Local 8259A PIC & PIT for TriFlex SMP APs (cpu >= 1)
 * ============================================================================ */

static void syspro_ap_pic_update(CompaqSysproState *s, unsigned cpu_idx)
{
    if (cpu_idx < 1 || cpu_idx >= SYSPRO_MAX_CPUS) {
        return;
    }
    SysproLocalPic *p = &s->ap_pic[cpu_idx];
    uint16_t pending = p->irr & ~p->imr & ~p->isr;
    if (p->imr & (1U << 2)) {
        pending &= 0x00FFU; /* slave cascade masked */
    }
    if (!pending) {
        return;
    }
    /* Prefer IPI (IRQ 13, higher NT IRQL 0x1D) over local PIT clock (IRQ 0, IRQL 0x1C) */
    int irq = -1;
    if (pending & (1U << 13)) {
        irq = 13;
    } else if (pending & (1U << 0)) {
        if (p->isr & (1U << 13)) {
            return; /* don't preempt IPI with lower-priority clock */
        }
        irq = 0;
    } else {
        for (int i = 0; i < 16; i++) {
            if (pending & (1U << i)) {
                irq = i;
                break;
            }
        }
    }
    if (irq < 0) {
        return;
    }
    p->irr &= ~(1U << irq);
    p->isr |= (1U << irq);
    uint8_t vec = (irq < 8) ? (uint8_t)(p->base_master + irq)
                            : (uint8_t)(p->base_slave + (irq - 8));
    syspro_inject_ap_vec(cpu_idx, vec);
}

static void syspro_ap_pit_cb(void *opaque)
{
    SysproLocalPic *p = opaque;
    CompaqSysproState *s = p->owner;
    if (!p->pit_active) {
        return;
    }
    p->irr |= (1U << 0);
    syspro_ap_pic_update(s, p->cpu_idx);
    int64_t period_ns = 10000000LL; /* 10 ms default */
    if (p->pit_reload > 0) {
        period_ns = ((int64_t)p->pit_reload * 1000000000LL) / 1193182LL;
        if (period_ns < 1000000LL) {
            period_ns = 1000000LL;
        }
    }
    timer_mod(p->pit_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period_ns);
}

static uint64_t syspro_orig_io_read(MemoryRegionSection *sec, hwaddr off, unsigned size)
{
    uint64_t val = 0xFF;
    if (!sec->mr) {
        return 0xFF;
    }
    memory_region_dispatch_read(sec->mr, sec->offset_within_region + off, &val,
                                size_memop(size) | MO_LE, MEMTXATTRS_UNSPECIFIED);
    return val;
}

static void syspro_orig_io_write(MemoryRegionSection *sec, hwaddr off, uint64_t val, unsigned size)
{
    if (!sec->mr) {
        return;
    }
    memory_region_dispatch_write(sec->mr, sec->offset_within_region + off, val,
                                 size_memop(size) | MO_LE, MEMTXATTRS_UNSPECIFIED);
}

static void syspro_enable_triflex_overlays(CompaqSysproState *s)
{
    if (!s->is_smp || s->overlays_installed) {
        return;
    }
    MemoryRegion *io_mr = isa_address_space_io(ISA_DEVICE(s));
    s->orig_pic_m = memory_region_find(io_mr, 0x20, 2);
    s->orig_pic_s = memory_region_find(io_mr, 0xA0, 2);
    s->orig_pit   = memory_region_find(io_mr, 0x40, 4);
    memory_region_set_enabled(&s->pic_master_overlay, true);
    memory_region_set_enabled(&s->pic_slave_overlay, true);
    memory_region_set_enabled(&s->pit_overlay, true);
    s->overlays_installed = true;
}

static uint64_t syspro_pic_m_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        return syspro_orig_io_read(&s->orig_pic_m, addr, size);
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    if (addr == 0) {
        return p->read_isr_m ? (p->isr & 0xFF) : (p->irr & 0xFF);
    }
    return p->imr & 0xFF;
}

static void syspro_pic_m_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        syspro_orig_io_write(&s->orig_pic_m, addr, val, size);
        return;
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    uint8_t v = (uint8_t)val;
    if (addr == 0) {
        if (v & 0x10) { /* ICW1 */
            p->icw_step_m = 1;
            p->isr &= 0xFF00U;
            p->irr &= 0xFF00U;
        } else if ((v & 0x98) == 0x08) { /* OCW3 */
            if (v & 0x02) {
                p->read_isr_m = (v & 0x01) != 0;
            }
        } else if ((v & 0xE0) == 0x60) { /* Specific EOI */
            uint8_t irq = v & 7;
            p->isr &= ~(1U << irq);
            syspro_clear_ap_isr(cur, (uint8_t)(p->base_master + irq));
            syspro_ap_pic_update(s, cur);
        } else if (v == 0x20) { /* Non-specific EOI */
            for (int i = 0; i < 8; i++) {
                if (p->isr & (1U << i)) {
                    p->isr &= ~(1U << i);
                    syspro_clear_ap_isr(cur, (uint8_t)(p->base_master + i));
                    break;
                }
            }
            syspro_ap_pic_update(s, cur);
        }
    } else {
        if (p->icw_step_m == 1) {
            p->base_master = v & 0xF8;
            p->icw_step_m = 2;
        } else if (p->icw_step_m == 2) {
            p->icw_step_m = 3;
        } else if (p->icw_step_m == 3) {
            p->icw_step_m = 0;
        } else {
            p->imr = (p->imr & 0xFF00U) | v;
            syspro_ap_pic_update(s, cur);
        }
    }
}

static uint64_t syspro_pic_s_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        return syspro_orig_io_read(&s->orig_pic_s, addr, size);
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    if (addr == 0) {
        return p->read_isr_s ? (p->isr >> 8) : (p->irr >> 8);
    }
    return p->imr >> 8;
}

static void syspro_pic_s_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        syspro_orig_io_write(&s->orig_pic_s, addr, val, size);
        return;
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    uint8_t v = (uint8_t)val;
    if (addr == 0) {
        if (v & 0x10) { /* ICW1 */
            p->icw_step_s = 1;
            p->isr &= 0x00FFU;
            p->irr &= 0x00FFU;
        } else if ((v & 0x98) == 0x08) { /* OCW3 */
            if (v & 0x02) {
                p->read_isr_s = (v & 0x01) != 0;
            }
        } else if ((v & 0xE0) == 0x60) { /* Specific EOI */
            uint8_t irq = (v & 7) + 8;
            p->isr &= ~(1U << irq);
            syspro_clear_ap_isr(cur, (uint8_t)(p->base_slave + (v & 7)));
            syspro_ap_pic_update(s, cur);
        } else if (v == 0x20) { /* Non-specific EOI */
            for (int i = 8; i < 16; i++) {
                if (p->isr & (1U << i)) {
                    p->isr &= ~(1U << i);
                    syspro_clear_ap_isr(cur, (uint8_t)(p->base_slave + (i - 8)));
                    break;
                }
            }
            syspro_ap_pic_update(s, cur);
        }
    } else {
        if (p->icw_step_s == 1) {
            p->base_slave = v & 0xF8;
            p->icw_step_s = 2;
        } else if (p->icw_step_s == 2) {
            p->icw_step_s = 3;
        } else if (p->icw_step_s == 3) {
            p->icw_step_s = 0;
        } else {
            p->imr = (p->imr & 0x00FFU) | ((uint16_t)v << 8);
            syspro_ap_pic_update(s, cur);
        }
    }
}

static uint16_t syspro_pit_current_count(const SysproLocalPic *p)
{
    uint32_t reload = p->pit_reload ? (uint32_t)p->pit_reload : 65536U;
    int64_t elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - p->pit_load_ns;
    if (elapsed < 0) {
        elapsed = 0;
    }
    uint64_t ticks = ((uint64_t)elapsed * 1193182ULL) / 1000000000ULL;
    uint32_t rem = reload - (uint32_t)(ticks % reload);
    return (uint16_t)(rem & 0xFFFFU);
}

static uint64_t syspro_pit_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        return syspro_orig_io_read(&s->orig_pit, addr, size);
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    if (addr == 0) {
        if ((p->pit_latch_state & 2) == 0 && (p->pit_latch_state & 1) == 0) {
            p->pit_latch_val = syspro_pit_current_count(p);
        }
        uint8_t b = (p->pit_latch_state & 1) ? (p->pit_latch_val >> 8) : (p->pit_latch_val & 0xFF);
        if (p->pit_latch_state & 1) {
            p->pit_latch_state = 0;
        } else {
            p->pit_latch_state |= 1;
        }
        return b;
    }
    return 0;
}

static void syspro_pit_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur == 0 || cur >= SYSPRO_MAX_CPUS) {
        syspro_orig_io_write(&s->orig_pit, addr, val, size);
        return;
    }
    SysproLocalPic *p = &s->ap_pic[cur];
    uint8_t v = (uint8_t)val;
    if (addr == 3) {
        if ((v & 0xC0) == 0x00) {
            if ((v & 0x30) == 0x00) {
                /* Counter 0 latch: snapshot free-running 1.193182 MHz down-counter */
                p->pit_latch_val = syspro_pit_current_count(p);
                p->pit_latch_state = 2; /* latched, LSB next */
            } else {
                p->pit_latch_state = 0;
            }
        }
    } else if (addr == 0) {
        if ((p->pit_latch_state & 1) == 0) {
            p->pit_reload = (p->pit_reload & 0xFF00U) | v;
            p->pit_latch_state = 1;
        } else {
            p->pit_reload = (p->pit_reload & 0x00FFU) | ((uint16_t)v << 8);
            p->pit_latch_state = 0;
            p->pit_load_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            p->pit_active = true;
            int64_t period_ns = ((int64_t)(p->pit_reload ? p->pit_reload : 65536) * 1000000000LL) / 1193182LL;
            if (period_ns < 1000000LL) {
                period_ns = 1000000LL;
            }
            timer_mod(p->pit_timer, p->pit_load_ns + period_ns);
        }
    }
}

static const MemoryRegionOps syspro_pic_m_ops = {
    .read = syspro_pic_m_read,
    .write = syspro_pic_m_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps syspro_pic_s_ops = {
    .read = syspro_pic_s_read,
    .write = syspro_pic_s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps syspro_pit_ops = {
    .read = syspro_pit_read,
    .write = syspro_pit_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* ============================================================================
 * EISA Slot IDs (0x0C80..0x0C84 and 0xFC80..0xFC84)
 * ============================================================================ */

static uint64_t syspro_slot0_id_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    /* AMP: CPQ0101 | TriFlex SMP: CPQ1501 (XL), CPQ1509 (PL4000), CPQ1519 (PL2000), CPQ1529 (PL4500) */
    uint8_t id[5];
    id[0] = 0x0E;
    id[1] = 0x11;
    id[2] = s->eisa_id2;
    id[3] = s->eisa_id3;
    id[4] = 0x01; /* EISA board enabled */
    return addr < 5 ? id[addr] : 0xFF;
}

static void syspro_nop_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
}

static const MemoryRegionOps syspro_slot0_id_ops = {
    .read = syspro_slot0_id_read,
    .write = syspro_nop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_slot15_id_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (s->num_cpus < 2) {
        return 0xFF;
    }
    /* Secondary Processor Board: CPQ5900 (Compaq 486 Secondary Processor), enabled */
    static const uint8_t id[5] = { 0x0E, 0x11, 0x59, 0x00, 0x01 };
    return addr < 5 ? id[addr] : 0xFF;
}

static const MemoryRegionOps syspro_slot15_id_ops = {
    .read = syspro_slot15_id_read,
    .write = syspro_nop_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* ============================================================================
 * Original Compaq SystemPro AMP Registers (0x0C6A, 0xFC6A, 0xFC68)
 * ============================================================================ */

static uint64_t syspro_p1_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->p1_ctrl;
}

static void syspro_p1_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    uint8_t old = s->p1_ctrl;
    uint8_t nv = (uint8_t)val;
    s->p1_ctrl = nv;

    if (!(old & 0x40) && (nv & 0x40)) {
        s->ipi_count_to_bsp++;
        qemu_set_irq(s->irq13, 1);
    } else if ((old & 0x40) && !(nv & 0x40)) {
        qemu_set_irq(s->irq13, 0);
    }
}

static const MemoryRegionOps syspro_p1_ops = {
    .read = syspro_p1_read,
    .write = syspro_p1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_p2_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->p2_ctrl;
}

static void syspro_p2_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    uint8_t old = s->p2_ctrl;
    uint8_t nv = (uint8_t)val;
    s->p2_ctrl = nv;

    /* AMP AP wakeup: HALSP.DLL writes (old | 0x01) & ~0x08 to release P2 from SLEEP */
    if (!s->is_smp && !s->ap_started[1] && (nv & 0x01) && !(nv & 0x08)) {
        syspro_wake_ap(s, 1);
    }

    /* AMP PINT IPI to P2 (bit 6 = 0x40) -> inject vector [0xFC68] directly into vCPU 1 */
    if (!(old & 0x40) && (nv & 0x40)) {
        s->ipi_count_to_ap++;
        s->p2_ipi_in_service = true;
        syspro_inject_ap_vec(1, s->p2_ipi_vec ? s->p2_ipi_vec : 0x3D);
    } else if ((old & 0x40) && !(nv & 0x40)) {
        s->p2_ipi_in_service = false;
        syspro_clear_ap_isr(1, s->p2_ipi_vec ? s->p2_ipi_vec : 0x3D);
    }
}

static const MemoryRegionOps syspro_p2_ops = {
    .read = syspro_p2_read,
    .write = syspro_p2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_p2_vec_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->p2_ipi_vec;
}

static void syspro_p2_vec_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    s->p2_ipi_vec = (uint8_t)val;
    fprintf(stderr, "[syspro-amp] P2 IPI vector programmed: 0x%02x\n", s->p2_ipi_vec);
}

static const MemoryRegionOps syspro_p2_vec_ops = {
    .read = syspro_p2_vec_read,
    .write = syspro_p2_vec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* ============================================================================
 * Compaq SystemPro/XL & ProLiant 4000 TriFlex SMP Registers
 *   0x0C67 (Mode), 0x0C71 (CPU ID), 0x0C74..0x0C77 (Remote I/O Proxy),
 *   0x0CB0..0x0CCF (Distributed IRQ Routing / Ack), 0x0CD0 (IPI Broadcast)
 * ============================================================================ */

static uint64_t syspro_triflex_mode_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->triflex_mode;
}

static void syspro_triflex_mode_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    s->triflex_mode = (uint8_t)val;
    if (s->triflex_mode & 0x20) {
        syspro_enable_triflex_overlays(s);
    }
    fprintf(stderr, "[syspro-smp] TriFlex mode register 0x0C67 <- 0x%02x (cpus=%u, overlays=%d)\n",
            s->triflex_mode, s->num_cpus, (int)s->overlays_installed);
}

static const MemoryRegionOps syspro_triflex_mode_ops = {
    .read = syspro_triflex_mode_read,
    .write = syspro_triflex_mode_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_triflex_cpuid_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (addr == 0) {
        /* 0x0C70: TriFlex WHO_AM_I — returns calling CPU's own logical ID (used by OS/2 PROLIANT.PSD) */
        unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
        return (cur < SYSPRO_MAX_CPUS) ? s->logical_id[cur] : 0;
    }
    /* 0x0C71: CPU presence / logical ID for slot selected via 0x0C74 */
    if (s->proxy_cpu < s->num_cpus) {
        return s->logical_id[s->proxy_cpu];
    }
    return 0xFF; /* slot empty */
}

static void syspro_triflex_cpuid_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (addr == 1 && s->proxy_cpu < s->num_cpus) {
        s->logical_id[s->proxy_cpu] = (uint8_t)val;
    }
}

static const MemoryRegionOps syspro_triflex_cpuid_ops = {
    .read = syspro_triflex_cpuid_read,
    .write = syspro_triflex_cpuid_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void syspro_triflex_deliver_ipi_cpu(CompaqSysproState *s, unsigned cpu, uint8_t irq)
{
    if (cpu >= s->num_cpus || cpu >= SYSPRO_MAX_CPUS) {
        return;
    }
    s->ipi_pending[cpu] = 1;
    if (cpu == 0) {
        s->ipi_count_to_bsp++;
        qemu_set_irq(s->irq13, 0);
        qemu_set_irq(s->irq13, 1);
    } else {
        s->ipi_count_to_ap++;
        s->ap_pic[cpu].irr |= (1U << irq);
        syspro_ap_pic_update(s, cpu);
    }
}

static uint64_t syspro_cfg6d_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->cfg_0c6d;
}

static void syspro_cfg6d_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    s->cfg_0c6d = (uint8_t)val;
}

static const MemoryRegionOps syspro_cfg6d_ops = {
    .read = syspro_cfg6d_read,
    .write = syspro_cfg6d_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_cfg94_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return addr < sizeof(s->cfg_0c94) ? s->cfg_0c94[addr] : 0xFF;
}

static void syspro_cfg94_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (addr < sizeof(s->cfg_0c94)) {
        s->cfg_0c94[addr] = (uint8_t)val;
    }
}

static const MemoryRegionOps syspro_cfg94_ops = {
    .read = syspro_cfg94_read,
    .write = syspro_cfg94_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void syspro_triflex_proxy_exec_write(CompaqSysproState *s, uint8_t cpu, uint16_t port, uint8_t data)
{
    if (port == 0x0C6A && cpu >= 1 && cpu < s->num_cpus) {
        /* Release AP from SLEEP: HALSP.DLL writes 0x26; OS/2 PROLIANT.PSD writes 0x20 then 0x16 */
        if ((data & 0x06) == 0x06) {
            syspro_wake_ap(s, cpu);
        }
    } else if (port == 0x0CC8 && cpu < s->num_cpus) {
        /* OS/2 PROLIANT.PSD _GenIPI writes 0x01 to target CPU's 0x0CC8 via proxy */
        if (data & 0x01) {
            syspro_triflex_deliver_ipi_cpu(s, cpu, 13);
        }
        if (data & 0x02) {
            s->ipi_pending[cpu] = 0;
            if (cpu == 0) {
                qemu_set_irq(s->irq13, 0);
            }
        }
        s->dist_regs[cpu][0x18] = data;
    } else if (port >= 0x0CB0 && port <= 0x0CCF && cpu < s->num_cpus) {
        s->dist_regs[cpu][port - 0x0CB0] = data;
    } else if (cpu == 0 && (port == 0x20 || port == 0x21)) {
        syspro_orig_io_write(&s->orig_pic_m, port - 0x20, data, 1);
    } else if (cpu == 0 && (port == 0xA0 || port == 0xA1)) {
        syspro_orig_io_write(&s->orig_pic_s, port - 0xA0, data, 1);
    } else if (cpu == 0 && port >= 0x40 && port <= 0x43) {
        syspro_orig_io_write(&s->orig_pit, port - 0x40, data, 1);
    } else if (cpu == 0 && ((port >= 0x48 && port <= 0x4B) || port == 0x61)) {
        address_space_stb(&address_space_io, port, data, MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static uint64_t syspro_triflex_proxy_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (addr == 0) {
        return s->proxy_cpu;
    }
    if (addr == 3) {
        /* Proxy 8-bit read from (s->proxy_cpu, s->proxy_port) */
        uint8_t cpu = s->proxy_cpu;
        uint16_t port = s->proxy_port;
        if (port == 0x0C6A && cpu < s->num_cpus) {
            if (cpu == 0) {
                return s->p1_ctrl;
            }
            /* Bit 3 (0x08) = SLEEP before AP wakeup, 0x04 active after wakeup (PROLIANT.PSD checks bit 3) */
            return s->ap_started[cpu] ? 0x04 : 0x09;
        }
        if (port >= 0x0CB0 && port <= 0x0CCF && cpu < s->num_cpus) {
            uint8_t v = s->dist_regs[cpu][port - 0x0CB0];
            if (port == 0x0CC8) {
                v = (v & 0xFE) | (s->ipi_pending[cpu] ? 1 : 0);
            }
            return v;
        }
        if (cpu == 0 && (port == 0x20 || port == 0x21)) {
            /* Used by NT 4.0 HALSP.DLL KeQueryPerformanceCounter to inspect BSP PIC IMR */
            return syspro_orig_io_read(&s->orig_pic_m, port - 0x20, 1);
        }
        if (cpu == 0 && (port == 0xA0 || port == 0xA1)) {
            return syspro_orig_io_read(&s->orig_pic_s, port - 0xA0, 1);
        }
        if (cpu == 0 && port >= 0x40 && port <= 0x43) {
            return syspro_orig_io_read(&s->orig_pit, port - 0x40, 1);
        }
        if (cpu == 0 && ((port >= 0x48 && port <= 0x4B) || port == 0x61)) {
            return address_space_ldub(&address_space_io, port, MEMTXATTRS_UNSPECIFIED, NULL);
        }
        if (cpu >= 1 && cpu < s->num_cpus) {
            SysproLocalPic *p = &s->ap_pic[cpu];
            if (port == 0x20) {
                return p->read_isr_m ? (p->isr & 0xFF) : (p->irr & 0xFF);
            }
            if (port == 0x21) {
                return p->imr & 0xFF;
            }
            if (port == 0xA0) {
                return p->read_isr_s ? (p->isr >> 8) : (p->irr >> 8);
            }
            if (port == 0xA1) {
                return p->imr >> 8;
            }
        }
        return 0xFF;
    }
    return 0;
}

static void syspro_triflex_proxy_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    if (addr == 0 && size == 4) {
        /* Atomic 32-bit TriFlex remote I/O write: (data8 << 24) | (port16 << 8) | cpu8 */
        uint8_t cpu = (uint8_t)(val & 0xFF);
        uint16_t port = (uint16_t)((val >> 8) & 0xFFFF);
        uint8_t data = (uint8_t)((val >> 24) & 0xFF);
        s->proxy_cpu = cpu;
        s->proxy_port = port;
        syspro_triflex_proxy_exec_write(s, cpu, port, data);
    } else if (addr == 0 && size == 1) {
        s->proxy_cpu = (uint8_t)val;
    } else if (addr == 1 && size == 2) {
        s->proxy_port = (uint16_t)val;
    } else if (addr == 1 && size == 1) {
        s->proxy_port = (s->proxy_port & 0xFF00U) | (uint8_t)val;
    } else if (addr == 2 && size == 1) {
        s->proxy_port = (s->proxy_port & 0x00FFU) | ((uint16_t)(val & 0xFF) << 8);
    } else if (addr == 3 && size == 1) {
        /* 8-bit proxy data write to (s->proxy_cpu, s->proxy_port) (used by OS/2 PROLIANT.PSD) */
        syspro_triflex_proxy_exec_write(s, s->proxy_cpu, s->proxy_port, (uint8_t)val);
    }
}

static const MemoryRegionOps syspro_triflex_proxy_ops = {
    .read = syspro_triflex_proxy_read,
    .write = syspro_triflex_proxy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t syspro_triflex_dist_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur >= SYSPRO_MAX_CPUS) {
        cur = 0;
    }
    if (addr == 0x18) {
        /* 0x0CC8 read: returns IPI pending bit 0 (PROLIANT.PSD) & acks CPU 0 IRQ 13 (HALSP.DLL) */
        uint8_t pend = s->ipi_pending[cur];
        if (cur == 0) {
            qemu_set_irq(s->irq13, 0);
        }
        return (s->dist_regs[cur][addr] & 0xFE) | (pend ? 1 : 0);
    }
    return addr < 0x20 ? s->dist_regs[cur][addr] : 0;
}

static void syspro_triflex_dist_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    unsigned cur = current_cpu ? (unsigned)current_cpu->cpu_index : 0;
    if (cur >= SYSPRO_MAX_CPUS) {
        cur = 0;
    }
    if (addr == 0x18) {
        /* 0x0CC8 write bit 1 (0x02): clear calling CPU's pending IPI (OS/2 PROLIANT.PSD _EndIPI) */
        if (val & 0x02) {
            s->ipi_pending[cur] = 0;
            if (cur == 0) {
                qemu_set_irq(s->irq13, 0);
            }
        }
    }
    if (addr < 0x20) {
        s->dist_regs[cur][addr] = (uint8_t)val;
    }
}

static const MemoryRegionOps syspro_triflex_dist_ops = {
    .read = syspro_triflex_dist_read,
    .write = syspro_triflex_dist_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_triflex_ipi_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void syspro_triflex_ipi_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    CompaqSysproState *s = opaque;
    uint32_t v = (uint32_t)val;
    uint8_t irq = (uint8_t)((v >> 24) & 0x0F);
    uint32_t mask = v & 0x00FFFFFFU;
    if (irq == 0) {
        irq = 13;
    }
    for (unsigned c = 0; c < s->num_cpus && c < SYSPRO_MAX_CPUS; c++) {
        if (mask & (1U << c)) {
            syspro_triflex_deliver_ipi_cpu(s, c, irq);
        }
    }
}

static const MemoryRegionOps syspro_triflex_ipi_ops = {
    .read = syspro_triflex_ipi_read,
    .write = syspro_triflex_ipi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* ============================================================================
 * Device Realize & Reset
 * ============================================================================ */

static void compaq_syspro_reset(DeviceState *dev)
{
    CompaqSysproState *s = COMPAQ_SYSPRO(dev);
    s->p1_ctrl = 0x04; /* P1 active, cache enabled */
    s->p2_ctrl = 0x09; /* P2 present, held in SLEEP (bit 3) + RESET (bit 0) */
    s->p2_ipi_vec = 0x3D;
    s->p2_ipi_in_service = false;
    s->triflex_mode = 0;
    s->cfg_0c6d = 0x14; /* !CPQ1509/1519/1529.CFG default rrr101rr */
    memset(s->cfg_0c94, 0, sizeof(s->cfg_0c94));
    s->cfg_0c94[0] = 0x03; /* 0x0C94 default from ProLiant CFGs */
    s->proxy_cpu = 0;
    s->proxy_port = 0;
    memset(s->dist_regs, 0, sizeof(s->dist_regs));
    memset(s->ipi_pending, 0, sizeof(s->ipi_pending));
    memset(s->ap_started, 0, sizeof(s->ap_started));
    s->ipi_count_to_bsp = 0;
    s->ipi_count_to_ap = 0;
    if (s->is_smp && s->overlays_installed) {
        memory_region_set_enabled(&s->pic_master_overlay, false);
        memory_region_set_enabled(&s->pic_slave_overlay, false);
        memory_region_set_enabled(&s->pit_overlay, false);
        s->overlays_installed = false;
    }
    qemu_set_irq(s->irq13, 0);

    for (unsigned i = 0; i < SYSPRO_MAX_CPUS; i++) {
        s->logical_id[i] = (uint8_t)i;
        SysproLocalPic *p = &s->ap_pic[i];
        p->imr = 0xFFFF;
        p->irr = 0;
        p->isr = 0;
        p->base_master = 0x30;
        p->base_slave = 0x38;
        p->icw_step_m = 0;
        p->icw_step_s = 0;
        p->read_isr_m = false;
        p->read_isr_s = false;
        p->pit_reload = 0x2EAD; /* ~10 ms */
        p->pit_latch_state = 0;
        p->pit_load_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        p->pit_active = false;
        if (p->pit_timer) {
            timer_del(p->pit_timer);
        }
    }
}

static void compaq_syspro_realize(DeviceState *dev, Error **errp)
{
    CompaqSysproState *s = COMPAQ_SYSPRO(dev);
    ISADevice *isadev = ISA_DEVICE(dev);

    if (s->num_cpus < 1) {
        s->num_cpus = 2;
    }
    if (s->model_str && *s->model_str) {
        if (g_ascii_strcasecmp(s->model_str, "systempro") == 0) {
            s->is_smp = false;
            s->eisa_id2 = 0x01;
            s->eisa_id3 = 0x01;
            s->model_name = "SystemPro AMP (CPQ0101+CPQ5900)";
        } else if (g_ascii_strcasecmp(s->model_str, "systempro-xl") == 0) {
            s->is_smp = true;
            s->eisa_id2 = 0x15;
            s->eisa_id3 = 0x01;
            s->model_name = "SystemPro/XL (CPQ1501)";
        } else if (g_ascii_strcasecmp(s->model_str, "proliant-2000") == 0) {
            s->is_smp = true;
            s->eisa_id2 = 0x15;
            s->eisa_id3 = 0x19;
            s->model_name = "ProLiant 2000 (CPQ1519)";
        } else if (g_ascii_strcasecmp(s->model_str, "proliant-4000") == 0) {
            s->is_smp = true;
            s->eisa_id2 = 0x15;
            s->eisa_id3 = 0x09;
            s->model_name = "ProLiant 4000 (CPQ1509)";
        } else if (g_ascii_strcasecmp(s->model_str, "proliant-4500") == 0) {
            s->is_smp = true;
            s->eisa_id2 = 0x15;
            s->eisa_id3 = 0x29;
            s->model_name = "ProLiant 4500 (CPQ1529)";
        } else {
            s->is_smp = true;
            s->eisa_id2 = 0x15;
            s->eisa_id3 = (s->num_cpus > 2) ? 0x09 : 0x01;
            s->model_name = (s->num_cpus > 2) ? "ProLiant 4000 (CPQ1509)" : "SystemPro/XL (CPQ1501)";
        }
    } else {
        s->is_smp = (s->mode_str && g_ascii_strcasecmp(s->mode_str, "smp") == 0);
        if (!s->is_smp) {
            s->eisa_id2 = 0x01;
            s->eisa_id3 = 0x01;
            s->model_name = "SystemPro AMP (CPQ0101+CPQ5900)";
        } else {
            s->eisa_id2 = 0x15;
            s->eisa_id3 = (s->num_cpus > 2) ? 0x09 : 0x01;
            s->model_name = (s->num_cpus > 2) ? "ProLiant 4000 (CPQ1509)" : "SystemPro/XL (CPQ1501)";
        }
    }
    if (!s->is_smp && s->num_cpus > 2) {
        s->num_cpus = 2; /* Original SystemPro AMP is 2-way (P1 + P2) */
    }
    if (s->num_cpus > SYSPRO_MAX_CPUS) {
        s->num_cpus = SYSPRO_MAX_CPUS;
    }

    s->irq13 = isa_get_irq(isadev, 13);

    /* EISA Slot 0 ID (0x0C80..0x0C84) */
    memory_region_init_io(&s->eisa_slot0_io, OBJECT(dev), &syspro_slot0_id_ops, s,
                          "syspro-slot0-id", 5);
    isa_register_ioport(isadev, &s->eisa_slot0_io, 0x0C80);

    /* EISA Slot 15 ID (0xFC80..0xFC84) for P2 in AMP mode */
    memory_region_init_io(&s->eisa_slot15_io, OBJECT(dev), &syspro_slot15_id_ops, s,
                          "syspro-slot15-id", 5);
    isa_register_ioport(isadev, &s->eisa_slot15_io, 0xFC80);

    /* Processor Control Ports (0x0C6A, 0xFC6A) & P2 Vector (0xFC68) */
    memory_region_init_io(&s->p1_ctrl_io, OBJECT(dev), &syspro_p1_ops, s,
                          "syspro-p1-ctrl", 1);
    isa_register_ioport(isadev, &s->p1_ctrl_io, 0x0C6A);

    memory_region_init_io(&s->p2_ctrl_io, OBJECT(dev), &syspro_p2_ops, s,
                          "syspro-p2-ctrl", 1);
    isa_register_ioport(isadev, &s->p2_ctrl_io, 0xFC6A);

    memory_region_init_io(&s->p2_vec_io, OBJECT(dev), &syspro_p2_vec_ops, s,
                          "syspro-p2-vec", 1);
    isa_register_ioport(isadev, &s->p2_vec_io, 0xFC68);

    /* TriFlex SMP registers & per-CPU local PIC/PIT overlays (enabled when OS sets 0x0C67 bit 5) */
    if (s->is_smp) {
        MemoryRegion *io_mr = isa_address_space_io(isadev);

        memory_region_init_io(&s->pic_master_overlay, OBJECT(dev), &syspro_pic_m_ops, s,
                              "syspro-local-pic-m", 2);
        memory_region_set_enabled(&s->pic_master_overlay, false);
        memory_region_add_subregion_overlap(io_mr, 0x20, &s->pic_master_overlay, 10);

        memory_region_init_io(&s->pic_slave_overlay, OBJECT(dev), &syspro_pic_s_ops, s,
                              "syspro-local-pic-s", 2);
        memory_region_set_enabled(&s->pic_slave_overlay, false);
        memory_region_add_subregion_overlap(io_mr, 0xA0, &s->pic_slave_overlay, 10);

        memory_region_init_io(&s->pit_overlay, OBJECT(dev), &syspro_pit_ops, s,
                              "syspro-local-pit", 4);
        memory_region_set_enabled(&s->pit_overlay, false);
        memory_region_add_subregion_overlap(io_mr, 0x40, &s->pit_overlay, 10);
        s->overlays_installed = false;

        memory_region_init_io(&s->triflex_mode_io, OBJECT(dev), &syspro_triflex_mode_ops, s,
                              "syspro-triflex-mode", 1);
        isa_register_ioport(isadev, &s->triflex_mode_io, 0x0C67);

        memory_region_init_io(&s->triflex_cfg6d_io, OBJECT(dev), &syspro_cfg6d_ops, s,
                              "syspro-triflex-cfg6d", 1);
        isa_register_ioport(isadev, &s->triflex_cfg6d_io, 0x0C6D);

        memory_region_init_io(&s->triflex_cpuid_io, OBJECT(dev), &syspro_triflex_cpuid_ops, s,
                              "syspro-triflex-cpuid", 2);
        isa_register_ioport(isadev, &s->triflex_cpuid_io, 0x0C70);

        memory_region_init_io(&s->triflex_proxy_io, OBJECT(dev), &syspro_triflex_proxy_ops, s,
                              "syspro-triflex-proxy", 4);
        isa_register_ioport(isadev, &s->triflex_proxy_io, 0x0C74);

        memory_region_init_io(&s->triflex_cfg94_io, OBJECT(dev), &syspro_cfg94_ops, s,
                              "syspro-triflex-cfg94", 5);
        isa_register_ioport(isadev, &s->triflex_cfg94_io, 0x0C94);

        memory_region_init_io(&s->triflex_dist_io, OBJECT(dev), &syspro_triflex_dist_ops, s,
                              "syspro-triflex-dist", 0x20);
        isa_register_ioport(isadev, &s->triflex_dist_io, 0x0CB0);

        memory_region_init_io(&s->triflex_ipi_io, OBJECT(dev), &syspro_triflex_ipi_ops, s,
                              "syspro-triflex-ipi", 4);
        isa_register_ioport(isadev, &s->triflex_ipi_io, 0x0CD0);

        for (unsigned i = 1; i < SYSPRO_MAX_CPUS; i++) {
            s->ap_pic[i].owner = s;
            s->ap_pic[i].cpu_idx = i;
            s->ap_pic[i].pit_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, syspro_ap_pit_cb, &s->ap_pic[i]);
        }
    }

    compaq_syspro_reset(dev);
    fprintf(stderr, "[syspro-%s] initialized: %s cpus=%u\n",
            s->is_smp ? "smp" : "amp",
            s->model_name,
            s->num_cpus);
}

static const Property compaq_syspro_properties[] = {
    DEFINE_PROP_STRING("mode", CompaqSysproState, mode_str),
    DEFINE_PROP_STRING("model", CompaqSysproState, model_str),
    DEFINE_PROP_UINT8("cpus", CompaqSysproState, num_cpus, 2),
};

static void compaq_syspro_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = compaq_syspro_realize;
    device_class_set_legacy_reset(dc, compaq_syspro_reset);
    device_class_set_props(dc, compaq_syspro_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo compaq_syspro_info = {
    .name          = TYPE_COMPAQ_SYSPRO,
    .parent        = TYPE_ISA_DEVICE,
    .instance_size = sizeof(CompaqSysproState),
    .class_init    = compaq_syspro_class_init,
};

static void compaq_syspro_register_types(void)
{
    type_register_static(&compaq_syspro_info);
}

type_init(compaq_syspro_register_types)
