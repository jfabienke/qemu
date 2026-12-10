/*
 * Virtual Silicon: Corollary C-Bus II (SIMPL + RRD) SMP Controller
 *
 * Emulates the Corollary C-Bus II ROM Resource Descriptor (RRD) at 0xE0000,
 * port 0x00F1 CPU ID arbitration register, and per-CPU SIMPL MMIO CSR space
 * at 0xFE000000 (2x 64 KiB windows) for fabiBIOS ($FAP) and Windows NT 4.0
 * HALCBUS.DLL verification.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/isa/isa.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "cpu.h"
#include "hw/i386/apic.h"
#include "hw/i386/apic_internal.h"

#define TYPE_COROLLARY_CBUS2 "corollary-cbus2"
OBJECT_DECLARE_SIMPLE_TYPE(CorollaryCbus2State, COROLLARY_CBUS2)

#define CBUS2_RRD_PHYS   0x000E0000ULL
#define CBUS2_RRD_SIZE   0x8000
#define CBUS2_MAX_CPUS   16
#define CBUS2_CSR_PHYS   0xFE000000ULL
#define CBUS2_CSR_SIZE   (CBUS2_MAX_CPUS * 0x00010000) /* 16 x 64 KiB per-CPU SIMPL CSR windows */
#define CBUS2_CPU_ID_IO  0x00F1
#define CBUS2_EISA_SLOT0_IO 0x0C80
#define CBUS2_EISA_SLOT1_IO 0x1C80
#define CBUS2_EISA_FIFO_SZ  4096
#define CBUS2_MCA_FIFO_SZ   4096
#define CBUS2_MCA_DEVA_IO   0x2400
#define CBUS2_MCA_DEVB_IO   0x2410

typedef struct CbusMcaDmaChan {
    uint32_t addr;    /* 24-bit physical address (0x00FFFFFF) */
    uint16_t count;   /* 16-bit transfer count - 1 */
    uint8_t  mode;    /* bit2=xfer, bit3=dir(1=to-RAM), bit6=16-bit */
    bool     masked;
} CbusMcaDmaChan;

typedef enum CbusLegacyBusType {
    CBUS_LEGACY_ISA = 0,
    CBUS_LEGACY_EISA = 1,
    CBUS_LEGACY_MCA = 2,
} CbusLegacyBusType;

typedef enum CbusArbFaultMode {
    CBUS_ARB_FAULT_NONE = 0,
    CBUS_ARB_FAULT_UNMAPPED = 1,
    CBUS_ARB_FAULT_STUCK = 2,
} CbusArbFaultMode;

struct CorollaryCbus2State {
    ISADevice parent_obj;
    MemoryRegion rrd_rom;
    MemoryRegion rrd_rom_sys;
    MemoryRegion rrd_hi;
    MemoryRegion csr_mmio;
    MemoryRegion ioapic_proxy;
    MemoryRegion i82489dx_io_proxy;
    MemoryRegion cpuid_io;
    MemoryRegion eisa_slot0_io;
    MemoryRegion eisa_slot1_io;
    qemu_irq eisa_irq_line;
    /* MCA virtual silicon regions & state */
    MemoryRegion mca_dma_func_io;
    MemoryRegion mca_dma_exec_io;
    MemoryRegion mca_pos_sel_io;
    MemoryRegion mca_pos_regs_io;
    MemoryRegion mca_deva_io;
    MemoryRegion mca_devb_io;
    qemu_irq mca_irq_line;
    uint32_t csr_regs[CBUS2_MAX_CPUS][0x400]; /* 4 KiB shadow per CPU */
    uint8_t intr_pending[CBUS2_MAX_CPUS][256]; /* §4.2.35 Interrupt Pending bits */
    bool bridge_inited;
    bool sig_hi_probed;          /* OS probed 0xFFFEFFF0 (Windows NT 4.0 / 5.2 HAL) */
    bool ap_started[CBUS2_MAX_CPUS];
    bool lapic_inited[CBUS2_MAX_CPUS];
    uint8_t irq_vec[16];
    uint32_t bridge_hw_map[CBUS2_MAX_CPUS][16]; /* Per-bridge §4.2.30 HW map */
    uint8_t bridge_pin[CBUS2_MAX_CPUS][16];     /* Per-(bridge,irq) IOAPIC pin, 0xFF=none */
    int16_t ioapic_pin_owner[24];               /* -1=free, else (bridge<<4)|irq */
    uint8_t num_cpus;
    uint8_t gen;                 /* 1 = C-Bus I (CBC + port 0xF1 arb), 2 = C-Bus II */
    uint8_t ap1_hwid;            /* Hardware ID for NT CPU 1 on C-Bus I (default 5) */
    bool early_board;            /* Include ineligible early C-Bus I CPU board (hw_id=3) */
    QEMUTimer *rrd_pg_timer;     /* Auto-exposes 0xE0000 RRD once CPU 0 enables paging */
    char *arb_fault;             /* "none", "unmapped", or "stuck" */
    CbusArbFaultMode arb_fault_mode;
    int8_t hw_id_to_vcpu[16];    /* Hardware board ID (0..15) -> QEMU vCPU index (-1=none) */
    uint8_t vcpu_to_hwid[CBUS2_MAX_CPUS];
    uint8_t arb_queue[16];
    uint8_t arb_len;
    uint8_t arb_pos;
    bool arb_armed;
    char *legacy_bus;
    CbusLegacyBusType legacy_bus_type;
    uint8_t eisa_irq;
    uint8_t mca_irq;
    /* EISA Slot 1 virtual 24-bit bus-master DMA/IRQ + real 8237A ch5 test state */
    uint8_t eisa_ctrl;
    uint8_t eisa_status;
    uint8_t eisa_peer_status;
    bool eisa_irq_a;
    bool eisa_irq_b;
    uint32_t eisa_dma_addr; /* Hardware-masked to 24 bits (0x00FFFFFF) */
    uint16_t eisa_dma_len;
    uint8_t eisa_fifo[CBUS2_EISA_FIFO_SZ];
    IsaDma *isa_dma5;
    uint8_t eisa_dma5_cmd; /* 1=RAM->FIFO, 2=FIFO->RAM, 3=half-transfer RAM->FIFO */
    uint8_t eisa_dma5_fifo[CBUS2_EISA_FIFO_SZ];
    /* MCA POS + Extended DMA + Dual-Adapter Shared-IRQ state */
    uint8_t mca_slot_sel;
    uint16_t mca_pos_subaddr;
    bool mca_pos_ext_active;
    CbusMcaDmaChan mca_dma[8];
    uint8_t mca_dma_func;
    uint8_t mca_dma_byte_idx;
    uint8_t mca_deva_status;
    uint8_t mca_devb_status;
    bool mca_deva_irq;
    bool mca_devb_irq;
    uint8_t mca_fifo[CBUS2_MCA_FIFO_SZ];
};

static int cbus2_highest_lapic_isr(AddressSpace *as)
{
    for (int i = 7; i >= 0; i--) {
        uint32_t w = address_space_ldl_le(as, 0xFEE00100ULL + (hwaddr)i * 0x10ULL,
                                          MEMTXATTRS_UNSPECIFIED, NULL);
        if (w != 0) {
            return (i * 32) + (31 - __builtin_clz(w));
        }
    }
    return -1;
}

static uint32_t cbus2_target_lapic_id(unsigned vcpu)
{
    CPUState *target = qemu_get_cpu(vcpu);
    if (target) {
        X86CPU *x86 = X86_CPU(target);
        if (x86->apic_state) {
            return (uint32_t)APIC_COMMON(x86->apic_state)->id;
        }
    }
    return vcpu;
}

static void cbus2_queue_or_deliver_vec(CorollaryCbus2State *s, unsigned cpu_idx,
                                       uint8_t vec, AddressSpace *sender_as)
{
    if (cpu_idx >= CBUS2_MAX_CPUS || vec < 0x10 || !sender_as) {
        return;
    }
    uint8_t target_tpr = (uint8_t)(s->csr_regs[cpu_idx][0x0200 >> 2] & 0xFF);
    if (vec <= target_tpr) {
        /* Masked by target CPU's Task Priority: keep readable/clearable in §4.2.35 */
        s->intr_pending[cpu_idx][vec] = 1;
        return;
    }
    /* Unmasked: deliver immediately and auto-clear pending bit per §4.2.35 */
    s->intr_pending[cpu_idx][vec] = 0;
    address_space_stl_le(sender_as, 0xFEE00310ULL,
                         cbus2_target_lapic_id(cpu_idx) << 24,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(sender_as, 0xFEE00300ULL,
                         0x00004000U | vec, MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cbus2_clear_pending_vec(CorollaryCbus2State *s, unsigned cpu_idx,
                                    uint8_t vec)
{
    if (cpu_idx >= CBUS2_MAX_CPUS) {
        return;
    }
    s->intr_pending[cpu_idx][vec] = 0;
    CPUState *target = qemu_get_cpu(cpu_idx);
    if (target) {
        X86CPU *x86 = X86_CPU(target);
        if (x86->apic_state) {
            APICCommonState *apic = APIC_COMMON(x86->apic_state);
            apic->irr[vec >> 5] &= ~(1U << (vec & 31));
            /* Use QEMU's canonical APIC update path: schedules CPU_INTERRUPT_POLL
             * on remote CPUs and preserves pending legacy 8259 PIC ExtINT state. */
            apic_poll_irq(apic);
        }
    }
}

static uint64_t cbus2_csr_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    unsigned cpu_idx = (addr >> 16) & (CBUS2_MAX_CPUS - 1);
    unsigned off = addr & 0xFFFF;
    uint32_t val = 0;

    if (off == 0x2000) {
        if (s->gen == 1) {
            fprintf(stderr, "[cbus1] WARNING: unexpected read of C-Bus II timer +0x2000\n");
            return 0;
        }
        /* C-Bus II System Timer (spec §4.2.36): free-running monotonic counter */
        return (uint32_t)(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 100);
    }
    if (off == 0x0200 && current_cpu && current_cpu->cpu_index < CBUS2_MAX_CPUS) {
        /* C-Bus II Task Priority (0x0200) is CPU-private (self-aliased like LAPIC TPR) */
        val = s->csr_regs[current_cpu->cpu_index][off >> 2];
    } else if (off >= 0x1800 && off < 0x2000 && (off & 7) == 0) {
        /* §4.2.35 Interrupt Pending register: readable pending bit (0 or 1) */
        uint8_t vec = (uint8_t)((off - 0x1800) >> 3);
        val = s->intr_pending[cpu_idx][vec];
        if (!val) {
            CPUState *target = qemu_get_cpu(cpu_idx);
            if (target) {
                X86CPU *x86 = X86_CPU(target);
                if (x86->apic_state) {
                    APICCommonState *apic = APIC_COMMON(x86->apic_state);
                    if (apic->irr[vec >> 5] & (1U << (vec & 31))) {
                        val = 1;
                    }
                }
            }
        }
    } else if (off < 0x1000) {
        val = s->csr_regs[cpu_idx][off >> 2];
    }
    if (off == 0x0300) {
        /* CSR_SIMPL_ICR: always report delivery idle (bit 12 = 0) */
        val &= ~0x1000U;
    } else if (off == 0x0218 || off == 0x0230) {
        /* Fault Indication / Interrupt Indication: no active fault/NMI */
        val = 0;
    }
    static int rlog = 0;
    if (rlog < 50) {
        rlog++;
        fprintf(stderr, "[cbus2] RD cpu=%u off=0x%04x sz=%u -> 0x%08x\n", cpu_idx, off, size, val);
    }
    return val;
}

static void cbus2_csr_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    CorollaryCbus2State *s = opaque;
    unsigned cpu_idx = (addr >> 16) & (CBUS2_MAX_CPUS - 1);
    unsigned off = addr & 0xFFFF;
    static int wlog = 0;
    if (wlog < 120 && !(off >= 0x0800 && off < 0x1000 && val == 0)) {
        wlog++;
        fprintf(stderr, "[cbus2] WR cpu=%u off=0x%04x sz=%u val=0x%08x\n", cpu_idx, off, size, (uint32_t)val);
    }
    if (off == 0x0200 && current_cpu && current_cpu->cpu_index < CBUS2_MAX_CPUS) {
        s->csr_regs[current_cpu->cpu_index][off >> 2] = (uint32_t)val;
    } else if (off < 0x1000) {
        s->csr_regs[cpu_idx][off >> 2] = (uint32_t)val;
    }

    /* Initialize each CPU's LAPIC on its first CSR write so bridged IOAPIC IRQs
     * and IPIs are accepted by both BSP and APs.
     * On C-Bus II (gen==2), mask LVT0 ExtINT immediately (CBC owns all IRQs).
     * On C-Bus I (gen==1, Intel 82489DX), preserve LVT0 ExtINT until CBC/bridge
     * init (so OS/2 CAVERUN.PSD can run in 8259 PIC mode before SetAdvIntMode),
     * and initialize BSP LAPIC_ID to 1 (2*cpu+1, leaving ID 0 for the 82489DX
     * I/O Unit so CAVERUN.PSD's _ApicArbsync write of ICR=0x00000001 to dest=0
     * does not inject vector 0x01 / TRAP 0001 into CPU 0!). */
    if (current_cpu && current_cpu->as) {
        unsigned cur = current_cpu->cpu_index;
        if (cur < CBUS2_MAX_CPUS && !s->lapic_inited[cur]) {
            s->lapic_inited[cur] = true;
            if (s->gen == 1) {
                X86CPU *x86 = X86_CPU(current_cpu);
                if (x86->apic_state && APIC_COMMON(x86->apic_state)->id == cur) {
                    address_space_stl_le(current_cpu->as, 0xFEE00020ULL,
                                         ((cur * 2U) + 1U) << 24,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
                }
                /* Now that CPU 0's LAPIC ID is moved off 0 (so IOAPIC MSIs no
                 * longer target 0xFEE00000), expose the 82489DX I/O Unit proxy
                 * at 0xFEE00000..0xFEE0001F for HALCBUS.DLL / CAVERUN.PSD. */
                memory_region_set_enabled(&s->i82489dx_io_proxy, true);
            }
            address_space_stl_le(current_cpu->as, 0xFEE000F0ULL, 0x000001FFU,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(current_cpu->as, 0xFEE000E0ULL, 0xFFFFFFFFU,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(current_cpu->as, 0xFEE000D0ULL,
                                 (cur < 8) ? ((1U << cur) << 24) : 0U,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
            if (s->gen != 1 || s->sig_hi_probed) {
                address_space_stl_le(current_cpu->as, 0xFEE00350ULL, 0x00010700U,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
            }
        }
    }
    if (off >= 0x0200 && current_cpu && current_cpu->as) {
        if (cpu_idx == 0 && off == 0x0800 && val == 0) {
            s->bridge_inited = true;
        }
        /* Accessing CBC CSR registers (TPR/HWMap/IntrConfig/IntrReq/EOI at
         * off >= 0x0200) enters CBC interrupt delivery mode (not 8259A PIC),
         * so mask LVT0 ExtINT and clear any latched ExtINT IRR bit. */
        address_space_stl_le(current_cpu->as, 0xFEE00350ULL, 0x00010700U,
                             MEMTXATTRS_UNSPECIFIED, NULL);
        X86CPU *x86 = X86_CPU(current_cpu);
        if (x86->apic_state) {
            APICCommonState *apic = APIC_COMMON(x86->apic_state);
            apic->irr[0] &= ~1U;
            apic_poll_irq(apic);
        }
    }

    /* C-Bus I port 0xF1 arbitration CSR hooks (gen == 1):
     *   Broadcast/System CSR (hw_id 0x0F) + 0x0008 = ArbSignal (arms port 0xF1)
     *   Responder CSR (hw_id N)           + 0x000C = ArbReset  (advances arb queue) */
    if (s->gen == 1) {
        if (cpu_idx == 0x0F && off == 0x0008 && (val & 0xFFU) == 0x01U) {
            s->arb_armed = true;
            fprintf(stderr, "[cbus1-arb] signal armed (pos=%u/%u)\n", s->arb_pos, s->arb_len);
        } else if (off == 0x000C && (val & 0xFFU) == 0x01U) {
            uint8_t expected = (s->arb_pos < s->arb_len) ? s->arb_queue[s->arb_pos] : 0;
            fprintf(stderr, "[cbus1-arb] reset hw_id=%u (expected=%u, fault=%d)\n",
                    cpu_idx, expected, (int)s->arb_fault_mode);
            if (s->arb_armed && s->arb_pos < s->arb_len && expected == cpu_idx &&
                s->arb_fault_mode != CBUS_ARB_FAULT_STUCK) {
                s->arb_pos++;
            }
        }
    }

    /* AP startup via CSR + 0x0000:
     *   C-Bus II (gen==2): write 0 to CSR[vcpu]+0x0000 after CBC bridge init
     *   C-Bus I  (gen==1): write 1 (ApStartCsrValue) to CSR[hw_id]+0x0000 -> translate hw_id->vcpu!
     *   Note: stock NT 4.0 C-Bus I programs the local APIC at 0xFEE00000 directly
     *   without touching CSR+0x0800, so allow gen==1 AP release once port 0xF1
     *   arbitration has completed (arb_pos >= arb_len) in addition to bridge_inited. */
    bool ap_start_ready = s->bridge_inited ||
                          (s->gen == 1 && s->arb_len > 0 && s->arb_pos >= s->arb_len);
    if (ap_start_ready && off == 0x0000 && current_cpu && current_cpu->as) {
        bool trigger = (s->gen == 1) ? ((val & 0xFFU) == 0x01U) : (val == 0);
        int target_vcpu = (s->gen == 1) ? (int)s->hw_id_to_vcpu[cpu_idx] : (int)cpu_idx;
        if (trigger && s->gen == 1 && target_vcpu < 0 && cpu_idx != 0x0F) {
            fprintf(stderr, "[cbus1] ERROR: attempted AP wakeup of ineligible hw_id=%u\n", cpu_idx);
        }
        if (trigger && target_vcpu >= 1 && target_vcpu < s->num_cpus &&
            !s->ap_started[target_vcpu]) {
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
            fprintf(stderr, "[cbus%u] StartupAp hw_id=%u -> vcpu=%d 40:67h=%04x:%04x (phys=0x%05x, SIPI=0x9E)\n",
                    s->gen, cpu_idx, target_vcpu, warm_cs, warm_ip, phys);
            /* Deliver INIT + SIPI directly to target_vcpu rather than routing by
             * physical APIC ID through 0xFEE00300/0x310. On C-Bus I, stock NT 4.0
             * (FUN_800200ac) reprograms CPU 0's LAPIC_ID to 1 (2*cpu+1), which
             * would collide with vCPU 1's reset APIC ID of 1 and reset CPU 0! */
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
    }

    /* C-Bus II CBC Hardware Interrupt Map (spec §4.2.30: 0x0600..0x0678, 16 IRQs x 8 bytes) -> IOAPIC
     * Decodes Figure 4-30 Mode bits (10:8):
     *   0 = disabled (masked), 1 = rising edge, 2 = falling edge,
     *   5 = high level, 6 = low level (PCI INTx / MCA shared level-triggered).
     * Primary bridge (cpu_idx == 0) owns IOAPIC pins 0..15 (IRQ 0 -> pin 2).
     * Independent secondary bridges (cpu_idx > 0) dynamically allocate free
     * IOAPIC pins 16..23 so they never overwrite primary bridge routes. */
    if (off >= 0x0600 && off < 0x0680 && (off & 7) == 0) {
        uint32_t irq = (off - 0x0600) >> 3;
        uint32_t vec = (uint32_t)(val & 0xFF);
        uint32_t mode = (uint32_t)((val >> 8) & 0x07);
        int16_t owner = (int16_t)((cpu_idx << 4) | irq);
        uint32_t pin = 0xFFU;

        s->bridge_hw_map[cpu_idx][irq] = (uint32_t)val;

        if (cpu_idx == 0) {
            pin = (irq == 0) ? 2 : irq;
            s->bridge_pin[0][irq] = (uint8_t)pin;
            s->ioapic_pin_owner[pin] = owner;
            s->irq_vec[irq] = (mode != 0) ? (uint8_t)vec : 0;
        } else {
            uint8_t cur_pin = s->bridge_pin[cpu_idx][irq];
            if (cur_pin < 24 && s->ioapic_pin_owner[cur_pin] == owner) {
                pin = cur_pin;
            } else if (mode != 0 && vec >= 0x10) {
                for (uint32_t p = 16; p < 24; p++) {
                    if (s->ioapic_pin_owner[p] < 0) {
                        pin = p;
                        s->bridge_pin[cpu_idx][irq] = (uint8_t)p;
                        s->ioapic_pin_owner[p] = owner;
                        break;
                    }
                }
            }
        }

        if (pin < 24) {
            uint32_t cur = current_cpu ? (uint32_t)current_cpu->cpu_index : 0;
            bool use_logical = (s->gen == 1 && cur < 8);
            uint32_t dest = use_logical ? ((1U << cur) << 24) : (cur << 24);
            uint32_t redir_lo = 0x00010000U; /* masked by default */
            if (mode != 0 && vec >= 0x10) {
                redir_lo = vec;
                if (use_logical) {
                    redir_lo |= 0x00000800U; /* Logical dest avoids 0xFEE00000 82489DX overlay */
                }
                if (mode == 5 || mode == 6) {
                    redir_lo |= 0x00008000U; /* IOAPIC level-triggered */
                }
                if (mode == 2 || mode == 6) {
                    redir_lo |= 0x00002000U; /* IOAPIC active-low polarity */
                }
            } else if (cpu_idx > 0) {
                s->ioapic_pin_owner[pin] = -1;
                s->bridge_pin[cpu_idx][irq] = 0xFFU;
            }
            fprintf(stderr, "[cbus2-irq] bridge=%u cur=%u irq=%u(pin=%u) vec=0x%02x mode=%u redir=0x%08x\n",
                    cpu_idx, current_cpu ? current_cpu->cpu_index : 0, irq, pin, vec, mode, redir_lo);
            address_space_stl_le(&address_space_memory, 0xFEC00000ULL,
                                 0x10U + pin * 2 + 1, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00010ULL,
                                 dest, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00000ULL,
                                 0x10U + pin * 2, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00010ULL,
                                 redir_lo, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }

    /* When an AP enables RTC IRQ 8 (0x0800 + vec*8 = 1) during HalpCalibrateStallExecution,
     * retarget IOAPIC pin 8 to current_cpu. Do NOT retarget PIT IRQ 0 away from CPU 0
     * because NT 4.0 runs KeUpdateSystemTime exclusively on CPU 0! */
    if (off >= 0x0800 && off < 0x1000 && (off & 7) == 0 && val == 1 && current_cpu) {
        uint8_t vec = (uint8_t)((off - 0x0800) >> 3);
        if (s->irq_vec[8] == vec && vec >= 0x10) {
            uint32_t pin = 8;
            uint32_t cur = (uint32_t)current_cpu->cpu_index;
            uint32_t dest = (s->gen == 1 && cur < 8) ? ((1U << cur) << 24) : (cur << 24);
            uint32_t redir_lo = (uint32_t)vec | ((s->gen == 1 && cur < 8) ? 0x00000800U : 0U);
            fprintf(stderr, "[cbus2-retarget] cur=%u irq=8(pin=8) vec=0x%02x\n",
                    cur, vec);
            address_space_stl_le(&address_space_memory, 0xFEC00000ULL,
                                 0x10U + pin * 2 + 1, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00010ULL,
                                 dest, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00000ULL,
                                 0x10U + pin * 2, MEMTXATTRS_UNSPECIFIED, NULL);
            address_space_stl_le(&address_space_memory, 0xFEC00010ULL,
                                 redir_lo, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }

    /* C-Bus Interrupt Request registers (0x1000..0x17F8, 8 bytes/vec):
     * On C-Bus I, CSR window index is hardware board ID -> translate to QEMU vCPU! */
    if (off >= 0x1000 && off < 0x1800 && (off & 7) == 0 && (val & 1) != 0 &&
        current_cpu && current_cpu->as) {
        uint8_t vec = (uint8_t)((off - 0x1000) >> 3);
        int target_vcpu = (s->gen == 1) ? (int)s->hw_id_to_vcpu[cpu_idx] : (int)cpu_idx;
        if (target_vcpu >= 0) {
            if (s->gen == 1 && vec == 0xEF) {
                static int ipilog = 0;
                if (ipilog < 40) {
                    ipilog++;
                    fprintf(stderr, "[cbus1-ipi] src_vcpu=%u -> dst_hwid=%u(vcpu=%d) vec=0x%02x\n",
                            current_cpu->cpu_index, cpu_idx, target_vcpu, vec);
                }
            }
            cbus2_queue_or_deliver_vec(s, (unsigned)target_vcpu, vec, current_cpu->as);
        }
    }

    if (off == 0x0200 && current_cpu && current_cpu->as) {
        /* C-Bus Task Priority (0x0200) -> mirror to LAPIC TPR (0xFEE00080).
         * Software/IPI vectors (0x1F APC, 0x2F DPC, 0xEF C-Bus I IPI, 0xFD C-Bus II IPI)
         * auto-clear on delivery and have no explicit EOI register write. */
        unsigned cur = current_cpu->cpu_index;
        uint8_t new_tpr = (uint8_t)(val & 0xFF);
        address_space_stl_le(current_cpu->as, 0xFEE00080ULL, (uint32_t)new_tpr,
                             MEMTXATTRS_UNSPECIFIED, NULL);
        if (cur < CBUS2_MAX_CPUS) {
            int top_isr = cbus2_highest_lapic_isr(current_cpu->as);
            if (top_isr == 0x1F || top_isr == 0x2F || top_isr == 0xEF || top_isr == 0xFD) {
                address_space_stl_le(current_cpu->as, 0xFEE000B0ULL, 0,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
            }
            /* Deliver any §4.2.35 queued Interrupt Pending vectors now unmasked */
            for (int v = 255; v > (int)new_tpr; v--) {
                if (s->intr_pending[cur][v]) {
                    s->intr_pending[cur][v] = 0;
                    address_space_stl_le(current_cpu->as, 0xFEE00310ULL,
                                         cbus2_target_lapic_id(cur) << 24,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
                    address_space_stl_le(current_cpu->as, 0xFEE00300ULL,
                                         0x00004000U | (uint32_t)v, MEMTXATTRS_UNSPECIFIED, NULL);
                }
            }
        }
    } else if (off == 0x0300) {
        /* CSR_SIMPL_ICR: if armed with an IPI vector (not 0x88D00 init), signal target CPU */
        uint8_t vec = (uint8_t)(val & 0xFF);
        if (vec != 0 && (uint32_t)val != 0x00088D00U) {
            uint32_t dest_id = (s->csr_regs[cpu_idx][0x0310 >> 2] >> 24) & 0x0F;
            CPUState *target = qemu_get_cpu(dest_id);
            if (target) {
                cpu_interrupt(target, CPU_INTERRUPT_HARD);
            }
        }
    } else if (off >= 0x0700 && off < 0x0800) {
        /* CSR_HW_INTR_EOI_BASE (0x0700): Hardware Interrupt EOI -> mirror to LAPIC EOI */
        s->csr_regs[cpu_idx][off >> 2] = 0;
        if (current_cpu && current_cpu->as) {
            address_space_stl_le(current_cpu->as, 0xFEE000B0ULL, 0,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
        }
    } else if (off >= 0x1800 && off < 0x2000 && (off & 7) == 0 &&
               current_cpu && current_cpu->as) {
        /* C-Bus II Interrupt Pending register (§4.2.35: 0x1800..0x1FF8):
         * Writing 1 sets the Interrupt Pending bit independent of Interrupt Config;
         * writing 0 cancels the pending vector in both shadow state and LAPIC IRR. */
        uint8_t vec = (uint8_t)((off - 0x1800) >> 3);
        if ((val & 1) != 0) {
            cbus2_queue_or_deliver_vec(s, cpu_idx, vec, current_cpu->as);
        } else {
            cbus2_clear_pending_vec(s, cpu_idx, vec);
        }
    }
}

static const MemoryRegionOps cbus2_csr_ops = {
    .read = cbus2_csr_read,
    .write = cbus2_csr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static uint64_t cbus2_cpuid_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    CPUState *cs = current_cpu;
    if (!s->rrd_rom_sys.enabled && cs && (X86_CPU(cs)->env.cr[0] & CR0_PG_MASK)) {
        memory_region_set_enabled(&s->rrd_rom_sys, true);
        fprintf(stderr, "[cbus%u] port 0xF1 probe (CR0.PG=1): exposed 0xE0000 RRD ROM\n", s->gen);
    }
    if (s->gen == 1) {
        if (s->arb_armed) {
            uint8_t id = (s->arb_pos < s->arb_len) ? (s->arb_queue[s->arb_pos] & 0x0FU) : 0U;
            fprintf(stderr, "[cbus1-arb] IN 0xF1 -> 0x%x (pos=%u/%u)\n", id, s->arb_pos, s->arb_len);
            if (id == 0) {
                s->arb_armed = false;
            }
            return id;
        }
        return (cs && cs->cpu_index < CBUS2_MAX_CPUS) ? (s->vcpu_to_hwid[cs->cpu_index] & 0x0FU) : 0;
    }
    return cs ? (cs->cpu_index & 0x0F) : 0;
}

static void cbus2_cpuid_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
}

static const MemoryRegionOps cbus2_cpuid_ops = {
    .read = cbus2_cpuid_read,
    .write = cbus2_cpuid_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t cbus2_ioapic_proxy_read(void *opaque, hwaddr addr, unsigned size)
{
    return address_space_ldl_le(&address_space_memory, 0xFEC00000ULL + (addr & 0xFF),
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static void cbus2_ioapic_proxy_write(void *opaque, hwaddr addr, uint64_t val,
                                     unsigned size)
{
    static uint32_t last_sel = 0;
    hwaddr off = addr & 0xFF;
    if (off == 0x00) {
        /* QEMU i440FX routes PIT IRQ 0 -> IOAPIC pin 2 (reg 0x14/0x15) instead of
         * pin 0 (0x10/0x11), whereas Corollary C-Bus I/II routes PIT IRQ 0 -> pin 0
         * and 8259 cascade/NMI -> pin 2. Swap pin 0 <-> pin 2 cleanly so writing
         * cascade/NMI on pin 2 never overwrites PIT IRQ 0! */
        uint32_t sel = (uint32_t)val;
        if (sel == 0x10 || sel == 0x11) {
            sel += 4;
        } else if (sel == 0x14 || sel == 0x15) {
            sel -= 4;
        }
        last_sel = sel;
        address_space_stl_le(&address_space_memory, 0xFEC00000ULL, sel,
                             MEMTXATTRS_UNSPECIFIED, NULL);
    } else if (off == 0x10) {
        uint32_t v = (uint32_t)val;
        uint32_t deliv_mode = (v >> 8) & 7U;
        if (last_sel >= 0x10 && (last_sel & 1) == 0) {
            if (deliv_mode == 7U) {
                /* 82489DX ExtINT passthrough (e.g. OS/2 CAVERUN.PSD MODE=8259):
                 * keep the QEMU IOAPIC pin masked so it does not double-read
                 * isa_pic alongside CPU 0's active LVT0 ExtINT path. */
                v |= 0x00010000U;
            } else if ((v & 0xFF) < 0x10) {
                /* Keep invalid x86 exception vectors (< 0x10, e.g. cascade 0x00
                 * or NMI 0x02) masked so they never trigger #DE/#NMI. */
                v |= 0x00010000U;
            } else if (!(v & 0x00010000U) && current_cpu && current_cpu->as) {
                /* Once the OS switches to 82489DX Symmetric IOAPIC mode by
                 * unmasking a real non-ExtINT vector (>= 0x10), mask LVT0 ExtINT
                 * on the programming CPU and clear any latched ExtINT bit
                 * (irr[0] bit 0) so legacy 8259A PIC vectors (or stale intno=-1
                 * / #GP(0xFFFA)) cannot fire after switching to IOAPIC! */
                address_space_stl_le(current_cpu->as, 0xFEE00350ULL, 0x00010700U,
                                     MEMTXATTRS_UNSPECIFIED, NULL);
                X86CPU *x86 = X86_CPU(current_cpu);
                if (x86->apic_state) {
                    APICCommonState *apic = APIC_COMMON(x86->apic_state);
                    apic->irr[0] &= ~1U;
                    apic_poll_irq(apic);
                }
            }
        }
        static int ilog = 0;
        if (ilog < 40) {
            ilog++;
            fprintf(stderr, "[cbus2-ioapic] reg=0x%02x val=0x%08x\n", last_sel, v);
        }
        address_space_stl_le(&address_space_memory, 0xFEC00010ULL, v,
                             MEMTXATTRS_UNSPECIFIED, NULL);
    }
}

static const MemoryRegionOps cbus2_ioapic_proxy_ops = {
    .read = cbus2_ioapic_proxy_read,
    .write = cbus2_ioapic_proxy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void cbus2_rrd_pg_poll(void *opaque)
{
    CorollaryCbus2State *s = opaque;
    if (s->rrd_rom_sys.enabled) {
        return;
    }
    CPUState *cpu0 = qemu_get_cpu(0);
    if (cpu0 && (X86_CPU(cpu0)->env.cr[0] & CR0_PG_MASK)) {
        memory_region_set_enabled(&s->rrd_rom_sys, true);
        fprintf(stderr, "[cbus%u] CR0.PG=1 detected: exposed 0xE0000 RRD ROM\n", s->gen);
        return;
    }
    timer_mod(s->rrd_pg_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 50);
}

static uint64_t cbus2_sig_hi_read(void *opaque, hwaddr addr, unsigned size)
{
    static const uint8_t sig[16] = "Corollary\0\0\0\0\0\0";
    CorollaryCbus2State *s = opaque;
    /* Once the OS HAL (with paging enabled, CR0.PG=1) probes the top-of-4GB
     * Corollary signature (0xFFFEFFF0), BIOS POST is finished; expose RRD at
     * 0xE0000 above PAM shadow RAM so stock SeaBIOS boots read RRD cleanly. */
    if (current_cpu && (X86_CPU(current_cpu)->env.cr[0] & CR0_PG_MASK)) {
        s->sig_hi_probed = true;
        if (!s->rrd_rom_sys.enabled) {
            memory_region_set_enabled(&s->rrd_rom_sys, true);
        }
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < size && (addr + i) < 16; i++) {
        v |= ((uint64_t)sig[addr + i]) << (i * 8);
    }
    return v;
}

static void cbus2_sig_hi_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
}

static const MemoryRegionOps cbus2_sig_hi_ops = {
    .read = cbus2_sig_hi_read,
    .write = cbus2_sig_hi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cbus2_setup_hwid_map(CorollaryCbus2State *s)
{
    for (int i = 0; i < 16; i++) {
        s->hw_id_to_vcpu[i] = -1;
    }
    for (int i = 0; i < CBUS2_MAX_CPUS; i++) {
        s->vcpu_to_hwid[i] = (uint8_t)i;
    }

    if (s->gen == 1) {
        uint8_t ap1 = (s->ap1_hwid >= 1 && s->ap1_hwid <= 14 && s->ap1_hwid != 3)
                      ? s->ap1_hwid : 5;
        s->hw_id_to_vcpu[0] = 0;
        s->vcpu_to_hwid[0] = 0;
        for (uint8_t k = 1; k < s->num_cpus && k < CBUS2_MAX_CPUS; k++) {
            uint8_t hid = (k == 1) ? ap1 : (uint8_t)((ap1 + k) & 0x0EU);
            if (hid == 0 || hid == 3 || hid == 0x0F) {
                hid = (uint8_t)(k + 6);
            }
            s->hw_id_to_vcpu[hid] = (int8_t)k;
            s->vcpu_to_hwid[k] = hid;
        }
    } else {
        for (uint8_t i = 0; i < s->num_cpus && i < CBUS2_MAX_CPUS; i++) {
            s->hw_id_to_vcpu[i] = (int8_t)i;
            s->vcpu_to_hwid[i] = i;
        }
    }
}

static void cbus2_populate_rrd(CorollaryCbus2State *s, uint8_t *buf)
{
    static const char copyright[] =
        "Copyright(C) Corollary, Inc. 1991. All Rights Reserved";
    uint32_t off = 0;
    uint8_t n = s->num_cpus;

    if (n < 1) {
        n = 1;
    }
    if (n > CBUS2_MAX_CPUS) {
        n = CBUS2_MAX_CPUS;
    }

    memset(buf, 0, CBUS2_RRD_SIZE);
    memcpy(buf + 0x0040, copyright, sizeof(copyright));

    /* TLV chain starting at 0x0100: signature 0xFEEDBEEF (id, size=0) */
    off = 0x0100;
    stl_le_p(buf + off + 0, 0xFEEDBEEFU);
    stl_le_p(buf + off + 4, 0);
    off += 8;

    if (s->gen == 1) {
        /* C-Bus I ExtID Info Table:
         *   [0] System/Broadcast CSR (BoardType 0x0F -> 0xFE0F0000)
         *   [1] BSP CPU 0 (hw_id=0, Entry[3] & 0x40 set)
         *   [opt] Ineligible early CPU board (hw_id=3, Entry[3] & 0x40 == 0)
         *   [..] Eligible APs with non-matching hw_id (e.g. CPU 1 -> hw_id=5 @ 0xFE050000)
         *   [..] Memory board + 0x7F sentinel */
        uint32_t rec = 0;
        uint32_t total = 1U + (uint32_t)n + (s->early_board ? 1U : 0U) + 2U;
        uint32_t extid_size = total * 24U;
        stl_le_p(buf + off + 0, 0x01BADCABU);
        stl_le_p(buf + off + 4, extid_size);
        off += 8;

        /* Record 0: BSP CPU 0 (MUST be index 0! OS/2 CAVERUN.PSD indexes
         * _CbusExtIDTable[cpu_num] directly in _IrqEOI to test bit 6 = 0x40!) */
        {
            uint8_t *e = buf + off + (rec++) * 24;
            stl_le_p(e + 0, 0x80U | 0U);
            stl_le_p(e + 4, (uint32_t)CBUS2_CSR_PHYS);
            stl_le_p(e + 8, 0x00010000U);
            stl_le_p(e + 12, 0x00000048U); /* bit 6 (0x40) = advanced intr ctl, bit 3 = I/O bridge */
        }
        /* Eligible APs (CPU k -> non-matching hw_id = vcpu_to_hwid[k]) */
        for (uint8_t k = 1; k < n; k++) {
            uint8_t hid = s->vcpu_to_hwid[k];
            uint8_t *e = buf + off + (rec++) * 24;
            stl_le_p(e + 0, 0x80U | hid);
            stl_le_p(e + 4, (uint32_t)(CBUS2_CSR_PHYS + (uint32_t)hid * 0x10000U));
            stl_le_p(e + 8, 0x00010000U);
            stl_le_p(e + 12, 0x00000040U); /* bit 6 = eligible AP */
        }
        /* Optional ineligible early C-Bus I CPU board (hw_id=3, bit 6 == 0) */
        if (s->early_board) {
            uint8_t *e = buf + off + (rec++) * 24;
            stl_le_p(e + 0, 0x80U | 3U);
            stl_le_p(e + 4, (uint32_t)(CBUS2_CSR_PHYS + 3U * 0x10000U));
            stl_le_p(e + 8, 0x00010000U);
            stl_le_p(e + 12, 0x00000000U); /* NO bit 6 -> must be filtered! */
        }
        /* Broadcast / System CSR (0x0F) */
        {
            uint8_t *e = buf + off + (rec++) * 24;
            stl_le_p(e + 0, 0x0000000FU);
            stl_le_p(e + 4, (uint32_t)(CBUS2_CSR_PHYS + 0x0FU * 0x10000U));
            stl_le_p(e + 8, 0x00010000U);
            stl_le_p(e + 12, 0x00000000U);
        }
        /* Memory board */
        {
            uint8_t *m = buf + off + (rec++) * 24;
            stl_le_p(m + 0, 0x00090010U);
            stl_le_p(m + 4, 0x00000000U);
            stl_le_p(m + 8, 0x10000000U);
            stl_le_p(m + 12, 0x00000000U);
            stl_le_p(m + 16, 0xFE100000U);
            stl_le_p(m + 20, 0x00004000U);
        }
        stl_le_p(buf + off + (rec++) * 24, 0x7FU);
        off += extid_size;

        /* C-Bus I ExtCfg Info Table (0xDEEDCAFE, 0x80 bytes) */
        stl_le_p(buf + off + 0, 0xDEEDCAFEU);
        stl_le_p(buf + off + 4, 0x80);
        off += 8;
        stl_le_p(buf + off + 0x08, 0x00100000U); /* ResetVectorPhys */
        buf[off + 0x10] = 0x00;                  /* BspBoardType = 0 */
        buf[off + 0x11] = 0x01;                  /* Enable base memory region */
        stl_le_p(buf + off + 0x14, 0x00000000U); /* ApStartCsrOffset = +0x0000 */
        stl_le_p(buf + off + 0x18, 0x00000001U); /* ApStartCsrValue  = 0x01 */
        stl_le_p(buf + off + 0x1C, 0x00000004U); /* ApCsrInitOffset  = +0x0004 */
        stl_le_p(buf + off + 0x20, 0x00000001U); /* ApCsrInitValue   = 0x01 */
        stl_le_p(buf + off + 0x24, 0x00000008U); /* ArbSignalOffset  = +0x0008 */
        stl_le_p(buf + off + 0x28, 0x00000001U); /* ArbSignalValue   = 0x01 */
        stl_le_p(buf + off + 0x2C, 0x0000000CU); /* ArbResetOffset   = +0x000C */
        stl_le_p(buf + off + 0x30, 0x00000001U); /* ArbResetValue    = 0x01 */
        stl_le_p(buf + off + 0x64, 0x00000002U); /* CBUS_GEN_FLAG_CBUS1 (0x02) */
        stl_le_p(buf + off + 0x68, 0x00000024U); /* CBUS_FEATURE_CBC_EXTENDED (0x24) */
        stl_le_p(buf + off + 0x6C, 0x0000000FU); /* SystemCsrBoardType = 15 & max arb retries = 15 */
        off += 0x80;

        stl_le_p(buf + off + 0, 0);
        stl_le_p(buf + off + 4, 0);
        return;
    }

    /* C-Bus II TLV 1: ExtID Info Table (0x01BADCAB, 24-byte entries: N CPUs + 1 Memory + 1 System CSR + 0x7F) */
    uint32_t extid_size = (uint32_t)(n + 3) * 24U;
    stl_le_p(buf + off + 0, 0x01BADCABU);
    stl_le_p(buf + off + 4, extid_size);
    off += 8;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t *e = buf + off + i * 24;
        stl_le_p(e + 0, 0x80U | i);                 /* Present CPU | proc_id */
        stl_le_p(e + 4, (uint32_t)(CBUS2_CSR_PHYS + (uint32_t)i * 0x10000U));
        stl_le_p(e + 8, 0x00010000U);               /* 64 KiB CSR window */
        /* Bit 5 (0x20) = C-Bus II CBC (populates Cbus2IpiRegister[cpu] @ +0x17E8);
         * Bit 3 (0x08) = I/O Bridge on BSP */
        stl_le_p(e + 12, (i == 0) ? 0x00000028U : 0x00000020U);
    }
    /* Memory Board entry (SubType=9, bit 7=0 -> CbusAddMemoryRegion(0, 256 MiB)) */
    {
        uint8_t *m = buf + off + n * 24;
        stl_le_p(m + 0, 0x00090010U);               /* SubType=9 (Memory), id=0x10, bit7=0 */
        stl_le_p(m + 4, 0x00000000U);               /* RAM base = 0 */
        stl_le_p(m + 8, 0x10000000U);               /* RAM length = 256 MiB */
        stl_le_p(m + 12, 0x00000000U);
        stl_le_p(m + 16, 0xFE100000U);              /* Memory Board CSR phys base (above 16 CPU CSRs) */
        stl_le_p(m + 20, 0x00004000U);              /* Memory Board CSR len = 16 KiB */
    }
    /* System CSR Board entry (matches HWCFG_SYSTEM_CSR_BOARD_TYPE = 0x7E -> SystemTimer @ +0x2000) */
    {
        uint8_t *sb = buf + off + (n + 1) * 24;
        stl_le_p(sb + 0, 0x0000007EU);              /* BoardType = 0x7E (System CSR) */
        stl_le_p(sb + 4, (uint32_t)CBUS2_CSR_PHYS); /* System CSR phys base = 0xFE000000 */
        stl_le_p(sb + 8, 0x00010000U);              /* 64 KiB window (incl. +0x2000 SystemTimer) */
        stl_le_p(sb + 12, 0x00000000U);
    }
    stl_le_p(buf + off + (n + 2) * 24, 0x7FU);      /* Sentinel */
    off += extid_size;

    /* TLV 2: ExtCfg Info Table (0xDEEDCAFE, size=0x80 >= 0x70) */
    stl_le_p(buf + off + 0, 0xDEEDCAFEU);
    stl_le_p(buf + off + 4, 0x80);
    off += 8;
    buf[off + 0x10] = 0x00;        /* BSP processor ID = 0 */
    buf[off + 0x11] = 0x01;        /* Enable base memory region -> HalpMemoryMapCount >= 1 */
    buf[off + 0x64] = 0x04;        /* CBUS_GEN_FLAG_CBUS2 (selects Cbus2Ops @ 0x80018ca8) */
    buf[off + 0x68] = 0x20;        /* CBUS_FEATURE_APIC_PRESENT */
    buf[off + 0x6C] = 0x7E;        /* HWCFG_SYSTEM_CSR_BOARD_TYPE (distinct from BSP 0!) */
    off += 0x80;

    /* Terminator (id = 0, size = 0) */
    stl_le_p(buf + off + 0, 0);
    stl_le_p(buf + off + 4, 0);
}

/* EISA Slot 0 (System Board ID: COR0001 = 0x0E, 0x52, 0x00, 0x01) */
static uint64_t cbus2_eisa_slot0_read(void *opaque, hwaddr addr, unsigned size)
{
    static const uint8_t id[4] = { 0x0E, 0x52, 0x00, 0x01 };
    uint64_t v = 0;
    for (unsigned i = 0; i < size && (addr + i) < 4; i++) {
        v |= (uint64_t)id[addr + i] << (i * 8);
    }
    return v;
}

static void cbus2_eisa_slot0_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
}

static const MemoryRegionOps cbus2_eisa_slot0_ops = {
    .read = cbus2_eisa_slot0_read,
    .write = cbus2_eisa_slot0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void cbus2_eisa_update_irq(CorollaryCbus2State *s)
{
    if (s->eisa_irq_line) {
        qemu_set_irq(s->eisa_irq_line, (s->eisa_irq_a || s->eisa_irq_b) ? 1 : 0);
    }
}

/* Real Intel 8237A (QEMU hw/dma/i8257.c) channel 5 subordinate DMA callback */
static int cbus2_isa_dma5_handler(void *opaque, int nchan, int pos, int size)
{
    CorollaryCbus2State *s = opaque;
    IsaDmaClass *k = ISADMA_GET_CLASS(s->isa_dma5);
    int xfer = size;

    if (s->eisa_dma5_cmd == 0 || size <= 0) {
        return 0;
    }
    if (xfer > CBUS2_EISA_FIFO_SZ) {
        xfer = CBUS2_EISA_FIFO_SZ;
    }
    if (s->eisa_dma5_cmd == 3 && xfer >= 2) {
        /* Half-transfer to exercise real 8237A residual count in HalReadDmaCounter */
        xfer /= 2;
    }

    if (s->eisa_dma5_cmd == 1 || s->eisa_dma5_cmd == 3) {
        uint8_t tmp[CBUS2_EISA_FIFO_SZ];
        k->read_memory(s->isa_dma5, nchan, tmp, pos, xfer);
        for (int i = 0; i < xfer; i++) {
            s->eisa_dma5_fifo[i] = tmp[i] ^ 0x3CU;
        }
        fprintf(stderr, "[cbus2-8237] ch=%d RAM->FIFO pos=%d xfer=%d/%d\n",
                nchan, pos, xfer, size);
    } else if (s->eisa_dma5_cmd == 2) {
        k->write_memory(s->isa_dma5, nchan, s->eisa_dma5_fifo, pos, xfer);
        fprintf(stderr, "[cbus2-8237] ch=%d FIFO->RAM pos=%d xfer=%d/%d\n",
                nchan, pos, xfer, size);
    }

    s->eisa_dma5_cmd = 0;
    k->release_DREQ(s->isa_dma5, nchan);
    s->eisa_status |= 0x84U;
    s->eisa_irq_a = true;
    cbus2_eisa_update_irq(s);
    return xfer;
}

/* EISA Slot 1 (24-bit EISA DMA/IRQ + real 8237A ch5 + shared-IRQ peer: COR1001)
 *   +0x00..+0x03 (RO): EISA Compressed ID
 *   +0x04        (RW): Expansion Board Control (bit 0 = ENABLE)
 *   +0x08..+0x0B (RW): 24-bit DMA physical address (masked to 0x00FFFFFF!)
 *   +0x0C..+0x0D (RW): DMA transfer length (1..4096)
 *   +0x0E        (RW): Command/Status:
 *                        WR 0x01 = 24-bit BM DMA RAM->FIFO (stores byte ^ 0xA5), raises IRQ A
 *                        WR 0x02 = 24-bit BM DMA FIFO->RAM, raises IRQ A
 *                        WR 0x05 = Real 8237A ch5 subordinate DMA RAM->FIFO (^ 0x3C), raises IRQ A
 *                        WR 0x06 = Real 8237A ch5 subordinate DMA FIFO->RAM, raises IRQ A
 *                        WR 0x07 = Real 8237A ch5 partial (1/2) RAM->FIFO, raises IRQ A
 *                        WR 0x10 = Assert IRQ A directly
 *                        WR 0x80 = Ack/clear IRQ A
 *                        RD      = status (bit 7 = IRQ A)
 *   +0x0F        (RW): Shared-IRQ Peer Device B:
 *                        WR 0x10 = Assert IRQ B on shared wire-OR EISA IRQ line
 *                        WR 0x80 = Ack/clear IRQ B
 *                        RD      = peer status (bit 7 = IRQ B) */
static uint64_t cbus2_eisa_slot1_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    static const uint8_t id[4] = { 0x0E, 0x52, 0x10, 0x01 };
    uint64_t v = 0;

    for (unsigned i = 0; i < size; i++) {
        hwaddr a = addr + i;
        uint8_t b = 0xFF;
        if (a < 4) {
            b = id[a];
        } else if (a == 4) {
            b = s->eisa_ctrl;
        } else if (a >= 8 && a < 12) {
            b = (uint8_t)((s->eisa_dma_addr >> ((a - 8) * 8)) & 0xFFU);
        } else if (a == 12) {
            b = (uint8_t)(s->eisa_dma_len & 0xFFU);
        } else if (a == 13) {
            b = (uint8_t)((s->eisa_dma_len >> 8) & 0xFFU);
        } else if (a == 14) {
            b = (s->eisa_status & 0x7FU) | (s->eisa_irq_a ? 0x80U : 0x00U);
        } else if (a == 15) {
            b = (s->eisa_peer_status & 0x7FU) | (s->eisa_irq_b ? 0x80U : 0x00U);
        }
        v |= (uint64_t)b << (i * 8);
    }
    return v;
}

static void cbus2_eisa_slot1_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
    CorollaryCbus2State *s = opaque;

    for (unsigned i = 0; i < size; i++) {
        hwaddr a = addr + i;
        uint8_t b = (uint8_t)((val >> (i * 8)) & 0xFFU);
        if (a == 4) {
            s->eisa_ctrl = b;
        } else if (a >= 8 && a < 12) {
            unsigned shift = (unsigned)((a - 8) * 8);
            s->eisa_dma_addr = (s->eisa_dma_addr & ~(0xFFU << shift)) | ((uint32_t)b << shift);
            s->eisa_dma_addr &= 0x00FFFFFFU; /* Strict 24-bit hardware address bus! */
        } else if (a == 12) {
            s->eisa_dma_len = (s->eisa_dma_len & 0xFF00U) | b;
        } else if (a == 13) {
            s->eisa_dma_len = (s->eisa_dma_len & 0x00FFU) | ((uint16_t)b << 8);
        } else if (a == 14) {
            uint32_t len = s->eisa_dma_len;
            if (len > CBUS2_EISA_FIFO_SZ) {
                len = CBUS2_EISA_FIFO_SZ;
            }
            if (b == 0x01 && len > 0) {
                uint8_t tmp[CBUS2_EISA_FIFO_SZ];
                address_space_read(&address_space_memory, s->eisa_dma_addr,
                                   MEMTXATTRS_UNSPECIFIED, tmp, len);
                for (uint32_t k = 0; k < len; k++) {
                    s->eisa_fifo[k] = tmp[k] ^ 0xA5U;
                }
                s->eisa_status |= 0x81U;
                s->eisa_irq_a = true;
                fprintf(stderr, "[cbus2-eisa] DMA WRITE addr=0x%06x len=%u -> raise IRQ %u\n",
                        s->eisa_dma_addr, len, s->eisa_irq);
                cbus2_eisa_update_irq(s);
            } else if (b == 0x02 && len > 0) {
                address_space_write(&address_space_memory, s->eisa_dma_addr,
                                    MEMTXATTRS_UNSPECIFIED, s->eisa_fifo, len);
                s->eisa_status |= 0x82U;
                s->eisa_irq_a = true;
                fprintf(stderr, "[cbus2-eisa] DMA READ  addr=0x%06x len=%u -> raise IRQ %u\n",
                        s->eisa_dma_addr, len, s->eisa_irq);
                cbus2_eisa_update_irq(s);
            } else if ((b == 0x05 || b == 0x06 || b == 0x07) && s->isa_dma5) {
                IsaDmaClass *k = ISADMA_GET_CLASS(s->isa_dma5);
                s->eisa_dma5_cmd = (b == 0x05) ? 1 : ((b == 0x06) ? 2 : 3);
                k->hold_DREQ(s->isa_dma5, 5);
                k->schedule(s->isa_dma5);
            } else if (b == 0x10) {
                s->eisa_irq_a = true;
                cbus2_eisa_update_irq(s);
            } else if (b == 0x80) {
                s->eisa_status &= ~0x80U;
                s->eisa_irq_a = false;
                cbus2_eisa_update_irq(s);
            }
        } else if (a == 15) {
            if (b == 0x10) {
                s->eisa_peer_status |= 0x01U;
                s->eisa_irq_b = true;
                cbus2_eisa_update_irq(s);
            } else if (b == 0x80) {
                s->eisa_irq_b = false;
                cbus2_eisa_update_irq(s);
            }
        }
    }
}

static const MemoryRegionOps cbus2_eisa_slot1_ops = {
    .read = cbus2_eisa_slot1_read,
    .write = cbus2_eisa_slot1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ======================================================================
 * MCA Virtual Silicon (POS 0x96/0x100..0x107, Extended DMA 0x18/0x1A,
 * and Dual Adapters at 0x2400 / 0x2410 Sharing Wire-OR Level IRQ)
 * ====================================================================== */

static void cbus2_mca_update_irq(CorollaryCbus2State *s)
{
    if (s->mca_irq_line) {
        int level = (s->mca_deva_irq || s->mca_devb_irq) ? 1 : 0;
        qemu_set_irq(s->mca_irq_line, level);
    }
}

static uint64_t cbus2_mca_pos_sel_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    return s->mca_slot_sel;
}

static void cbus2_mca_pos_sel_write(void *opaque, hwaddr addr, uint64_t val,
                                    unsigned size)
{
    CorollaryCbus2State *s = opaque;
    s->mca_slot_sel = (uint8_t)(val & 0xFFU);
    s->mca_pos_subaddr = 0;
    s->mca_pos_ext_active = false;
}

static const MemoryRegionOps cbus2_mca_pos_sel_ops = {
    .read = cbus2_mca_pos_sel_read,
    .write = cbus2_mca_pos_sel_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t cbus2_mca_pos_regs_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    static const uint8_t ext0[16] = "MCA0-POS-EXT-OK!";
    static const uint8_t ext1[16] = "MCA1-POS-EXT-OK!";
    uint64_t v = 0;

    if ((s->mca_slot_sel & 0x08U) == 0) {
        return (size == 1) ? 0xFFULL : 0xFFFFFFFFULL;
    }
    uint8_t slot = s->mca_slot_sel & 0x07U;
    uint8_t base0[6] = { 0x01, 0x72, 0x01, s->mca_irq, 0x20, 0x05 };
    uint8_t base1[6] = { 0x02, 0x72, 0x01, s->mca_irq, 0x21, 0x00 };

    for (unsigned i = 0; i < size; i++) {
        hwaddr r = addr + i;
        uint8_t b = 0xFFU;
        if (slot == 0 || slot == 1) {
            const uint8_t *base = (slot == 0) ? base0 : base1;
            const uint8_t *ext  = (slot == 0) ? ext0 : ext1;
            if (r == 3 && s->mca_pos_ext_active) {
                uint32_t idx = (uint32_t)s->mca_pos_subaddr * 2U;
                b = (idx < 16U) ? ext[idx] : 0x00U;
            } else if (r == 4 && s->mca_pos_ext_active) {
                uint32_t idx = (uint32_t)s->mca_pos_subaddr * 2U + 1U;
                b = (idx < 16U) ? ext[idx] : 0x00U;
            } else if (r < 6) {
                b = base[r];
            } else if (r == 6) {
                b = (uint8_t)(s->mca_pos_subaddr & 0xFFU);
            } else if (r == 7) {
                b = (uint8_t)((s->mca_pos_subaddr >> 8) & 0xFFU);
            }
        }
        v |= (uint64_t)b << (i * 8);
    }
    return v;
}

static void cbus2_mca_pos_regs_write(void *opaque, hwaddr addr, uint64_t val,
                                     unsigned size)
{
    CorollaryCbus2State *s = opaque;
    if ((s->mca_slot_sel & 0x08U) == 0) {
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        hwaddr r = addr + i;
        uint8_t b = (uint8_t)((val >> (i * 8)) & 0xFFU);
        if (r == 6) {
            s->mca_pos_subaddr = (s->mca_pos_subaddr & 0xFF00U) | b;
            s->mca_pos_ext_active = true;
        } else if (r == 7) {
            s->mca_pos_subaddr = (s->mca_pos_subaddr & 0x00FFU) | ((uint16_t)b << 8);
            s->mca_pos_ext_active = true;
        }
    }
}

static const MemoryRegionOps cbus2_mca_pos_regs_ops = {
    .read = cbus2_mca_pos_regs_read,
    .write = cbus2_mca_pos_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 2 },
};

static uint64_t cbus2_mca_dma_func_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0xFF;
}

static void cbus2_mca_dma_func_write(void *opaque, hwaddr addr, uint64_t val,
                                     unsigned size)
{
    CorollaryCbus2State *s = opaque;
    uint8_t f = (uint8_t)(val & 0xFFU);
    uint8_t cmd = f & 0xF0U;
    uint8_t ch = f & 0x07U;

    s->mca_dma_func = f;
    s->mca_dma_byte_idx = 0;

    if (cmd == 0x90U) {
        s->mca_dma[ch].masked = true;
    } else if (cmd == 0xA0U) {
        s->mca_dma[ch].masked = false;
    }
}

static const MemoryRegionOps cbus2_mca_dma_func_ops = {
    .read = cbus2_mca_dma_func_read,
    .write = cbus2_mca_dma_func_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t cbus2_mca_dma_exec_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    uint8_t cmd = s->mca_dma_func & 0xF0U;
    uint8_t ch = s->mca_dma_func & 0x07U;
    uint8_t b = 0xFFU;

    if (cmd == 0x50U) {
        if (s->mca_dma_byte_idx == 0) {
            b = (uint8_t)(s->mca_dma[ch].count & 0xFFU);
            s->mca_dma_byte_idx = 1;
        } else {
            b = (uint8_t)((s->mca_dma[ch].count >> 8) & 0xFFU);
            s->mca_dma_byte_idx = 0;
        }
    }
    return b;
}

static void cbus2_mca_dma_exec_write(void *opaque, hwaddr addr, uint64_t val,
                                     unsigned size)
{
    CorollaryCbus2State *s = opaque;
    uint8_t cmd = s->mca_dma_func & 0xF0U;
    uint8_t ch = s->mca_dma_func & 0x07U;
    uint8_t b = (uint8_t)(val & 0xFFU);

    if (cmd == 0x20U) {
        /* 3-byte 24-bit physical memory address */
        if (s->mca_dma_byte_idx == 0) {
            s->mca_dma[ch].addr = (s->mca_dma[ch].addr & 0x00FFFF00U) | b;
            s->mca_dma_byte_idx = 1;
        } else if (s->mca_dma_byte_idx == 1) {
            s->mca_dma[ch].addr = (s->mca_dma[ch].addr & 0x00FF00FFU) | ((uint32_t)b << 8);
            s->mca_dma_byte_idx = 2;
        } else {
            s->mca_dma[ch].addr = (s->mca_dma[ch].addr & 0x0000FFFFU) | ((uint32_t)b << 16);
            s->mca_dma_byte_idx = 0;
        }
        s->mca_dma[ch].addr &= 0x00FFFFFFU;
    } else if (cmd == 0x40U) {
        /* 2-byte transfer count */
        if (s->mca_dma_byte_idx == 0) {
            s->mca_dma[ch].count = (s->mca_dma[ch].count & 0xFF00U) | b;
            s->mca_dma_byte_idx = 1;
        } else {
            s->mca_dma[ch].count = (s->mca_dma[ch].count & 0x00FFU) | ((uint16_t)b << 8);
            s->mca_dma_byte_idx = 0;
        }
    } else if (cmd == 0x70U) {
        s->mca_dma[ch].mode = b;
    }
}

static const MemoryRegionOps cbus2_mca_dma_exec_ops = {
    .read = cbus2_mca_dma_exec_read,
    .write = cbus2_mca_dma_exec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* MCA Adapter A (Slot 0, 0x2400): Subordinate MCA DMA ch 5 + Shared Level IRQ 11 */
static uint64_t cbus2_mca_deva_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    if (addr == 0) {
        return s->mca_deva_status | (s->mca_deva_irq ? 0x80U : 0x00U);
    }
    return 0xFFU;
}

static void cbus2_mca_deva_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    CorollaryCbus2State *s = opaque;
    uint8_t b = (uint8_t)(val & 0xFFU);
    if (addr != 0) {
        return;
    }
    if (b == 0x01U || b == 0x03U) {
        /* Trigger MCA Extended Subordinate DMA on channel 5 */
        CbusMcaDmaChan *ch = &s->mca_dma[5];
        if (!ch->masked && (ch->mode & 0x04U) != 0) {
            bool is_word = (ch->mode & 0x40U) != 0;
            bool to_ram  = (ch->mode & 0x08U) != 0;
            uint32_t units = (uint32_t)ch->count + 1U;
            uint32_t bytes = is_word ? (units << 1) : units;
            if (bytes > CBUS2_MCA_FIFO_SZ) {
                bytes = CBUS2_MCA_FIFO_SZ;
            }
            uint32_t paddr = ch->addr & 0x00FFFFFFU;
            if (!to_ram) {
                uint8_t tmp[CBUS2_MCA_FIFO_SZ];
                address_space_read(&address_space_memory, paddr,
                                   MEMTXATTRS_UNSPECIFIED, tmp, bytes);
                for (uint32_t k = 0; k < bytes; k++) {
                    s->mca_fifo[k] = tmp[k] ^ 0x5AU;
                }
                s->mca_deva_status |= 0x01U;
                fprintf(stderr, "[cbus2-mca] DMA5 WRITE paddr=0x%06x bytes=%u word=%d\n",
                        paddr, bytes, is_word ? 1 : 0);
            } else {
                address_space_write(&address_space_memory, paddr,
                                    MEMTXATTRS_UNSPECIFIED, s->mca_fifo, bytes);
                s->mca_deva_status |= 0x02U;
                fprintf(stderr, "[cbus2-mca] DMA5 READ  paddr=0x%06x bytes=%u word=%d\n",
                        paddr, bytes, is_word ? 1 : 0);
            }
            /* b==0x03 simulates partial transfer leaving exact half residual for HalReadDmaCounter */
            if (b == 0x03U && units >= 2U) {
                ch->count = (uint16_t)((units / 2U) - 1U);
            } else {
                ch->count = 0xFFFFU; /* terminal count -> (count + 1) & 0xFFFF == 0 */
            }
            s->mca_deva_irq = true;
            cbus2_mca_update_irq(s);
        }
    } else if (b == 0x10U) {
        s->mca_deva_irq = true;
        cbus2_mca_update_irq(s);
    } else if (b == 0x80U) {
        s->mca_deva_irq = false;
        cbus2_mca_update_irq(s);
    }
}

static const MemoryRegionOps cbus2_mca_deva_ops = {
    .read = cbus2_mca_deva_read,
    .write = cbus2_mca_deva_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* MCA Adapter B (Slot 1, 0x2410): Shared Level-Triggered IRQ 11 Peer */
static uint64_t cbus2_mca_devb_read(void *opaque, hwaddr addr, unsigned size)
{
    CorollaryCbus2State *s = opaque;
    if (addr == 0) {
        return s->mca_devb_status | (s->mca_devb_irq ? 0x80U : 0x00U);
    }
    return 0xFFU;
}

static void cbus2_mca_devb_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    CorollaryCbus2State *s = opaque;
    uint8_t b = (uint8_t)(val & 0xFFU);
    if (addr != 0) {
        return;
    }
    if (b == 0x10U) {
        s->mca_devb_status |= 0x01U;
        s->mca_devb_irq = true;
        cbus2_mca_update_irq(s);
    } else if (b == 0x80U) {
        s->mca_devb_irq = false;
        cbus2_mca_update_irq(s);
    }
}

static const MemoryRegionOps cbus2_mca_devb_ops = {
    .read = cbus2_mca_devb_read,
    .write = cbus2_mca_devb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void corollary_cbus2_realize(DeviceState *dev, Error **errp)
{
    CorollaryCbus2State *s = COROLLARY_CBUS2(dev);
    ISADevice *isadev = ISA_DEVICE(dev);

    if (s->gen != 1 && s->gen != 2) {
        error_setg(errp, "Invalid gen %u (expected 1 or 2)", s->gen);
        return;
    }

    if (!s->arb_fault || strcmp(s->arb_fault, "none") == 0) {
        s->arb_fault_mode = CBUS_ARB_FAULT_NONE;
    } else if (strcmp(s->arb_fault, "unmapped") == 0) {
        s->arb_fault_mode = CBUS_ARB_FAULT_UNMAPPED;
    } else if (strcmp(s->arb_fault, "stuck") == 0) {
        s->arb_fault_mode = CBUS_ARB_FAULT_STUCK;
    } else {
        error_setg(errp, "Invalid arb-fault '%s' (expected none, unmapped, or stuck)",
                   s->arb_fault);
        return;
    }

    if (!s->legacy_bus || strcmp(s->legacy_bus, "isa") == 0) {
        s->legacy_bus_type = CBUS_LEGACY_ISA;
    } else if (strcmp(s->legacy_bus, "eisa") == 0) {
        s->legacy_bus_type = CBUS_LEGACY_EISA;
    } else if (strcmp(s->legacy_bus, "mca") == 0) {
        s->legacy_bus_type = CBUS_LEGACY_MCA;
    } else {
        error_setg(errp, "Invalid legacy-bus '%s' (expected isa, eisa, or mca)",
                   s->legacy_bus);
        return;
    }

    cbus2_setup_hwid_map(s);

    memory_region_init_ram(&s->rrd_rom, OBJECT(dev), "cbus2-rrd",
                           CBUS2_RRD_SIZE, errp);
    if (*errp) {
        return;
    }
    cbus2_populate_rrd(s, memory_region_get_ram_ptr(&s->rrd_rom));
    memory_region_set_readonly(&s->rrd_rom, true);
    memory_region_add_subregion_overlap(isa_address_space(isadev), CBUS2_RRD_PHYS,
                                        &s->rrd_rom, 100);
    memory_region_init_alias(&s->rrd_rom_sys, OBJECT(dev), "cbus2-rrd-sys",
                             &s->rrd_rom, 0, CBUS2_RRD_SIZE);
    memory_region_set_enabled(&s->rrd_rom_sys, false);
    memory_region_add_subregion_overlap(get_system_memory(), CBUS2_RRD_PHYS,
                                        &s->rrd_rom_sys, 100);
    s->rrd_pg_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, cbus2_rrd_pg_poll, s);
    /* Expose 16-byte "Corollary" signature at 0xFFFEFFF0 (top-of-4GB ROM shadow)
     * as an MMIO read-only region for HALCBUS.DLL Step 3 scan without overlapping
     * fabiBIOS's LZMA payload or requiring 4 KiB RAM alignment. */
    memory_region_init_io(&s->rrd_hi, OBJECT(dev), &cbus2_sig_hi_ops, s,
                          "cbus2-rrd-hi", 16);
    memory_region_add_subregion_overlap(get_system_memory(), 0xFFFEFFF0ULL,
                                        &s->rrd_hi, 100);

    memory_region_init_io(&s->csr_mmio, OBJECT(dev), &cbus2_csr_ops, s,
                          "cbus2-simpl-csr", CBUS2_CSR_SIZE);
    memory_region_add_subregion(get_system_memory(), CBUS2_CSR_PHYS,
                                &s->csr_mmio);

    /* HALCBUS.DLL maps the C-Bus II Bridge's Intel I/O APIC at (CSR_PHYS - 0x02820000).
     * Proxy that 4 KiB window straight to QEMU's real hardware IOAPIC at 0xFEC00000! */
    memory_region_init_io(&s->ioapic_proxy, OBJECT(dev), &cbus2_ioapic_proxy_ops, s,
                          "cbus2-ioapic-proxy", 0x1000);
    memory_region_add_subregion(get_system_memory(), CBUS2_CSR_PHYS - 0x02820000ULL,
                                &s->ioapic_proxy);

    /* On C-Bus I (Intel 82489DX discrete APIC), stock NT 4.0 HALCBUS.DLL and
     * OS/2 CAVERUN.PSD access the integrated I/O Unit IOREGSEL/IOWIN at
     * 0xFEE00000 (+0x00/+0x10). Keep it disabled until the guest enters C-Bus I
     * CSR mode (which moves CPU 0's LAPIC ID off 0) so standard MPS/ACPI OSes
     * using IOAPIC 0xFEC00000 -> CPU 0 MSI (0xFEE00000) are never shadowed. */
    if (s->gen == 1) {
        memory_region_init_io(&s->i82489dx_io_proxy, OBJECT(dev), &cbus2_ioapic_proxy_ops, s,
                              "cbus1-82489dx-io-proxy", 0x20);
        memory_region_add_subregion_overlap(get_system_memory(), 0xFEE00000ULL,
                                            &s->i82489dx_io_proxy, 0x2000);
        memory_region_set_enabled(&s->i82489dx_io_proxy, false);
    }

    memory_region_init_io(&s->cpuid_io, OBJECT(dev), &cbus2_cpuid_ops, s,
                          "cbus2-cpuid", 1);
    isa_register_ioport(isadev, &s->cpuid_io, CBUS2_CPU_ID_IO);

    if (s->legacy_bus_type == CBUS_LEGACY_EISA) {
        s->eisa_irq_line = isa_get_irq(isadev, s->eisa_irq);
        memory_region_init_io(&s->eisa_slot0_io, OBJECT(dev), &cbus2_eisa_slot0_ops, s,
                              "cbus2-eisa-slot0", 4);
        isa_register_ioport(isadev, &s->eisa_slot0_io, CBUS2_EISA_SLOT0_IO);
        memory_region_init_io(&s->eisa_slot1_io, OBJECT(dev), &cbus2_eisa_slot1_ops, s,
                              "cbus2-eisa-slot1", 16);
        isa_register_ioport(isadev, &s->eisa_slot1_io, CBUS2_EISA_SLOT1_IO);
        s->isa_dma5 = isa_bus_get_dma(isa_bus_from_device(isadev), 5);
        if (s->isa_dma5) {
            IsaDmaClass *k = ISADMA_GET_CLASS(s->isa_dma5);
            k->register_channel(s->isa_dma5, 5, cbus2_isa_dma5_handler, s);
        }
    } else if (s->legacy_bus_type == CBUS_LEGACY_MCA) {
        s->mca_irq_line = isa_get_irq(isadev, s->mca_irq);
        memory_region_init_io(&s->mca_dma_func_io, OBJECT(dev), &cbus2_mca_dma_func_ops, s,
                              "cbus2-mca-dma-func", 1);
        isa_register_ioport(isadev, &s->mca_dma_func_io, 0x0018);
        memory_region_init_io(&s->mca_dma_exec_io, OBJECT(dev), &cbus2_mca_dma_exec_ops, s,
                              "cbus2-mca-dma-exec", 1);
        isa_register_ioport(isadev, &s->mca_dma_exec_io, 0x001A);
        memory_region_init_io(&s->mca_pos_sel_io, OBJECT(dev), &cbus2_mca_pos_sel_ops, s,
                              "cbus2-mca-pos-sel", 1);
        isa_register_ioport(isadev, &s->mca_pos_sel_io, 0x0096);
        memory_region_init_io(&s->mca_pos_regs_io, OBJECT(dev), &cbus2_mca_pos_regs_ops, s,
                              "cbus2-mca-pos-regs", 8);
        isa_register_ioport(isadev, &s->mca_pos_regs_io, 0x0100);
        memory_region_init_io(&s->mca_deva_io, OBJECT(dev), &cbus2_mca_deva_ops, s,
                              "cbus2-mca-deva", 16);
        isa_register_ioport(isadev, &s->mca_deva_io, CBUS2_MCA_DEVA_IO);
        memory_region_init_io(&s->mca_devb_io, OBJECT(dev), &cbus2_mca_devb_ops, s,
                              "cbus2-mca-devb", 16);
        isa_register_ioport(isadev, &s->mca_devb_io, CBUS2_MCA_DEVB_IO);
    }
}

static const Property corollary_cbus2_properties[] = {
    DEFINE_PROP_UINT8("cpus", CorollaryCbus2State, num_cpus, 2),
    DEFINE_PROP_UINT8("gen", CorollaryCbus2State, gen, 2),
    DEFINE_PROP_UINT8("ap1-hwid", CorollaryCbus2State, ap1_hwid, 5),
    DEFINE_PROP_BOOL("early-board", CorollaryCbus2State, early_board, false),
    DEFINE_PROP_STRING("arb-fault", CorollaryCbus2State, arb_fault),
    DEFINE_PROP_STRING("legacy-bus", CorollaryCbus2State, legacy_bus),
    DEFINE_PROP_UINT8("eisa-irq", CorollaryCbus2State, eisa_irq, 10),
    DEFINE_PROP_UINT8("mca-irq", CorollaryCbus2State, mca_irq, 11),
};

static void corollary_cbus2_reset(DeviceState *dev)
{
    CorollaryCbus2State *s = COROLLARY_CBUS2(dev);

    memset(s->csr_regs, 0, sizeof(s->csr_regs));
    memset(s->intr_pending, 0, sizeof(s->intr_pending));
    s->bridge_inited = false;
    s->sig_hi_probed = false;
    memset(s->ap_started, 0, sizeof(s->ap_started));
    memset(s->lapic_inited, 0, sizeof(s->lapic_inited));
    memset(s->irq_vec, 0, sizeof(s->irq_vec));
    memset(s->bridge_hw_map, 0, sizeof(s->bridge_hw_map));
    memset(s->bridge_pin, 0xFF, sizeof(s->bridge_pin));
    for (int p = 0; p < 24; p++) {
        s->ioapic_pin_owner[p] = -1;
    }
    s->arb_len = 0;
    s->arb_pos = 0;
    s->arb_armed = false;
    memory_region_set_enabled(&s->rrd_rom_sys, false);
    if (s->rrd_pg_timer) {
        timer_mod(s->rrd_pg_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 50);
    }
    if (s->gen == 1) {
        memory_region_set_enabled(&s->i82489dx_io_proxy, false);
        if (s->arb_fault_mode == CBUS_ARB_FAULT_UNMAPPED) {
            s->arb_queue[s->arb_len++] = 9; /* Unmapped hardware ID */
        } else if (s->arb_fault_mode == CBUS_ARB_FAULT_STUCK) {
            s->arb_queue[s->arb_len++] = s->vcpu_to_hwid[1]; /* Never clears on reset */
        } else {
            if (s->early_board) {
                s->arb_queue[s->arb_len++] = 3; /* Filtered early CPU board responds first */
            }
            for (uint8_t k = 1; k < s->num_cpus && k < CBUS2_MAX_CPUS; k++) {
                s->arb_queue[s->arb_len++] = s->vcpu_to_hwid[k];
            }
        }
    }
    s->eisa_ctrl = 0x01;
    s->eisa_status = 0;
    s->eisa_peer_status = 0;
    s->eisa_irq_a = false;
    s->eisa_irq_b = false;
    s->eisa_dma_addr = 0;
    s->eisa_dma_len = 0;
    s->eisa_dma5_cmd = 0;
    memset(s->eisa_fifo, 0, sizeof(s->eisa_fifo));
    memset(s->eisa_dma5_fifo, 0, sizeof(s->eisa_dma5_fifo));
    if (s->eisa_irq_line) {
        qemu_set_irq(s->eisa_irq_line, 0);
    }
    s->mca_slot_sel = 0;
    s->mca_pos_subaddr = 0;
    s->mca_pos_ext_active = false;
    memset(s->mca_dma, 0, sizeof(s->mca_dma));
    for (int i = 0; i < 8; i++) {
        s->mca_dma[i].masked = true;
    }
    s->mca_dma_func = 0;
    s->mca_dma_byte_idx = 0;
    s->mca_deva_status = 0;
    s->mca_devb_status = 0;
    s->mca_deva_irq = false;
    s->mca_devb_irq = false;
    memset(s->mca_fifo, 0, sizeof(s->mca_fifo));
    if (s->mca_irq_line) {
        qemu_set_irq(s->mca_irq_line, 0);
    }
    if (s->rrd_rom_sys.enabled) {
        memory_region_set_enabled(&s->rrd_rom_sys, false);
    }
}

static void corollary_cbus2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = corollary_cbus2_realize;
    device_class_set_legacy_reset(dc, corollary_cbus2_reset);
    device_class_set_props(dc, corollary_cbus2_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo corollary_cbus2_info = {
    .name          = TYPE_COROLLARY_CBUS2,
    .parent        = TYPE_ISA_DEVICE,
    .instance_size = sizeof(CorollaryCbus2State),
    .class_init    = corollary_cbus2_class_init,
};

static void corollary_cbus2_register_types(void)
{
    type_register_static(&corollary_cbus2_info);
}

type_init(corollary_cbus2_register_types)
