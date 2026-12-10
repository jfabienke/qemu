/*
 * Virtual Silicon: Compaq SystemPro EISA SMP Processor Control Boardset
 *
 * Emulates Compaq SystemPro EISA System Board ID ("CPQ1501" at 0x0C80..0x0C84)
 * and Processor Control Ports 0x0C6A (P1) and 0xFC6A (P2) for fabiBIOS and
 * Windows NT 4.0 HALSP.DLL detection & bring-up.
 */

#include "qemu/osdep.h"
#include "hw/isa/isa.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_COMPAQ_SYSPRO "compaq-syspro"
OBJECT_DECLARE_SIMPLE_TYPE(CompaqSysproState, COMPAQ_SYSPRO)

struct CompaqSysproState {
    ISADevice parent_obj;
    MemoryRegion eisa_id_io;
    MemoryRegion p1_ctrl_io;
    MemoryRegion p2_ctrl_io;
    uint8_t p1_ctrl;
    uint8_t p2_ctrl;
};

/* Compressed EISA ID for "CPQ1501" (Compaq SystemPro): 0x0E, 0x11, 0x15, 0x01 */
static uint64_t syspro_eisa_id_read(void *opaque, hwaddr addr, unsigned size)
{
    static const uint8_t id[5] = { 0x0E, 0x11, 0x15, 0x01, 0x01 };
    return addr < 5 ? id[addr] : 0xFF;
}

static void syspro_eisa_id_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
}

static const MemoryRegionOps syspro_eisa_id_ops = {
    .read = syspro_eisa_id_read,
    .write = syspro_eisa_id_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t syspro_p1_read(void *opaque, hwaddr addr, unsigned size)
{
    CompaqSysproState *s = opaque;
    return s->p1_ctrl;
}

static void syspro_p1_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    CompaqSysproState *s = opaque;
    s->p1_ctrl = (uint8_t)val;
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

static void syspro_p2_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    CompaqSysproState *s = opaque;
    s->p2_ctrl = (uint8_t)val;
}

static const MemoryRegionOps syspro_p2_ops = {
    .read = syspro_p2_read,
    .write = syspro_p2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void compaq_syspro_realize(DeviceState *dev, Error **errp)
{
    CompaqSysproState *s = COMPAQ_SYSPRO(dev);
    ISADevice *isadev = ISA_DEVICE(dev);

    s->p1_ctrl = 0x04; /* P1 active, cache enabled */
    s->p2_ctrl = 0x01; /* P2 present, held in sleep/reset */

    memory_region_init_io(&s->eisa_id_io, OBJECT(dev), &syspro_eisa_id_ops, s,
                          "syspro-eisa-id", 5);
    isa_register_ioport(isadev, &s->eisa_id_io, 0x0C80);

    memory_region_init_io(&s->p1_ctrl_io, OBJECT(dev), &syspro_p1_ops, s,
                          "syspro-p1-ctrl", 1);
    isa_register_ioport(isadev, &s->p1_ctrl_io, 0x0C6A);

    memory_region_init_io(&s->p2_ctrl_io, OBJECT(dev), &syspro_p2_ops, s,
                          "syspro-p2-ctrl", 1);
    isa_register_ioport(isadev, &s->p2_ctrl_io, 0xFC6A);
}

static void compaq_syspro_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = compaq_syspro_realize;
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
