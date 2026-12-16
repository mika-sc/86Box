/*
 * Native integration tests for the experimental SC-98III adapter and
 * SMIT-98C transport model.  The real WD33C93B core and generic SCSI device
 * engine run behind the board's indirect ports and DWORD window.
 * Firmware images are synthetic; no vendor ROM is required for these tests.
 */
#define PCLOG_IMPLEMENTATION
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <86box/hdc_ide.h>
#include "../../src/scsi/scsi_iodata_sc98iii.c"

void pclog_ex(const char *fmt, va_list ap) { (void) fmt; (void) ap; }

double   cpuclock = 1000000.0;
uint64_t tsc = 0;

static unsigned checks, failures;
#define CHECK(expr) do { checks++; if (!(expr)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); failures++; } } while (0)

static unsigned mask_irq, irq_count;
static uint8_t (*io_read)(uint16_t, void *);
static void (*io_write)(uint16_t, uint8_t, void *);
static mem_mapping_t *smit_map, *rom_map;
static uint8_t rom_template[SC98III_ROM_SIZE];
static unsigned rom_variants = 7, invalidations, flush_calls, io_handlers;
static unsigned configured_base = 0x0cc0, configured_irq = 5, configured_id = 7, configured_dma = 0;
static int configured_addr = 0xd0000;
static const char *configured_bios = "sc98iiibios_104";
static const char *initialized_bios;
static sc98iii_t *adapter;

void pclog(const char *fmt, ...) { (void) fmt; }
void picint_common(uint16_t mask, int level, int set, uint8_t *p) {
    (void) level; (void) p;
    if (set) { mask_irq |= mask; irq_count++; } else mask_irq &= (uint16_t) ~mask;
}
void timer_add(pc_timer_t *t, void (*cb)(void *), void *priv, int start) { (void) t; (void) cb; (void) priv; (void) start; }
void timer_on_auto(pc_timer_t *t, double period) { (void) t; (void) period; }
void timer_stop(pc_timer_t *t) { (void) t; }
void timer_disable(pc_timer_t *t) { (void) t; }
int device_get_config_int(const char *name) {
    if (!strcmp(name, "base")) return (int) configured_base;
    if (!strcmp(name, "irq")) return (int) configured_irq;
    if (!strcmp(name, "scsi_id")) return (int) configured_id;
    if (!strcmp(name, "dma")) return (int) configured_dma;
    return 0;
}
int device_get_config_hex20(const char *name) { (void) name; return configured_addr; }
const char *device_get_config_bios(const char *name) { (void) name; return configured_bios; }
const char *device_get_bios_file(const device_t *d, const char *name, unsigned int n) {
    (void) d; (void) n;
    if (!strcmp(name, "sc98iiibios_104")) return SC98III_BIOS_104;
    if (!strcmp(name, "sc98iiibios_103")) return SC98III_BIOS_103;
    if (!strcmp(name, "sc98iiibios_102")) return SC98III_BIOS_102;
    return NULL;
}
int rom_present(const char *path) {
    if (strstr(path, "SC98III_104")) return (rom_variants & 4) != 0;
    if (strstr(path, "SC98III_103")) return (rom_variants & 2) != 0;
    if (strstr(path, "SC98III_102")) return (rom_variants & 1) != 0;
    return 0;
}
int rom_init(rom_t *r, const char *fn, uint32_t addr, int size, int mask, int offset, uint32_t flags) {
    initialized_bios = fn;
    CHECK(fn != NULL && size == SC98III_ROM_SIZE && mask == SC98III_ROM_SIZE - 1 && offset == 0);
    CHECK(flags == MEM_MAPPING_EXTERNAL);
    r->rom = (uint8_t *) malloc((size_t) size);
    if (!r->rom) abort();
    memcpy(r->rom, rom_template, sizeof(rom_template));
    r->mapping.base = addr; r->mapping.size = size; r->mapping.exec = r->rom;
    rom_map = &r->mapping;
    return 0;
}
void mem_mapping_add(mem_mapping_t *m, uint32_t base, uint32_t size,
    uint8_t (*rb)(uint32_t, void *), uint16_t (*rw)(uint32_t, void *), uint32_t (*rl)(uint32_t, void *),
    void (*wb)(uint32_t, uint8_t, void *), void (*ww)(uint32_t, uint16_t, void *), void (*wl)(uint32_t, uint32_t, void *),
    uint8_t *exec, uint32_t flags, void *priv) {
    CHECK(m != NULL && base >= 0xd0000 && base + size <= 0x100000 && size == 0x1000);
    CHECK(rb && rw && rl && wb && ww && wl && !exec && flags == MEM_MAPPING_EXTERNAL);
    m->base = base; m->size = size; m->read_b = rb; m->read_w = rw; m->read_l = rl;
    m->write_b = wb; m->write_w = ww; m->write_l = wl; m->priv = priv; m->enable = 1; m->exec = NULL;
    smit_map = m;
}
void mem_mapping_set_addr(mem_mapping_t *m, uint32_t addr, uint32_t size) { m->base = addr; m->size = size; }
void mem_mapping_set_handler(mem_mapping_t *m, uint8_t (*rb)(uint32_t, void *), uint16_t (*rw)(uint32_t, void *), uint32_t (*rl)(uint32_t, void *),
    void (*wb)(uint32_t, uint8_t, void *), void (*ww)(uint32_t, uint16_t, void *), void (*wl)(uint32_t, uint32_t, void *)) {
    m->read_b = rb; m->read_w = rw; m->read_l = rl; m->write_b = wb; m->write_w = ww; m->write_l = wl;
}
void mem_mapping_set_p(mem_mapping_t *m, void *p) { m->priv = p; }
void mem_mapping_set_exec(mem_mapping_t *m, uint8_t *exec) { m->exec = exec; }
void mem_mapping_disable(mem_mapping_t *m) { m->enable = 0; }
void mem_invalidate_range(uint32_t a, uint32_t b) { CHECK(a <= b); invalidations++; }
void flushmmucache(void) { flush_calls++; }
void io_sethandler(uint16_t base, uint16_t size, uint8_t (*rb)(uint16_t, void *), uint16_t (*rw)(uint16_t, void *), uint32_t (*rl)(uint16_t, void *),
    void (*wb)(uint16_t, uint8_t, void *), void (*ww)(uint16_t, uint16_t, void *), void (*wl)(uint16_t, uint32_t, void *), void *p) {
    (void) rw; (void) rl; (void) ww; (void) wl;
    CHECK(base == configured_base && size == 8 && rb && wb && p != NULL);
    io_read = rb; io_write = wb; io_handlers++;
}
void io_removehandler(uint16_t base, uint16_t size, uint8_t (*rb)(uint16_t, void *), uint16_t (*rw)(uint16_t, void *), uint32_t (*rl)(uint16_t, void *),
    void (*wb)(uint16_t, uint8_t, void *), void (*ww)(uint16_t, uint16_t, void *), void (*wl)(uint16_t, uint32_t, void *), void *p) {
    (void) base; (void) size; (void) rw; (void) rl; (void) ww; (void) wl;
    if (rb == io_read && wb == io_write && p == adapter) { io_read = NULL; io_write = NULL; io_handlers--; }
}
uint8_t scsi_get_bus(void) { return 0; }
void scsi_bus_set_speed(uint8_t bus, double speed) { CHECK(bus == 0 && speed > 0.0); }

static uint8_t pio_in(unsigned off) { return io_read((uint16_t) (adapter->io_base + off), adapter); }
static void pio_out(unsigned off, uint8_t v) { io_write((uint16_t) (adapter->io_base + off), v, adapter); }
static uint8_t vendor_read(uint8_t reg) { pio_out(0, reg); return pio_in(2); }
static void vendor_write(uint8_t reg, uint8_t v) { pio_out(0, reg); pio_out(2, v); }
static uint8_t wd_read(uint8_t reg) { pio_out(0, reg); return pio_in(2); }
static void wd_write(uint8_t reg, uint8_t v) { pio_out(0, reg); pio_out(2, v); }

static scsi_common_t target_sc;
static ide_tf_t target_tf;
static scsi_device_t *target;
static uint8_t disk[SC98III_SMIT_CAP + 1024];
static uint8_t last_cdb[16];
static unsigned commands, stops;
static unsigned long command_bytes;

static void fake_command(scsi_common_t *sc, const uint8_t *cdb) {
    const unsigned blocks = ((unsigned) cdb[7] << 8) | cdb[8];
    commands++; memcpy(last_cdb, cdb, 16); command_bytes = blocks * 512ul;
    CHECK(command_bytes <= sizeof(disk));
    sc->temp_buffer = disk; target->buffer_length = command_bytes;
    if (cdb[0] == 0x28) {
        for (unsigned i = 0; i < command_bytes; i++) disk[i] = (uint8_t) (i * 73u + 19u);
        target->phase = SCSI_PHASE_DATA_IN;
    } else if (cdb[0] == 0x2a) {
        target->phase = SCSI_PHASE_DATA_OUT;
    } else {
        target->buffer_length = 0; target->phase = SCSI_PHASE_STATUS;
    }
}
static void fake_stop(scsi_common_t *sc) { (void) sc; stops++; }

static void prepare_target(void) {
    scsi_device_init();
    memset(&target_sc, 0, sizeof(target_sc)); memset(&target_tf, 0, sizeof(target_tf));
    target_sc.tf = &target_tf; target_sc.temp_buffer = disk; target_sc.id = 0;
    target = &scsi_devices[0][0]; target->type = SCSI_FIXED_DISK; target->sc = &target_sc;
    target->lun_mask = 1; target->command = fake_command; target->command_stop = fake_stop;
    commands = stops = 0; command_bytes = 0;
}
static void open_adapter_with_rom(const char *bios, unsigned variants, int addr) {
    prepare_target(); irq_count = 0; mask_irq = 0; io_handlers = 0; smit_map = NULL; rom_map = NULL;
    initialized_bios = NULL;
    configured_base = 0x0cc0; configured_irq = 5; configured_id = 7; configured_dma = 0;
    configured_addr = addr; configured_bios = bios; rom_variants = variants;
    adapter = (sc98iii_t *) scsi_iodata_sc98iii_device.init(&scsi_iodata_sc98iii_device);
    CHECK(adapter != NULL);
    CHECK(io_handlers == 1 && smit_map != NULL);
}
static void open_adapter(void) {
    open_adapter_with_rom("sc98iiibios_104", 7, 0xd0000);
    CHECK(rom_map != NULL);
}
static void close_adapter(void) {
    scsi_iodata_sc98iii_device.close(adapter); adapter = NULL;
    CHECK(io_handlers == 0 && mask_irq == 0 && io_read == NULL);
}
static void program_cdb(uint8_t opcode, uint16_t blocks) {
    for (unsigned i = 0; i < 16; i++) wd_write((uint8_t) (WD33C93B_CDB1 + i), 0);
    wd_write(WD33C93B_CDB1, opcode);
    wd_write((uint8_t) (WD33C93B_CDB1 + 7), (uint8_t) (blocks >> 8));
    wd_write((uint8_t) (WD33C93B_CDB1 + 8), (uint8_t) blocks);
    const uint32_t count = (uint32_t) blocks * 512u;
    wd_write(WD33C93B_TRANSFER_COUNT_MSB, (uint8_t) (count >> 16));
    wd_write(WD33C93B_TRANSFER_COUNT_MID, (uint8_t) (count >> 8));
    wd_write(WD33C93B_TRANSFER_COUNT_LSB, (uint8_t) count);
}
static void start_transfer(uint8_t opcode, uint16_t blocks, uint8_t ctrl) {
    program_cdb(opcode, blocks);
    wd_write(WD33C93B_DEST_ID, 0); wd_write(WD33C93B_TARGET_LUN, 0);
    wd_write(WD33C93B_CONTROL, ctrl);
    wd_write(WD33C93B_COMMAND, WD33C93B_CMD_SELECT_ATN_TRANSFER);
}

static void test_configuration_and_rom(void) {
    CHECK(!strcmp(scsi_iodata_sc98iii_device.name, "I-O DATA SC-98III SCSI"));
    CHECK(!strcmp(scsi_iodata_sc98iii_device.internal_name, "iodata_sc98iii"));
    CHECK(!strcmp(scsi_iodata_sc98iii_device.short_name, "SC-98III"));
    CHECK(!strcmp(sc98iii_config[0].description, "BIOS ROM (64 KiB)"));
    CHECK(sc98iii_config[0].type == CONFIG_BIOS && sc98iii_config[0].bios[0].size == 65536);
    CHECK(!strcmp(sc98iii_config[0].bios[0].name, "SC-98III BIOS 1.04"));
    CHECK(!strcmp(sc98iii_config[0].bios[1].name, "SC-98III BIOS 1.03"));
    CHECK(!strcmp(sc98iii_config[0].bios[2].name, "SC-98III BIOS 1.02"));
    CHECK(sc98iii_config[0].bios[3].files_no == 0);
    const device_config_t *addr = &sc98iii_config[1];
    CHECK(addr->default_int == 0xd0000);
    const unsigned expect_addr[] = {0,0xd0000,0xd2000,0xd4000,0xd6000,0xd8000,0xda000,0xdc000,0xde000,0xe8000,0xea000,0xec000,0xee000};
    for (unsigned i = 0; i < sizeof(expect_addr)/sizeof(expect_addr[0]); i++) CHECK(addr->selection[i].value == (int) expect_addr[i]);
    CHECK(!strcmp(addr->selection[0].description, "None"));
    CHECK(sc98iii_config[2].default_int == 0x0cc0 && sc98iii_config[3].default_int == 5);
    CHECK(sc98iii_config[4].default_int == 7 && sc98iii_config[5].default_int == 0);
    for (unsigned mask = 0; mask < 8; mask++) {
        rom_variants = mask; CHECK(sc98iii_available() == (mask != 0));
    }
    open_adapter();
    CHECK(!strcmp(configured_bios, "sc98iiibios_104"));
    CHECK(adapter->rom_addr == 0xd0000 && adapter->bios != NULL);
    CHECK(adapter->bios->mapping.base == 0xd0000 && adapter->bios->mapping.size == 0x2000);
    CHECK(adapter->bios->mapping.exec == adapter->bios->rom);
    CHECK(adapter->bios->mapping.read_b == sc98iii_rom_readb && adapter->bios->mapping.priv == adapter);
    CHECK(adapter->bios->mapping.read_b(0xd0000, adapter) == rom_template[0]);
    CHECK(adapter->bios->mapping.read_b(0xd1fff, adapter) == rom_template[0x1fff]);
    CHECK(adapter->bios->mapping.read_w(0xd0002, adapter) == (uint16_t) (rom_template[2] | rom_template[3] << 8));
    uint32_t word = adapter->bios->mapping.read_l(0xd0004, adapter);
    for (unsigned i = 0; i < 4; i++) CHECK(((word >> (8 * i)) & 0xff) == rom_template[4 + i]);
    close_adapter();
    /* Each labelled BIOS setting selects its corresponding ROM path. */
    static const char *const variants[] = { "sc98iiibios_104", "sc98iiibios_103", "sc98iiibios_102" };
    static const char *const paths[] = { SC98III_BIOS_104, SC98III_BIOS_103, SC98III_BIOS_102 };
    static const unsigned masks[] = { 4, 2, 1 };
    for (unsigned i = 0; i < 3; i++) {
        open_adapter_with_rom(variants[i], masks[i], 0xd0000);
        CHECK(initialized_bios == paths[i]);
        CHECK(adapter->bios != NULL && adapter->rom_addr == 0xd0000);
        CHECK(adapter->bios->rom[0] == rom_template[0] && adapter->bios->rom[0xffff] == rom_template[0xffff]);
        close_adapter();
    }
    /* Missing selected image rejects init without registering resources. */
    prepare_target(); io_handlers = 0; initialized_bios = NULL;
    configured_base = 0x0cc0; configured_irq = 5; configured_id = 7; configured_dma = 0;
    configured_addr = 0xd0000; configured_bios = "sc98iiibios_104"; rom_variants = 3;
    CHECK(scsi_iodata_sc98iii_device.init(&scsi_iodata_sc98iii_device) == NULL);
    CHECK(io_handlers == 0 && initialized_bios == NULL);
    /* BIOS address None leaves the controller usable without mapping a ROM. */
    open_adapter_with_rom("sc98iiibios_104", 7, 0);
    CHECK(adapter->bios == NULL && initialized_bios == NULL);
    wd_write(WD33C93B_QUEUE_TAG, 0x5a); CHECK(wd_read(WD33C93B_QUEUE_TAG) == 0x5a);
    close_adapter();
    /* The inclusive C0000..EFFFF range is accepted when page aligned. */
    open_adapter_with_rom("sc98iiibios_104", 7, 0xc0000);
    CHECK(adapter->bios != NULL && adapter->bios->mapping.base == 0xc0000);
    close_adapter();
    /* Reject unsupported resources or a ROM outside the PC-98 option-ROM area. */
    static const struct { unsigned base, irq, id, dma; int addr; } invalid[] = {
        { 0x0cc1, 5, 7, 0, 0xd0000 }, { 0x0cc0, 16, 7, 0, 0xd0000 },
        { 0x0cc0, 5, 8, 0, 0xd0000 }, { 0x0cc0, 5, 7, 8, 0xd0000 },
        { 0x0cc0, 5, 7, 0, 0xb0000 }, { 0x0cc0, 5, 7, 0, 0xf0000 },
        { 0x0cc0, 5, 7, 0, 0xd0800 }
    };
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        prepare_target(); io_handlers = 0; initialized_bios = NULL;
        configured_base = invalid[i].base; configured_irq = invalid[i].irq;
        configured_id = invalid[i].id; configured_dma = invalid[i].dma;
        configured_addr = invalid[i].addr; configured_bios = "sc98iiibios_104"; rom_variants = 7;
        CHECK(scsi_iodata_sc98iii_device.init(&scsi_iodata_sc98iii_device) == NULL);
        CHECK(io_handlers == 0 && initialized_bios == NULL);
    }
}

static void test_indirect_registers_and_reset(void) {
    open_adapter();
    CHECK(adapter->vendor[0x31] == 1);
    CHECK(adapter->smit_active == 0 && adapter->smit_count == 0 && adapter->smit_started == 0);
    CHECK(smit_map->base == 0xd3000 && smit_map->size == 0x1000 && smit_map->priv == adapter);
    CHECK(smit_map->write_b && smit_map->write_w && smit_map->write_l && smit_map->read_l);
    CHECK(pio_in(0) == (adapter->wd.regs[WD33C93B_AUX_STATUS] & ~WD33C93B_ASR_DBR) && pio_in(4) == 0 && pio_in(1) == 0xff && pio_in(5) == 0xff);
    CHECK(vendor_read(0x36) == 0);
    vendor_write(0x36, 0x5a); vendor_write(0x3f, 0xbe); vendor_write(0x43, 2);
    CHECK(vendor_read(0x36) == 0x5a && vendor_read(0x3f) == 0xbe && vendor_read(0x43) == 2);
    pio_out(0, 0xff); CHECK(adapter->board_addr == 0x7f);
    vendor_write(0x7f, 0x77); CHECK(adapter->vendor[0x7f] == 0x77 && vendor_read(0x7f) == 0x77);
    /* Indirect WD33C93B register reads and writes still function. */
    wd_write(WD33C93B_QUEUE_TAG, 0xa5); CHECK(wd_read(WD33C93B_QUEUE_TAG) == 0xa5);
    CHECK(adapter->wd.state == WD33C93B_STATE_IDLE);
    /* Every vendor31 selector moves the SMIT window to the next odd 4 KiB page. */
    for (unsigned sel = 0; sel < 8; sel++) {
        vendor_write(SC98III_REG_WINDOW_SEL, (uint8_t) (0xc8 | sel));
        CHECK(smit_map->base == (uint32_t) (0xd1000 + sel * 0x2000));
        CHECK(vendor_read(SC98III_REG_WINDOW_SEL) == (uint8_t) (0xc8 | sel));
        CHECK(smit_map->base + smit_map->size <= 0x100000u);
    }
    /* Writing unrelated vendor registers leaves the selected window intact. */
    vendor_write(0x36, 0xe7); CHECK(smit_map->base == (uint32_t) (0xd1000 + 7 * 0x2000));
    /* H/M/L and compatibility controls all latch; only enable and direction
       drive this functional transport.  Bit 6/7 electrical effects are not modeled. */
    static const uint8_t receive_modes[] = { 0x01, 0x41, 0x81 };
    static const uint8_t send_modes[] = { 0x03, 0x43, 0x83 };
    for (unsigned i = 0; i < 3; i++) {
        vendor_write(SC98III_REG_XFER_CTRL, receive_modes[i]);
        CHECK(vendor_read(SC98III_REG_XFER_CTRL) == receive_modes[i]);
        CHECK(adapter->smit_active && adapter->smit_dir == 0 && !adapter->smit_started && pio_in(4) == 0);
        vendor_write(SC98III_REG_XFER_CTRL, 0);
        CHECK(vendor_read(SC98III_REG_XFER_CTRL) == 0 && !adapter->smit_active);
        vendor_write(SC98III_REG_XFER_CTRL, send_modes[i]);
        CHECK(vendor_read(SC98III_REG_XFER_CTRL) == send_modes[i]);
        CHECK(adapter->smit_active && adapter->smit_dir == 1 && !adapter->smit_started && pio_in(4) == 0);
        vendor_write(SC98III_REG_XFER_CTRL, 0);
        CHECK(vendor_read(SC98III_REG_XFER_CTRL) == 0 && pio_in(4) == 0);
    }
    /* Reset drops transport state and restores the safe default window. */
    vendor_write(SC98III_REG_WINDOW_SEL, 5);
    vendor_write(SC98III_REG_XFER_CTRL, 3);
    CHECK(adapter->smit_active && adapter->smit_dir == 1);
    CHECK(smit_map->base == 0xdb000);
    scsi_iodata_sc98iii_device.reset(adapter);
    CHECK(adapter->smit_active == 0 && adapter->smit_count == 0 && adapter->smit_started == 0);
    CHECK(adapter->vendor[SC98III_REG_WINDOW_SEL] == 1 && smit_map->base == 0xd3000);
    CHECK(adapter->vendor[SC98III_REG_XFER_CTRL] == 0);
    CHECK(wd_read(WD33C93B_SCSI_STATUS) == WD33C93B_CSR_RESET);
    CHECK(mask_irq == 0 && adapter->irq_line == 0);
    close_adapter();
}

static void test_smit_receive_real_wd_transfer(void) {
    open_adapter();
    CHECK(commands == 0);
    vendor_write(SC98III_REG_XFER_CTRL, 1); /* device to host, enable */
    CHECK(pio_in(4) == 0); /* enabled, but no transfer started yet */
    vendor_write(SC98III_REG_XFER_CTRL, 1);
    start_transfer(0x28, 1, WD33C93B_CONTROL_DM_BURST);
    CHECK(commands == 1 && command_bytes == 512 && last_cdb[0] == 0x28);
    CHECK(adapter->wd.state != WD33C93B_STATE_TRANSFER && adapter->wd.xfer_count == 0);
    CHECK(adapter->smit_count == 512 && adapter->smit_started == 1);
    CHECK((mask_irq & (1u << 5)) != 0 && adapter->irq_pending == 1);
    CHECK(pio_in(4) == SC98III_SMIT_READY);
    for (unsigned i = 0; i < 128; i++) {
        const uint32_t got = smit_map->read_l(smit_map->base + ((i & 3) * 4), smit_map->priv);
        for (unsigned j = 0; j < 4; j++) CHECK(((got >> (8 * j)) & 0xff) == (uint8_t) ((i * 4 + j) * 73u + 19u));
        CHECK(pio_in(4) == ((i == 127) ? SC98III_SMIT_TERMINATE : SC98III_SMIT_READY));
    }
    CHECK(adapter->smit_count == 0 && pio_in(4) == SC98III_SMIT_TERMINATE);
    CHECK(smit_map->read_l(smit_map->base, adapter) == 0xffffffffu);
    /* Disable after terminal is the driver's documented stop handshake. */
    vendor_write(SC98III_REG_XFER_CTRL, 0);
    CHECK(adapter->smit_active == 0 && pio_in(4) == 0);
    /* Re-enable with another direction starts a fresh queue. */
    vendor_write(SC98III_REG_XFER_CTRL, 0x83);
    CHECK(adapter->smit_active == 1 && adapter->smit_dir == 1 && adapter->smit_count == 0 && adapter->smit_started == 0);
    CHECK(vendor_read(SC98III_REG_XFER_CTRL) == 0x83);
    vendor_write(SC98III_REG_XFER_CTRL, 0);
    close_adapter();
}

static void test_smit_send_real_wd_transfer(void) {
    open_adapter();
    vendor_write(SC98III_REG_XFER_CTRL, 3); /* host to device, enable */
    CHECK(pio_in(4) == 0);
    start_transfer(0x2a, 1, WD33C93B_CONTROL_DM_BURST);
    CHECK(commands == 1 && last_cdb[0] == 0x2a && command_bytes == 512);
    CHECK(adapter->wd.state == WD33C93B_STATE_TRANSFER && adapter->wd.xfer_count == 512);
    CHECK(adapter->smit_started == 1 && adapter->smit_count == 0 && pio_in(4) == SC98III_SMIT_READY);
    /* Invalid-direction callbacks must not move bytes. */
    CHECK(adapter->wd.dma_write(adapter, 0xaa) == -1);
    CHECK(adapter->smit_count == 0);
    for (unsigned i = 0; i < 128; i++) {
        uint32_t v = 0;
        for (unsigned j = 0; j < 4; j++) v |= (uint32_t) ((0x5bu ^ (i * 4 + j) * 29u) & 0xffu) << (8 * j);
        smit_map->write_l(smit_map->base + ((i & 3) * 4), v, smit_map->priv);
        CHECK(adapter->smit_count == 0); /* WD core consumes the queued dword immediately */
        CHECK(adapter->wd.xfer_count == 512 - (i + 1) * 4);
        CHECK(pio_in(4) == ((i == 127) ? SC98III_SMIT_TERMINATE : SC98III_SMIT_READY));
    }
    for (unsigned i = 0; i < 512; i++) CHECK(disk[i] == (uint8_t) (0x5bu ^ i * 29u));
    CHECK((mask_irq & (1u << 5)) != 0 && adapter->wd.status == 0);
    CHECK(wd_read(WD33C93B_SCSI_STATUS) == WD33C93B_CSR_SELECT_TRANSFER_SUCCESS);
    CHECK(adapter->irq_pending == 0 && mask_irq == 0);
    vendor_write(SC98III_REG_XFER_CTRL, 0);
    CHECK(adapter->smit_active == 0 && pio_in(4) == 0);
    close_adapter();
}

static void test_queue_backpressure_and_widths(void) {
    open_adapter();
    vendor_write(SC98III_REG_XFER_CTRL, 1);
    start_transfer(0x28, 129, WD33C93B_CONTROL_DM_SINGLE); /* one byte more than the queue can hold */
    CHECK(command_bytes == 66048 && adapter->smit_count == SC98III_SMIT_CAP);
    CHECK(adapter->wd.state == WD33C93B_STATE_TRANSFER && adapter->wd.xfer_count == 512);
    CHECK((mask_irq & (1u << 5)) == 0 && pio_in(4) == SC98III_SMIT_READY);
    unsigned delivered = 0;
    uint8_t byte = smit_map->read_b(smit_map->base, adapter);
    CHECK(byte == 19 && ++delivered == 1);
    CHECK(adapter->smit_count == SC98III_SMIT_CAP && adapter->wd.xfer_count == 511);
    uint16_t word = smit_map->read_w(smit_map->base + 0x800, adapter);
    for (unsigned j = 0; j < 2; j++) CHECK(((word >> (8 * j)) & 0xff) == (uint8_t) ((delivered + j) * 73u + 19u));
    delivered += 2;
    CHECK(adapter->smit_count == SC98III_SMIT_CAP && adapter->wd.xfer_count == 509);
    /* Each dword frees four bytes, which the stalled WD core refills. */
    while (command_bytes - delivered >= 4) {
        uint32_t v = smit_map->read_l(smit_map->base, adapter);
        for (unsigned j = 0; j < 4; j++) CHECK(((v >> (8 * j)) & 0xff) == (uint8_t) ((delivered + j) * 73u + 19u));
        delivered += 4;
    }
    CHECK(delivered == command_bytes - 1);
    byte = smit_map->read_b(smit_map->base, adapter);
    CHECK(byte == (uint8_t) ((command_bytes - 1) * 73u + 19u) && ++delivered == command_bytes);
    CHECK(adapter->smit_count == 0 && adapter->wd.xfer_count == 0);
    CHECK(adapter->wd.state != WD33C93B_STATE_TRANSFER && pio_in(4) == SC98III_SMIT_TERMINATE);
    CHECK((mask_irq & (1u << 5)) != 0);
    CHECK(wd_read(WD33C93B_SCSI_STATUS) == WD33C93B_CSR_SELECT_TRANSFER_SUCCESS);
    CHECK(adapter->irq_pending == 0 && mask_irq == 0);
    vendor_write(SC98III_REG_XFER_CTRL, 0);

    /* Byte and word writes feed the same ordered stream into a real WRITE(10). */
    vendor_write(SC98III_REG_XFER_CTRL, 3); /* host to device: enable plus direction bit */
    start_transfer(0x2a, 1, WD33C93B_CONTROL_DM_BURST);
    for (unsigned i = 0; i < 16; i++) smit_map->write_b(smit_map->base, (uint8_t) (0x20 + i), adapter);
    for (unsigned i = 0; i < 8; i++) {
        uint16_t v = (uint16_t) (0x40u + i * 2u) | (uint16_t) ((0x41u + i * 2u) << 8);
        smit_map->write_w(smit_map->base + 0x10, v, adapter);
    }
    for (unsigned i = 0; i < 480; i++) smit_map->write_b(smit_map->base, (uint8_t) (0x60u + i), adapter);
    CHECK(adapter->wd.xfer_count == 0 && adapter->smit_count == 0 && pio_in(4) == SC98III_SMIT_TERMINATE);
    for (unsigned i = 0; i < 512; i++) {
        uint8_t expect = i < 16 ? (uint8_t) (0x20 + i) : i < 32 ? (uint8_t) (0x40 + (i - 16)) : (uint8_t) (0x60 + i - 32);
        CHECK(disk[i] == expect);
    }
    vendor_write(SC98III_REG_XFER_CTRL, 0);
    /* A stopped transport rejects all window accesses until re-enabled. */
    smit_map->write_l(smit_map->base, 0x12345678, adapter);
    CHECK(adapter->smit_count == 0 && smit_map->read_l(smit_map->base, adapter) == 0xffffffffu);
    close_adapter();
}

int main(void) {
    for (unsigned i = 0; i < sizeof(rom_template); i++) rom_template[i] = (uint8_t) ((i * 17u + 3u) & 0xff);
    test_configuration_and_rom();
    test_indirect_registers_and_reset();
    test_smit_receive_real_wd_transfer();
    test_smit_send_real_wd_transfer();
    test_queue_backpressure_and_widths();
    printf("SC-98III: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}