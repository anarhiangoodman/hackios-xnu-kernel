/*
 * Songyuan SM8850 CTL0 / INTF1, dual VIG scanout. The apps SMMU context is
 * dedicated to the inherited display stream. Keep ABL's source identity
 * mapped across takeover and restore its pipe registers before disabling M.
 * Register layout and scaling reference: data-a-live d2c7089b, pandora_dpu.c.
 */
#include "MiniSongyuanScanoutGeometry.h"

static TUNABLE(uint32_t, gSongyuanScanout, "songyuan_scanout", 0);
static constexpr uint32_t syFaultMask = 0xc00001feu;
static constexpr uint32_t syScanoutFlush = (1u << 17) | 3;
static constexpr uint32_t sySlots[] = {0x80000000u, 0x81000000u};
static constexpr uint32_t syTablePages = 32;
static constexpr uint32_t syRecRegs[] = {
    SY_REC_OP_MODE, SY_REC_SRC_SIZE, SY_REC_SRC_XY, SY_REC_OUT_SIZE, SY_REC_OUT_XY,
    0x24, 0x28, 0x40, 0x44, SY_REC_ADDR, SY_REC_STRIDE
};
static constexpr uint32_t syScalerRegs[] = {
    0x04, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x40, 0x44, 0x48, 0x90, 0x94, 0x98, 0x9c
};
static constexpr uint32_t syContextRegs[] = {
    0x00, 0x04, 0x10, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38, 0x3c
};
static struct {
    bool refused, owned, enabled, poisoned, pending, latching;
    unsigned nextTable, activeSlot;
    uint32_t panel, context, globalBank, savedCbar, savedCba2r, outputBits;
    uint32_t latchFrame, latchAddr;
    uint32_t rec[2][sizeof(syRecRegs) / sizeof(uint32_t)];
    uint32_t scaler[2][sizeof(syScalerRegs) / sizeof(uint32_t)];
    uint32_t contextState[sizeof(syContextRegs) / sizeof(uint32_t)];
    uint64_t tablesPA;
    uint64_t *tables;
    uint64_t pages[4096];
    uint32_t pageCount[2];
    MiniIOSurface *held[2];
    uint32_t frame, shown, faults;
} syScan;

extern "C" void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern "C" uint64_t kvtophys(vm_offset_t va);
extern "C" bool songyuan_dpu_return_safe(void);

static void
songyuanDisplayWrite(uint32_t reg, uint32_t value)
{
    *(volatile uint32_t *)(syDisplaySmmu + reg) = value;
    __asm__ volatile ("dsb sy" ::: "memory");
}

static void
songyuanDpuWrite(uint32_t reg, uint32_t value)
{
    *(volatile uint32_t *)(syDpu + reg) = value;
}

static bool
songyuanDpuWait(uint32_t frame, uint32_t address)
{
    const uint64_t since = mach_absolute_time();
    do {
        if (syDpuRead(SY_DPU_CTL(0) + 0x18) == 0 &&
            syDpuRead(SY_DPU_INTF(1) + 0xac) != frame &&
            syDpuRead(syDpuPipe[0] + 0x1000 + SY_REC_CURRENT) == address &&
            syDpuRead(syDpuPipe[1] + 0x1000 + SY_REC_CURRENT) == address) {
            return true;
        }
        IODelay(50);
    } while (micros(mach_absolute_time() - since) < 25000);
    return false;
}

static bool
songyuanDisplayTlbSync()
{
    uint32_t cb = syScan.context;
    songyuanDisplayWrite(cb + 0x618, 0);
    songyuanDisplayWrite(cb + 0x7f0, 1);
    for (unsigned i = 0; i < 1000; i++) {
        if (!(syDisplayRead(cb + 0x7f4) & 1u)) return true;
        IODelay(10);
    }
    return false;
}

static bool
songyuanDisplayMapPage(uint32_t iova, uint64_t pa)
{
    if ((iova & 4095u) || (pa & 4095u) || (pa >> syScan.outputBits)) return false;
    auto *table = syScan.tables;
    for (unsigned shift = 30; shift >= 21; shift -= 9) {
        auto *entry = &table[(iova >> shift) & 511u];
        if (*entry == 0) {
            if (pa == 0) return true;
            if (syScan.nextTable == syTablePages) return false;
            *entry = (syScan.tablesPA + 4096ull * syScan.nextTable++) | 3;
            FlushPoC_DcacheRegion((vm_offset_t)entry, sizeof(*entry));
        }
        table = syScan.tables + (((*entry & 0xfffffffff000ull) - syScan.tablesPA) / sizeof(uint64_t));
    }
    auto *entry = &table[(iova >> 12) & 511u];
    constexpr uint64_t readOnly = 3 | (1u << 6) | (1u << 7) | (2u << 8) |
        (1u << 10) | (1u << 11) | (3ull << 53);
    *entry = pa ? pa | readOnly : 0;
    FlushPoC_DcacheRegion((vm_offset_t)entry, sizeof(*entry));
    return true;
}

static void
songyuanClearSlot(unsigned slot)
{
    for (unsigned i = 0; i < syScan.pageCount[slot]; i++)
        (void)songyuanDisplayMapPage(sySlots[slot] + i * 4096, 0);
    syScan.pageCount[slot] = 0;
}

static bool
songyuanDpuRetirePrevious(bool dropOld)
{
    if (!syScan.latching) return true;
    uint32_t faults = syDisplayRead(syScan.context + 0x58) & syFaultMask;
    if (!songyuanDpuWait(syScan.latchFrame, syScan.latchAddr) || faults ||
        (syDisplayRead(syScan.context + 0x58) & syFaultMask)) {
        syScan.faults++;
        return false;
    }
    syScan.latching = false;
    syScan.frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
    if (dropOld) {
        unsigned prev = syScan.activeSlot ^ 1;
        songyuanClearSlot(prev);
        MiniIOSurfaceDrop(syScan.held[prev]);
        syScan.held[prev] = nullptr;
    }
    return true;
}

static bool
songyuanDpuLatchPanel(bool dropOld)
{
    if (!syScan.pending) return true;
    if (!songyuanDpuRetirePrevious(dropOld)) return false;
    const uint64_t since = mach_absolute_time();
    while (syDpuRead(SY_DPU_CTL(0) + 0x18) != 0) {
        if (micros(mach_absolute_time() - since) >= 25000) return false;
        IODelay(50);
    }
    uint32_t frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
    for (unsigned pipe = 0; pipe < 2; pipe++) {
        uint32_t base = syDpuPipe[pipe];
        for (unsigned i = 0; i < sizeof(syRecRegs) / sizeof(*syRecRegs); i++)
            songyuanDpuWrite(base + 0x1000 + syRecRegs[i], syScan.rec[pipe][i]);
        for (unsigned i = 0; i < sizeof(syScalerRegs) / sizeof(*syScalerRegs); i++)
            songyuanDpuWrite(base + 0x2000 + syScalerRegs[i], syScan.scaler[pipe][i]);
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    songyuanDpuWrite(SY_DPU_CTL(0) + 0x18, syScanoutFlush);
    if (!songyuanDpuWait(frame, syScan.panel)) return false;
    syScan.pending = false;
    syScan.frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
    return true;
}

static bool
songyuanDpuShowPanel()
{
    if (!syScan.enabled || !syScan.pending) return !syScan.poisoned;
    if (!songyuanDpuLatchPanel(true)) {
        syScan.poisoned = true;
        return false;
    }
    for (unsigned i = 0; i < 2; i++) {
        songyuanClearSlot(i);
        MiniIOSurfaceDrop(syScan.held[i]);
        syScan.held[i] = nullptr;
    }
    return true;
}

static bool
songyuanDpuRestore()
{
    if (!syScan.owned) return true;
    if (!songyuanDpuLatchPanel(false)) return false;
    uint32_t cb = syScan.context, global = syScan.globalBank;
    songyuanDisplayWrite(cb, 0);
    if ((syDisplayRead(cb) & 1) || !songyuanDisplayTlbSync()) return false;
    songyuanDisplayWrite(global + 0x800, syScan.savedCba2r);
    songyuanDisplayWrite(global, syScan.savedCbar);
    for (unsigned i = 1; i < sizeof(syContextRegs) / sizeof(*syContextRegs); i++)
        songyuanDisplayWrite(cb + syContextRegs[i], syScan.contextState[i]);
    songyuanDisplayWrite(cb + 0x58, syDisplayRead(cb + 0x58) & syFaultMask);
    songyuanDisplayWrite(cb, syScan.contextState[0]);
    if (syDisplayRead(cb) != syScan.contextState[0]) return false;
    syScan.enabled = syScan.owned = false;
    return true;
}

extern "C" bool
songyuan_dpu_return_safe()
{
    /* Called with other CPUs parked. Release no object or kernel lock here. */
    return songyuanDpuRestore();
}

static bool
songyuanDpuEnable(uint64_t panel, uint32_t stride, uint32_t height)
{
    if (syScan.enabled) return !syScan.poisoned;
    if (syScan.refused || syScan.poisoned) return false;
    if (syDpuVersion != 0xd0000000u || syDpuCtlMask != 1 || syDpuPipeMask != 3 ||
        stride != 4800 || height != 2608 || panel > UINT32_MAX || (panel & 4095u) ||
        panel < sySlots[1] + (16u << 20) || syDpuRead(SY_DPU_CTL(0) + 0xf4) != 2 ||
        syDpuRead(SY_DPU_CTL(0) + 0xfc) != 0x30000 || syDpuRead(SY_DPU_CTL(0) + 0x18)) {
        IOLog("songyuan scanout: refused step=1 ver=%x ctl=%x pipe=%x panel=%llx flush=%x\n",
            syDpuVersion, syDpuCtlMask, syDpuPipeMask, panel, syDpuRead(SY_DPU_CTL(0) + 0x18));
        syScan.refused = true;
        return false;
    }
    for (unsigned pipe = 0; pipe < 2; pipe++) {
        uint32_t base = syDpuPipe[pipe];
        uint32_t rec = base + 0x1000, sourceSize = (2608u << 16) | 600u;
        if (syDpuRead(rec + SY_REC_ADDR) != panel || syDpuRead(rec + SY_REC_CURRENT) != panel ||
            (syDpuRead(rec + SY_REC_STRIDE) & 0xffffu) != stride || syDpuRead(rec + SY_REC_FORMAT) != 0x237ff ||
            syDpuRead(rec + SY_REC_UNPACK) != 0x3020001 || syDpuRead(rec + SY_REC_OP_MODE) != 0 ||
            syDpuRead(rec + SY_REC_SRC_SIZE) != sourceSize || syDpuRead(rec + SY_REC_OUT_SIZE) != sourceSize ||
            syDpuRead(rec + SY_REC_SRC_XY) != pipe * 600 || syDpuRead(rec + SY_REC_OUT_XY) != pipe * 600 ||
            syDpuRead(base + 0x3000 + SY_REC_ADDR) != 0) {
            IOLog("songyuan scanout: refused step=2 pipe=%u stride=%x fmt=%x rec1=%x\n",
                pipe, syDpuRead(rec + SY_REC_STRIDE), syDpuRead(rec + SY_REC_FORMAT), syDpuRead(base + 0x3000 + SY_REC_ADDR));
            syScan.refused = true;
            return false;
        }
        for (unsigned i = 0; i < sizeof(syRecRegs) / sizeof(*syRecRegs); i++)
            syScan.rec[pipe][i] = syDpuRead(rec + syRecRegs[i]);
        for (unsigned i = 0; i < sizeof(syScalerRegs) / sizeof(*syScalerRegs); i++)
            syScan.scaler[pipe][i] = syDpuRead(base + 0x2000 + syScalerRegs[i]);
    }
    uint32_t id1 = syDisplayRead(0x24), id2 = syDisplayRead(0x28);
    uint32_t page = (id1 & (1u << 31)) ? 0x10000u : 0x1000u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    unsigned matches = 0;
    for (unsigned slot = 0; slot < (syDisplayRead(0x20) & 0xffu); slot++) {
        uint32_t smr = syDisplayRead(0x800 + 4 * slot);
        uint32_t route = syDisplayRead(0xc00 + 4 * slot);
        if ((smr & 0x80000000u) && !(route & 0x30000u) && (route & 0xffu) == 2) {
            if (smr != 0x80020800u || route != 2) {
                IOLog("songyuan scanout: refused step=3 slot=%u smr=%x route=%x\n", slot, smr, route);
                syScan.refused = true;
                return false;
            }
            matches++;
        }
    }
    uint32_t oas = (id2 >> 4) & 15u;
    if (matches != 1 || (id1 & 0xffu) <= 2 || ((id1 >> 16) & 0xffu) > 2 || oas < 1) {
        IOLog("songyuan scanout: refused step=4 matches=%u id1=%x id2=%x\n", matches, id1, id2);
        syScan.refused = true;
        return false;
    }
    uint32_t outBits = (oas >= 2) ? 40u : 36u;
    uint32_t tcrPs = (oas >= 2) ? (2u << 16) : (1u << 16);
    uint32_t cb = (pages + 2) * page, global = page + 8;
    if (cb > 0x100000u - 0x1000u || syDisplayRead(cb) != 0xe0u ||
        (syDisplayRead(cb + 0x58) & syFaultMask)) {
        IOLog("songyuan scanout: refused step=5 cb=%x sctlr=%x fsr=%x\n", cb, syDisplayRead(cb), syDisplayRead(cb + 0x58));
        syScan.refused = true;
        return false;
    }

    if (!syScan.tables) {
        vm_offset_t va = 0;
        if (kmem_alloc_contig(kernel_map, &va, syTablePages * 4096u, PAGE_MASK, 0, 0,
            (kma_flags_t)(KMA_KOBJECT | KMA_DATA | KMA_ZERO), VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
            syScan.refused = true;
            return false;
        }
        syScan.tables = (uint64_t *)va;
        syScan.tablesPA = kvtophys(va);
        syScan.nextTable = 1;
        syScan.outputBits = outBits;
        if (!syScan.tablesPA || (syScan.tablesPA >> outBits)) {
            syScan.refused = true;
            return false;
        }
        for (uint64_t offset = 0; offset < (uint64_t)stride * height; offset += 4096) {
            if (panel + offset > UINT32_MAX || !songyuanDisplayMapPage((uint32_t)(panel + offset), panel + offset)) {
                syScan.refused = true;
                return false;
            }
        }
        FlushPoC_DcacheRegion(va, syTablePages * 4096u);
    }
    syScan.context = cb;
    syScan.globalBank = global;
    syScan.savedCba2r = syDisplayRead(global + 0x800);
    syScan.savedCbar = syDisplayRead(global);
    syScan.panel = (uint32_t)panel;
    for (unsigned i = 0; i < sizeof(syContextRegs) / sizeof(*syContextRegs); i++)
        syScan.contextState[i] = syDisplayRead(cb + syContextRegs[i]);
    syScan.owned = true;

    uint32_t tcr = (2u << 30) | (1u << 23) | tcrPs | 0x2020u;
    songyuanDisplayWrite(cb, 0);
    songyuanDisplayWrite(cb + 4, 1);
    songyuanDisplayWrite(global + 0x800, 1);
    songyuanDisplayWrite(global, 0x1f300);
    songyuanDisplayWrite(cb + 0x10, (7u << 15) | (1u << 4) | 2);
    songyuanDisplayWrite(cb + 0x30, tcr);
    songyuanDisplayWrite(cb + 0x20, (uint32_t)syScan.tablesPA);
    songyuanDisplayWrite(cb + 0x24, (syScan.tablesPA >> 32) | (1u << 16));
    songyuanDisplayWrite(cb + 0x28, 0);
    songyuanDisplayWrite(cb + 0x2c, 1u << 16);
    songyuanDisplayWrite(cb + 0x38, 0xff44);
    songyuanDisplayWrite(cb + 0x3c, 0);
    bool ready = songyuanDisplayTlbSync() &&
        syDisplayRead(cb + 0x20) == (uint32_t)syScan.tablesPA &&
        syDisplayRead(cb + 0x24) == ((syScan.tablesPA >> 32) | (1u << 16)) &&
        syDisplayRead(cb + 0x30) == tcr;
    if (ready) {
        uint32_t frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
        songyuanDisplayWrite(cb, 0x1067);
        ready = (syDisplayRead(cb) & 1) && songyuanDpuWait(frame, syScan.panel) &&
            !(syDisplayRead(cb + 0x58) & syFaultMask);
    }
    if (!ready) {
        syScan.refused = true;
        syScan.poisoned = !songyuanDpuRestore();
        IOLog("songyuan scanout: display bank refused, restore %s\n", syScan.poisoned ? "held" : "complete");
        return false;
    }
    syScan.enabled = true;
    IOLog("songyuan scanout: display bank2 ready with ABL identity mapping\n");
    return true;
}

static bool
songyuanDpuPresent(MiniIOSurface *surface, uint32_t width, uint32_t height)
{
    if (!songyuanDpuRetirePrevious(true)) return false;
    SongyuanScanoutRect rects[2];
    uint32_t phaseY, pageCount = 0, pitch = surface->info.bytesPerRow;
    if (!songyuanScanoutGeometry(surface->info.width, surface->info.height, pitch,
        width, height, rects, phaseY) || (uint64_t)pitch * surface->info.height > surface->info.allocSize ||
        syDpuRead(SY_DPU_CTL(0) + 0x18) ||
        MiniIOSurfaceScanoutPages(surface, syScan.pages, 4096, &pageCount) != kIOReturnSuccess) {
        return false;
    }

    unsigned slot = syScan.activeSlot ^ 1;
    uint32_t address = sySlots[slot];
    songyuanClearSlot(slot);
    syScan.held[slot] = MiniIOSurfaceCopy(surface->sid);
    if (syScan.held[slot] != surface) {
        MiniIOSurfaceDrop(syScan.held[slot]);
        syScan.held[slot] = nullptr;
        return false;
    }
    for (unsigned i = 0; i < pageCount; i++) {
        if (!songyuanDisplayMapPage(address + i * 4096, syScan.pages[i])) {
            syScan.pageCount[slot] = i;
            songyuanClearSlot(slot);
            MiniIOSurfaceDrop(syScan.held[slot]);
            syScan.held[slot] = nullptr;
            return false;
        }
    }
    syScan.pageCount[slot] = pageCount;
    if (!songyuanDisplayTlbSync()) {
        songyuanClearSlot(slot);
        MiniIOSurfaceDrop(syScan.held[slot]);
        syScan.held[slot] = nullptr;
        return false;
    }

    uint32_t frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
    syScan.pending = true;
    for (unsigned pipe = 0; pipe < 2; pipe++) {
        uint32_t rec = syDpuPipe[pipe] + 0x1000, qseed = rec + 0x1000;
        const auto &r = rects[pipe];
        uint32_t source = (surface->info.height << 16) | r.width;
        uint32_t destination = (height << 16) | (width / 2);
        uint32_t geometry[] = {1u << 31, source, r.x, destination, pipe * (width / 2),
            0, 0, 0, 0, address, pitch};
        for (unsigned i = 0; i < sizeof(syRecRegs) / sizeof(*syRecRegs); i++)
            songyuanDpuWrite(rec + syRecRegs[i], geometry[i]);
        bool scale = r.width != width / 2 || surface->info.height != height;
        uint32_t mode = scale ? 0xa0034401u : syScan.scaler[pipe][0];
        uint32_t scaler[] = {mode, r.phaseX, phaseY, r.phaseX, phaseY,
            0x02040204u, source, source, destination, 0, 0, 0, 0};
        for (unsigned i = 0; i < sizeof(syScalerRegs) / sizeof(*syScalerRegs); i++)
            songyuanDpuWrite(qseed + syScalerRegs[i], scaler[i]);
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    songyuanDpuWrite(SY_DPU_CTL(0) + 0x18, syScanoutFlush);
    uint32_t faults = syDisplayRead(syScan.context + 0x58) & syFaultMask;
    if (!songyuanDpuWait(frame, address) || faults ||
        (syDisplayRead(syScan.context + 0x58) & syFaultMask)) {
        syScan.faults++;
        return false;
    }
    syScan.activeSlot = slot;
    syScan.latching = false;
    syScan.frame = syDpuRead(SY_DPU_INTF(1) + 0xac);
    if (++syScan.shown == 1)
        IOLog("songyuan scanout: first IOSurface latched on both VIGs, frame=%u\n", syScan.frame);
    slot ^= 1;
    songyuanClearSlot(slot);
    MiniIOSurfaceDrop(syScan.held[slot]);
    syScan.held[slot] = nullptr;
    return true;
}

static bool
songyuanDpuFallback()
{
    if (!syScan.owned) return !syScan.poisoned;
    if (!songyuanDpuRestore()) {
        syScan.poisoned = true;
        return false;
    }
    for (unsigned i = 0; i < 2; i++) {
        songyuanClearSlot(i);
        MiniIOSurfaceDrop(syScan.held[i]);
        syScan.held[i] = nullptr;
    }
    return true;
}

static int
songyuanScanoutReport SYSCTL_HANDLER_ARGS
{
    (void)oidp; (void)arg1; (void)arg2;
    char line[144];
    int length = snprintf(line, sizeof(line), "enabled=%u held=%u presented=%u frame=%u failed=%u",
        syScan.enabled, syScan.poisoned, syScan.shown, syScan.frame, syScan.faults);
    return SYSCTL_OUT(req, line, (size_t)length + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, songyuan_scanout, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, songyuanScanoutReport, "A", "SM8850 native scanout latch and ownership state");
