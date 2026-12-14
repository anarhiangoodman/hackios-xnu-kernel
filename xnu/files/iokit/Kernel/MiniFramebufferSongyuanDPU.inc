/* SM8850 DPU v13 discovery. Opt-in read-only first stage of native scanout.
 * Layout cross-checked with songyuan live Android DT and pudding_dpu.c at
 * UniXNU-pudding 6571dfc1 (MDSS version 0xd0000000, not a physical address).
 * No controller, clock, interrupt or SMMU register is written here.
 */
static TUNABLE(uint32_t, gSongyuanDPUProbe, "songyuan_dpu_probe", 0);
static vm_offset_t syDpu, syDisplaySmmu;
static uint32_t syDpuVersion, syDpuCtlMask, syDpuPipeMask;
static uint32_t syDpuFrames, syDpuTears, syDpuSampleUS;
static bool syDpuProbed;
#define SY_DPU_PHYS 0x09800000ULL
#define SY_DPU_BYTES 0x1c8800u
#define SY_DPU_CTL(n) (0x20000u + 0x1000u * (n))
#define SY_DPU_INTF(n) (0x18e000u + 0x1000u * (n))
/* DPU v13 source registers are relative to REC0/REC1. The SSPP-wide
 * offsets from DPU v12 refer to different registers on this controller. */
#define SY_REC_FORMAT 0x00u
#define SY_REC_UNPACK 0x04u
#define SY_REC_OP_MODE 0x08u
#define SY_REC_SRC_SIZE 0x14u
#define SY_REC_SRC_XY 0x18u
#define SY_REC_OUT_SIZE 0x1cu
#define SY_REC_OUT_XY 0x20u
#define SY_REC_ADDR 0x4cu
#define SY_REC_STRIDE 0x5cu
#define SY_REC_CURRENT 0x64u
static const uint32_t syDpuPipe[] = {
    0x2c000,0x35000,0x3e000,0x47000,0x98000,
    0xa1000,0xaa000,0xb3000,0xbc000,0xc5000
};
static uint32_t syDpuRead(uint32_t offset)
{
    if (!syDpu || offset > SY_DPU_BYTES - 4 || (offset & 3)) return 0;
    return *(volatile uint32_t *)(syDpu + offset);
}
#ifdef SONGYUAN_PORT
static void
songyuanDsiSnapshot(void)
{
    // The inherited primary panel uses DSI0. DSI1 can be clock-gated.
    vm_offset_t base = ml_io_map(0x09ac0000, DCS_DSI_SIZE);
    if (!base) {
        IOLog("songyuan DSI0: mapping failed\n");
        return;
    }
    volatile const uint32_t *regs = (volatile const uint32_t *)base;
    IOLog("songyuan DSI0: read-only hw=%08x ctrl=%08x status=%08x trigger=%08x\n",
        regs[DSI_HW_VERSION / 4], regs[DSI_CTRL / 4],
        regs[DSI_STATUS / 4], regs[DSI_TRIG_CTRL / 4]);
}
#endif

static uint32_t syDisplayRead(uint32_t offset)
{
    if (!syDisplaySmmu || offset > 0x100000u - 4 || (offset & 3)) return 0;
    return *(volatile uint32_t *)(syDisplaySmmu + offset);
}
static void songyuanDpuProbe(uint64_t fb, uint32_t stride, uint32_t height, bool force = false)
{
    if ((!gSongyuanDPUProbe && !force) || syDpuProbed) return;
    syDpuProbed = true;
    syDpu = ml_io_map(SY_DPU_PHYS, SY_DPU_BYTES);
    if (!syDpu) { IOLog("songyuan DPU: read-only mapping failed\n"); return; }
    syDpuVersion = syDpuRead(0);
    IOLog("songyuan DPU: probe read-only hw=%08x fb=%llx stride=%u rows=%u\n",
        syDpuVersion, fb, stride, height);
    if (syDpuVersion != 0xd0000000u) {
        IOLog("songyuan DPU: unexpected hardware version; no further access\n"); return;
    }
    for (unsigned n=0;n<6;n++) {
        uint32_t ctl=SY_DPU_CTL(n),intf=syDpuRead(ctl+0xf4),fetch=syDpuRead(ctl+0xfc);
        if (!intf || !fetch) continue;
        syDpuCtlMask |= 1u<<n;
        IOLog("songyuan DPU: ctl%u intf=%x fetch=%x flush=%x\n",n,intf,fetch,syDpuRead(ctl+0x18));
    }
    for (unsigned n = 0; n < sizeof(syDpuPipe) / sizeof(syDpuPipe[0]); n++) {
        for (unsigned rec = 0; rec < 2; rec++) {
            const uint32_t base = syDpuPipe[n] + (rec ? 0x3000u : 0x1000u);
            const uint32_t addr = syDpuRead(base + SY_REC_ADDR);
            if (addr < fb || (uint64_t)addr - fb >= (uint64_t)stride * height) {
                continue;
            }
            syDpuPipeMask |= 1u << n;
            IOLog("songyuan DPU: pipe%u rec%u addr=%x current=%x pitch=%x format=%x unpack=%x op=%x\n",
                n, rec, addr, syDpuRead(base + SY_REC_CURRENT),
                syDpuRead(base + SY_REC_STRIDE) & 0xffffu, syDpuRead(base + SY_REC_FORMAT),
                syDpuRead(base + SY_REC_UNPACK), syDpuRead(base + SY_REC_OP_MODE));
            IOLog("songyuan DPU: pipe%u rec%u src=%x xy=%x dst=%x xy=%x\n",
                n, rec, syDpuRead(base + SY_REC_SRC_SIZE), syDpuRead(base + SY_REC_SRC_XY),
                syDpuRead(base + SY_REC_OUT_SIZE), syDpuRead(base + SY_REC_OUT_XY));
        }
    }
    /* This is the display's apps-smmu, never the GPU or UFS context. */
    syDisplaySmmu=ml_io_map(0x15000000ULL,0x100000);
    if (syDisplaySmmu) {
        uint32_t id0=syDisplayRead(0x20),id1=syDisplayRead(0x24);
        unsigned count=id0&0xffu,page=(id1&(1u<<31))?0x10000u:0x1000u;
        unsigned pages=1u<<(((id1>>28)&7u)+1u);
        for (unsigned i=0;i<count;i++) {
            uint32_t smr=syDisplayRead(0x800+4*i),s2cr=syDisplayRead(0xc00+4*i);
            if (!(smr&(1u<<31)) || ((0x800u^(smr&0x7fff))&~((smr>>16)&0x7fff))) continue;
            unsigned bank=s2cr&0xffu,cb=page*pages+bank*page;
            if (cb>0x100000u-0x1000u) continue;
            IOLog("songyuan DPU: stream 800 slot=%u smr=%x s2cr=%x bank=%u sctlr=%x fsr=%x\n",
                i,smr,s2cr,bank,syDisplayRead(cb),syDisplayRead(cb+0x58));
        }
    }
    uint32_t f0=syDpuRead(SY_DPU_INTF(1)+0xac),t0=syDpuRead(SY_DPU_INTF(1)+0x2b0);
    uint64_t began=mach_absolute_time();IOSleep(100);
    syDpuFrames=syDpuRead(SY_DPU_INTF(1)+0xac)-f0;
    syDpuTears=syDpuRead(SY_DPU_INTF(1)+0x2b0)-t0;
    syDpuSampleUS=(uint32_t)micros(mach_absolute_time()-began);
    IOLog("songyuan DPU: intf1 sample frames=%u tears=%u elapsed_us=%u; no hardware writes\n",
        syDpuFrames,syDpuTears,syDpuSampleUS);
}
static int songyuanDpuReport SYSCTL_HANDLER_ARGS
{
    (void)oidp; (void)arg1; (void)arg2;
    char line[256];
    int n=snprintf(line,sizeof(line),"probe=%u hw=%08x ctls=%x pipes=%x sample_frames=%u sample_tears=%u sample_us=%u scanout_enabled=0",
        gSongyuanDPUProbe,syDpuVersion,syDpuCtlMask,syDpuPipeMask,syDpuFrames,syDpuTears,syDpuSampleUS);
    return SYSCTL_OUT(req,line,(size_t)n+1);
}
SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale,OID_AUTO,songyuan_dpu,CTLTYPE_STRING|CTLFLAG_RD|CTLFLAG_LOCKED,
    NULL,0,songyuanDpuReport,"A","Read-only SM8850 DPU v13 topology; no scanout writes");
