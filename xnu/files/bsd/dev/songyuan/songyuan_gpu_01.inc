/*
 * Qualcomm Adreno Gen8 (SM8850 / Kaanapali, Adreno 840v2, chip 0x44050a01 -> 0x44050a31) GPU driver
 * for HakiOS / XNU arm64, implementing the HakiosGPU backend (iokit/Kernel/BoardGPU.cpp) for Mesa
 * Freedreno / Metal.
 *
 * Current integration: only adreno=1 is permitted; no DMA or service.
 * Arguments below describe the historical backend, not enabled features.
 * Boot arguments:
 *   gpu=1            full bring-up (levels 1..15), keep GPU on, start HakiosGPU + DCVS governor
 *   adreno=N         staged bring-up up to level N (1..15)
 *   adreno_keep=1    keep GPU on after adreno=14/15 and start HakiosGPU
 *   adreno_return=1  cleanly stop GPU after staged test and return to xnuloader
 *   gpu_perf=N       pin OPP level 1..18 (disables DCVS)
 *   gpu_recover=1    reset and re-initialize CP on GPU hang
 *
 * Firmware files loaded from the RAM disk (/fw/):
 *   gen80200_gmu.bin, gen80200_sqe.fw, gen80200_zap.mbn
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "cmd_db.h"
#include "gen8_regs.h"
#include "kernel.h"
#include "scm.h"
extern void annibale_tl(const char *format, ...) __printflike(1, 2);
#define hakios_tl annibale_tl

extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
#define hakios_image_file annibale_image_file
extern bool AnnibaleGPUStart(void);
#define HakiosGPUStart AnnibaleGPUStart
extern void AnnibaleGPUStop(void);
#define HakiosGPUStop AnnibaleGPUStop
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern unsigned int ml_phys_read_word(uint64_t paddr);
extern uint32_t gpu_va;
extern uint32_t gpu_log;

/* Public entry points delegated from drivers/board/adreno.c when HAKIOS_HAS_GPU_GEN8 is set. */
void hakios_gen8_init(void);
void hakios_gen8_stop(void);
void hakios_gen8_quiesce(void);
void hakios_gen8_minute(void);
uint32_t hakios_gen8_core_mhz(void);
bool hakios_gen8_ready(void);
bool hakios_gen8_parameter(uint32_t which, uint64_t *value);
uint64_t hakios_gen8_address(uint64_t size);
void hakios_gen8_address_free(uint64_t address, uint64_t size);
void hakios_gen8_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused);
bool hakios_gen8_map(uint64_t address, uint64_t phys, bool read_only);
void hakios_gen8_mapped(void);
bool hakios_gen8_unmap(uint64_t address, uint64_t size);
void hakios_gen8_to_memory(void *start, uint64_t size);
uint32_t hakios_gen8_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count);
bool hakios_gen8_done(uint32_t fence);
uint32_t hakios_gen8_last(void);
void hakios_gen8_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
void hakios_gen8_report(const char *why);
bool hakios_gen8_recover(void);
void hakios_gen8_gpu_stop(void);

/* ---- SM8850 (Kaanapali / Canoe) GPU hardware constants ------------------------------------------------ */

#define GCC_GPU_CFG_AHB                 0x71004u        /* gcc_gpu_cfg_ahb_clk CBCR */
#define GCC_GEMNOC_GFX                  0x71010u        /* gcc_gpu_gemnoc_gfx_clk CBCR */
#define GCC_GPLL0_VOTE                  0x52000u        /* APCS PLL vote; bits 15/16: GPU votes */

#define GPUCC_SIZE                      0x9800u
#define GPUCC_SMMU_VOTE                 0x7000u         /* gpu_cc_..._smmu vote clock CBCR */
#define GPUCC_CX_GDSCR                  0x9080u
#define GPUCC_CX_GDS_HW                 0x9094u
#define GPUCC_AHB                       0x90bcu
#define GPUCC_CX_GMU                    0x90d4u
#define GPUCC_CXO                       0x90e4u
#define GPUCC_HUB_CX_INT                0x90e8u
#define GPUCC_GMU_RCG                   0x9318u
#define GPUCC_HUB_RCG                   0x93f0u

#define CBCR_CLK_OFF                    (1u << 31)
#define CBCR_CLK_ENABLE                 (1u << 0)
#define GDSCR_PWR_ON                    (1u << 31)
#define GDSCR_SW_COLLAPSE               (1u << 0)

#define SMMU_SIZE                       0x40000u
#define SMMU_SCR0                       0x000u
#define SMMU_ID0                        0x020u
#define SMMU_ID1                        0x024u
#define SMMU_ID2                        0x028u
#define SMMU_SGFSR                      0x048u
#define SMMU_SMR(n)                     (0x800u + 4u * (n))
#define SMMU_S2CR(n)                    (0xc00u + 4u * (n))
#define SMMU_S2CR_FAULT                 (2u << 16)

#define GMU_SIZE                        0x68000u
#define GPU_SIZE                        0x40000u
#define GMU_REG(dw)                     (gen8_gpu_pa + 4u * (dw) - gen8_gmu_pa)

/* SCM GPU init registers call */
#define SCM_SVC_GPU                     0x28u
#define SCM_GPU_INIT_REGS               0x01u
#define GPU_ALWAYS_EN_REQ               (1u << 0)
#define GPU_TSENSE_EN_REQ               (1u << 3)
#define PAS_GPU                         13u
#define GPU_ZAP_PA                      0x9959a000ull
#define GPU_ZAP_SIZE                    0x2000ull

/* SMMU bank/slot assignments (matching Qualcomm qsmmu-v500 on SM8850) */
#define GMU_SID                         5u
#define GMU_BANK                        1u
#define GMU_ASID                        1u
#define GMU_SLOT                        2u
#define GMU_TABLE_PAGES                 64u
#define GPU_SID                         0u
#define GPU_BANK                        0u
#define GPU_ASID                        2u
#define GPU_SLOT                        3u
#define GPU_TABLE_PAGES                 2048u           /* 8 MiB -> covers ~4 GiB of 4K pages */
#define GPU_INPUT_BITS                  36u
#define GPU_ACTLR                       0x32bu

/* GMU registers (dword offsets from GPU base) */
#define GMU_CM3_ITCM_START              0x1b400u
#define GMU_CM3_DTCM_START              0x1c400u
#define GMU_CORE_FW_VERSION             0x1d3f8u
#define GMU_ICACHE_CONFIG               0x1f400u
#define GMU_DCACHE_CONFIG               0x1f401u
#define GMU_SYS_BUS_CONFIG              0x1f40fu
#define GMU_MRC_GBIF_QOS_CTRL           0x1f50bu
#define GMU_PWR_CLK_STATUS              0x1f7e8u
#define GMU_RPMH_POWER_STATE            0x1f7e9u
#define GMU_CX_FAL_INTF                 0x1f7ecu
#define GMU_CX_FALNEXT_INTF             0x1f7edu
#define GMU_CM3_SYSRESET                0x1f800u
#define GMU_CM3_BOOT_CONFIG             0x1f801u
#define GMU_CM3_FW_INIT_RESULT          0x1f81cu
#define GMU_CM3_CFG                     0x1f82du
#define GMU_HFI_CTRL_STATUS             0x1f980u
#define GMU_HFI_QTBL_INFO               0x1f984u
#define GMU_HFI_QTBL_ADDR               0x1f985u
#define GMU_HFI_CTRL_INIT               0x1f986u
#define GMU_GMU2HOST_INTR_CLR           0x1f991u
#define GMU_GMU2HOST_INTR_INFO          0x1f992u
#define GMU_GMU2HOST_INTR_MASK          0x1f993u
#define GMU_HOST2GMU_INTR_SET           0x1f994u
#define GMU_GENERAL_8                   0x1f9c8u
#define GMU_GENERAL_9                   0x1f9c9u
#define GMU_GENERAL_10                  0x1f9cau
#define GMU_POWER_COUNTER_ENABLE_A8     0x1fc10u
#define GMU_POWER_COUNTER_SELECT_XO0    0x1fc40u
#define GMU_POWER_COUNTER_XO0_L         0x1fca0u
#define GMU_POWER_COUNTER_XO0_H         0x1fca1u
#define GMU_AO_HOST_INTR_STATUS         0x23b05u
#define GMU_AO_GPU_CX_BUSY_STATUS       0x23b0cu
#define GMU_AO_GPU_CX_BUSY_MASK         0x23b0eu
#define GMU_AHB_FENCE_RANGE_0           0x23b11u
#define GMU_AHB_FENCE_STATUS            0x23b13u
#define GMU_DTCM_BASE                   0x10004000u
#define GMU_CHIPID                      0x08020100u     /* a6xx_catalog.c for chip 0x44050a01 */

#define GBIF_CX_CONFIG                  0x3c00u
#define GBIF_QSB_SIDE0                  0x3c03u
#define GBIF_HALT                       0x3c45u
#define GBIF_HALT_ACK                   0x3c46u

/* HFI constants */
#define HFI_QUEUE_DWORDS                1024u
#define HFI_H2F_MSG_BW_TABLE            3u
#define HFI_H2F_MSG_START               10u
#define HFI_H2F_MSG_CORE_FW_START       14u
#define HFI_H2F_MSG_TABLE               15u
#define HFI_H2F_MSG_GX_BW_PERF_VOTE     30u
#define HFI_H2F_MSG_PREPARE_SLUMBER     33u
#define HFI_F2H_MSG_ERROR               100u
#define HFI_TABLE_GPU_PERF              1u
#define BCM_CMD(commit, valid, x, y) \
	(((uint32_t)(commit) << 30) | ((uint32_t)(valid) << 29) | (((uint32_t)(x) & 0x3fffu) << 14) | ((uint32_t)(y) & 0x3fffu))

/* GPU VA layout & scratch offsets */
#define GEN8_VA_START                   0x20000000ull
#define GEN8_VA_SIZE                    0xe0000000ull   /* 3.5 GiB below 4 GiB */
#define GEN8_VA_GRANULE                 0x10000ull      /* 64 KiB alignment */
#define GEN8_MEMPTRS_OFF                0x100u          /* +0 rptr, +4 fence, +8 bv_rptr, +12 bv_fence */
#define GEN8_TIMES_OFF                  0x400u          /* 64 pairs of 64-bit timestamps (1024 bytes) */
#define GEN8_TIMES_COUNT                64u
#define GEN8_PWRLIST_OFF                0x800u          /* zeroed power-up list */
#define GEN8_RING_BYTES                 0x8000u         /* 8192 dwords */
#define GEN8_RING_WORDS                 (GEN8_RING_BYTES / 4u)
#define GEN8_GMEM_BYTES                 (18u << 20)
#define GEN8_GMEM_BASE                  (64ull << 20)
#define GEN8_UCHE_TRAP_BASE             0x1fffffffff000ull
#define GEN8_RECOVERIES_MAX             64u

/* Aperture helpers */
#define CP_APERTURE_PIPE(p)             ((uint32_t)(p) << 12)
#define PIPE_NONE                       0u
#define PIPE_BR                         1u
#define PIPE_BV                         2u

/* DCVS constants (SM8850 qcom,gpu-pwrlevels-1) */
#define DCVS_TICK_MS                    16u
#define DCVS_INITIAL                    3u              /* 222 MHz */
#define DCVS_BOOST_MIN_HZ               578000000u
#define DCVS_BOOST_NS                   (50ull * NSEC_PER_MSEC)
#define DCVS_IDLE_NS                    (80ull * NSEC_PER_MSEC)
#define DCVS_CEILING_NS                 (50ull * NSEC_PER_MSEC)

/* ---- OPP & BW tables (verified from Xiaomi 17 phone.dts qcom,gpu-pwrlevels-1 / speed-bin 0xfc) -------- */

static const struct { uint32_t hz, level; uint8_t bw; } gen8_gpu_opps[] = {
	{  160000000, 0x032,  1 }, {  191000000, 0x033,  1 }, {  222000000, 0x034,  1 },
	{  282000000, 0x036,  2 }, {  342000000, 0x038,  2 }, {  382000000, 0x03c,  2 },
	{  422000000, 0x040,  3 }, {  461000000, 0x04c,  3 }, {  500000000, 0x050,  3 },
	{  578000000, 0x080,  3 }, {  646000000, 0x090,  5 }, {  726000000, 0x0c0,  5 },
	{  826000000, 0x0e0,  7 }, {  902000000, 0x100,  7 }, { 1000000000, 0x180,  9 },
	{ 1050000000, 0x1a0,  9 }, { 1100000000, 0x1b0, 11 }, { 1200000000, 0x1c0, 11 },
};
static const struct { uint32_t hz, level; } gen8_gmu_opps[] = {
	{ 475000000, 0x38 }, { 575000000, 0x40 }, { 700000000, 0x80 }, { 750000000, 0x100 },
};
static const uint32_t gen8_ddr_kbps[] = {
	0, 2136718, 5285156, 6074218, 6672899, 8171875, 10687500, 12449218, 14398437, 16500000, 18671875, 20832031,
};
static const struct { const char *name; uint32_t buswidth; bool fixed; uint32_t perfmode; } gen8_bcms[] = {
	{ "SH0", 16, false, 0 }, { "MC0", 4, false, 0 }, { "ACV", 0, true, 1u << 2 },
};
#define NGPU_OPP                        (1u + (unsigned)(sizeof(gen8_gpu_opps) / sizeof(gen8_gpu_opps[0])))
#define NGMU_OPP                        (1u + (unsigned)(sizeof(gen8_gmu_opps) / sizeof(gen8_gmu_opps[0])))
#define NBW_LVL                         ((unsigned)(sizeof(gen8_ddr_kbps) / sizeof(gen8_ddr_kbps[0])))
#define NBCM                            ((unsigned)(sizeof(gen8_bcms) / sizeof(gen8_bcms[0])))

/* ---- A840 hw_init register tables (a6xx_catalog.c / gen8_reg.h) --------------------------------------- */

struct gen8_pipe_reg {
	uint32_t off, val, pipes;
};
static const struct gen8_pipe_reg a840_nonctxt[] = {
	{ 0x00814, 0x00000101, 0x1 },   /* CP_SMMU_STREAM_ID_LPAC */
	{ 0x08702, 0x00000800, 0x6 },   /* GRAS_DBG_ECO_CNTL */
	{ 0x08600, 0x00200000, 0x6 },   /* GRAS_TSEFE_DBG_ECO_CNTL */
	{ 0x09e0a, 0x00000001, 0x6 },   /* PC_AUTO_VERTEX_STRIDE */
	{ 0x09e0d, 0x10010000, 0x6 },   /* PC_VIS_STREAM_CNTL */
	{ 0x09e64, 0x00000002, 0x6 },   /* PC_CONTEXT_SWITCH_STABILIZE_CNTL_1 */
	{ 0x09e50, 0x00000003, 0x6 },   /* PC_CHICKEN_BITS_1 */
	{ 0x09f20, 0x00000200, 0x6 },   /* PC_CHICKEN_BITS_2 */
	{ 0x09e22, 0x00500000, 0x6 },   /* PC_CHICKEN_BITS_3 */
	{ 0x09e23, 0x00500050, 0x6 },   /* PC_CHICKEN_BITS_4 */
	{ 0x08e01, 0x00000020, 0x6 },   /* RB_RBP_CNTL */
	{ 0x08e07, 0x00000068, 0x2 },   /* RB_CCU_CNTL */
	{ 0x08e06, 0x00002200, 0x2 },   /* RB_CCU_DBG_ECO_CNTL */
	{ 0x08e09, 0x12000000, 0x2 },   /* RB_GC_GMEM_PROTECT */
	{ 0x08f01, 0x00000007, 0x2 },   /* RB_RESOLVE_PREFETCH_CNTL */
	{ 0x08f02, 0x00004000, 0x2 },   /* RB_CMP_DBG_ECO_CNTL */
	{ 0x00440, 0x00000001, 0x1 },   /* RBBM_NC_MODE_CNTL */
	{ 0x005ec, 0x00000001, 0x1 },   /* RBBM_SLICE_NC_MODE_CNTL */
	{ 0x0007d, 0x70809060, 0x1 },   /* RBBM_POWER_UP_RESET_SW_OVERRIDE */
	{ 0x0007e, 0x30000000, 0x1 },   /* RBBM_POWER_UP_RESET_SW_BV_OVERRIDE */
	{ 0x00010, 0x00000030, 0x1 },   /* RBBM_WAIT_IDLE_CLOCKS_CNTL */
	{ 0x00011, 0x00000030, 0x1 },   /* RBBM_WAIT_IDLE_CLOCKS_CNTL2 */
	{ 0x0002f, 0x0fffffff, 0x1 },   /* RBBM_INTERFACE_HANG_INT_CNTL */
	{ 0x00008, 0x22122212, 0x1 },   /* RBBM_GBIF_CLIENT_QOS_CNTL */
	{ 0x0009d, 0x00000040, 0x1 },   /* RBBM_CGC_P2S_CNTL */
	{ 0x0ae03, 0x05000000, 0x1 },   /* SP_CHICKEN_BITS */
	{ 0x0ae05, 0x00000008, 0x1 },   /* SP_SS_CHICKEN_BITS_0 */
	{ 0x0ae09, 0x00c21800, 0x1 },   /* SP_CHICKEN_BITS_2 */
	{ 0x0ae0a, 0x00300000, 0x1 },   /* SP_CHICKEN_BITS_3 */
	{ 0x0ae0b, 0x00000002, 0x1 },   /* SP_CHICKEN_BITS_4 */
	{ 0x0ae0f, 0x0000003f, 0x1 },   /* SP_PERFCTR_SHADER_MASK */
	{ 0x0ae6c, 0x00004000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL */
	{ 0x0ae73, 0x00020000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_1 */
	{ 0x0ae74, 0x01000000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_2 */
	{ 0x0ae76, 0x00000080, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_3 */
	{ 0x0ae6b, 0x00000080, 0x1 },   /* SP_HLSQ_TIMEOUT_THRESHOLD_DP */
	{ 0x0ae6d, 0x0001ff00, 0x1 },   /* SP_READ_SEL */
	{ 0x0b600, 0x10100000, 0x1 },   /* TPL1_DBG_ECO_CNTL */
	{ 0x0b602, 0x04000720, 0x1 },   /* TPL1_DBG_ECO_CNTL1 */
	{ 0x00e01, 0x80080000, 0x1 },   /* UCHE_MODE_CNTL */
	{ 0x00f01, 0x00001000, 0x1 },   /* UCHE_CCHE_MODE_CNTL */
	{ 0x00f02, 0x00000800, 0x1 },   /* UCHE_CCHE_CACHE_WAYS */
	{ 0x00e12, 0x010240e0, 0x1 },   /* UCHE_GBIF_GX_CONFIG */
	{ 0x00e10, 0x00000020, 0x1 },   /* UCHE_VARB_IDLE_TIMEOUT */
	{ 0x0a600, 0x00008000, 0x6 },   /* VFD_DBG_ECO_CNTL */
	{ 0x0a639, 0x00500050, 0x6 },   /* VFD_CB_BV_THRESHOLD */
	{ 0x0a63a, 0x00600060, 0x6 },   /* VFD_CB_BR_THRESHOLD */
	{ 0x0a63b, 0x00200020, 0x6 },   /* VFD_CB_BUSY_REQ_CNT */
	{ 0x0a63c, 0x00000020, 0x6 },   /* VFD_CB_LP_REQ_CNT */
	{ 0x09741, 0x00000001, 0x6 },   /* VPC_FLATSHADE_MODE_CNTL */
};

#define PROT_RO(r, l)                   ((((uint32_t)(l) & 0x3fffu) << 18) | ((uint32_t)(r) & 0x3ffffu))
#define PROT_NA(r, l)                   ((1u << 31) | PROT_RO(r, l))
static const uint32_t a840_protect[] = {
	PROT_RO(0x00008, 0x039b), PROT_RO(0x003b4, 0x008b), PROT_NA(0x00440, 0x001f),
	PROT_RO(0x00580, 0x005f), PROT_NA(0x005e0, 0x011f), PROT_RO(0x0074a, 0x0005),
	PROT_RO(0x00759, 0x001b), PROT_NA(0x00775, 0x000a), PROT_RO(0x00789, 0x0000),
	PROT_RO(0x0078c, 0x0013), PROT_NA(0x00800, 0x0029), PROT_NA(0x00837, 0x00af),
	PROT_RO(0x008e7, 0x00c9), PROT_NA(0x008ec, 0x00c3), PROT_NA(0x009b1, 0x0250),
	PROT_NA(0x00c07, 0x0008), PROT_RO(0x00ce0, 0x0001), PROT_RO(0x00df0, 0x0000),
	PROT_NA(0x00df1, 0x0000), PROT_NA(0x00e01, 0x0000), PROT_NA(0x00e03, 0x1fff),
	PROT_NA(0x03c00, 0x00c5), PROT_RO(0x03cc6, 0x0039), PROT_NA(0x03d00, 0x1fff),
	PROT_NA(0x08600, 0x01ff), PROT_NA(0x08e00, 0x00ff), PROT_RO(0x08f00, 0x0000),
	PROT_NA(0x08f01, 0x01be), PROT_NA(0x09600, 0x01ff), PROT_RO(0x0981a, 0x02e5),
	PROT_NA(0x09e00, 0x01ff), PROT_NA(0x0a600, 0x01ff), PROT_NA(0x0a82e, 0x0000),
	PROT_NA(0x0ae00, 0x0000), PROT_NA(0x0ae02, 0x0004), PROT_NA(0x0ae08, 0x0006),
	PROT_NA(0x0ae10, 0x00bf), PROT_RO(0x0aed0, 0x002f), PROT_NA(0x0af00, 0x027f),
	PROT_NA(0x0b600, 0x1fff), PROT_NA(0x0dc00, 0x1fff), PROT_RO(0x0fc00, 0x1fff),
	PROT_NA(0x18400, 0x003f), PROT_RO(0x18440, 0x013f), PROT_NA(0x18580, 0x1fff),
	PROT_NA(0x1b400, 0x1fff), PROT_NA(0x1f400, 0x0477), PROT_RO(0x1f878, 0x0507),
	PROT_NA(0x1f930, 0x0329), PROT_NA(0x1fd80, 0x1fff), PROT_NA(0x27800, 0x007f),
	PROT_RO(0x27880, 0x0385), PROT_NA(0x27882, 0x0009), PROT_NA(0x27c06, 0x0000),
};

static const uint32_t a8xx_bicubic[20] = {
	0x00000000, 0x3fe05ff4, 0x3fa0ebee, 0x3f5193ed, 0x3f0243f0, 0x00000000, 0x3fd093e8, 0x3f4133dc,
	0x3ea1dfdb, 0x3e0283e0, 0x0000ac2b, 0x0000f01d, 0x00114412, 0x0021980a, 0x0051ec05, 0x0000380e,
	0x3ff09001, 0x3fc10bfa, 0x3f9193f7, 0x3f7227f7,
};

/* ---- Driver state ------------------------------------------------------------------------------------- */

struct gen8_buf {
	const char *name;
	uint64_t iova, bytes;
	unsigned perm;                  /* bit0 R, bit1 W, bit2 X, bit3 Priv */
	vm_offset_t va;
	uint64_t pa;
};

#define GEN8_PERM_R                     (1u << 0)
#define GEN8_PERM_W                     (1u << 1)
#define GEN8_PERM_X                     (1u << 2)
#define GEN8_PERM_PRIV                  (1u << 3)

static struct gen8_buf gmu_bufs[] = {
	{ "icache", 0x00004000u, 0x00ffc000u, GEN8_PERM_R | GEN8_PERM_W | GEN8_PERM_X | GEN8_PERM_PRIV, 0, 0 },
	{ "dummy",  0x60000000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "log",    0x60004000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "hfi",    0x60008000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "debug",  0x60400000u, 0x00007000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
};
#define GMU_NBUFS                       ((unsigned)(sizeof(gmu_bufs) / sizeof(gmu_bufs[0])))

static struct gen8_buf gpu_bufs[] = {
	{ "ring",    0x00100000u, GEN8_RING_BYTES, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "sqe",     0x00200000u, 0x00020000u,     GEN8_PERM_R | GEN8_PERM_X, 0, 0 },
	{ "scratch", 0x00300000u, 0x00001000u,     GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "ib",      0x00400000u, 0x00001000u,     GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
};
#define GPU_NBUFS                       ((unsigned)(sizeof(gpu_bufs) / sizeof(gpu_bufs[0])))

struct gen8_smmu_ctx {
	vm_offset_t tva;
	uint64_t tpa;
	unsigned tpages, tnext;
	unsigned in_bits, out_bits, start_level;
	unsigned bank, asid, slot, sid;
	uint32_t cb;
	uint32_t id0;
	bool active;
};

static uint32_t gen8_gcc_pa, gen8_gpu_pa, gen8_gmu_pa, gen8_gpucc_pa, gen8_cx_misc_pa, gen8_rscc_pa, gen8_smmu_pa, gen8_qfprom_pa;
static vm_offset_t gen8_gcc71, gen8_gcc52, gen8_gpucc, gen8_smmu_va, gen8_gmu, gen8_gpu, gen8_gbif;
static const struct cmd_db_header *gen8_cmd_db;
static uint32_t gen8_cmd_db_size;
static struct gen8_smmu_ctx gmu_smmu, gpu_smmu;

static bool gen8_kept;
static bool gen8_cx_up;
static bool gen8_gmu_up;
static bool gen8_oob_held;
static bool gen8_core_up;
static bool gen8_zap_up;
static bool gen8_need_ctx_reset;
static uint32_t gen8_chip_id = 0x44050a01u;
static uint32_t gen8_speed_bin = 0xfcu;
static uint32_t gen8_cur_perf = DCVS_INITIAL;
static uint32_t gen8_ring_wptr;
static uint32_t gen8_fence;
static uint32_t gen8_hfi_seq;
static uint32_t gen8_timed;
static uint64_t gen8_ticks;
static uint32_t gen8_timed_count;
static uint32_t gen8_timed_by[7];
static uint32_t gen8_gpu_exact = 1;
static uint32_t gen8_gpu_recover;
static uint32_t gen8_recoveries;
static uint32_t gen8_faults;

/* VA free-list allocator (matches adreno.c semantics) */
static struct { uint64_t start, size; } gen8_va_free[1024];
static unsigned gen8_va_free_count;
static uint64_t gen8_va_used, gen8_va_lost;
static uint32_t gen8_va_live, gen8_va_refused;
static unsigned gen8_va_holes_max;

/* DCVS thread state */
static LCK_GRP_DECLARE(gen8_hfi_grp, "gen8_hfi");
static LCK_MTX_DECLARE(gen8_hfi_lock, &gen8_hfi_grp);
static int gen8_dcvs_chan;
static uint32_t gen8_dcvs_kick;
static uint32_t gen8_dcvs_changes;
static volatile uint32_t gen8_dcvs_stop;
static volatile uint32_t gen8_dcvs_running;
static uint64_t gen8_last_submit_abs;

/* ---- Low-level MMIO, cache, delay helpers ------------------------------------------------------------- */

static inline uint32_t
g8_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static inline void
g8_wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline void
g8_wr64(vm_offset_t base, uint32_t off, uint64_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint64_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline uint32_t
gmu_rd(uint32_t dw)
{
	return g8_rd(gen8_gmu, GMU_REG(dw));
}

static inline void
gmu_wr(uint32_t dw, uint32_t v)
{
	g8_wr(gen8_gmu, GMU_REG(dw), v);
}

static inline uint32_t
gr(uint32_t dw)
{
	return g8_rd(gen8_gpu, 4u * dw);
}

static inline void
gw(uint32_t dw, uint32_t v)
{
	g8_wr(gen8_gpu, 4u * dw, v);
}

static inline void
gw64(uint32_t dw, uint64_t v)
{
	gw(dw, (uint32_t)v);
	gw(dw + 1, (uint32_t)(v >> 32));
}

static inline void
gw_pipe(uint32_t pipe, uint32_t dw, uint32_t v)
{
	gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
	gw(dw, v);
}

static inline uint32_t
gr_pipe(uint32_t pipe, uint32_t dw)
{
	gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
	return gr(dw);
}

static void
g8_cache_sync(vm_offset_t va, uint64_t len)
{
	if (va != 0 && len != 0) {
		vm_offset_t from = va & ~(vm_offset_t)63;
		vm_offset_t end = (va + (vm_offset_t)len + 63) & ~(vm_offset_t)63;
		FlushPoC_DcacheRegion(from, (size_t)(end - from));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
g8_poll(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t want, unsigned us, bool *ok)
{
	uint32_t v = g8_rd(base, off);
	for (unsigned t = 0; (v & mask) != want && t < us; t += 10) {
		delay(10);
		v = g8_rd(base, off);
	}
	*ok = (v & mask) == want;
	return v;
}

static vm_offset_t
g8_contig(uint64_t bytes, uint64_t *pa)
{
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, (vm_size_t)bytes, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	*pa = kvtophys(va);
	g8_cache_sync(va, bytes);
	return va;
}

/* ---- PM4 packet helpers ------------------------------------------------------------------------------- */

static inline uint32_t
pm4_parity(uint32_t v)
{
	return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^ (v >> 20) ^ (v >> 24) ^
	    (v >> 28)))) & 1u;
}

static inline uint32_t
pkt4(uint32_t reg, uint32_t cnt)
{
	return 0x40000000u | cnt | (pm4_parity(cnt) << 7) | ((reg & 0x3ffffu) << 8) | (pm4_parity(reg) << 27);
}

static inline uint32_t
pkt7(uint32_t op, uint32_t cnt)
{
	return 0x70000000u | cnt | (pm4_parity(cnt) << 15) | ((op & 0x7fu) << 16) | (pm4_parity(op) << 23);
}

static inline void
ring_put(uint32_t v)
{
	((uint32_t *)gpu_bufs[0].va)[gen8_ring_wptr] = v;
	gen8_ring_wptr = (gen8_ring_wptr + 1u) % GEN8_RING_WORDS;
}

static void
ring_put_n(uint32_t op, const uint32_t *p, uint32_t n)
{
	ring_put(pkt7(op, n));
	for (uint32_t i = 0; i < n; i++) {
		ring_put(p[i]);
	}
}

static void
ring_kick(bool verbose)
{
	g8_cache_sync(gpu_bufs[0].va, gpu_bufs[0].bytes);
	unsigned tries = 0;
	do {
		gw(G8_CP_RB_WPTR, gen8_ring_wptr);
		__asm__ volatile ("dsb sy" ::: "memory");
		if (!(gmu_rd(GMU_AHB_FENCE_STATUS) & 1u)) {
			break;
		}
		delay(10);
	} while (++tries < 200);
	if (verbose || tries > 0) {
		annibale_tl("adreno-gen8: WPTR %u%s (fence_status %08x)\n", gen8_ring_wptr,
		    tries ? " after fence retries" : "", gmu_rd(GMU_AHB_FENCE_STATUS));
	}
}

static bool
ring_idle(unsigned ms, bool verbose)
{
	uint32_t rptr = 0, st = 0;
	for (unsigned t = 0; t < ms * 10; t++) {
		rptr = gr(G8_CP_RB_RPTR);
		st = gr(G8_RBBM_STATUS);
		if (rptr == gen8_ring_wptr && !(st & ~1u)) {
			break;
		}
		delay(100);
	}
	g8_cache_sync(gpu_bufs[2].va, 0x200);
	if (verbose || rptr != gen8_ring_wptr || (st & ~1u)) {
		const uint32_t *scratch = (const uint32_t *)gpu_bufs[2].va;
		annibale_tl("adreno-gen8: rptr %u (mem %u, bv %u) wptr %u rbbm %08x int %08x cx_busy %08x sqe %08x cp_int %08x\n",
		    rptr, scratch[GEN8_MEMPTRS_OFF / 4], gr(G8_CP_RB_RPTR_BV), gen8_ring_wptr, st,
		    gr(G8_RBBM_INT_0_STATUS), gmu_rd(GMU_AO_GPU_CX_BUSY_STATUS), gr(G8_CP_SQE_STATUS_PIPE),
		    gr(G8_CP_INTERRUPT_STATUS_GLOBAL));
	}
	return rptr == gen8_ring_wptr && !(st & ~1u);
}

/* ---- Self-contained ARM SMMUv2 4K stage-1 engine (qsmmu-v500) ----------------------------------------- */

static int
smmu_width_code(unsigned bits)
{
	switch (bits) {
	case 32: return 0;
	case 36: return 1;
	case 40: return 2;
	case 42: return 3;
	case 44: return 4;
	case 48: return 5;
	default: return -1;
	}
}

static uint64_t
smmu_leaf_attr(unsigned perm)
{
	/* MAIR0 = 0x0000ff44: attr idx 0 = 0x44 (normal non-cacheable), SH=2 (outer shareable), AF=1, nG=1, page=3 */
	uint64_t attr = (1ull << 11) | (1ull << 10) | (2ull << 8) | 3ull;
	if (!(perm & GEN8_PERM_PRIV)) {
		attr |= 1ull << 6;              /* AP[1]: unprivileged */
	}
	if (!(perm & GEN8_PERM_W)) {
		attr |= 1ull << 7;              /* AP[2]: read-only */
	}
	if (!(perm & GEN8_PERM_X)) {
		attr |= 3ull << 53;             /* UXN | PXN */
	}
	return attr;
}

static bool
smmu_tlb_sync(struct gen8_smmu_ctx *c, bool all)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	g8_wr(gen8_smmu_va, c->cb + (all ? 0x618u : 0x610u), all ? 0u : c->asid);
	g8_wr(gen8_smmu_va, c->cb + 0x7f0u, 1u);
	__asm__ volatile ("dsb sy" ::: "memory");
	bool ok = false;
	(void)g8_poll(gen8_smmu_va, c->cb + 0x7f4u, 1u, 0u, 10000, &ok);
	__asm__ volatile ("dsb sy" ::: "memory");
	return ok;
}

static bool
smmu_map_4k(struct gen8_smmu_ctx *c, uint64_t iova, uint64_t pa, uint64_t attr)
{
	if ((iova | pa) & 0xfffu) {
		return false;
	}
	if (iova >= (1ull << c->in_bits)) {
		return false;
	}
	uint64_t *t = (uint64_t *)c->tva;
	for (unsigned level = c->start_level; level < 3; level++) {
		unsigned shift = 39u - 9u * level;
		unsigned width = (level == c->start_level) ? (c->in_bits - shift) : 9u;
		uint64_t *e = &t[(iova >> shift) & ((1u << width) - 1u)];
		if (*e == 0) {
			if (c->tnext >= c->tpages) {
				annibale_tl("adreno-gen8: SMMU bank %u table pool full (%u pages) at iova %#llx\n",
				    c->bank, c->tpages, iova);
				return false;
			}
			*e = (c->tpa + 0x1000ull * c->tnext++) | 3ull;
			g8_cache_sync((vm_offset_t)e, 8);
		}
		t = (uint64_t *)(c->tva + ((*e & 0xfffffffff000ull) - c->tpa));
	}
	uint64_t *leaf = &t[(iova >> 12) & 511u];
	*leaf = (pa == 0 && attr == 0) ? 0ull : (pa | attr);
	g8_cache_sync((vm_offset_t)leaf, 8);
	return true;
}

static uint64_t
smmu_translate(const struct gen8_smmu_ctx *c, uint64_t iova)
{
	if (!c->active || iova >= (1ull << c->in_bits)) {
		return 0;
	}
	const uint64_t *t = (const uint64_t *)c->tva;
	for (unsigned level = c->start_level; level < 3; level++) {
		unsigned shift = 39u - 9u * level;
		unsigned width = (level == c->start_level) ? (c->in_bits - shift) : 9u;
		uint64_t e = t[(iova >> shift) & ((1u << width) - 1u)];
		if ((e & 3ull) != 3ull) {
			return 0;
		}
		t = (const uint64_t *)(c->tva + ((e & 0xfffffffff000ull) - c->tpa));
	}
	uint64_t leaf = t[(iova >> 12) & 511u];
	if ((leaf & 3ull) != 3ull) {
		return 0;
	}
	return (leaf & 0xfffffffff000ull) | (iova & 0xfffu);
}

static bool
smmu_ctx_down(struct gen8_smmu_ctx *c)
{
	if (!c->active) return true;
	if (!gen8_smmu_va) return false;
	/* Keep ownership until detach, disable and TLB completion are proven. */
	g8_wr(gen8_smmu_va, SMMU_S2CR(c->slot), SMMU_S2CR_FAULT);
	g8_wr(gen8_smmu_va, SMMU_SMR(c->slot), 0);
	g8_wr(gen8_smmu_va, c->cb, 0);
	bool synced = smmu_tlb_sync(c, true);
	bool detached = g8_rd(gen8_smmu_va, SMMU_S2CR(c->slot)) == SMMU_S2CR_FAULT &&
	    g8_rd(gen8_smmu_va, SMMU_SMR(c->slot)) == 0 &&
	    !(g8_rd(gen8_smmu_va, c->cb) & 1u);
	if (synced && detached) c->active = false;
	return !c->active;
}

static bool
smmu_ctx_up(const char *who, struct gen8_smmu_ctx *c, const struct gen8_buf *bufs, unsigned nbufs,
    unsigned bank, unsigned asid, unsigned slot, unsigned sid, unsigned tpages, unsigned want_in)
{
	if (!gen8_smmu_va) {
		gen8_smmu_va = ml_io_map(gen8_smmu_pa, SMMU_SIZE);
		if (!gen8_smmu_va) {
			annibale_tl("adreno-gen8: SMMU window not mapped\n");
			return false;
		}
	}
	uint32_t id0 = g8_rd(gen8_smmu_va, SMMU_ID0);
	uint32_t id1 = g8_rd(gen8_smmu_va, SMMU_ID1);
	uint32_t id2 = g8_rd(gen8_smmu_va, SMMU_ID2);
	static const uint8_t oas_tbl[16] = { 32, 36, 40, 42, 44, 48 };
	static const uint8_t ubs_tbl[16] = { 32, 36, 40, 42, 44, 49, 64 };
	unsigned oas = ((id2 >> 4) & 15u) < 6 ? oas_tbl[(id2 >> 4) & 15u] : 0;
	if (oas > 40) {
		oas = 40;
	}
	unsigned ubs = ((id2 >> 8) & 15u) < 7 ? ubs_tbl[(id2 >> 8) & 15u] : 32;
	unsigned in_bits = want_in <= ubs ? want_in : 32;
	int oas_code = smmu_width_code(oas);
	if (oas_code < 0) {
		annibale_tl("adreno-gen8: %s unsupported OAS %u (id2 %08x)\n", who, oas, id2);
		return false;
	}

	if (!c->tva) {
		c->tva = g8_contig((uint64_t)tpages * 0x1000ull, &c->tpa);
		if (!c->tva) {
			annibale_tl("adreno-gen8: %s SMMU table pool (%u pages) alloc failed\n", who, tpages);
			return false;
		}
		c->tpages = tpages;
	} else {
		bzero((void *)c->tva, (size_t)c->tpages * 0x1000u);
		g8_cache_sync(c->tva, (uint64_t)c->tpages * 0x1000ull);
	}
	c->tnext = 1;                   /* page 0 is root table */
	c->in_bits = in_bits;
	c->out_bits = oas;
	c->start_level = 4u - (in_bits - 12u + 8u) / 9u;
	c->bank = bank;
	c->asid = asid;
	c->slot = slot;
	c->sid = sid;
	c->id0 = id0;

	/* Map initial static buffers */
	for (unsigned i = 0; i < nbufs; i++) {
		uint64_t attr = smmu_leaf_attr(bufs[i].perm);
		if ((bufs[i].pa >> oas) != 0) {
			annibale_tl("adreno-gen8: %s %s pa %#llx exceeds %u-bit OAS\n", who, bufs[i].name, bufs[i].pa, oas);
			return false;
		}
		for (uint64_t off = 0; off < bufs[i].bytes; off += 0x1000u) {
			if (!smmu_map_4k(c, bufs[i].iova + off, bufs[i].pa + off, attr)) {
				return false;
			}
		}
	}
	g8_cache_sync(c->tva, (uint64_t)c->tnext * 0x1000ull);

	uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
	uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
	uint64_t gr1 = page;
	uint64_t cb = (numpage + bank) * page;
	if (cb + 0x1000ull > SMMU_SIZE) {
		annibale_tl("adreno-gen8: %s context bank %u out of range\n", who, bank);
		return false;
	}
	c->cb = (uint32_t)cb;

	/* Never overwrite an inherited active bank or route. */
	uint32_t inherited_smr = g8_rd(gen8_smmu_va, SMMU_SMR(slot));
	uint32_t inherited_route = g8_rd(gen8_smmu_va, SMMU_S2CR(slot));
	if (c->active || (g8_rd(gen8_smmu_va, c->cb) & 1u) ||
	    (inherited_smr & (1u << 31)) || (inherited_route & (1u << 10))) {
		annibale_tl("songyuan GPU: refusing inherited SMMU context/stream\n");
		return false;
	}
	/* From the first register write, failure retains ownership for teardown. */
	c->active = true;

	/* Program bank registers in ArmSmmu4KProgramDisabledContext exact order */
	uint32_t cbar = 0x1f300u;
	uint32_t cba2r = 1u;
	uint32_t tcr2 = (7u << 15) | (1u << 4) | (uint32_t)oas_code;
	uint32_t tcr = (2u << 30) | (1u << 23) | 0x2000u | (64u - in_bits);
	uint64_t ttbr0 = ((uint64_t)asid << 48) | c->tpa;
	uint64_t ttbr1 = ((uint64_t)asid << 48);
	uint32_t mair0 = 0x0000ff44u;
	uint32_t sctlr = 0x1067u;

	g8_wr(gen8_smmu_va, c->cb + 0x04u, GPU_ACTLR);          /* ACTLR */
	g8_wr(gen8_smmu_va, c->cb + 0x00u, 0);                  /* SCTLR = 0 */
	g8_wr(gen8_smmu_va, (uint32_t)(gr1 + 0x800u + bank * 4u), cba2r);
	g8_wr(gen8_smmu_va, (uint32_t)(gr1 + bank * 4u), cbar);
	g8_wr(gen8_smmu_va, c->cb + 0x10u, tcr2);
	g8_wr(gen8_smmu_va, c->cb + 0x30u, tcr);
	g8_wr64(gen8_smmu_va, c->cb + 0x20u, ttbr0);
	g8_wr64(gen8_smmu_va, c->cb + 0x28u, ttbr1);
	g8_wr(gen8_smmu_va, c->cb + 0x38u, mair0);
	g8_wr(gen8_smmu_va, c->cb + 0x3cu, 0);
	g8_wr(gen8_smmu_va, c->cb + 0x58u, 0xffffffffu);        /* clear FSR */
	if (!smmu_tlb_sync(c, false)) {
		annibale_tl("adreno-gen8: %s bank %u pre-enable TLB sync timed out\n", who, bank);
		return false;
	}
	g8_wr(gen8_smmu_va, c->cb + 0x00u, sctlr);
	uint32_t rb_sctlr = g8_rd(gen8_smmu_va, c->cb + 0x00u);
	uint32_t rb_fsr = g8_rd(gen8_smmu_va, c->cb + 0x58u);
	if (!(rb_sctlr & 1u)) {
		annibale_tl("adreno-gen8: %s bank %u failed to enable (sctlr %08x fsr %08x)\n", who, bank, rb_sctlr, rb_fsr);
		return false;
	}

	/* Route SID via SMR/S2CR (handle EXIDS bit 8 of ID0) */
	bool exids = ((id0 >> 8) & 1u) != 0;
	uint32_t smr_val = (exids ? 0u : (1u << 31)) | (sid & 0xffffu);
	uint32_t s2cr_val = bank | (exids ? (1u << 10) : 0u);
	g8_wr(gen8_smmu_va, SMMU_S2CR(slot), SMMU_S2CR_FAULT);
	g8_wr(gen8_smmu_va, SMMU_SMR(slot), smr_val);
	g8_wr(gen8_smmu_va, SMMU_S2CR(slot), s2cr_val);

	c->active = true;
	annibale_tl("adreno-gen8: %s SMMU bank %u slot %u sid %#x up (in %u oas %u tables %u sctlr %08x smr %08x s2cr %08x)\n",
	    who, bank, slot, sid, in_bits, oas, c->tnext, rb_sctlr,
	    g8_rd(gen8_smmu_va, SMMU_SMR(slot)), g8_rd(gen8_smmu_va, SMMU_S2CR(slot)));
	return true;
}

/* ---- HFI transport ------------------------------------------------------------------------------------ */

static inline uint32_t *
hfi_q(unsigned q)
{
	return (uint32_t *)gmu_bufs[3].va + 6u + 12u * q;
}

static bool
hfi_send(uint32_t id, uint32_t *msg, uint32_t dwords, bool verbose)
{
	lck_mtx_lock(&gen8_hfi_lock);
	uint32_t *cq = hfi_q(0), *rq = hfi_q(1);
	uint32_t *cdata = (uint32_t *)(gmu_bufs[3].va + 0x1000u);
	uint32_t *rdata = (uint32_t *)(gmu_bufs[3].va + 0x2000u);
	uint32_t seq = (++gen8_hfi_seq) % 0xfffu;
	if (seq == 0) {
		seq = ++gen8_hfi_seq;
	}
	msg[0] = (seq << 20) | (dwords << 8) | id;

	g8_cache_sync((vm_offset_t)cq, 48);
	uint32_t w = cq[11], r = cq[10];
	uint32_t space = (r - w - 1u) & (HFI_QUEUE_DWORDS - 1u);
	if (space < dwords) {
		annibale_tl("adreno-gen8: HFI cmd queue full (r %u w %u)\n", r, w);
		lck_mtx_unlock(&gen8_hfi_lock);
		return false;
	}
	for (uint32_t i = 0; i < dwords; i++) {
		cdata[w] = msg[i];
		w = (w + 1u) % HFI_QUEUE_DWORDS;
	}
	for (; w % 4u; w = (w + 1u) % HFI_QUEUE_DWORDS) {
		cdata[w] = 0xfafafafau;
	}
	g8_cache_sync((vm_offset_t)cdata, 0x1000);
	cq[11] = w;
	g8_cache_sync((vm_offset_t)cq, 48);
	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u);

	for (unsigned tries = 0; tries < 8; tries++) {
		bool ok = false;
		uint32_t info = g8_poll(gen8_gmu, GMU_REG(GMU_GMU2HOST_INTR_INFO), 1u, 1u, 1000000, &ok);
		if (!ok) {
			g8_cache_sync((vm_offset_t)cq, 48);
			uint32_t *dq = hfi_q(2);
			g8_cache_sync((vm_offset_t)dq, 48);
			annibale_tl("adreno-gen8: HFI id %u seq %u timeout (intr %08x cmd r %u w %u dbg r %u w %u)\n",
			    id, seq, info, cq[10], cq[11], dq[10], dq[11]);
			if (dq[10] != dq[11]) {
				uint32_t *ddata = (uint32_t *)(gmu_bufs[3].va + 0x3000u);
				g8_cache_sync((vm_offset_t)ddata, 0x1000);
				annibale_tl("adreno-gen8:   DBGQ[%u]: %08x %08x %08x %08x\n", dq[10],
				    ddata[dq[10] % HFI_QUEUE_DWORDS], ddata[(dq[10] + 1u) % HFI_QUEUE_DWORDS],
				    ddata[(dq[10] + 2u) % HFI_QUEUE_DWORDS], ddata[(dq[10] + 3u) % HFI_QUEUE_DWORDS]);
			}
			lck_mtx_unlock(&gen8_hfi_lock);
			return false;
		}
		gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u);
		for (;;) {
			g8_cache_sync((vm_offset_t)rq, 48);
			g8_cache_sync((vm_offset_t)rdata, 0x1000);
			uint32_t ri = rq[10];
			if (ri == rq[11]) {
				rq[8] = 1u;
				g8_cache_sync((vm_offset_t)rq, 48);
				break;
			}
			uint32_t resp[19] = { 0 };
			uint32_t hdr = rdata[ri], size = (hdr >> 8) & 0xffu;
			if (size == 0 || size > 19) {
				annibale_tl("adreno-gen8: HFI bad resp size %u (hdr %08x)\n", size, hdr);
				lck_mtx_unlock(&gen8_hfi_lock);
				return false;
			}
			for (uint32_t i = 0; i < size; i++) {
				resp[i] = rdata[ri];
				ri = (ri + 1u) % HFI_QUEUE_DWORDS;
			}
			ri = ((ri + 3u) & ~3u) % HFI_QUEUE_DWORDS;
			rq[10] = ri;
			g8_cache_sync((vm_offset_t)rq, 48);
			if ((resp[0] & 0xffu) == HFI_F2H_MSG_ERROR) {
				annibale_tl("adreno-gen8: HFI fw error code %u (%08x %08x)\n", resp[1], resp[2], resp[3]);
				continue;
			}
			uint32_t rseq = (resp[1] >> 20) & 0xfffu;
			if (verbose || resp[2] != 0) {
				annibale_tl("adreno-gen8: HFI resp %08x for %08x err %u\n", resp[0], resp[1], resp[2]);
			}
			if (rseq != seq) {
				continue;
			}
			bool good = (resp[2] == 0);
			lck_mtx_unlock(&gen8_hfi_lock);
			return good;
		}
	}
	lck_mtx_unlock(&gen8_hfi_lock);
	return false;
}

static bool
gmu_vote_perf(uint32_t perf, uint32_t bw, bool verbose)
{
	uint32_t vote[4] = { 0, 1u, perf, bw };
	return hfi_send(HFI_H2F_MSG_GX_BW_PERF_VOTE, vote, 4, verbose);
}

static bool
gmu_oob_set(void)
{
	bool ok = false;
	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 30);
	(void)g8_poll(gen8_gmu, GMU_REG(GMU_GMU2HOST_INTR_INFO), 1u << 31, 1u << 31, 100000, &ok);
	gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u << 31);
	if (ok) {
		gen8_oob_held = true;
	}
	return ok;
}

static void
gmu_oob_clear(void)
{
	if (gen8_gmu && gen8_oob_held) {
		gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
		gen8_oob_held = false;
	}
}

/* ---- Bring-up stages (Levels 1..15) ------------------------------------------------------------------- */

static bool
gen8_branch_on(uint32_t cbcr, const char *name)
{
	bool ok = false;
	uint32_t v = g8_rd(gen8_gpucc, cbcr);
	if ((v & CBCR_CLK_ENABLE) && !(v & CBCR_CLK_OFF)) {
		return true;
	}
	g8_wr(gen8_gpucc, cbcr, v | CBCR_CLK_ENABLE);
	v = g8_poll(gen8_gpucc, cbcr, CBCR_CLK_OFF, 0, 500, &ok);
	if (!ok) {
		annibale_tl("adreno-gen8: %s failed to turn on (%08x)\n", name, v);
	}
	return ok;
}

