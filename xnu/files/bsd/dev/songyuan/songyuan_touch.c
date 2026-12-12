/* songyuan SM8850 FocalTech SPI/GPI port, extracted from the restored pre-UniXNU HakiOS work.
 * Explicit opt-in only; see docs/songyuan-touch.md for the offline validation boundary. */
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/annibale_input.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

extern void annibale_tl(const char *format, ...) __printflike(1, 2);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern kern_return_t thread_terminate(thread_t thread);

#define say(...) annibale_tl("dtouch: " __VA_ARGS__)

static vm_offset_t tlmm, gcc, se, rsc, cmd_db;
static bool sy_stopping, sy_gpi_owned;
/* Diagnostic gate: stop the worker before the first hardware access beyond this phase. */
static uint32_t sy_phase_limit, sy_trace_transfer;
static uint32_t sy_gpio_mode = 1; /* verified fallback; GPI TX DMA is still an explicit experiment */
static bool sy_gpio_active;
static bool sy_first_transfer = true;
static bool
sy_touch_phase(uint32_t phase, const char *name)
{
	annibale_tl("dtouch: phase %u %s\n", phase, name);
	if (sy_phase_limit && phase == sy_phase_limit) return false;
	return true;
}
static bool songyuan_touch_cleanup(void);
bool songyuan_touch_return_safe(void);

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

#define TLMM_PHYS               0x0f100000UL    /* GPIO 0 (Android's "sun-tlmm" node starts 1 MB lower) */
#define TLMM_SIZE               0x102000UL
#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define PULL_NONE               0
#define PULL_DOWN               1
#define PULL_UP                 3

static void
gpio_set(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), high ? 2 : 0);
}

static bool
gpio_get(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

#define CMD_DB_PHYS             0x81c60000UL
#define CMD_DB_SIZE             0x20000UL
#define RSC_SIZE                0x10000UL
#define TCS_BASE                0xd00           /* command slot set 0: the first "active" one (tcs-config) */
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100
#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

/* register offsets inside a slot set: RSC version 2 and version 3 (SM8550 on) differ */
static struct {
	uint32_t wait, control, status, cmd_enable, msgid, addr, data, cmd_size;
} tcs_reg = { 0x10, 0x14, 0x18, 0x1c, 0x30, 0x34, 0x38, 20 };
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS(reg)                (rsc + TCS_BASE + (reg))

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;
	char id[8] = { 0 };

	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		say("no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1], db->magic[2],
		    db->magic[3]);
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

static bool
rpmh_wait(uint32_t reg, uint32_t mask, uint32_t value, const char *what)
{
	for (int i = 0; i < 2000; i++) {
		if ((rd(TCS(reg)) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	say("RPMh: timeout waiting for %s (register %#x = %#x)\n", what, reg, rd(TCS(reg)));
	return false;
}

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	uint32_t irq_enable = rd(TCS(TCS_IRQ_ENABLE));
	bool done;

	for (int i = 0; rd(TCS(tcs_reg.status)) == 0; i++) {
		if (i > 2000) {
			say("RPMh: the command slots stay busy\n");
			return false;
		}
		sleep_us(100);
	}
	wr(TCS(tcs_reg.control), rd(TCS(tcs_reg.control)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(tcs_reg.control), rd(TCS(tcs_reg.control)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	for (unsigned i = 0; i < count; i++) {
		wr(TCS(tcs_reg.msgid + tcs_reg.cmd_size * i), MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
		wr(TCS(tcs_reg.addr + tcs_reg.cmd_size * i), address[i]);
		wr(TCS(tcs_reg.data + tcs_reg.cmd_size * i), data[i]);
	}
	wr(TCS(tcs_reg.wait), (1u << count) - 1);
	wr(TCS(tcs_reg.cmd_enable), (1u << count) - 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable | 1);
	wr(TCS(tcs_reg.control), TCS_CONTROL_ENABLE);
	wr(TCS(tcs_reg.control), TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER);

	done = rpmh_wait(TCS_IRQ_STATUS, 1, 1, "the request");
	wr(TCS(tcs_reg.control), rd(TCS(tcs_reg.control)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(tcs_reg.control), rd(TCS(tcs_reg.control)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(tcs_reg.cmd_enable), 0);
	wr(TCS(tcs_reg.wait), 0);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable);
	return done;
}

static bool
ldo_on(const char *name, uint32_t millivolts)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		say("RPMh: no regulator \"%s\" (address %#x)\n", name, base);
		return false;
	}
	if (!rpmh_write(address, data, 3)) {
		return false;
	}
	say("%s on at %u mV (RPMh address %#x)\n", name, millivolts, base);
	return true;
}

#define SE_SIZE                 0x4000UL
#define GENI_FORCE_DEFAULT      (se + 0x020)
#define GENI_OUTPUT_CTRL        (se + 0x024)
#define GENI_CGC_CTRL           (se + 0x028)
#define GENI_STATUS             (se + 0x040)
#define GENI_SER_M_CLK_CFG      (se + 0x048)
#define GENI_IF_DISABLE_RO      (se + 0x064)
#define GENI_FW_REVISION_RO     (se + 0x068)
#define GENI_CLK_SEL            (se + 0x07c)
#define SPI_CPHA                (se + 0x224)
#define SPI_LOOPBACK            (se + 0x22c)
#define SPI_CPOL                (se + 0x230)
#define SPI_DEMUX_OUTPUT_INV    (se + 0x24c)
#define SPI_DEMUX_SEL           (se + 0x250)
#define GENI_BYTE_GRAN          (se + 0x254)
#define GENI_DMA_MODE_EN        (se + 0x258)
#define SPI_TRANS_CFG           (se + 0x25c)
#define GENI_TX_PACKING_CFG0    (se + 0x260)
#define GENI_TX_PACKING_CFG1    (se + 0x264)
#define SPI_WORD_LEN            (se + 0x268)
#define SPI_TX_TRANS_LEN        (se + 0x26c)
#define SPI_RX_TRANS_LEN        (se + 0x270)
#define SPI_DELAY_COUNTERS      (se + 0x278)
#define GENI_RX_PACKING_CFG0    (se + 0x284)
#define GENI_RX_PACKING_CFG1    (se + 0x288)
#define GENI_M_CMD0             (se + 0x600)
#define GENI_M_CMD_CTRL         (se + 0x604)
#define GENI_M_IRQ_STATUS       (se + 0x610)
#define GENI_M_IRQ_EN           (se + 0x614)
#define GENI_M_IRQ_CLEAR        (se + 0x618)
#define GENI_S_IRQ_CLEAR        (se + 0x648)
#define GENI_TX_FIFO            (se + 0x700)
#define GENI_RX_FIFO            (se + 0x780)
#define GENI_TX_FIFO_STATUS     (se + 0x800)
#define GENI_RX_FIFO_STATUS     (se + 0x804)
#define GENI_TX_WATERMARK       (se + 0x80c)
#define GENI_RX_WATERMARK       (se + 0x810)
#define GENI_RX_RFR_WATERMARK   (se + 0x814)
#define SE_DMA_TX_IRQ_CLR       (se + 0xc44)
#define SE_DMA_RX_IRQ_CLR       (se + 0xd44)
#define SE_GSI_EVENT_EN         (se + 0xe18)
#define SE_IRQ_EN               (se + 0xe1c)
#define SE_HW_PARAM_0           (se + 0xe24)
#define SE_DMA_GENERAL_CFG      (se + 0xe30)

#define M_CMD_DONE              (1u << 0)
#define M_CMD_CANCEL            (1u << 4)
#define M_CMD_ABORT             (1u << 5)
#define M_ERRORS                ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 24) | (1u << 25) | (1u << 28) | (1u << 29))
#define SPI_FULL_DUPLEX         (3u << 27)

#define GCC_PHYS 0x00100000UL
#define XO_HZ 19200000u
#define CLOCK_OFF (1u<<31)
static uint32_t se_source_hz,se_clock_select;
static uint32_t
rcg_rate(uint32_t cfg, uint32_t m, uint32_t not_n_minus_m)
{
	/* parent map 5: 0 crystal, 1 GPLL0 (600 MHz), 2 GPLL7 (not known here), 6 GPLL0 even (300 MHz) */
	static const uint32_t parent[8] = { XO_HZ, 600000000, 0, 0, 0, 0, 300000000, 0 };
	uint64_t hz = parent[cfg >> 8 & 7];
	uint32_t divider = cfg & 0x1f, mode = cfg >> 12 & 3;

	if (divider) {
		hz = hz * 2 / (divider + 1);
	}
	if (mode) {
		uint32_t n = (~not_n_minus_m & 0xffff) + (m & 0xffff);

		if (n) {
			hz = hz * (m & 0xffff) / n;
		}
	}
	return (uint32_t)hz;
}


#define SY_APPS_SMMU_PHYS       0x15000000UL
#define SY_GPI_PA               0x01a14000UL    /* 0x01a00000 - 0x10000 + 0x20000 + 0x4000 * 1 (GPII 1) */
#define SY_GPI_CH(k)            (0x0000u + 0x80u * (k))
#define SY_GPI_EV               0x1000u
#define SY_GPI_CHDB(k)          (0x2000u + 8u * (k))
#define SY_GPI_EVDB             0x2100u
#define SY_GPI_GPII             0x3000u
#define SY_DMA_SIZE             0x4000u
#define SY_EV_OFF               0x0000u
#define SY_RING_OFF(k)          (0x1000u + 0x400u * (k))
#define SY_TXB_OFF              0x2000u
#define SY_RXB_OFF              0x3000u
#define SY_RING_LEN             64u
#define SY_EVRING_LEN           256u
#define SY_SPI_DIV              4u              /* 19.2 MHz / 4 = 4.8 MHz */

static vm_offset_t sy_gpi, sy_smmu, sy_dma;
static uint64_t sy_dma_pa;
static uint32_t sy_wp[2], sy_evrp;
static bool sy_gpi_dead;
static struct { unsigned slot; uint32_t smr, s2cr; } sy_saved_smmu[2];
static unsigned sy_saved_smmu_count;

static bool
sy_smmu_sync(void)
{
	__asm__ volatile("dsb sy" ::: "memory");
	wr(sy_smmu + 0x70, 0); /* SMMUv2 TLBGSYNC / TLBGSTATUS */
	for (unsigned i = 0; i < 50000; i++) {
		if (!(rd(sy_smmu + 0x74) & 1u)) return true;
		sleep_us(1);
	}
	return false;
}

static void
sy_gpio_cfg(unsigned pin, unsigned func, unsigned pull, unsigned ma, bool output)
{
	uint32_t cur = rd(GPIO_CFG(pin));
	uint32_t ctl = (cur & (1u << 11)) | (pull & 3u) | ((func & 0xfu) << 2) |
	    (((ma / 2 - 1) & 7u) << 6) | (output ? (1u << 9) : 0u);
	if (cur & (1u << 11)) {
		ctl |= (1u << 12);
	}
	wr(GPIO_CFG(pin), ctl);
}

static void
sy_dma_sync(uint32_t off, uint32_t len)
{
	vm_offset_t from = (sy_dma + off) & ~(vm_offset_t)63u;
	vm_offset_t end = (sy_dma + off + len + 63u) & ~(vm_offset_t)63u;
	FlushPoC_DcacheRegion(from, (size_t)(end - from));
	__asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t
sy_gstate(uint32_t ctx)
{
	return (rd(sy_gpi + ctx) >> 20) & 0xfu;
}

static bool
sy_gpi_cmd(uint32_t reg, uint32_t v, uint32_t ctx, uint32_t want)
{
	wr(sy_gpi + SY_GPI_GPII + reg, v);
	for (unsigned i = 0; i < 50000; i++) {
		uint32_t st = sy_gstate(ctx);
		if (st == want) {
			wr(sy_gpi + SY_GPI_GPII + 0xa0, rd(sy_gpi + SY_GPI_GPII + 0x90));
			wr(sy_gpi + SY_GPI_GPII + 0xa4, rd(sy_gpi + SY_GPI_GPII + 0x94));
			return true;
		}
		if (st == 0xfu) break;
		sleep_us(1);
	}
	say("songyuan: GPI cmd %#x -> state %#x (want %u) errlog %#x\n",
	    v, sy_gstate(ctx), want, rd(sy_gpi + SY_GPI_GPII + 0x200));
	return false;
}

/* DMA descriptors contain physical addresses: never borrow UFS's translated context. */
static bool
sy_smmu_setup(void)
{
	const uint16_t sids[2] = { 0x536, 0x523 };
	uint32_t scr0 = rd(sy_smmu), nsmr = rd(sy_smmu + 0x20) & 0xffu;
	bool wide = (scr0 & (1u << 3)) != 0;
	if (scr0 & 1u) return false; /* global client fault, not bypass */
	bool unmatched_bypass = !(scr0 & (1u << 10));
	if (nsmr == 0 || nsmr > 128) return false;
	uint32_t mask = wide ? 0xffffu : 0x7fffu;
	for (unsigned j = 0; j < 2; j++) {
		unsigned freei = ~0u; bool found = false;
		for (unsigned i = 0; i < nsmr; i++) {
			uint32_t smr = rd(sy_smmu + 0x800 + 4*i), cur = rd(sy_smmu + 0xc00 + 4*i);
			bool valid = wide ? !!(cur & (1u << 10)) : !!(smr & 0x80000000u);
			if (!valid) { if (freei == ~0u) freei = i; continue; }
			if (((sids[j] ^ smr) & ~(smr >> 16) & mask) == 0) {
				if (((cur >> 16) & 3u) != 1u) return false;
				found = true; break;
			}
		}
		if (found || unmatched_bypass) continue;
		if (freei == ~0u) return false;
		unsigned n = sy_saved_smmu_count++;
		sy_saved_smmu[n].slot = freei;
		sy_saved_smmu[n].smr = rd(sy_smmu + 0x800 + 4*freei);
		sy_saved_smmu[n].s2cr = rd(sy_smmu + 0xc00 + 4*freei);
		/* Exact SID, BYPASS; preserve the displaced invalid slot for hand-back. */
		if (wide) wr(sy_smmu + 0x800 + 4*freei, sids[j]);
		wr(sy_smmu + 0xc00 + 4*freei, (1u << 16) | (wide ? (1u << 10) : 0));
		if (!wide) wr(sy_smmu + 0x800 + 4*freei, 0x80000000u | sids[j]);
	}
	return sy_smmu_sync();
}

static bool
sy_gpi_init(void)
{
	uint32_t lo = (uint32_t)sy_dma_pa, hi = (uint32_t)(sy_dma_pa >> 32);
	for (unsigned k = 0; k < 2; k++) {
		if (sy_gstate(SY_GPI_CH(k)) == 2) (void)sy_gpi_cmd(0x08, (2u << 24) | k, SY_GPI_CH(k), 3);
		if (sy_gstate(SY_GPI_CH(k))) {
			(void)sy_gpi_cmd(0x08, (9u << 24) | k, SY_GPI_CH(k), 1);
			wr(sy_gpi + SY_GPI_GPII + 0x08, (10u << 24) | k);
			sleep_us(1000);
		}
	}
	if (sy_gstate(SY_GPI_EV)) {
		(void)sy_gpi_cmd(0x10, 9u << 24, SY_GPI_EV, 1);
		wr(sy_gpi + SY_GPI_GPII + 0x10, 10u << 24);
		sleep_us(1000);
	}
	bzero((void *)sy_dma, SY_DMA_SIZE);
	sy_dma_sync(0, SY_DMA_SIZE);
	/* Polled channel/event state: do not route unhandled IRQs into the GIC. */
	wr(sy_gpi + SY_GPI_GPII + 0x88, 0);
	wr(sy_gpi + SY_GPI_GPII + 0xb8, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x98, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x9c, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x108, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x120, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x188, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x18c, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x400, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x404, 0);
	wr(sy_gpi + SY_GPI_GPII + 0x180, 1);
	wr(sy_gpi + SY_GPI_GPII + 0x200, 0);
	if (!sy_gpi_cmd(0x10, 0, SY_GPI_EV, 1)) return false;
	wr(sy_gpi + SY_GPI_EV + 0x00, 0x10010002u);
	wr(sy_gpi + SY_GPI_EV + 0x04, SY_EVRING_LEN * 16);
	wr(sy_gpi + SY_GPI_EV + 0x08, lo + SY_EV_OFF);
	wr(sy_gpi + SY_GPI_EV + 0x0c, hi);
	wr(sy_gpi + SY_GPI_EVDB + 4, hi);
	for (uint32_t o = 0x20; o <= 0x34; o += 4) wr(sy_gpi + SY_GPI_EV + o, 0);
	sy_evrp = 0;
	wr(sy_gpi + SY_GPI_EVDB, lo + SY_EV_OFF + SY_EVRING_LEN * 16 - 16);
	for (unsigned k = 0; k < 2; k++) {
		if (!sy_gpi_cmd(0x08, k, SY_GPI_CH(k), 1)) return false;
		wr(sy_gpi + SY_GPI_CH(k) + 0x00, k ? 0x10000002u : 0x1000000au);
		wr(sy_gpi + SY_GPI_CH(k) + 0x04, SY_RING_LEN * 16);
		wr(sy_gpi + SY_GPI_CH(k) + 0x08, lo + SY_RING_OFF(k));
		wr(sy_gpi + SY_GPI_CH(k) + 0x0c, hi);
		wr(sy_gpi + SY_GPI_CHDB(k) + 4, hi);
		wr(sy_gpi + SY_GPI_CH(k) + 0x60, k ? 0x00000010u : 0x00010010u);
		wr(sy_gpi + SY_GPI_CH(k) + 0x64, 0);
		wr(sy_gpi + SY_GPI_CH(k) + 0x68, 0);
		wr(sy_gpi + SY_GPI_CH(k) + 0x6c, 0);
		wr(sy_gpi + SY_GPI_CH(k) + 0x5c, 1);
		sy_wp[k] = 0;
	}
	for (unsigned k = 0; k < 2; k++) {
		if (!sy_gpi_cmd(0x08, (1u << 24) | k, SY_GPI_CH(k), 2)) return false;
	}
	return true;
}

static void
sy_tre(unsigned k, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
	uint32_t off = SY_RING_OFF(k) + 16 * sy_wp[k];
	volatile uint32_t *t = (volatile uint32_t *)(sy_dma + off);
	t[0] = d0; t[1] = d1; t[2] = d2; t[3] = d3;
	sy_dma_sync(off, 16);
	sy_wp[k] = (sy_wp[k] + 1) % SY_RING_LEN;
}

static bool
sy_gpi_spi(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
	if (sy_stopping || sy_gpi_dead || n == 0 || n > 4096) return false;
	bool trace = sy_trace_transfer && sy_first_transfer;
	sy_first_transfer = false;
	if (trace) { say("first SPI: DMA buffer prepare\n"); sleep_ms(300); }
	uint8_t *txb = (uint8_t *)(sy_dma + SY_TXB_OFF);
	uint8_t *rxb = (uint8_t *)(sy_dma + SY_RXB_OFF);
	if (tx) memcpy(txb, tx, n); else memset(txb, 0xff, n);
	sy_dma_sync(SY_TXB_OFF, n);
	sy_dma_sync(SY_RXB_OFF, n);
	uint32_t hi = (uint32_t)(sy_dma_pa >> 32);
	sy_tre(1, (uint32_t)sy_dma_pa + SY_RXB_OFF, hi, n, 0x00100200u);
	sy_tre(0, 0x03000004u, 0, (se_clock_select << 16) | SY_SPI_DIV, 0x00220001u);
	sy_tre(0, 3u, 0, n, 0x00200801u);
	sy_tre(0, (uint32_t)sy_dma_pa + SY_TXB_OFF, hi, n, 0x00100200u);
	__asm__ volatile("dsb sy" ::: "memory");
	if (trace) { say("first SPI: RX doorbell\n"); sleep_ms(300); }
	wr(sy_gpi + SY_GPI_CHDB(1), (uint32_t)sy_dma_pa + SY_RING_OFF(1) + 16 * sy_wp[1]);
	if (trace) { say("first SPI: TX doorbell\n"); sleep_ms(300); }
	wr(sy_gpi + SY_GPI_CHDB(0), (uint32_t)sy_dma_pa + SY_RING_OFF(0) + 16 * sy_wp[0]);

	if (trace) { say("first SPI: event poll\n"); sleep_ms(300); }
	unsigned seen = 0;
	for (unsigned us = 0; us < 50000; us++) {
		uint32_t hw = rd(sy_gpi + SY_GPI_EV + 0x10);
		bool bad = false;
		if (hw < (uint32_t)sy_dma_pa + SY_EV_OFF ||
		    hw >= (uint32_t)sy_dma_pa + SY_EV_OFF + SY_EVRING_LEN * 16 || (hw & 15u)) break;
		while (hw != (uint32_t)sy_dma_pa + SY_EV_OFF + 16 * sy_evrp) {
			uint32_t off = SY_EV_OFF + 16 * sy_evrp;
			sy_dma_sync(off, 16);
			volatile uint32_t *e = (volatile uint32_t *)(sy_dma + off);
			uint32_t d2 = e[2], d3 = e[3];
			sy_evrp = (sy_evrp + 1) % SY_EVRING_LEN;
			unsigned code = d2 >> 24, type = (d3 >> 16) & 0xffu, ch = d3 >> 24;
			if (code == 16 || type == 0xffu || ch >= 2) bad = true;
			else if (type == 0x22u && code == 2u) seen |= 1u << ch;
		}
		wr(sy_gpi + SY_GPI_EVDB, (uint32_t)sy_dma_pa + SY_EV_OFF +
		    16 * ((sy_evrp + SY_EVRING_LEN - 1) % SY_EVRING_LEN));
		wr(sy_gpi + SY_GPI_GPII + 0xc0, 1);
		if (bad) break;
		if ((seen & 3u) == 3u) {
			sy_dma_sync(SY_RXB_OFF, n);
			if (rx) memcpy(rx, rxb, n);
			return true;
		}
		sleep_us(1);
	}
	if (trace) say("first SPI: transfer failed; retaining DMA until cleanup\n");
	sy_gpi_dead = true; /* caller exits; never reset a possibly active DMA transfer in place */
	return false;
}

/* ---- Redmi K100 Pro Max (songyuan, SM8850): FocalTech 0x5883 on QUP4 SE0 SPI ----------------------- */

#define SY_RSC_PHYS             0x18920000UL    /* rsc@18900000 drv-2 */
#define SY_GCC_SIZE             0x000c0000UL    /* covers QUP4 S0 at 0xa9004 */
#define SY_SE_PHYS              0x01a80000UL    /* qupv3_4_geni_se spi@1a80000 */
#define SY_GCC_VOTE4            (gcc + 0x52018)
#define SY_VOTE_QUP4_ALL        (0x1fu << 22)   /* m_ahb(22) s_ahb(23) core(24) core_2x(25) s0(26) */
#define SY_QUP4_M_AHB_CBCR      (gcc + 0x23548)
#define SY_QUP4_S_AHB_CBCR      (gcc + 0x2354c)
#define SY_QUP4_S0_CBCR         (gcc + 0xa9004)
#define SY_QUP4_S0_CMD          (gcc + 0xa9014)
#define SY_QUP4_S0_CFG          (gcc + 0xa9018)
#define SY_QUP4_S0_DFSR         (gcc + 0xa9028)
#define SY_QUP4_S0_PERF_CFG(l)  (gcc + 0xa9030 + 4 * (l))
#define SY_QUP4_S0_PERF_M(l)    (gcc + 0xa9070 + 4 * (l))
#define SY_QUP4_S0_PERF_N(l)    (gcc + 0xa90b0 + 4 * (l))

#define SY_PIN_MISO             48
#define SY_PIN_MOSI             49
#define SY_PIN_CLK              50
#define SY_PIN_CS               51
#define SY_PIN_RESET            66
#define SY_PIN_AVDD             117
#define SY_PIN_INT              158
#define SY_MAX_X                1200u
#define SY_MAX_Y                2608u

#define SY_FTS_READ_CTRL        0xa0
#define SY_FTS_MAX_TOUCHES      10
#define SY_FTS_REPORT_LEN       (4 + 8 * SY_FTS_MAX_TOUCHES)

/* Diagnostic transport adapted from the restored HakiOS software SPI fallback.
 * Mode 0, MSB first; no GPI, SMMU or DMA is enabled by this path. */
static bool
sy_gpio_spi(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	if (sy_stopping || !sy_gpio_active || length == 0 || length > 4096) return false;
	gpio_set(SY_PIN_CS, false); (void)gpio_get(SY_PIN_CS); sleep_us(1);
	for (uint32_t i = 0; i < length; i++) {
		uint8_t out = tx ? tx[i] : 0xff, in = 0;
		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(SY_PIN_MOSI, (out >> bit) & 1); (void)gpio_get(SY_PIN_MISO); sleep_us(1);
			gpio_set(SY_PIN_CLK, true); (void)gpio_get(SY_PIN_CLK); sleep_us(1);
			in = (uint8_t)((in << 1) | gpio_get(SY_PIN_MISO));
			gpio_set(SY_PIN_CLK, false);
		}
		if (rx) rx[i] = in;
	}
	sleep_us(1); gpio_set(SY_PIN_CS, true); (void)gpio_get(SY_PIN_CS);
	return true;
}

static bool
sy_spi_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	return sy_gpio_mode ? sy_gpio_spi(tx, rx, length) : sy_gpi_spi(tx, rx, length);
}

static uint16_t
sy_fts_crc(const uint8_t *data, uint32_t len)
{
	uint16_t crc = 0xffff;
	for (uint32_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 1) ? ((crc >> 1) ^ 0x8408) : (crc >> 1);
		}
	}
	return crc;
}

static bool
sy_fts_write(uint8_t cmd, const uint8_t *data, uint32_t len)
{
	static uint8_t wtx[10 + 2048];
	static uint8_t wrx[10 + 2048];
	uint32_t total = (len == 0) ? 4 : (10 + len);

	if (len > 2048) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(wtx, 0, total);
		memset(wrx, 0, total);
		wtx[0] = 0x00;
		wtx[1] = cmd;
		wtx[2] = (uint8_t)(len >> 8);
		wtx[3] = (uint8_t)len;
		if (len > 0 && data != NULL) {
			memcpy(wtx + 10, data, len);
		}
		if (!sy_spi_transfer(wtx, wrx, total)) {
			continue;
		}
		if ((wrx[3] & 0xa0) == 0) {
			return true;
		}
		sleep_us(200);
	}
	return false;
}

static bool
sy_fts_read(uint8_t addr, uint8_t *out, uint32_t len)
{
	uint8_t tx[10 + SY_FTS_REPORT_LEN + 2];
	uint8_t rx[10 + SY_FTS_REPORT_LEN + 2];
	uint32_t total = 10 + len + 2;

	if (len == 0 || total > sizeof(tx)) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(tx, 0, total);
		memset(rx, 0, total);
		tx[0] = SY_FTS_READ_CTRL;
		tx[1] = addr;
		tx[2] = (uint8_t)(len >> 8);
		tx[3] = (uint8_t)len;
		bool xok = sy_spi_transfer(tx, rx, total);
		static unsigned dbg_n;
		if (dbg_n++ < 6) {
			say("songyuan: fts_read(%#x,%u) xok=%d rx=%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
			    addr, len, xok, rx[0], rx[1], rx[2], rx[3], rx[4], rx[5], rx[6], rx[7], rx[8], rx[9], rx[10], rx[11], rx[12]);
		}
		if (!xok) {
			continue;
		}
		uint16_t exp = sy_fts_crc(rx + 10, len);
		uint16_t got = (uint16_t)(rx[10 + len] | (rx[10 + len + 1] << 8));
		if ((rx[3] & 0xa0) == 0 && exp == got) {
			memcpy(out, rx + 10, len);
			return true;
		}
		sleep_us(200);
	}
	return false;
}

static bool
sy_clocks_on(void)
{
	wr(SY_GCC_VOTE4, rd(SY_GCC_VOTE4) | SY_VOTE_QUP4_ALL);
	if (rd(SY_QUP4_S0_DFSR) & 1) {
		se_source_hz = 0;
		for (uint32_t level = 0; level < 8; level++) {
			uint32_t hz = rcg_rate(rd(SY_QUP4_S0_PERF_CFG(level)), rd(SY_QUP4_S0_PERF_M(level)),
			    rd(SY_QUP4_S0_PERF_N(level)));
			if (hz >= 4000000 && (se_source_hz == 0 || hz < se_source_hz)) {
				se_source_hz = hz;
				se_clock_select = level;
			}
		}
		if (se_source_hz == 0) {
			se_source_hz = XO_HZ;
			se_clock_select = 0;
		}
	} else {
		wr(SY_QUP4_S0_CFG, 0);
		wr(SY_QUP4_S0_CMD, 1);
		for (int i = 0; i < 1000 && (rd(SY_QUP4_S0_CMD) & 1); i++) {
			sleep_us(1);
		}
		se_source_hz = XO_HZ;
		se_clock_select = 0;
	}
	for (int i = 0; i < 1000; i++) {
		if (!((rd(SY_QUP4_M_AHB_CBCR) | rd(SY_QUP4_S_AHB_CBCR) | rd(SY_QUP4_S0_CBCR)) & CLOCK_OFF)) {
			return true;
		}
		sleep_us(10);
	}
	say("songyuan: clocks stay off: %#x %#x %#x\n", rd(SY_QUP4_M_AHB_CBCR), rd(SY_QUP4_S_AHB_CBCR), rd(SY_QUP4_S0_CBCR));
	return false;
}

struct sy_contact { bool down, seen; uint32_t x, y; };
/* Level-low IRQ is GPIO158 in the live Android DT. The watchdog read
 * retains a recovery path if firmware leaves the line high; active contacts
 * keep the original rate so release reports are not skipped. */
static bool
sy_touch_read_due(bool asserted, bool contact, uint64_t now, uint64_t last, uint64_t watchdog)
{
	return asserted || contact || now - last >= watchdog;
}
static void
sy_touch_poll_wait(uint32_t us, bool block)
{
	if (!block) { sleep_us(us); return; }
	uint64_t deadline;clock_interval_to_deadline(us, NSEC_PER_USEC, &deadline);
	assert_wait_deadline((event_t)&sy_stopping, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
sy_touch_report(struct sy_contact ct[SY_FTS_MAX_TOUCHES], const uint8_t *rep)
{
	unsigned fmt = rep[1] >> 4, count = rep[1] & 15u;
	if ((fmt != 0 && fmt != 2) || count > SY_FTS_MAX_TOUCHES) return;
	for (uint32_t i = 0; i < SY_FTS_MAX_TOUCHES; i++) ct[i].seen = false;
	if (count > 0 && count <= SY_FTS_MAX_TOUCHES) {
		for (uint32_t i = 0; i < count; i++) {
			const uint8_t *t = (fmt == 2) ? (rep + 4 + 8 * i) : (rep + 2 + 6 * i);
			uint32_t fid = (t[2] >> 4) & 0x0f;
			uint32_t ev = (t[0] >> 6) & 0x3;
			if (fid >= SY_FTS_MAX_TOUCHES || ev == 3) continue;
			if (ev == 1) {
				ct[fid].seen = true;
				if (ct[fid].down) {
					ct[fid].down = false;
					annibale_touch_post(ANNIBALE_TOUCH_UP, fid, ct[fid].x, ct[fid].y);
				}
				continue;
			}
			uint32_t rx = ((uint32_t)(t[0] & 0x0f) << 8) | t[1];
			uint32_t ry = ((uint32_t)(t[2] & 0x0f) << 8) | t[3];
			if (rx >= SY_MAX_X) rx = SY_MAX_X - 1;
			if (ry >= SY_MAX_Y) ry = SY_MAX_Y - 1;
			uint32_t sx = (uint32_t)(((uint64_t)rx * 65535) / (SY_MAX_X - 1));
			uint32_t sy = (uint32_t)(((uint64_t)ry * 65535) / (SY_MAX_Y - 1));
			ct[fid].seen = true;
			if (!ct[fid].down) {
				ct[fid].down = true;
				annibale_touch_post(ANNIBALE_TOUCH_DOWN, fid, sx, sy);
			} else if (ct[fid].x != sx || ct[fid].y != sy) {
				annibale_touch_post(ANNIBALE_TOUCH_MOVE, fid, sx, sy);
			}
			ct[fid].x = sx;
			ct[fid].y = sy;
		}
	}
	for (uint32_t i = 0; i < SY_FTS_MAX_TOUCHES; i++) {
		if (!ct[i].seen && ct[i].down) {
			ct[i].down = false;
			annibale_touch_post(ANNIBALE_TOUCH_UP, i, ct[i].x, ct[i].y);
		}
	}
}

static void
songyuan_touch_thread(__unused void *arg, __unused wait_result_t wres)
{
	uint32_t poll_us = 4000;
	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	if (poll_us < 1000 || poll_us > 20000) poll_us = 4000;

	if (!sy_touch_phase(1, "mapping")) goto done;
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, SY_GCC_SIZE);
	se = ml_io_map(SY_SE_PHYS, SE_SIZE);
	rsc = ml_io_map(SY_RSC_PHYS, RSC_SIZE);
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	if (!tlmm || !gcc || !se || !rsc || !cmd_db) {
		say("songyuan: could not map registers\n");
		goto done;
	}
	if (!sy_touch_phase(2, "RPMh ID read")) goto done;
	uint32_t id = rd(rsc);
	if ((id >> 16 & 0xff) >= 3) {
		tcs_reg.wait = 0x20; tcs_reg.control = 0x24; tcs_reg.status = 0x28;
		tcs_reg.cmd_enable = 0x2c; tcs_reg.msgid = 0x34; tcs_reg.addr = 0x38;
		tcs_reg.data = 0x3c; tcs_reg.cmd_size = 24;
	}
	if (!sy_touch_phase(3, "regulator vote")) goto done;
	if (rpmh_address("L4I_E0")) {
		ldo_on("L4I_E0", 1800);
	} else if (rpmh_address("ldoi4")) {
		ldo_on("ldoi4", 1800);
	}
	if (!sy_touch_phase(4, "AVDD GPIO")) goto done;
	gpio_set(SY_PIN_AVDD, true);
	sy_gpio_cfg(SY_PIN_AVDD, 0, PULL_NONE, 2, true);
	sleep_ms(10);

	if (!sy_touch_phase(5, "clock vote")) goto done;
	if (!sy_clocks_on()) {
		goto done;
	}
	if (!sy_touch_phase(6, "SPI pins and SE read")) goto done;
	sy_gpio_cfg(SY_PIN_MISO, 1, PULL_DOWN, 4, false);
	sy_gpio_cfg(SY_PIN_MOSI, 1, PULL_NONE, 4, false);
	sy_gpio_cfg(SY_PIN_CLK,  1, PULL_NONE, 4, false);
	sy_gpio_cfg(SY_PIN_CS,   1, PULL_UP,   4, false);
	sy_gpio_cfg(SY_PIN_INT,  0, PULL_UP,   2, false);
	gpio_set(SY_PIN_RESET, true);
	sy_gpio_cfg(SY_PIN_RESET, 0, PULL_NONE, 2, true);

	if (sy_gpio_mode) {
		gpio_set(SY_PIN_CS, true); sy_gpio_cfg(SY_PIN_CS, 0, PULL_UP, 6, true);
		gpio_set(SY_PIN_CLK, false); sy_gpio_cfg(SY_PIN_CLK, 0, PULL_NONE, 6, true);
		gpio_set(SY_PIN_MOSI, true); sy_gpio_cfg(SY_PIN_MOSI, 0, PULL_NONE, 6, true);
		sy_gpio_cfg(SY_PIN_MISO, 0, PULL_DOWN, 2, false);
		sy_gpio_active = true;
		say("software SPI mode 0: no GPI or SMMU DMA\n");
		goto controller_start;
	}
	if ((rd(GENI_FW_REVISION_RO) >> 8 & 0xff) != 1) {
		say("songyuan: SE fw %#x is not SPI\n", rd(GENI_FW_REVISION_RO));
		goto done;
	}
	if (!sy_touch_phase(7, "SE programming")) goto done;
	wr(SE_GSI_EVENT_EN, 0);
	wr(GENI_M_IRQ_CLEAR, 0xffffffffu);
	wr(GENI_S_IRQ_CLEAR, 0xffffffffu);
	wr(SE_DMA_TX_IRQ_CLR, 0xffffffffu);
	wr(SE_DMA_RX_IRQ_CLR, 0xffffffffu);
	wr(GENI_CGC_CTRL, rd(GENI_CGC_CTRL) | 0x7fu);
	wr(SE_DMA_GENERAL_CFG, rd(SE_DMA_GENERAL_CFG) | 0xfu);
	wr(GENI_OUTPUT_CTRL, 0x7fu);
	wr(GENI_FORCE_DEFAULT, 1);
	wr(SE_IRQ_EN, 0);
	wr(GENI_M_IRQ_EN, rd(GENI_M_IRQ_EN) & ~((1u << 0) | (1u << 26) | (1u << 27) | (1u << 30)));
	wr(se + 0x644u, rd(se + 0x644u) & ~1u);
	wr(GENI_DMA_MODE_EN, 1);
	wr(SE_GSI_EVENT_EN, rd(SE_GSI_EVENT_EN) | 0xfu);

	if (!sy_touch_phase(8, "GPI and SMMU")) goto done;
	sy_smmu = ml_io_map(SY_APPS_SMMU_PHYS, 0x1000);
	sy_gpi = ml_io_map(SY_GPI_PA, 0x4000);
	if (!sy_smmu || !sy_gpi) {
		say("songyuan: SMMU/GPI map failed\n"); goto done;
	}
	if (!sy_touch_phase(11, "GPI state read")) goto done;
	if (sy_gstate(SY_GPI_CH(0)) || sy_gstate(SY_GPI_CH(1)) || sy_gstate(SY_GPI_EV)) {
		say("songyuan: GPI is not unallocated; refusing ownership\n"); goto done;
	}
	if (!sy_touch_phase(12, "SMMU stream configuration")) goto done;
	if (!sy_smmu_setup()) {
		say("songyuan: SMMU/GPI map failed\n");
		goto done;
	}
	if (!sy_touch_phase(13, "DMA allocation")) goto done;
	if (kmem_alloc_contig(kernel_map, &sy_dma, SY_DMA_SIZE, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		say("songyuan: DMA alloc failed\n");
		goto done;
	}
	sy_dma_pa = kvtophys(sy_dma);
	if (!sy_touch_phase(14, "GPI ring initialization")) goto done;
	sy_gpi_owned = true;
	if (!sy_dma_pa || !sy_gpi_init()) {
		say("songyuan: GPI init failed (dma_pa=%#llx)\n", sy_dma_pa);
		goto done;
	}
	say("songyuan: GPI DMA ready (pa=%#llx, sel=%u)\n", sy_dma_pa, se_clock_select);
controller_start:
	if (!sy_touch_phase(9, "controller identify and PRAM")) goto done;
	if (sy_trace_transfer) { say("first SPI: diagnostic start pause\n"); sleep_ms(5000); }
	uint8_t idh = 0, idl = 0, fw = 0;
	if (!(sy_fts_read(0xa3, &idh, 1) && sy_fts_read(0x9f, &idl, 1) && idh == 0x58 && idl == 0x83)) {
		if (sy_gpi_dead) goto done;
		uint64_t fw_len = 0;
		const uint8_t *fw_buf = annibale_image_file("fw", "focaltech_ts_fw_songyuan.bin", &fw_len, NULL);
		say("songyuan: chip not in FW mode (id=%02x%02x), loading PRAM fw (%llu bytes)\n", idh, idl, fw_len);
		if (fw_buf != NULL && fw_len > 0x120 && fw_len <= 0x1000000u) {
			uint8_t aa = 0xaa, bid[2] = { 0 };
			gpio_set(SY_PIN_RESET, false);
			sleep_ms(5);
			gpio_set(SY_PIN_RESET, true);
			sleep_ms(12);
			(void)sy_fts_write(0x55, &aa, 1);
			sleep_ms(12);
			(void)sy_fts_read(0x90, bid, 2);
			say("songyuan: boot ROM id=%02x%02x\n", bid[0], bid[1]);
			bool pok = true;
			for (uint32_t off = 0; off < (uint32_t)fw_len; off += 2048) {
				uint32_t chunk = (uint32_t)fw_len - off;
				if (chunk > 2048) chunk = 2048;
				uint8_t addr3[3] = { (uint8_t)(off >> 16), (uint8_t)(off >> 8), (uint8_t)off };
				if (!sy_fts_write(0xad, addr3, 3) || !sy_fts_write(0xae, fw_buf + off, chunk)) {
					say("songyuan: PRAM write failed at %#x\n", off);
					pok = false;
					break;
				}
			}
			if (pok) {
				(void)sy_fts_write(0x08, NULL, 0);
				sleep_ms(220);
			}
		}
		for (int i = 0; i < 6; i++) {
			if (sy_fts_read(0xa3, &idh, 1) && sy_fts_read(0x9f, &idl, 1) && idh == 0x58 && idl == 0x83) {
				break;
			}
			sleep_ms(100);
		}
	}
	(void)sy_fts_read(0xa6, &fw, 1);
	uint8_t zero = 0, raw_reg = 0xff;
	if (!sy_fts_write(0x9e, &zero, 1)) goto done;
	sleep_ms(10);
	if (!sy_fts_read(0x9e, &raw_reg, 1) || raw_reg != 0) {
		say("songyuan: failed to exit THP/raw mode\n"); goto done;
	}
	say("songyuan: FocalTech IC %02x%02x fw %#x reg9e=%#x (se_hz=%u, int=%u)\n", idh, idl, fw, raw_reg, se_source_hz, gpio_get(SY_PIN_INT));
	if (idh != 0x58 || idl != 0x83) {
		goto done;
	}

	if (!sy_touch_phase(10, "report polling")) goto done;
	struct sy_contact ct[SY_FTS_MAX_TOUCHES] = { 0 };
	uint8_t rep[SY_FTS_REPORT_LEN];
	unsigned raw_logged = 0;
	uint32_t irq_idle = 0;uint64_t last_report = 0, watchdog;
	PE_parse_boot_argn("touch_irq_idle", &irq_idle, sizeof(irq_idle));
	clock_interval_to_absolutetime_interval(250, NSEC_PER_MSEC, &watchdog);
	while (!sy_stopping) {
		if (irq_idle) {
			bool contact = false;
			for (unsigned i=0;i<SY_FTS_MAX_TOUCHES;i++) contact |= ct[i].down;
			if (!sy_touch_read_due(!gpio_get(SY_PIN_INT),contact,mach_absolute_time(),last_report,watchdog)) {
				sy_touch_poll_wait(poll_us,true);continue;
			}
			last_report = mach_absolute_time();
		}
		if (sy_fts_read(0x01, rep, sizeof(rep))) {
			if (rep[0] == 0xa5 && (rep[1] >> 4) == 5) {
				sy_touch_poll_wait(poll_us,irq_idle != 0);
				continue;
			}
			uint32_t fmt = (rep[1] >> 4) & 0x0f;
			uint32_t count = rep[1] & 0x0f;
			if ((fmt != 0 && fmt != 2) || count > SY_FTS_MAX_TOUCHES) {
				sy_touch_poll_wait(poll_us,irq_idle != 0); continue;
			}
			if (count != 0 && count <= SY_FTS_MAX_TOUCHES && raw_logged++ < 6) {
				say("songyuan: rep fmt=%u cnt=%u bytes=%02x %02x | %02x %02x %02x %02x %02x %02x\n",
				    fmt, count, rep[0], rep[1], rep[4], rep[5], rep[6], rep[7], rep[8], rep[9]);
			}
			sy_touch_report(ct, rep);
		}
		sy_touch_poll_wait(poll_us,irq_idle != 0);
	}
done:
	if (!songyuan_touch_cleanup()) say("songyuan: touch cleanup held; loader must retain memory\n");
	thread_terminate(current_thread());
}

/* Called only after other CPUs have stopped and interrupts are masked. No sleeping locks. */
static bool
songyuan_touch_cleanup(void)
{
	sy_stopping = true;
	__asm__ volatile("dsb sy" ::: "memory");
	if (sy_gpio_active) {
		gpio_set(SY_PIN_CLK, false); gpio_set(SY_PIN_CS, true);
		(void)gpio_get(SY_PIN_CS); sy_gpio_active = false;
	}
	if (sy_gpi_owned) {
		/* Stop channel execution before disabling SE completions/event-ring service. */
		for (unsigned k = 0; k < 2; k++) {
			uint32_t state = sy_gstate(SY_GPI_CH(k));
			if (state == 2 && !sy_gpi_cmd(0x08, (2u << 24)|k, SY_GPI_CH(k), 3)) return false;
			if (sy_gstate(SY_GPI_CH(k))) {
				if (!sy_gpi_cmd(0x08, (9u << 24)|k, SY_GPI_CH(k), 1)) return false;
				if (!sy_gpi_cmd(0x08, (10u << 24)|k, SY_GPI_CH(k), 0)) return false;
			}
		}
		wr(SE_GSI_EVENT_EN, 0);
		if (sy_gstate(SY_GPI_EV)) {
			if (!sy_gpi_cmd(0x10, 9u << 24, SY_GPI_EV, 1)) return false;
			if (!sy_gpi_cmd(0x10, 10u << 24, SY_GPI_EV, 0)) return false;
		}
		sy_gpi_owned = false;
	}
	/* Restore SMMU only after all DMA is unallocated, preserving ownership on error. */
	while (sy_saved_smmu_count) {
		unsigned n = sy_saved_smmu_count-1, i = sy_saved_smmu[n].slot;
		wr(sy_smmu + 0xc00 + 4*i, sy_saved_smmu[n].s2cr);
		wr(sy_smmu + 0x800 + 4*i, sy_saved_smmu[n].smr);
		if (!sy_smmu_sync() || rd(sy_smmu+0xc00+4*i) != sy_saved_smmu[n].s2cr ||
		    rd(sy_smmu+0x800+4*i) != sy_saved_smmu[n].smr) return false;
		sy_saved_smmu_count--;
	}
	return true;
}

bool
songyuan_touch_return_safe(void)
{
	return songyuan_touch_cleanup();
}

void songyuan_touch_init(void)
{
	uint32_t enabled = 0; thread_t thread;
	PE_parse_boot_argn("touch_gpio", &sy_gpio_mode, sizeof(sy_gpio_mode));
	PE_parse_boot_argn("touch_trace", &sy_trace_transfer, sizeof(sy_trace_transfer));
	PE_parse_boot_argn("touch_phase", &sy_phase_limit, sizeof(sy_phase_limit));
	if (PE_parse_boot_argn("songyuantouch", &enabled, sizeof(enabled)) && enabled &&
	    kernel_thread_start(songyuan_touch_thread, NULL, &thread) == KERN_SUCCESS)
		thread_deallocate(thread);
}

#include "songyuan_buttons.inc"
