/*
 * annibale: TI BQ27Z561 at 0x55 on QUP1 SE5, SDA=GPIO52, SCL=GPIO53.
 * Read standard commands with open-drain GPIO and restore both pins after each
 * sample. The gauge's configuration remains firmware-owned; the DSP's charger gets its
 * limits by battery temperature and charger type from Xiaomi's tables (charge_bands, charge_inputs).
 * Sources: live Android DT/driver and TI SLUUBO7 chapters 10 and 13.
 * The battery trace (kern.annibale.battery_trace) is in annibale_battery_trace.inc.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <mach/mach_time.h>
#include <os/atomic_private.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_input.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <vm/memory_types.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern kern_return_t thread_terminate(thread_t);
extern void annibale_spmi_lock(void);
extern void annibale_spmi_unlock(void);
extern void annibale_ipa_init(void);
extern void annibale_modem_init(void);
/* iokit/Kernel/AnnibaleSMC.cpp: the AppleSMC-class stub iOS services match on */
extern bool AnnibaleSMCStart(void);                            /* iokit/Kernel/AnnibaleSMC.cpp */
extern bool AnnibaleBatteryStart(void);                        /* iokit/Kernel/AnnibaleBattery.cpp */

#define ARB_CORE_PHYS           0x0c400000UL
#define ARB_CORE_SIZE           0x003000UL
#define ARB_CNFG_PHYS           0x0c42d000UL
#define ARB_CNFG_SIZE           0x004000UL
#define ARB_OBSRV_PHYS          0x0c440000UL
#define ARB_OBSRV_SIZE          0x0080000UL

#define ARB_VERSION_7           0x70000000u
#define ARB_SYSTEM              0
#define APID_MAX                ((ARB_CORE_SIZE - 0x2000) / 4)
#define APID_MAP(n)             (0x2000UL + 4 * (n))
#define APID_OWNER(n)           (4 * (n))

#define CH_CMD                  0x00
#define CH_STATUS               0x08
#define CH_RDATA0               0x18
#define STATUS_DONE             0x1
#define STATUS_FAILURE          0x2
#define STATUS_DENIED           0x4
#define STATUS_DROPPED          0x8
#define OPC_EXT_READ            13
#define CMD_OPC(opc)            ((uint32_t)(opc) << 27)
#define CMD_REG(reg)            (((uint32_t)(reg) & 0xff) << 4)

/* An SPMI peripheral, read through the APPS observer channel of its APID. */
struct spmi_peripheral {
	uint16_t ppid;
	uint16_t apid;
	uint8_t owner;
	bool found;
	vm_offset_t chnl_rd;
};

/* The PMIC's own fuel gauge (QBG, slave 2), read when the BQ27Z561 does not answer. */
#define QBG_PPID                0x24cu
static struct spmi_peripheral qbg_mod;
/*
 * The CHGR block of PMIH010X (slave 7, the DSP's), read through its observer channel: bits 2:0 of
 * BATTERY_CHARGER_STATUS_1 are the charger state that the DSP answers as MCA 0x2001 (all 1781 samples
 * of the s2i battery trace: 0x83, 0x84, 0x85, 0x87 and 0xc3 with 3, 4, 5, 7 and 3; 0x07 with 7 and no
 * supply).
 */
#define CHGR_PPID               0x726u
#define CHGR_STATUS_1           0x06
#define CHGR_STATE_MASK         0x07u
static struct spmi_peripheral chgr_mod;
static vm_offset_t arb_core, arb_cnfg, arb_obsrvr;

/*
 * SM8750 PMIC_RTR_ADSP_APPS (pmic_glink) Battery Manager & Xiaomi MCA protocol.
 * Owner ID 32778 (0x800a), request/response type 1.
 * The property ids and sizes are those of enum mca_subpmic_prop and its getters and setters in
 * Xiaomi's mca_qcom_subpmic_proxy.c (drivers/power/supply/mca, published for another SM87xx phone in
 * github.com/xiaomi-onyx-dev/android_kernel_xiaomi_sm8735). Notes marked "piano" are from the MCA
 * driver for another Xiaomi SM8750 phone in github.com/slwyts/Project-SunUEFI (patches/linux/7.3/0217
 * and 0387, piano_mca.c).
 */
#define BATTMGR_OWNER           32778u          /* 0x800a */
#define BATTMGR_TYPE_REQ        1u
/*
 * What the DSP sends unasked (pmic_glink.h PMIC_GLINK_NOTIFY). Xiaomi's mca_adsp_glink.c takes every
 * message of this type as a notification: after the header the notification (enum mca_subpmic_notify,
 * 0 = SUBPMIC_NOTIFY_USB_TYPE on a supply that comes, goes or changes type) and its value. On annibale
 * mca,adsp_glink is the owner's only client (qcom,battery_charger is disabled in the device tree), and
 * neither it nor mca_qcom_subpmic_proxy.c asks for notifications; Linux's qcom_battmgr.c, which does
 * (BATTMGR_REQUEST_NOTIFICATION), receives them as opcode 7 with the code in the same word.
 */
#define BATTMGR_TYPE_NOTIFY     2u
#define BATTMGR_OP_BAT_INFO     0x0001u         /* also MCA_READ when size == 276 */
#define BATTMGR_OP_CHG_CTRL     0x0002u         /* also MCA_WRITE when size == 276 */

#define MCA_PROP_CHG_STATUS     0x2001u         /* 4B: the charger's state, enum chgr_state */
#define MCA_PROP_CHG_TYPE       0x2002u
#define MCA_PROP_CHG_ENABLE     0x2003u         /* 1B: 1=enable, 0=disable */
#define MCA_PROP_ICHG           0x2005u         /* 4B: fast charge current limit in mA; reads back 0 (piano) */
#define MCA_PROP_ITERM          0x2006u         /* 4B: termination current in mA; reads back 0 (piano) */
#define MCA_PROP_VTERM          0x2007u         /* 4B: float voltage in mV; read back at twice the step (piano) */
#define MCA_PROP_INPUT_CURR     0x2008u         /* 4B: USB input current limit (ICL) in mA */
#define MCA_PROP_AICL_CONT_THD  0x2015u         /* 4B: USB AICL continuous threshold in mV */
#define MCA_PROP_INPUT_SUSPEND  0x2019u         /* 1B: 0=unsuspend, 1=suspend */
#define MCA_PROP_PACK_VBAT      0x2026u         /* 4B: mV */
#define MCA_PROP_PACK_IBAT      0x2027u         /* 4B: mA */
#define MCA_PROP_AICL_STATUS    0x2029u         /* 4B */
#define MCA_PROP_PACK_TBAT      0x202au         /* 4B: deg C or 0.1 C */
#define MCA_PROP_USB_ONLINE     0x20001u        /* 4B: what qcom_subpmic_update_usb_type_work() takes for a supply */
#define MCA_PROP_VBUS_UV        0x20002u        /* 4B: uV (> 4000000 means VBUS present) */
#define MCA_PROP_IBUS_UA        0x20004u        /* 4B: uA */
#define MCA_PROP_USB_REAL_TYPE  0x2000cu        /* 4B: the charger's type, enum xm_charger_type */
#define MCA_PROP_PDOS           0x21011u        /* the PD source's PDOs, 3 x 4B each: min mV, max mV, max mA */

struct pmic_mca_request {
	uint32_t owner;
	uint32_t type;
	uint32_t opcode;
	uint32_t property;
	uint32_t seq;
	uint8_t  data[256];
};

/*
 * The MCA properties whose answers are kept. The first MCA_POLLED are asked for on every sample; a
 * battery trace (annibale_battery_trace.inc) asks for all of them. The enumeration of CHG_TYPE is not
 * known, so it is kept as the DSP answers it and decides nothing. USB_ONLINE also decides nothing
 * until a battery trace shows what this DSP answers for it. Of MCA_PDOS the first PDO's current is
 * kept, the vSafe5V one of every PD source.
 */
enum {
	MCA_VBUS, MCA_CHG_STATUS, MCA_USB_REAL_TYPE, MCA_PDOS, MCA_IBUS, MCA_CHG_TYPE, MCA_CHG_ENABLE,
	MCA_INPUT_SUSPEND, MCA_INPUT_CURR, MCA_ICHG, MCA_ITERM, MCA_VTERM, MCA_AICL_CONT_THD, MCA_AICL_STATUS,
	MCA_PACK_VBAT, MCA_PACK_IBAT, MCA_PACK_TBAT, MCA_USB_ONLINE, MCA_KEPT
};
#define MCA_POLLED              4
static const uint32_t mca_kept[MCA_KEPT] = {
	MCA_PROP_VBUS_UV, MCA_PROP_CHG_STATUS, MCA_PROP_USB_REAL_TYPE, MCA_PROP_PDOS, MCA_PROP_IBUS_UA,
	MCA_PROP_CHG_TYPE, MCA_PROP_CHG_ENABLE, MCA_PROP_INPUT_SUSPEND, MCA_PROP_INPUT_CURR, MCA_PROP_ICHG,
	MCA_PROP_ITERM, MCA_PROP_VTERM, MCA_PROP_AICL_CONT_THD, MCA_PROP_AICL_STATUS, MCA_PROP_PACK_VBAT,
	MCA_PROP_PACK_IBAT, MCA_PROP_PACK_TBAT, MCA_PROP_USB_ONLINE
};

/*
 * MCA_PROP_CHG_STATUS, taken as the charger state of the PM8550B CHGR block (BATTERY_CHARGER_STATUS_1
 * bits 2:0, named as in Qualcomm's smb5-reg.h): Xiaomi's driver takes 5 for charge done
 * (qcom_subpmic_is_charge_done()), and on a computer's port the DSP answered 3, then 4 at the float
 * voltage with the current falling off, then 5 with none.
 */
enum chgr_state {
	CHGR_INHIBIT, CHGR_TRICKLE, CHGR_PRECHARGE, CHGR_FULLON, CHGR_TAPER, CHGR_TERMINATE, CHGR_PAUSE,
	CHGR_DISABLE
};
struct mca_answer {
	int32_t  value;         /* of the last read that succeeded */
	uint32_t result;        /* of the last read, 0 for success */
	uint64_t at;            /* mach_absolute_time() of the last read's answer, 0 before the first */
	uint32_t sent;          /* value of the last write */
	uint32_t written;       /* result of the last write */
	uint64_t written_at;
};
/* A VBUS answer older than this no longer says whether a supply is there: two samples and a margin. */
#define MCA_RECENT_NS           (12ULL * NSEC_PER_SEC)

/*
 * What the charger is told: charge enable (0x2003), input current (0x2008), charge current (0x2005),
 * float voltage (0x2007) and termination current (0x2006).
 */
struct charge_limits {
	bool     enable;
	uint32_t icl_ma, ichg_ma, fv_mv, iterm_ma;
};

static struct {
	bool     applied_set;   /* applied went to this DSP session */
	struct charge_limits applied;
	uint32_t seq;
	struct mca_answer mca[MCA_KEPT];
	int      (*tx_fn)(const void *data, uint32_t len);
	bool     notified;      /* a notification came since the battery thread last looked; its wait event */
	uint32_t notices;       /* notifications since boot, and the last one's opcode, notification and value */
	uint32_t notice_op, notice_id;
	int32_t  notice_value;
} pmic_glink_state;

static LCK_GRP_DECLARE(pmic_glink_lck_grp, "pmic-glink");
static LCK_MTX_DECLARE(pmic_glink_lock, &pmic_glink_lck_grp);

#define SDA 0
#define SCL 1
#define OUTPUT (1u << 9)
#define GAUGE_ADDRESS 0x55
#define CHARGE_FLOW_UA 50000        /* 50 mA */
/* A device sees 4.40 V or more on VBUS from a USB 2.0 port; pulled out, VBUS falls towards 0. */
#define VBUS_PRESENT_UV 4000000
/* TLMM GPIO_CFG: FUNC_SEL in bits 5:2 is 0, GPIO, while a sample drives the pins. */
#define TLMM_FUNC_MASK          0x3cu
static vm_offset_t pins, dwc3_dev;
static uint32_t saved_cfg[2], saved_io[2], input_cfg[2];
static bool bus_ok;
/* For the battery trace: words read as 0xffff, and line changes that found a pin's function changed. */
static uint32_t gauge_ffff, pins_taken;

static uint32_t
rd(unsigned pin, unsigned offset)
{
	return *(volatile uint32_t *)(pins + pin * 0x1000 + offset);
}

static void
wr(unsigned pin, unsigned offset, uint32_t value)
{
	*(volatile uint32_t *)(pins + pin * 0x1000 + offset) = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
pause_bus(void)
{
	delay_for_interval(5, NSEC_PER_USEC);
}

/*
 * A high bit releases the line; the driver only drives low. A pin found with another function was
 * switched by another owner of these pins (they are QUP1 SE5's) during the transfer; the write takes it
 * back.
 */
static void
line(unsigned pin, bool high)
{
	if ((rd(pin, 0) & TLMM_FUNC_MASK) != 0) {
		pins_taken++;
	}
	wr(pin, 0, input_cfg[pin] | (high ? 0 : OUTPUT));
	pause_bus();
}

static bool
clock_high(void)
{
	line(SCL, true);
	/* The gauge may stretch SCL for 40.08 ms during its own flash update. */
	for (unsigned i = 0; i < 10000; i++) {
		if (rd(SCL, 4) & 1) { return true; }
		pause_bus();
	}
	bus_ok = false;
	return false;
}

static bool
start(void)
{
	line(SDA, true);
	if (!clock_high() || !(rd(SDA, 4) & 1)) { bus_ok = false; return false; }
	line(SDA, false);
	line(SCL, false);
	return true;
}

static void
stop(void)
{
	line(SCL, false);
	line(SDA, false);
	clock_high();
	line(SDA, true);
}

static bool
send_byte(uint8_t value)
{
	for (unsigned bit = 0; bit < 8; bit++) {
		line(SDA, (value & 0x80) != 0);
		if (!clock_high()) { return false; }
		line(SCL, false);
		value <<= 1;
	}
	line(SDA, true);
	if (!clock_high()) { return false; }
	bool acknowledged = !(rd(SDA, 4) & 1);
	line(SCL, false);
	return acknowledged;
}

static uint8_t
read_byte(bool acknowledge)
{
	uint8_t value = 0;
	line(SDA, true);
	for (unsigned bit = 0; bit < 8; bit++) {
		if (!clock_high()) { return 0; }
		value = (value << 1) | (rd(SDA, 4) & 1);
		line(SCL, false);
	}
	line(SDA, !acknowledge);
	clock_high();
	line(SCL, false);
	line(SDA, true);
	return value;
}

static bool
read_word(uint8_t reg, uint16_t *value)
{
	uint8_t low = 0, high = 0;
	bus_ok = true;
	bool acknowledged = start() && send_byte(GAUGE_ADDRESS << 1) && send_byte(reg) &&
	    start() && send_byte((GAUGE_ADDRESS << 1) | 1);
	if (acknowledged) {
		low = read_byte(true);
		high = read_byte(false);
	}
	stop();
	*value = low | ((uint16_t)high << 8);
	return acknowledged && bus_ok;
}

static uint32_t
spmi_wait(vm_offset_t channel)
{
	uint32_t status = 0;
	for (unsigned i = 0; i < 2000; i++) {
		status = *(volatile uint32_t *)(channel + CH_STATUS);
		if (status & (STATUS_DONE | STATUS_DENIED | STATUS_FAILURE | STATUS_DROPPED)) {
			break;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	return status;
}

static bool
spmi_read_reg(struct spmi_peripheral *mod, uint8_t reg, uint8_t *val)
{
	if (!mod->found || mod->chnl_rd == 0) {
		return false;
	}
	annibale_spmi_lock();
	*(volatile uint32_t *)(mod->chnl_rd + CH_CMD) = CMD_OPC(OPC_EXT_READ) | CMD_REG(reg) | 0;
	uint32_t status = spmi_wait(mod->chnl_rd);
	uint32_t data = *(volatile uint32_t *)(mod->chnl_rd + CH_RDATA0);
	annibale_spmi_unlock();

	if ((status & STATUS_DONE) && !(status & (STATUS_DENIED | STATUS_FAILURE | STATUS_DROPPED))) {
		*val = (uint8_t)(data & 0xff);
		return true;
	}
	return false;
}

#include "annibale_battery_trace.inc"
#include "annibale_battery_power.inc"

/* Maps the SPMI arbiter's windows for the observer reads and finds the QBG and CHGR (the last channel of each). */
static void
spmi_probe(void)
{
	if (arb_core == 0) {
		arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
		arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
		arb_obsrvr = ml_io_map(ARB_OBSRV_PHYS, ARB_OBSRV_SIZE);
	}
	if (arb_core == 0 || arb_cnfg == 0 || arb_obsrvr == 0) {
		printf("battery: failed to map SPMI arbiter windows\n");
		return;
	}
	uint32_t arb_version = *(volatile uint32_t *)(arb_core + 0);
	if (arb_version < ARB_VERSION_7) {
		printf("battery: SPMI arbiter version %#x not supported\n", arb_version);
		return;
	}
	uint32_t channels = *(volatile uint32_t *)(arb_core + 4) & 0x7ff;
	if (channels > APID_MAX) {
		channels = APID_MAX;
	}

	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = *(volatile uint32_t *)(arb_core + APID_MAP(n));
		uint16_t ppid = (map >> 8) & 0xfff;

		if (map == 0 || (ppid != QBG_PPID && ppid != CHGR_PPID)) {
			continue;
		}
		struct spmi_peripheral *mod = ppid == QBG_PPID ? &qbg_mod : &chgr_mod;
		mod->apid = (uint16_t)n;
		mod->ppid = ppid;
		mod->owner = *(volatile uint32_t *)(arb_cnfg + APID_OWNER(n)) & 7;
		mod->found = true;
		mod->chnl_rd = arb_obsrvr + 0x8000UL * ARB_SYSTEM + 0x20UL * n;
		printf("battery: found %s at channel %u (ppid %#05x, owner %u)\n", ppid == QBG_PPID ? "QBG" : "CHGR", n,
		    ppid, mod->owner);
	}
}

/* ---- SM8750 PMIC_RTR_ADSP_APPS (pmic_glink owner 0x800a) & Xiaomi MCA charging -------------------- */

void
annibale_pmic_glink_set_tx(int (*tx_fn)(const void *data, uint32_t len))
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.tx_fn = tx_fn;
	pmic_glink_state.applied_set = false;
	bzero(pmic_glink_state.mca, sizeof(pmic_glink_state.mca));
	lck_mtx_unlock(&pmic_glink_lock);
}

/*
 * From the ADSP's receive path (annibale_adsp.c glink_poll_rx()), under its receive lock: keeps the
 * answers and wakes the battery thread for a notification, nothing more.
 */
void
annibale_pmic_glink_rx(const void *data, uint32_t len)
{
	uint32_t header[9] = {0};

	if (data == NULL || len < 16) {
		return;
	}
	memcpy(header, data, len < sizeof(header) ? len : sizeof(header));
	if (header[0] != BATTMGR_OWNER) {
		return;
	}

	lck_mtx_lock(&pmic_glink_lock);
	uint64_t now = mach_absolute_time();
	if (header[1] == BATTMGR_TYPE_NOTIFY) {
		/* Xiaomi's 272 bytes: owner, type, opcode, notification, value (256 bytes); Qualcomm's 16 */
		pmic_glink_state.notices++;
		pmic_glink_state.notice_op = header[2];
		pmic_glink_state.notice_id = header[3];
		pmic_glink_state.notice_value = len >= 20 ? (int32_t)header[4] : 0;
		pmic_glink_state.notified = true;
		thread_wakeup((event_t)&pmic_glink_state.notified);
	}
	/*
	 * Xiaomi MCA 280-byte response: owner, type, opcode(1=read,2=write), property, result, seq, value
	 * (256 bytes, of MCA_PROP_PDOS the first PDO's min mV, max mV and max mA)
	 */
	if (len >= sizeof(header)) {
		uint32_t type = header[1];
		uint32_t op = header[2];
		if (type == BATTMGR_TYPE_REQ && (op == BATTMGR_OP_BAT_INFO || op == BATTMGR_OP_CHG_CTRL)) {
			for (unsigned i = 0; i < MCA_KEPT; i++) {
				struct mca_answer *answer = &pmic_glink_state.mca[i];

				if (mca_kept[i] != header[3]) {
					continue;
				}
				if (op == BATTMGR_OP_CHG_CTRL) {
					answer->written = header[4];
					answer->written_at = now;
				} else {
					answer->result = header[4];
					answer->at = now;
					if (header[4] == 0) {
						answer->value = (int32_t)header[mca_kept[i] == MCA_PROP_PDOS ? 8 : 6];
					}
				}
				break;
			}
		}
	}
	lck_mtx_unlock(&pmic_glink_lock);
}

/* WHICH's value when the DSP answered it with success at mach_absolute_time() SINCE or later. */
static bool
mca_since(unsigned which, uint64_t since, int32_t *value)
{
	bool answered;

	lck_mtx_lock(&pmic_glink_lock);
	const struct mca_answer *answer = &pmic_glink_state.mca[which];
	answered = answer->at != 0 && answer->result == 0 && answer->at >= since;
	*value = answer->value;
	lck_mtx_unlock(&pmic_glink_lock);
	return answered;
}

/* WHICH's value when the DSP answered it with success within MCA_RECENT_NS. */
static bool
mca_recent(unsigned which, int32_t *value)
{
	uint64_t window = 0, now = mach_absolute_time();

	nanoseconds_to_absolutetime(MCA_RECENT_NS, &window);
	return mca_since(which, now > window ? now - window : 0, value);
}

static void
pmic_glink_mca_send_buf(uint32_t opcode, uint32_t property, const void *buf, uint32_t buf_len)
{
	struct pmic_mca_request req;
	int (*tx_fn)(const void *data, uint32_t len) = NULL;

	lck_mtx_lock(&pmic_glink_lock);
	tx_fn = pmic_glink_state.tx_fn;
	if (tx_fn == NULL) {
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	bzero(&req, sizeof(req));
	req.owner = BATTMGR_OWNER;
	req.type = BATTMGR_TYPE_REQ;
	req.opcode = opcode;
	req.property = property;
	req.seq = ++pmic_glink_state.seq;
	if (opcode == BATTMGR_OP_CHG_CTRL && buf != NULL && buf_len > 0 && buf_len <= sizeof(req.data)) {
		memcpy(req.data, buf, buf_len);
		for (unsigned i = 0; i < MCA_KEPT; i++) {
			if (mca_kept[i] == property) {
				pmic_glink_state.mca[i].sent = 0;
				memcpy(&pmic_glink_state.mca[i].sent, buf, buf_len < 4 ? buf_len : 4);
			}
		}
	}
	lck_mtx_unlock(&pmic_glink_lock);

	if (tx_fn(&req, sizeof(req)) != 0) {
		trace_refused++;
	}
}

static void
pmic_glink_mca_send(uint32_t opcode, uint32_t property, uint32_t write_val)
{
	pmic_glink_mca_send_buf(opcode, property, &write_val, sizeof(write_val));
}

/*
 * Buck charging by battery temperature, from the CN normal table of MiCode kernel_devicetree
 * annibale-charger-common.dtsi (mca_buckchg_jeita jeita_para with its para_* voltage stages; the gauge's
 * 7100 mAh design capacity is the CN cell's): the range in degrees C, the hysteresis to leave it, the
 * charge current up to CHARGE_STAGE_MV and above it, float voltage and termination current. A current
 * of 0 stops charging. Android's MCA writes these; without them the DSP's charger floats at its own
 * default (CV at 4390 mV on the gauge, s1129 at 36 C).
 */
#define CHARGE_BAND_MIDDLE      6       /* 23..35 C, the band the others are restrictions of */
#define CHARGE_STAGE_MV         4200    /* para_*: the first current up to this battery voltage */
#define CHARGE_STAGE_HYST_MV    50      /* vbat_low_hyst, vbat_low_cold_hyst: back to the first current */
#define CHARGE_ITERM_COMP_MA    30      /* pmic_iterm_compensation (pmic_fv_compensation is 0) */

struct charge_band {
	int8_t   low_c, high_c;         /* [low_c, high_c) */
	uint8_t  low_hys_c, high_hys_c;
	uint16_t ma, staged_ma, fv_mv, iterm_ma;
};

static const struct charge_band charge_bands[] = {
	{ INT8_MIN, -9, 0, 0,     0,     0, 4500, 344 },
	{ -9,        3, 1, 2,   688,   535, 4500, 344 },
	{  3,        8, 1, 2,  1376,  1032, 4500, 344 },
	{  8,       13, 1, 2,  2064,  1376, 4500, 344 },
	{ 13,       18, 1, 2,  8256,  6880, 4500, 344 },
	{ 18,       23, 2, 0, 12400, 12400, 4480, 344 },
	{ 23,       35, 2, 0, 17600, 17600, 4480, 344 },
	{ 35,       40, 2, 0, 17600, 17600, 4470, 344 },
	{ 40,       48, 2, 0, 17600, 17600, 4460, 344 },
	{ 48,       55, 2, 2,  3440,  3440, 4070, 344 },
	{ 55, INT8_MAX, 2, 2,     0,     0, 4070, 344 },
};
#define CHARGE_BANDS            (sizeof(charge_bands) / sizeof(charge_bands[0]))

/*
 * Charging stopped by battery voltage as Xiaomi's MCA stops it: in a band whose float voltage is at most
 * CHARGE_HOT_FV_MV, from that voltage less CHARGE_HOT_STOP_MV until below it less CHARGE_HOT_RESUME_MV
 * (mca_buckchg_jeita_update()); and above the VBAT OVP threshold plus its hysteresis until the threshold
 * less the recharge delta (mca_vbat_ovp_monitor.c with mca_vbat_ovp_mon). Xiaomi does not watch for
 * OVP from 48 C; here the watch stays on.
 */
#define CHARGE_HOT_FV_MV        4200    /* ABNORMAL_BATT_FV_MAX */
#define CHARGE_HOT_STOP_MV      20      /* mca_buckchg_jeita jeita_hot_termination_hyst */
#define CHARGE_HOT_RESUME_MV    150     /* JEITA_HOT_RECHARGE_VBAT_HYS */
#define CHARGE_VBAT_OVP_MV      4530    /* vbat_ovp_threshold_normal */
#define CHARGE_VBAT_OVP_HYS_MV  15      /* vbat_ovp_threshold_hys */
#define CHARGE_VBAT_OVP_BACK_MV 50      /* vbat_ovp_recharge_delta */

/*
 * The charger's type as the DSP answers MCA 0x2000c: enum xm_charger_type of Xiaomi's
 * mca/protocol/protocol_class.h, which qcom_subpmic_update_usb_type_work() passes on as it comes.
 */
enum xm_charger_type {
	XM_UNKNOWN, XM_SDP, XM_CDP, XM_DCP, XM_FLOAT, XM_HVDCP2, XM_HVDCP3, XM_HVDCP3_B, XM_HVDCP3P5, XM_TYPEC,
	XM_PD, XM_PD_VERIFY, XM_PPS, XM_RESERVED_13, XM_ACA, XM_OCP, XM_TYPES
};

/*
 * The input current limit (in_*) and charge current limit (chg_*) in mA by charger type at 5 V, as
 * strategy_buckchg_select_charg_para() takes them from mca_strategy_buckchg_class of MiCode
 * kernel_devicetree mca.dtsi for a CN phone. Quick charge types count as DCP at 5 V, types it does not
 * name take its default (in_sdp, chg_sdp, 500 mA each), and PD takes in_pd up to the first PDO's current.
 * SDP keeps the 2500 mA input and 3000 mA charge current these limits had before the table: iOS here
 * draws more than in_sdp gives (a Mac's USB-A port on 11-30: 494 mA in, the battery at -261 mA), while
 * that port gave up to 2.24 A at 4.63 V VBUS under 2500 mA (s2b). The charger's AICL takes the input
 * current down when VBUS falls to its threshold (MCA 0x2015, 4100 mV); in s2b it settled at 1900..2250 mA.
 */
#define CHARGE_PD_NO_PDO_MA     500     /* DEFAULT_PD_CURRENT_MA: PD without a PDO current */

struct charge_input {
	uint16_t icl_ma, ichg_ma;
};

static const struct charge_input charge_inputs[XM_TYPES] = {
	{ 100, 100 },           /* unknown: STATEGY_INPUT_DEFAULT_VALUE until the type is known */
	{ 2500, 3000 },         /* SDP, a computer's port: not in_sdp, see above */
	{ 900, 900 },           /* CDP */
	{ 1500, 2000 },         /* DCP */
	{ 1000, 1000 },         /* float */
	{ 1500, 2000 }, { 1500, 2000 }, { 1500, 2000 }, { 1500, 2000 },        /* HVDCP2, 3, 3_B, 3P5 */
	{ 1500, 2000 },         /* Type-C current */
	{ 1600, 3000 }, { 1600, 3000 }, { 1600, 3000 },                        /* PD, PD_VERIFY, PPS */
	{ 500, 500 },           /* 13: the default */
	{ 500, 500 },           /* ACA: the default */
	{ 1000, 1000 },         /* OCP */
};

/* What a decision keeps for the next one. */
struct charge_latch {
	int  band;              /* -1 before the first */
	bool staged;            /* the band's current above CHARGE_STAGE_MV */
	bool hot_stop, ovp;
};

/*
 * The band for a temperature in hundredths of a degree. PREVIOUS (-1 for none) is kept while the
 * temperature is within its hysteresis, but only on the way towards CHARGE_BAND_MIDDLE: a band with
 * tighter limits always takes over at its edge. Xiaomi's mca_buckchg_jeita_update() keeps it both ways,
 * which would charge at 48..55 C's limits up to 57 C.
 */
static unsigned
charge_band_for(int32_t hundredths, int previous)
{
	unsigned band = 0, away, was_away;

	while (band + 1 < CHARGE_BANDS && hundredths >= charge_bands[band].high_c * 100) {
		band++;
	}
	if (previous < 0 || (unsigned)previous == band) {
		return band;
	}
	const struct charge_band *was = &charge_bands[previous];
	away = band > CHARGE_BAND_MIDDLE ? band - CHARGE_BAND_MIDDLE : CHARGE_BAND_MIDDLE - band;
	was_away = (unsigned)previous > CHARGE_BAND_MIDDLE ? (unsigned)previous - CHARGE_BAND_MIDDLE :
	    CHARGE_BAND_MIDDLE - (unsigned)previous;
	if (away < was_away && hundredths >= (was->low_c - was->low_hys_c) * 100 &&
	    hundredths < (was->high_c + was->high_hys_c) * 100) {
		return (unsigned)previous;
	}
	return band;
}

/*
 * The limits for a temperature in hundredths of a degree, the gauge's voltage, the charger's type
 * (XM_UNKNOWN until the DSP says) and the first PDO's current (0 for none): the smaller of the band's
 * and the type's charge current. The band's second current takes over above CHARGE_STAGE_MV and the
 * first comes back below it less CHARGE_STAGE_HYST_MV; a new band starts by the voltage alone
 * (mca_buckchg_jeita_get_curr() and mca_buckchg_jeita_update()).
 */
static void
charge_limits_for(int32_t hundredths, int32_t vbat_mv, int32_t type, int32_t pdo_ma, struct charge_latch *latch,
    struct charge_limits *limits)
{
	unsigned band = charge_band_for(hundredths, latch->band);
	const struct charge_band *b = &charge_bands[band];
	const struct charge_input *in = &charge_inputs[type >= 0 && type < XM_TYPES ? type : XM_RESERVED_13];
	uint32_t ma, icl_ma = in->icl_ma;

	if ((int)band != latch->band) {
		latch->staged = vbat_mv > CHARGE_STAGE_MV;
	} else if (latch->staged ? vbat_mv < CHARGE_STAGE_MV - CHARGE_STAGE_HYST_MV : vbat_mv > CHARGE_STAGE_MV) {
		latch->staged = !latch->staged;
	}
	latch->band = (int)band;
	if (b->fv_mv > CHARGE_HOT_FV_MV || vbat_mv < b->fv_mv - CHARGE_HOT_RESUME_MV) {
		latch->hot_stop = false;
	} else if (vbat_mv >= b->fv_mv - CHARGE_HOT_STOP_MV) {
		latch->hot_stop = true;
	}
	if (vbat_mv > CHARGE_VBAT_OVP_MV + CHARGE_VBAT_OVP_HYS_MV) {
		latch->ovp = true;
	} else if (vbat_mv <= CHARGE_VBAT_OVP_MV - CHARGE_VBAT_OVP_BACK_MV) {
		latch->ovp = false;
	}
	if (type >= XM_PD && type <= XM_PPS) {
		uint32_t pdo = pdo_ma > 0 ? (uint32_t)pdo_ma : CHARGE_PD_NO_PDO_MA;

		icl_ma = pdo < icl_ma ? pdo : icl_ma;
	}
	ma = latch->staged ? b->staged_ma : b->ma;
	limits->enable = ma != 0 && !latch->hot_stop && !latch->ovp;
	limits->icl_ma = icl_ma;
	limits->ichg_ma = ma < in->ichg_ma ? ma : in->ichg_ma;
	limits->fv_mv = b->fv_mv;
	limits->iterm_ma = b->iterm_ma + CHARGE_ITERM_COMP_MA;
}

/*
 * The limits to the DSP's charger. A new float voltage or termination current goes in with charging
 * paused through 0x2003, as piano_mca_normal_buck() does, so that the PMIC takes it up from any state.
 */
static void
pmic_glink_write_limits(const struct charge_limits *limits, bool pause)
{
	uint8_t zero_u8 = 0, enable_u8 = limits->enable ? 1u : 0u;

	if (pause) {
		pmic_glink_mca_send_buf(BATTMGR_OP_CHG_CTRL, MCA_PROP_CHG_ENABLE, &zero_u8, 1);
	}
	pmic_glink_mca_send(BATTMGR_OP_CHG_CTRL, MCA_PROP_VTERM, limits->fv_mv);
	pmic_glink_mca_send(BATTMGR_OP_CHG_CTRL, MCA_PROP_ITERM, limits->iterm_ma);
	pmic_glink_mca_send_buf(BATTMGR_OP_CHG_CTRL, MCA_PROP_INPUT_SUSPEND, &zero_u8, 1);
	pmic_glink_mca_send(BATTMGR_OP_CHG_CTRL, MCA_PROP_INPUT_CURR, limits->icl_ma);
	if (limits->enable) {
		pmic_glink_mca_send(BATTMGR_OP_CHG_CTRL, MCA_PROP_ICHG, limits->ichg_ma);
	}
	pmic_glink_mca_send_buf(BATTMGR_OP_CHG_CTRL, MCA_PROP_CHG_ENABLE, &enable_u8, 1);
}

/*
 * LIMITS on every sample with a temperature, NULL without one (the charger keeps what it was told).
 * Changed limits are written at once, the same ones again every third sample.
 */
static void
pmic_glink_poll_and_control(const struct charge_limits *limits)
{
	static uint32_t poll_tick = 0;
	bool voltage = false, changed = false;

	lck_mtx_lock(&pmic_glink_lock);
	if (pmic_glink_state.tx_fn == NULL) {
		lck_mtx_unlock(&pmic_glink_lock);
		return;
	}
	poll_tick++;
	if (limits != NULL) {
		const struct charge_limits *was = &pmic_glink_state.applied;

		voltage = !pmic_glink_state.applied_set || limits->fv_mv != was->fv_mv ||
		    limits->iterm_ma != was->iterm_ma;
		changed = voltage || limits->enable != was->enable || limits->icl_ma != was->icl_ma ||
		    limits->ichg_ma != was->ichg_ma;
		pmic_glink_state.applied = *limits;
		pmic_glink_state.applied_set = true;
	}
	lck_mtx_unlock(&pmic_glink_lock);

	if (limits != NULL && (changed || (poll_tick % 3) == 1)) {
		pmic_glink_write_limits(limits, voltage);
		if (changed) {
			printf("battery: MCA charging %s: FV %u mV, ITERM %u mA, ICHG %u mA, ICL %u mA\n",
			    limits->enable ? "on" : "stopped", limits->fv_mv, limits->iterm_ma, limits->ichg_ma, limits->icl_ma);
		}
	}
	/*
	 * VBUS last and the charger's state before it: sample() reads them right after this returns, and
	 * adsp_pmic_glink_tx() takes the answers in
	 */
	unsigned queries = os_atomic_load(&battery_power_capture, relaxed) ? MCA_IBUS + 1 : MCA_POLLED;
	for (unsigned i = battery_trace ? MCA_KEPT : queries; i-- > 0;) {
		pmic_glink_mca_send(BATTMGR_OP_BAT_INFO, mca_kept[i], 0);
	}
}

/* Fallback SPMI slave 2 qbg@4c00 read if BQ27Z561 I2C sample fails. */
static bool
qbg_read_fallback(uint16_t *soc_pct, uint16_t *vbat_mv, int16_t *ibat_ma)
{
	uint8_t v_lo = 0, v_hi = 0, i_lo = 0, i_hi = 0, soc_raw = 0;

	if (!qbg_mod.found) {
		return false;
	}
	if (!spmi_read_reg(&qbg_mod, 0xa0, &v_lo) || !spmi_read_reg(&qbg_mod, 0xa1, &v_hi) ||
	    !spmi_read_reg(&qbg_mod, 0xa4, &i_lo) || !spmi_read_reg(&qbg_mod, 0xa5, &i_hi) ||
	    !spmi_read_reg(&qbg_mod, 0xb0, &soc_raw)) {
		return false;
	}
	uint16_t v_raw = (uint16_t)v_lo | ((uint16_t)v_hi << 8);
	int16_t  i_raw = (int16_t)((uint16_t)i_lo | ((uint16_t)i_hi << 8));
	uint32_t mv = (uint32_t)(((uint64_t)v_raw * 1953125ULL) / 10000000ULL);
	if (mv < 2800 || mv > 4600) {
		return false;
	}
	*vbat_mv = (uint16_t)mv;
	*ibat_ma = (int16_t)(((int64_t)i_raw * 61035LL) / 1000000LL);
	*soc_pct = soc_raw;
	return true;
}

/*
 * The percentage this phone's own system shows. Xiaomi's gauge strategy for annibale (strategy_fg in
 * MiCode kernel_devicetree annibale-charger-common.dtsi: report-full-rsoc = <9700>, soc-proportion =
 * <97>) shows 100% from a RemainingCapacity/FullChargeCapacity of 97.00% up and scales the raw value
 * by that proportion below it. The rounding up and the cap at 99% follow Xiaomi's BQ gauge driver for
 * other phones (bq28z610.c, bq_battery_soc_smooth_tracking_new: (raw + 97) / 98 for a 98% proportion).
 */
#define SHOWN_FULL_RAW          9700    /* hundredths of a percent */
#define SHOWN_PROPORTION        97

static int
shown_percent(uint32_t remaining_mah, uint32_t full_mah, uint32_t rsoc)
{
	uint32_t raw = full_mah != 0 ? remaining_mah * 10000u / full_mah : rsoc * 100u;
	uint32_t shown = (raw + SHOWN_PROPORTION - 1) / SHOWN_PROPORTION;

	if (raw >= SHOWN_FULL_RAW) {
		return 100;
	}
	return shown > 99 ? 99 : (int)shown;
}

/*
 * The loader's firmware USB drives the DWC3 controller. DCTL.RUN_STOP (bit 31) set with DSTS.USBLNKST
 * (bits 21:18) 0 is a link in ON (L0, high speed) or U0 (SuperSpeed), the state a host's traffic keeps
 * it in; suspend is 3, disconnected 4.
 */
static bool
usb_host_link(uint32_t dctl, uint32_t dsts)
{
	return (dctl & (1u << 31)) != 0 && ((dsts >> 18) & 0x0fu) == 0;
}

/*
 * Whether a computer is on the USB link now, by the controller's own registers as above; the
 * loader's record of the cable can be older than the run. *link gets DSTS.USBLNKST, or 0xff
 * when the controller is not mapped (battery=0): then nothing can be told, and true is answered.
 */
bool annibale_usb_host_attached(uint32_t *link);

bool
annibale_usb_host_attached(uint32_t *link)
{
	if (dwc3_dev == 0) {
		*link = 0xff;
		return true;
	}
	uint32_t dctl = *(volatile uint32_t *)(dwc3_dev + 0x704);
	uint32_t dsts = *(volatile uint32_t *)(dwc3_dev + 0x70c);

	*link = (dsts >> 18) & 0x0fu;
	return usb_host_link(dctl, dsts);
}

/*
 * Whether a supply is attached. The charger is the audio DSP's (its PMIH010X peripherals belong to
 * system 4), so its own VBUS measurement (MCA 0x20002) decides while the DSP answers for it: VBUS_NOW
 * when it answered this sample's request, VBUS_KNOWN within MCA_RECENT_NS. Without a recent answer, a
 * battery taking charge or a host holding the USB link up says so. Current into the battery needs a
 * supply whatever VBUS reads.
 *
 * GONE is the DSP's own word, in its answers to this sample, that nothing is attached: no charger type
 * (0x2000c 0) with the charger disabled (0x2001 7), as in all 13 samples without a supply of the s2i
 * trace. It decides before the current (with the charger disabled no charge flows in, so a current
 * that still reads as charging is the gauge's reading from before the cable was pulled) and before an
 * older VBUS answer; but not against VBUS present in the same answers, where the DSP is still finding
 * the type. Either alone says nothing: the type is unknown for a moment after a plug, and the state was
 * 7 with 5.1 V on a computer's port while charging was paused for a new float voltage (s2i, three
 * samples).
 */
static bool
external_power(bool vbus_now, bool vbus_known, int32_t vbus_uv, bool gone, int32_t current_ua, bool host_link)
{
	bool vbus = vbus_uv > VBUS_PRESENT_UV;

	if (gone && !(vbus_now && vbus)) {
		return false;
	}
	if (current_ua >= CHARGE_FLOW_UA) {
		return true;
	}
	if (vbus_now || vbus_known) {
		return vbus;
	}
	return host_link;
}

/*
 * POWER_SUPPLY_STATUS_* on a supply. Charging is the charger's: trickle, precharge, constant current or
 * constant voltage (CHGR, enum chgr_state, -1 while the DSP has not answered for it), as Qualcomm's
 * smblib_get_prop_batt_status() reports it and as AppleSmartBattery sets IsCharging from the charger's
 * status, also when the supply is weaker than the phone's draw. Without the charger's state, charge
 * flowing in counts; within CHARGE_FLOW_UA of 0 the gauge's reading counts as no flow (near full on USB
 * it read +17 mA once). A charger that does not charge is full at the shown 100%, otherwise not
 * charging: terminated below full, inhibited, paused, or stopped for temperature.
 */
static int32_t
charge_status(bool external, int32_t chgr, int32_t current_ua, int percent)
{
	bool charging;

	if (!external) {
		return 2;       /* DISCHARGING */
	}
	if (chgr >= CHGR_INHIBIT && chgr <= CHGR_DISABLE) {
		charging = chgr >= CHGR_TRICKLE && chgr <= CHGR_TAPER;
	} else {
		charging = current_ua >= CHARGE_FLOW_UA;
	}
	if (charging) {
		return 1;       /* CHARGING */
	}
	return percent >= 100 ? 4 : 3;  /* FULL, NOT_CHARGING */
}

/*
 * One of the gauge's words, read once more when it comes as 0xffff: now and then a read of these pins
 * returns sixteen high data bits from a gauge that acknowledged. Of the words read here only Current(),
 * AverageCurrent() and CycleCount() can be 0xffff (SLUUBO7 13.1).
 */
static bool
gauge_word(uint8_t reg, uint16_t *value)
{
	if (!read_word(reg, value)) {
		return false;
	}
	if (*value != 0xffff) {
		return true;
	}
	gauge_ffff++;
	return read_word(reg, value);
}

/* RemainingCapacity(), FullChargeCapacity() and DesignCapacity() are 0..32767 mAh (SLUUBO7 13.1). */
#define GAUGE_MAH_MAX           32767

/*
 * The battery thread samples every SAMPLE_MS, and SAMPLE_SOON_MS after a sample that found a change
 * (battery_soon) or that a wake brought. A notification from the DSP or a new state of the charger,
 * read every CHGR_POLL_MS, wakes it (battery_wait()), but not within SAMPLE_GAP_MS of the last sample,
 * so that a stream of notifications cannot keep the gauge's pins busy.
 */
#define SAMPLE_MS               5000
#define SAMPLE_SOON_MS          1000
#define SAMPLE_GAP_MS           250
#define CHGR_POLL_MS            500
static bool battery_soon;

static bool
sample(void)
{
	static const uint8_t registers[] = {0x2c, 0x08, 0x0c, 0x06, 0x10, 0x12, 0x3c, 0x2a};
	uint16_t values[sizeof(registers)] = {0};
	uint16_t traced[TRACE_REGISTERS] = {0};
	bool traced_ok = false;
	unsigned count = 0;
	for (unsigned pin = 0; pin < 2; pin++) {
		saved_cfg[pin] = rd(pin, 0);
		saved_io[pin] = rd(pin, 4) & 2;
		input_cfg[pin] = (saved_cfg[pin] & ~(0x3fu | OUTPUT)) | 3;
		wr(pin, 0, input_cfg[pin]);
		wr(pin, 4, 0);
	}
	/* Only take an idle bus; the charge pump at 0x6e shares these pins. */
	if ((rd(SDA, 4) & 1) && (rd(SCL, 4) & 1)) {
		for (; count < sizeof(registers); count++) {
			if (!gauge_word(registers[count], &values[count])) {
				values[count] = 0;
				break;
			}
		}
		if (count == sizeof(registers) && battery_trace) {
			traced_ok = true;
			for (unsigned i = 0; i < TRACE_REGISTERS && traced_ok; i++) {
				traced_ok = gauge_word(trace_registers[i], &traced[i]);
			}
		}
	}
	line(SDA, true);
	line(SCL, true);
	for (unsigned pin = 0; pin < 2; pin++) {
		wr(pin, 4, saved_io[pin]);
		wr(pin, 0, saved_cfg[pin]);
	}
	bool has_temperature = count > 3;
	if (count != sizeof(registers)) {
		uint16_t fb_soc = 0, fb_mv = 0;
		int16_t fb_ma = 0;
		if (qbg_read_fallback(&fb_soc, &fb_mv, &fb_ma)) {
			values[0] = fb_soc;
			values[1] = fb_mv;
			values[2] = (uint16_t)fb_ma;
			/* QBG supplies only these three fields. Retain completed BQ words. */
		} else {
			printf("battery: BQ27Z561 read failed at command %#x (%u completed)\n", registers[count], count);
			return false;
		}
	}
	if (values[0] > 100 || values[1] < 2500 || values[1] > 5000 ||
	    (has_temperature && (values[3] < 2331 || values[3] > 3582)) ||
	    values[4] > GAUGE_MAH_MAX || values[5] > GAUGE_MAH_MAX || values[6] > GAUGE_MAH_MAX) {
		printf("battery: BQ27Z561 invalid sample: SOC=%u voltage=%u temperature=%u RM=%u FCC=%u DC=%u\n",
		    values[0], values[1], values[3], values[4], values[5], values[6]);
		return false;
	}
	if (!has_temperature) {
		/* QBG supplies no temperature. Keep charging control active for valid fallback
		 * data without publishing a sample; the charger keeps the limits it has. */
		pmic_glink_poll_and_control(NULL);
		printf("battery: BQ27Z561 read failed at command %#x (%u completed)\n", registers[count], count);
		return false;
	}
	struct annibale_battery_state state = {0};
	state.size = sizeof(state);
	int percent = shown_percent(values[4], values[5], values[0]);
	state.percent_hundredths = percent * 100;
	state.voltage_uv = values[1] * 1000;
	state.current_ua = (int16_t)values[2] * 1000;
	/* BQ Temperature() is in 0.1 K; the published value is in 0.01 degrees C. */
	state.temperature_hundredths = values[3] * 10 - 27315;
	state.present = 1;
	static struct charge_latch latch = { .band = -1 };
	struct charge_limits limits;
	int32_t type = XM_UNKNOWN, pdo_ma = 0;
	/* the type and PDO answered to the previous sample's requests */
	if (!mca_recent(MCA_USB_REAL_TYPE, &type)) {
		type = XM_UNKNOWN;
	}
	if (!mca_recent(MCA_PDOS, &pdo_ma)) {
		pdo_ma = 0;
	}
	charge_limits_for(state.temperature_hundredths, (int32_t)values[1], type, pdo_ma, &latch, &limits);
	uint64_t asked = mach_absolute_time();
	/* also asks the DSP for VBUS, the charger's state and type, whose answers come in while the requests are sent */
	pmic_glink_poll_and_control(&limits);
	uint32_t dctl = 0, dsts = 0;
	if (dwc3_dev != 0) {
		dctl = *(volatile uint32_t *)(dwc3_dev + 0x704);
		dsts = *(volatile uint32_t *)(dwc3_dev + 0x70c);
	}
	bool host_link = usb_host_link(dctl, dsts);
	int32_t vbus_uv = 0, chgr = 0, type_now = XM_UNKNOWN, pdo_now = 0;
	bool vbus_now = mca_since(MCA_VBUS, asked, &vbus_uv);
	bool vbus_known = mca_recent(MCA_VBUS, &vbus_uv);
	bool chgr_now = mca_since(MCA_CHG_STATUS, asked, &chgr);
	if (!chgr_now && !mca_recent(MCA_CHG_STATUS, &chgr)) {
		chgr = -1;
	}
	bool type_answered = mca_since(MCA_USB_REAL_TYPE, asked, &type_now);
	bool gone = type_answered && type_now == XM_UNKNOWN && chgr_now && chgr == CHGR_DISABLE;
	state.external = external_power(vbus_now, vbus_known, vbus_uv, gone, state.current_ua, host_link);
	state.status = charge_status(state.external, chgr, state.current_ua, percent);
	/*
	 * Once more after SAMPLE_SOON_MS when the published supply or charging changed, or the DSP has
	 * answered another type or PDO than the limits were made for: what follows a plug (the type's
	 * limits, a PD contract) is then on the charger and in the published state within a second.
	 */
	static int32_t was_external = -1, was_status = -1;
	battery_soon = state.external != was_external || state.status != was_status ||
	    (type_answered && type_now != type) || (mca_since(MCA_PDOS, asked, &pdo_now) && pdo_now != pdo_ma);
	was_external = state.external;
	was_status = state.status;
	if (state.external) {
		state.usb_voltage_uv = vbus_known && vbus_uv > VBUS_PRESENT_UV ? vbus_uv : 5000000;
		state.usb_type = state.usb_voltage_uv >= 8000000 ? 6 : (host_link ? 1 : 2);
		state.usb_current_ua = state.usb_type == 6 ? 3000000 :
		    (host_link && state.current_ua <= CHARGE_FLOW_UA ? 500000 : 2000000);
	}
	state.charge_uah = values[4] * 1000;
	state.full_uah = values[5] * 1000;
	state.design_uah = values[6] * 1000;
	state.cycles = values[7];
	annibale_battery_report(&state);
	if (os_atomic_load(&battery_power_capture, relaxed)) {
		battery_power_sample(asked, values[0], &state);
	}
	battery_trace_sample(values, traced_ok ? traced : NULL, &state, vbus_now ? 2 : vbus_known, dctl, dsts);
	int magnitude = state.temperature_hundredths < 0 ? -state.temperature_hundredths : state.temperature_hundredths;
	printf("battery: BQ27Z561 SOC=%u%% V=%u mV I=%d mA T=%s%d.%02d C\n", values[0], values[1],
	    (int16_t)values[2], state.temperature_hundredths < 0 ? "-" : "", magnitude / 100, magnitude % 100);
	return true;
}

static void
bus_reinit(void)
{
	for (unsigned pin = 0; pin < 2; pin++) {
		saved_cfg[pin] = rd(pin, 0);
		saved_io[pin] = rd(pin, 4) & 2;
		input_cfg[pin] = (saved_cfg[pin] & ~(0x3fu | OUTPUT)) | 3;
		wr(pin, 0, input_cfg[pin]);
		wr(pin, 4, 0);
	}
	line(SDA, true);
	for (unsigned i = 0; i < 9; i++) {
		line(SCL, false);
		pause_bus();
		line(SCL, true);
		pause_bus();
		if (rd(SDA, 4) & 1) {
			break;
		}
	}
	stop();
	for (unsigned pin = 0; pin < 2; pin++) {
		wr(pin, 4, saved_io[pin]);
		wr(pin, 0, saved_cfg[pin]);
	}
	delay_for_interval(100, NSEC_PER_MSEC);
}

/*
 * Waits INTERVAL_MS for the next sample, or less: as Xiaomi's qcom_subpmic_notify_cb() reads the supply
 * again at once on a notification, and AppleSmartBattery publishes on the charger's interrupt. Without
 * notifications from the DSP the charger's state register stands in for them. True when woken early.
 */
static bool
battery_wait(uint32_t interval_ms)
{
	static int chgr_was = -1;
	uint64_t due = 0;

	clock_interval_to_deadline(interval_ms, NSEC_PER_MSEC, &due);
	delay_for_interval(SAMPLE_GAP_MS, NSEC_PER_MSEC);
	for (;;) {
		uint64_t until = due;
		uint32_t notices, op, id;
		int32_t value;
		bool notified;
		uint8_t status = 0;

		if (chgr_mod.found) {
			clock_interval_to_deadline(CHGR_POLL_MS, NSEC_PER_MSEC, &until);
			until = until < due ? until : due;
		}
		lck_mtx_lock(&pmic_glink_lock);
		if (!pmic_glink_state.notified && mach_absolute_time() < until) {
			(void)lck_mtx_sleep_deadline(&pmic_glink_lock, LCK_SLEEP_DEFAULT, (event_t)&pmic_glink_state.notified,
			    THREAD_UNINT, until);
		}
		notified = pmic_glink_state.notified;
		pmic_glink_state.notified = false;
		notices = pmic_glink_state.notices;
		op = pmic_glink_state.notice_op;
		id = pmic_glink_state.notice_id;
		value = pmic_glink_state.notice_value;
		lck_mtx_unlock(&pmic_glink_lock);
		if (notified) {
			printf("battery: DSP notification %u (opcode %u, value %d, %u since boot), sampling now\n", id, op,
			    value, notices);
			return true;
		}
		if (spmi_read_reg(&chgr_mod, CHGR_STATUS_1, &status)) {
			int was = chgr_was;

			chgr_was = status & CHGR_STATE_MASK;
			if (was >= 0 && chgr_was != was) {
				printf("battery: charger state %d -> %d, sampling now\n", was, chgr_was);
				return true;
			}
		}
		if (mach_absolute_time() >= due) {
			return false;
		}
	}
}

static void
battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	printf("battery: BQ27Z561 on GPIO52/53, address %#x; reading standard commands\n", GAUGE_ADDRESS);
	pins = ml_io_map(0x0f134000UL, 0x2000);
	dwc3_dev = ml_io_map(0x0a60c000UL, 0x1000);
#ifndef SONGYUAN_PORT
	spmi_probe();
#endif
	if (pins) {
		bool woken = false;

		for (;;) {
			bool sampled = sample();

			if (!sampled) {
				bus_reinit();
				sampled = sample();
			}
			woken = battery_wait(sampled && (battery_soon || woken) ? SAMPLE_SOON_MS : SAMPLE_MS);
		}
	}
	printf("battery: failed to map pins\n");
	thread_terminate(current_thread());
}

void
annibale_battery_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;
#ifdef SONGYUAN_PORT
	if (!AnnibaleSMCStart()) { printf("battery: the AppleSMC stub failed to register\n"); }
	if (!AnnibaleBatteryStart()) { printf("battery: the power source service failed to register\n"); }
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) { return; }
	battery_trace_boot();
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) { thread_deallocate(thread); }
	return;
#endif
	DTEntry entry;
	const void *property;
	unsigned size;
	if (pe_arm_get_soc_base_phys() != 0x400000 ||
	    SecureDTLookupEntry(NULL, "/arm-io/gic", &entry) != kSuccess ||
	    SecureDTGetProperty(entry, "reg", &property, &size) != kSuccess || size != 4 * sizeof(uint64_t)) { return; }
	const uint64_t *reg = property;
	if (reg[0] != 0x15c00000 || reg[2] != 0x15c80000 || reg[3] != 0x200000) { return; }
	annibale_ipa_init();
	annibale_modem_init();
	/* batteryintelligenced aborts without an AppleSMC service to enumerate keys from, and again
	 * when its first XPC activity finds no IOPMPowerSource (readings start seconds later) */
	if (!AnnibaleSMCStart()) { printf("battery: the AppleSMC stub failed to register\n"); }
	if (!AnnibaleBatteryStart()) { printf("battery: the power source service failed to register\n"); }
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) { return; }
	battery_trace_boot();
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) { thread_deallocate(thread); }
}
