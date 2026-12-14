/*
 * Shared SM8750 (annibale) CMD_DB (0x81c60000) and Apps RSC DRV2 (0x16520000) active TCS voter.
 */

#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <sys/annibale_rpmh.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);

#define CMD_DB_PHYS         0x81c60000UL
#define CMD_DB_SIZE         0x00020000UL
#ifdef SONGYUAN_PORT
/* SM8850 stock FDT: /soc/rsc@18900000 DRV 2 (0x18920000, size 0x10000). */
#define RSC_PHYS            0x18920000UL
#else
#define RSC_PHYS            0x16520000UL
#endif
#define RSC_SIZE            0x00010000UL
#define RSC_TCS_BASE        0x0d00u
#define RSC_IRQ_ENABLE      (RSC_TCS_BASE + 0x00u)
#define RSC_IRQ_STATUS      (RSC_TCS_BASE + 0x04u)
#define RSC_IRQ_CLEAR       (RSC_TCS_BASE + 0x08u)
#define RSC_TCS(n)          (RSC_TCS_BASE + 0x2a0u * (n))
#define TCS_ACTIVE_MODE     (1u << 16)
#define TCS_TRIGGER         (1u << 24)
#define TCS_WAIT_ALL        UINT32_MAX
#define RSC_ACTIVE_SLOTS    3u
#define RSC_MAX_COMMANDS    8u
#define MSGID_WRITE_WAITED  (8u | (1u << 8) | (1u << 16))

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};

struct cmd_db_header {
	uint32_t version;
	uint8_t  magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t  data[];
};

struct cmd_db_entry {
	char     id[8];
	uint32_t priority[2], address;
	uint16_t length, offset;
};

static LCK_GRP_DECLARE(annibale_rpmh_lck_grp, "annibale-rpmh");
static LCK_MTX_DECLARE(annibale_rpmh_lock, &annibale_rpmh_lck_grp);

static const struct cmd_db_header *cmd_db_va;
static vm_offset_t rsc_va;

enum rpmh_tcs_result {
	RPMH_TCS_NOT_SUBMITTED,
	RPMH_TCS_DIAGNOSTIC_BUSY,
	RPMH_TCS_COMPLETED,
	RPMH_TCS_UNCONFIRMED,
};

static enum rpmh_tcs_result rpmh_tcs_send(const uint32_t *addrs, const uint32_t *vals, unsigned count);

static inline uint32_t
rpmh_rd(vm_offset_t addr)
{
	uint32_t v = *(volatile uint32_t *)addr;
	__builtin_arm_dsb(0xf);
	return v;
}

static inline void
rpmh_wr(vm_offset_t addr, uint32_t val)
{
	__builtin_arm_dsb(0xf);
	*(volatile uint32_t *)addr = val;
	__builtin_arm_dsb(0xf);
}

uint32_t
annibale_cmd_db_lookup(const char *name, const uint8_t **data_out, uint32_t *len_out)
{
	char id[8] = { 0 };
	uint32_t found_addr = 0;
	size_t name_len;

	if (name == NULL) {
		return 0;
	}
	name_len = strnlen(name, sizeof(id) + 1u);
	if (name_len > sizeof(id)) {
		return 0;
	}
	/* CMD_DB IDs occupy eight bytes; a full-width ID has no terminator. */
	memcpy(id, name, name_len);
	lck_mtx_lock(&annibale_rpmh_lock);
	if (cmd_db_va == NULL) {
		cmd_db_va = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
		if (cmd_db_va == NULL) {
			lck_mtx_unlock(&annibale_rpmh_lock);
			return 0;
		}
	}
	if (cmd_db_va->magic[0] != 0xdb || cmd_db_va->magic[1] != 0x30 ||
	    cmd_db_va->magic[2] != 0x03 || cmd_db_va->magic[3] != 0x0c) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return 0;
	}
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slv = &cmd_db_va->slave[s];
		const struct cmd_db_entry *ent;
		if (slv->id == 0 || slv->header_offset >= CMD_DB_SIZE - 0x1000u || slv->count > 512u) {
			continue;
		}
		ent = (const struct cmd_db_entry *)(const void *)(cmd_db_va->data + slv->header_offset);
		for (unsigned i = 0; i < slv->count; i++) {
			if (memcmp(ent[i].id, id, sizeof(id)) != 0) {
				continue;
			}
			if ((uint32_t)slv->data_offset + ent[i].offset + ent[i].length > CMD_DB_SIZE - 0x1000u) {
				lck_mtx_unlock(&annibale_rpmh_lock);
				return 0;
			}
			if (data_out != NULL) {
				*data_out = cmd_db_va->data + slv->data_offset + ent[i].offset;
			}
			if (len_out != NULL) {
				*len_out = ent[i].length;
			}
			found_addr = ent[i].address;
			lck_mtx_unlock(&annibale_rpmh_lock);
			return found_addr;
		}
	}
	lck_mtx_unlock(&annibale_rpmh_lock);
	return 0;
}

bool
annibale_rpmh_tcs_send(const uint32_t *addrs, const uint32_t *vals, unsigned count)
{
	return rpmh_tcs_send(addrs, vals, count) == RPMH_TCS_COMPLETED;
}

static struct rpmh_inflight {
	uint32_t addresses[RSC_MAX_COMMANDS];
	unsigned count;
	bool irq_was_enabled;
	enum { RPMH_DIAGNOSTIC_NONE, RPMH_DIAGNOSTIC_RUNNING, RPMH_DIAGNOSTIC_RETAINED } diagnostic;
} rpmh_inflight[RSC_ACTIVE_SLOTS];
static bool rpmh_tcs0_started;

struct rpmh_tcs_layout {
	uint32_t wait, control, status, enable, command, stride;
};

static bool
rpmh_tcs_reclaim(unsigned slot, const struct rpmh_tcs_layout *layout)
{
	struct rpmh_inflight *request = &rpmh_inflight[slot];
	uint32_t bit = 1u << slot, base = RSC_TCS(slot);
	uint32_t irq = rpmh_rd(rsc_va + RSC_IRQ_STATUS);

	if (irq == UINT32_MAX || (irq & bit) == 0 || rpmh_rd(rsc_va + base + layout->status) != 1) {
		return false;
	}

	uint32_t control = rpmh_rd(rsc_va + base + layout->control);
	uint32_t irq_enabled = rpmh_rd(rsc_va + RSC_IRQ_ENABLE);
	if (control == UINT32_MAX || irq_enabled == UINT32_MAX) {
		return false;
	}
	rpmh_wr(rsc_va + base + layout->control, control & ~TCS_TRIGGER);
	rpmh_wr(rsc_va + base + layout->control, control & ~(TCS_TRIGGER | TCS_ACTIVE_MODE));
	rpmh_wr(rsc_va + base + layout->enable, 0);
	rpmh_wr(rsc_va + base + layout->wait, 0);
	rpmh_wr(rsc_va + RSC_IRQ_CLEAR, bit);
	rpmh_wr(rsc_va + RSC_IRQ_ENABLE, request->irq_was_enabled ? irq_enabled | bit : irq_enabled & ~bit);
	request->count = 0;
	return true;
}

/* The vendor excludes both identical resource addresses and the registers of one VRM. */
static bool
rpmh_tcs_conflicts(const struct rpmh_inflight *request, const uint32_t *addresses, unsigned count)
{
	for (unsigned i = 0; i < request->count; i++) {
		uint32_t previous = request->addresses[i];
		for (unsigned j = 0; j < count; j++) {
			uint32_t address = addresses[j];
			if (previous == address ||
			    (((address >> 16) & 7u) == 4u && (previous & ~0xfu) == (address & ~0xfu))) {
				return true;
			}
		}
	}
	return false;
}

void
annibale_rpmh_tcs_lock(void)
{
	lck_mtx_lock(&annibale_rpmh_lock);
}

void
annibale_rpmh_tcs_unlock(void)
{
	lck_mtx_unlock(&annibale_rpmh_lock);
}

bool
annibale_rpmh_tcs_reserve_diagnostic_locked(unsigned slot, const uint32_t addresses[2])
{
	if (slot >= RSC_ACTIVE_SLOTS || addresses[0] == 0 || addresses[1] == 0 ||
	    addresses[0] == addresses[1] || rpmh_inflight[slot].count != 0) {
		return false;
	}
	for (unsigned i = 0; i < RSC_ACTIVE_SLOTS; i++) {
		if (rpmh_tcs_conflicts(&rpmh_inflight[i], addresses, 2u)) {
			return false;
		}
	}
	rpmh_inflight[slot] = (struct rpmh_inflight){
		.addresses = { addresses[0], addresses[1] },
		.count = 2u,
		.diagnostic = RPMH_DIAGNOSTIC_RUNNING,
	};
	return true;
}

void
annibale_rpmh_tcs_finish_diagnostic_locked(unsigned slot, uint32_t retained_address)
{
	if (retained_address != 0) {
		rpmh_inflight[slot].addresses[0] = retained_address;
		rpmh_inflight[slot].count = 1u;
		rpmh_inflight[slot].diagnostic = RPMH_DIAGNOSTIC_RETAINED;
	} else {
		rpmh_inflight[slot] = (struct rpmh_inflight){ 0 };
	}
	thread_wakeup((event_t)rpmh_inflight);
}

/* Match the idle UEFI DDR vote layout observed at K90 handoff. */
static bool
rpmh_tcs0_inherited_idle(uint32_t identity, const struct rpmh_tcs_layout *layout, uint32_t control,
    uint32_t status, uint32_t enabled)
{
	static const uint32_t ddr_addresses[] = {
		0x50000, 0x50008, 0x50004, 0x50018, 0x50010, 0x50030, 0x50068,
	};
	uint32_t base = RSC_TCS(0);

	if (rpmh_tcs0_started || ((identity >> 8) & 0xffffu) != 0x308u ||
	    status != 1 || control != (TCS_TRIGGER | TCS_ACTIVE_MODE) ||
	    enabled != (1u << (sizeof(ddr_addresses) / sizeof(*ddr_addresses))) - 1u ||
	    rpmh_rd(rsc_va + base + layout->wait) != 0 ||
	    (rpmh_rd(rsc_va + RSC_IRQ_STATUS) & 1u) != 0) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(ddr_addresses) / sizeof(*ddr_addresses); i++) {
		if (rpmh_rd(rsc_va + base + layout->command + i * layout->stride + 4u) != ddr_addresses[i]) {
			return false;
		}
	}
	return true;
}

static enum rpmh_tcs_result
rpmh_tcs_send_slots(const uint32_t *addrs, const uint32_t *vals, unsigned count, uint32_t wait_mask,
    uint32_t slots, unsigned idle_polls, unsigned idle_interval_us, unsigned interval_us)
{
	if (addrs == NULL || vals == NULL || count == 0 || count > RSC_MAX_COMMANDS) {
		return RPMH_TCS_NOT_SUBMITTED;
	}

	const uint32_t enable_mask = (1u << count) - 1u;
	if (wait_mask == TCS_WAIT_ALL) {
		wait_mask = enable_mask;
	} else if ((wait_mask & ~enable_mask) != 0) {
		return RPMH_TCS_NOT_SUBMITTED;
	}

	lck_mtx_lock(&annibale_rpmh_lock);
	if (rsc_va == 0) {
		rsc_va = ml_io_map(RSC_PHYS, RSC_SIZE);
	}
	if (rsc_va == 0) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return RPMH_TCS_NOT_SUBMITTED;
	}

	uint32_t identity = rpmh_rd(rsc_va);
	if (identity == UINT32_MAX) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return RPMH_TCS_NOT_SUBMITTED;
	}
	uint32_t major = (identity >> 16) & 0xffu;
	const struct rpmh_tcs_layout layout = major >= 3u ?
	    (struct rpmh_tcs_layout){ 0x20u, 0x24u, 0x28u, 0x2cu, 0x34u, 24u } :
	    (struct rpmh_tcs_layout){ 0x10u, 0x14u, 0x18u, 0x1cu, 0x30u, 20u };

	unsigned slot = RSC_ACTIVE_SLOTS;
	for (unsigned attempt = 0; attempt < idle_polls; attempt++) {
		bool conflict = false;
		for (unsigned i = 0; i < RSC_ACTIVE_SLOTS; i++) {
			struct rpmh_inflight *request = &rpmh_inflight[i];
			if (request->count != 0 && !request->diagnostic) {
				(void)rpmh_tcs_reclaim(i, &layout);
			}
			if (rpmh_tcs_conflicts(request, addrs, count)) {
				if (request->diagnostic != RPMH_DIAGNOSTIC_NONE) {
					enum rpmh_tcs_result result = request->diagnostic == RPMH_DIAGNOSTIC_RUNNING ?
					    RPMH_TCS_DIAGNOSTIC_BUSY : RPMH_TCS_NOT_SUBMITTED;
					lck_mtx_unlock(&annibale_rpmh_lock);
					return result;
				}
				conflict = true;
			}
			if (request->count == 0) {
				uint32_t base = RSC_TCS(i);
				uint32_t control = rpmh_rd(rsc_va + base + layout.control);
				uint32_t enabled = rpmh_rd(rsc_va + base + layout.enable);
				uint32_t status = rpmh_rd(rsc_va + base + layout.status);
				bool foreign = (control & TCS_TRIGGER) != 0 || enabled != 0;
				if (i == 0 && foreign && rpmh_tcs0_inherited_idle(identity, &layout, control, status, enabled)) {
					foreign = false;
				}
				conflict |= foreign;
				if (!foreign && (slots & (1u << i)) != 0 && slot == RSC_ACTIVE_SLOTS && status == 1) {
					slot = i;
				}
			}
		}
		if (slot != RSC_ACTIVE_SLOTS && !conflict) {
			break;
		}
		slot = RSC_ACTIVE_SLOTS;
		if (attempt + 1u < idle_polls) {
			delay_for_interval(idle_interval_us, NSEC_PER_USEC);
		}
	}
	if (slot == RSC_ACTIVE_SLOTS) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return RPMH_TCS_NOT_SUBMITTED;
	}

	uint32_t base = RSC_TCS(slot), bit = 1u << slot;
	uint32_t irq_before = rpmh_rd(rsc_va + RSC_IRQ_ENABLE);
	uint32_t control = rpmh_rd(rsc_va + base + layout.control);
	uint32_t irq = rpmh_rd(rsc_va + RSC_IRQ_STATUS);
	if (irq_before == UINT32_MAX || irq == UINT32_MAX) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return RPMH_TCS_NOT_SUBMITTED;
	}
	rpmh_wr(rsc_va + RSC_IRQ_CLEAR, bit);
	irq = rpmh_rd(rsc_va + RSC_IRQ_STATUS);
	if (irq == UINT32_MAX || (irq & bit) != 0) {
		lck_mtx_unlock(&annibale_rpmh_lock);
		return RPMH_TCS_NOT_SUBMITTED;
	}
	if ((control & TCS_TRIGGER) != 0) {
		rpmh_wr(rsc_va + base + layout.control, control & ~TCS_TRIGGER);
	}
	control &= ~(TCS_TRIGGER | TCS_ACTIVE_MODE);
	rpmh_wr(rsc_va + base + layout.control, control);
	for (unsigned i = 0; i < count; i++) {
		uint32_t command = base + layout.command + i * layout.stride;
		rpmh_wr(rsc_va + command, MSGID_WRITE_WAITED);
		rpmh_wr(rsc_va + command + 4u, addrs[i]);
		rpmh_wr(rsc_va + command + 8u, vals[i]);
	}
	/* Active transfers request responses for all commands. The wait mask controls ordering within the slot. */
	rpmh_wr(rsc_va + base + layout.wait, wait_mask);
	rpmh_wr(rsc_va + base + layout.enable, enable_mask);
	rpmh_wr(rsc_va + RSC_IRQ_ENABLE, irq_before | bit);

	struct rpmh_inflight *request = &rpmh_inflight[slot];
	memcpy(request->addresses, addrs, count * sizeof(addrs[0]));
	request->count = count;
	request->irq_was_enabled = (irq_before & bit) != 0;
	if (slot == 0) {
		rpmh_tcs0_started = true;
	}
	rpmh_wr(rsc_va + base + layout.control, control | TCS_ACTIVE_MODE);
	rpmh_wr(rsc_va + base + layout.control, control | TCS_ACTIVE_MODE | TCS_TRIGGER);

	for (unsigned poll = 0; poll < 2000u; poll++) {
		if (rpmh_tcs_reclaim(slot, &layout)) {
			lck_mtx_unlock(&annibale_rpmh_lock);
			return RPMH_TCS_COMPLETED;
		}
		delay_for_interval(interval_us, NSEC_PER_USEC);
	}
	/* The next caller reclaims the slot only after the matching completion. */
	lck_mtx_unlock(&annibale_rpmh_lock);
	return RPMH_TCS_UNCONFIRMED;
}

static enum rpmh_tcs_result
rpmh_tcs_send(const uint32_t *addrs, const uint32_t *vals, unsigned count)
{
	return rpmh_tcs_send_slots(addrs, vals, count, TCS_WAIT_ALL, (1u << RSC_ACTIVE_SLOTS) - 1u, 200u, 50u, 25u);
}

bool
annibale_rpmh_tcs_send_fixed(unsigned slot, const uint32_t *addrs, const uint32_t *vals, unsigned count,
    bool wait_idle)
{
	return slot < RSC_ACTIVE_SLOTS &&
	       rpmh_tcs_send_slots(addrs, vals, count, TCS_WAIT_ALL, 1u << slot, wait_idle ? 2001u : 1u, 100u, 100u) ==
	       RPMH_TCS_COMPLETED;
}

/* The diagnostic publishes its ARC floor under the request lock before releasing its reservation. */
static bool
rpmh_arc_wait_for_diagnostic(uint32_t addr)
{
	uint64_t deadline;
	clock_interval_to_deadline(200u, NSEC_PER_MSEC, &deadline);
	lck_mtx_lock(&annibale_rpmh_lock);
	for (unsigned i = 0; i < RSC_ACTIVE_SLOTS; i++) {
		struct rpmh_inflight *request = &rpmh_inflight[i];
		while (request->diagnostic == RPMH_DIAGNOSTIC_RUNNING && rpmh_tcs_conflicts(request, &addr, 1u)) {
			if (lck_mtx_sleep_deadline(&annibale_rpmh_lock, LCK_SLEEP_DEFAULT,
			    (event_t)rpmh_inflight, THREAD_UNINT, deadline) != THREAD_AWAKENED) {
				lck_mtx_unlock(&annibale_rpmh_lock);
				return false;
			}
		}
	}
	lck_mtx_unlock(&annibale_rpmh_lock);
	return true;
}

bool
annibale_rpmh_regulator(const char *name, uint32_t mv, bool enable, uint32_t mode)
{
	uint32_t base_addr = annibale_cmd_db_lookup(name, NULL, NULL);
	uint32_t addrs[3], vals[3];
	unsigned n = 0;

	if (base_addr == 0) {
		return false;
	}
	if (mv != 0) {
		addrs[n] = base_addr + 0x0u;
		vals[n++] = mv;
	}
	if (mode != 0) {
		addrs[n] = base_addr + 0x8u;
		vals[n++] = mode;
	}
	addrs[n] = base_addr + 0x4u;
	vals[n++] = enable ? 1u : 0u;
	return annibale_rpmh_tcs_send(addrs, vals, n);
}

/*
 * One APPS DRV2 request per resource, aggregated over its clients the way Linux aggregates above RPMh: rpmhpd takes
 * the highest level asked; icc-rpmh bcm_aggregate() the sum of the averages (VOTE_X) and the highest peak (VOTE_Y),
 * and keeps a keepalive BCM at 1/1 in the active set when nothing is asked. The callers of annibale_rpmh_arc_vote()
 * and annibale_rpmh_bcm_vote() share the LEGACY client.
 */
#define RPMH_REQUESTS           32u
#define BCM_VOTE_MASK           0x3fffu
#define BCM_CMD_COMMIT          (1u << 30)
#define BCM_CMD_VALID           (1u << 29)
#define BCM_VOTE_X_SHIFT        14u

enum rpmh_ipa_vote_kind {
	RPMH_IPA_NONE,
	RPMH_IPA_BANDWIDTH_FLOOR,
	RPMH_IPA_MASK,
	RPMH_IPA_MASK_FLOOR,
};

struct rpmh_ipa_vote {
	enum rpmh_ipa_vote_kind kind;
	uint32_t y;  /* SVS2 has no average bandwidth request. */
};

static struct rpmh_request {
	uint32_t addr;                          /* 0: free */
	bool     keepalive;
	uint32_t level[ANNIBALE_RPMH_CLIENTS];  /* ARC */
	uint32_t x[ANNIBALE_RPMH_CLIENTS], y[ANNIBALE_RPMH_CLIENTS];    /* BCM */
	struct rpmh_ipa_vote ipa;
} rpmh_requests[RPMH_REQUESTS];
static LCK_MTX_DECLARE(annibale_rpmh_request_lock, &annibale_rpmh_lck_grp);

static struct rpmh_request *
rpmh_request_of(uint32_t addr)
{
	struct rpmh_request *spare = NULL;

	for (unsigned i = 0; i < RPMH_REQUESTS; i++) {
		if (rpmh_requests[i].addr == addr) {
			return &rpmh_requests[i];
		}
		if (rpmh_requests[i].addr == 0 && spare == NULL) {
			spare = &rpmh_requests[i];
		}
	}
	return spare;
}

/* The explicit Adreno clock preparation confirms at most these two ARC floors. */
static struct {
	uint32_t address, level;
} rpmh_diagnostic_arc_floors[2];

void
annibale_rpmh_arc_record_diagnostic_floors(const uint32_t addresses[2], const uint32_t levels[2])
{
	lck_mtx_lock(&annibale_rpmh_request_lock);
	for (unsigned i = 0; i < 2u; i++) {
		if (levels[i] != 0) {
			rpmh_diagnostic_arc_floors[i].address = addresses[i];
			rpmh_diagnostic_arc_floors[i].level = levels[i];
		}
	}
	lck_mtx_unlock(&annibale_rpmh_request_lock);
}

static enum rpmh_tcs_result
rpmh_arc_submit(uint32_t client, uint32_t addr, const uint8_t *data, uint32_t len, uint32_t min_level)
{
	uint32_t level = 0, selector = 0;
	struct rpmh_request *r;
	bool matched = false;
	enum rpmh_tcs_result result = RPMH_TCS_NOT_SUBMITTED;

	lck_mtx_lock(&annibale_rpmh_request_lock);
	r = rpmh_request_of(addr);
	if (r != NULL) {
		struct rpmh_request request = *r;

		request.addr = addr;
		request.level[client] = min_level;
		for (unsigned i = 0; i < 2u; i++) {
			if (rpmh_diagnostic_arc_floors[i].address == addr) {
				level = rpmh_diagnostic_arc_floors[i].level;
				break;
			}
		}
		for (unsigned c = 0; c < ANNIBALE_RPMH_CLIENTS; c++) {
			level = request.level[c] > level ? request.level[c] : level;
		}
		if (level == 0) {
			matched = true;
		}
		for (unsigned i = 0; level != 0 && i < len / 2u && i < 16u; i++) {
			uint32_t lv = (uint32_t)(data[2u * i] | ((uint32_t)data[2u * i + 1u] << 8));
			if (lv >= level) {
				selector = i;
				matched = true;
				break;
			}
		}
		if (matched) {
			result = rpmh_tcs_send(&addr, &selector, 1u);
			if (result == RPMH_TCS_COMPLETED || result == RPMH_TCS_UNCONFIRMED) {
				*r = request;
			}
		}
	}
	lck_mtx_unlock(&annibale_rpmh_request_lock);
	return result;
}

bool
annibale_rpmh_arc_request(uint32_t client, const char *name, uint32_t min_level)
{
	const uint8_t *data = NULL;
	uint32_t len = 0;

	if (client >= ANNIBALE_RPMH_CLIENTS) {
		return false;
	}
	uint32_t addr = annibale_cmd_db_lookup(name, &data, &len);
	if (addr == 0 || data == NULL || len < 2u) {
		return false;
	}
	enum rpmh_tcs_result result = rpmh_arc_submit(client, addr, data, len, min_level);
	if (result == RPMH_TCS_DIAGNOSTIC_BUSY && rpmh_arc_wait_for_diagnostic(addr)) {
		result = rpmh_arc_submit(client, addr, data, len, min_level);
	}
	return result == RPMH_TCS_COMPLETED;
}

static uint32_t
rpmh_bcm_value(const struct rpmh_request *request)
{
	uint32_t x = 0, y = request->ipa.y;
	bool mask = request->ipa.kind == RPMH_IPA_MASK || request->ipa.kind == RPMH_IPA_MASK_FLOOR;

	for (unsigned c = 0; c < ANNIBALE_RPMH_CLIENTS; c++) {
		x += request->x[c];
		if (mask) {
			y |= request->y[c];
		} else if (request->y[c] > y) {
			y = request->y[c];
		}
	}
	if (request->ipa.kind == RPMH_IPA_MASK_FLOOR) {
		y |= 1u;
	} else if (x == 0 && y == 0 && (request->keepalive || request->ipa.kind == RPMH_IPA_BANDWIDTH_FLOOR)) {
		x = y = 1u;
	}
	x = x > BCM_VOTE_MASK ? BCM_VOTE_MASK : x;
	return ((x | y) != 0 ? BCM_CMD_VALID : 0u) | (x << BCM_VOTE_X_SHIFT) | y;
}

bool
annibale_rpmh_bcm_request(uint32_t client, const char *name, uint32_t vote_x, uint32_t vote_y, bool keepalive)
{
	uint32_t addr, cmd;
	struct rpmh_request *r;
	bool ok = false;

	if (client >= ANNIBALE_RPMH_CLIENTS) {
		return false;
	}
	addr = annibale_cmd_db_lookup(name, NULL, NULL);
	if (addr == 0) {
		return false;
	}
	lck_mtx_lock(&annibale_rpmh_request_lock);
	r = rpmh_request_of(addr);
	if (r != NULL) {
		struct rpmh_request request = *r;

		request.addr = addr;
		request.x[client] = vote_x > BCM_VOTE_MASK ? BCM_VOTE_MASK : vote_x;
		request.y[client] = vote_y > BCM_VOTE_MASK ? BCM_VOTE_MASK : vote_y;
		request.keepalive = request.keepalive || keepalive;
		/* A request of nothing carries COMMIT without VALID, so that RPMh retires this DRV's vote. */
		cmd = BCM_CMD_COMMIT | rpmh_bcm_value(&request);
		enum rpmh_tcs_result result = rpmh_tcs_send(&addr, &cmd, 1u);

		/* Keep the submitted request when a completion timeout leaves its effect unknown. */
		if (result == RPMH_TCS_COMPLETED || result == RPMH_TCS_UNCONFIRMED) {
			*r = request;
		}
		ok = result == RPMH_TCS_COMPLETED;
	}
	lck_mtx_unlock(&annibale_rpmh_request_lock);
	return ok;
}

uint32_t
annibale_rpmh_bcm_kbps(const char *name, uint64_t kbps, uint32_t divisor)
{
	const uint8_t *data = NULL;
	uint32_t len = 0, unit, width;
	uint64_t v;

	if (kbps == 0 || annibale_cmd_db_lookup(name, &data, &len) == 0 || data == NULL || len < 8u) {
		return 0;
	}
	unit = (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
	width = (uint32_t)data[4] | ((uint32_t)data[5] << 8);
	if (unit == 0) {
		return 0;
	}
	/* bcm_div(): a non-zero quotient below 1 counts as 1. */
	v = divisor != 0 ? kbps * width : kbps;
	v = divisor == 0 ? v : v < divisor ? 1u : v / divisor;
	v *= 1000u;
	v = v < unit ? 1u : v / unit;
	return v > BCM_VOTE_MASK ? BCM_VOTE_MASK : (uint32_t)v;
}

bool
annibale_rpmh_arc_vote(const char *name, uint32_t min_level)
{
	return annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_LEGACY, name, min_level);
}

bool
annibale_rpmh_bcm_vote(const char *name, uint64_t bw_bytes_per_sec, uint32_t raw_vote)
{
	const uint8_t *data = NULL;
	uint32_t len = 0, unit, vote;

	if (raw_vote != 0) {
		/* VOTE_X occupies [27:14] and VOTE_Y occupies [13:0]. */
		return annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_LEGACY, name,
		    (raw_vote >> BCM_VOTE_X_SHIFT) & BCM_VOTE_MASK, raw_vote & BCM_VOTE_MASK, false);
	}
	if (bw_bytes_per_sec == 0) {
		return annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_LEGACY, name, 0, 0, false);
	}
	if (annibale_cmd_db_lookup(name, &data, &len) == 0 || data == NULL || len < 8u) {
		return false;
	}
	unit = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
	    ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
	if (unit == 0) {
		return false;
	}
	uint64_t vote64 = (bw_bytes_per_sec + (uint64_t)unit - 1ULL) / (uint64_t)unit;
	vote = vote64 < 1ULL ? 1u : (vote64 > BCM_VOTE_MASK ? BCM_VOTE_MASK : (uint32_t)vote64);
	return annibale_rpmh_bcm_request(ANNIBALE_RPMH_CLIENT_LEGACY, name, vote, vote, false);
}

/* K90 IPA SVS2 active-set ICC paths, in VCD order. */
enum annibale_rpmh_ipa_icc_result
annibale_rpmh_ipa_icc_active(bool acquire)
{
	enum { mc0_index = 0 };
	static const struct {
		const char *name;
		enum rpmh_ipa_vote_kind kind;
		uint8_t vcd;
	} bcms[] = {
		[mc0_index] = { "MC0", RPMH_IPA_BANDWIDTH_FLOOR, 0 },
		{ "SH0", RPMH_IPA_BANDWIDTH_FLOOR, 1 },
		{ "SH1", RPMH_IPA_MASK, 1 },
		{ "SN0", RPMH_IPA_BANDWIDTH_FLOOR, 3 },
		{ "SN3", RPMH_IPA_NONE, 3 },
		{ "CN0", RPMH_IPA_MASK_FLOOR, 5 },
		{ "ACV", RPMH_IPA_NONE, 13 },
	};
	enum { count_bcms = sizeof(bcms) / sizeof(bcms[0]) };
	_Static_assert(count_bcms <= RSC_MAX_COMMANDS, "IPA ICC fits in one active TCS");
	uint32_t addresses[count_bcms], addresses_to_send[count_bcms], values[count_bcms];
	struct rpmh_request *requests[count_bcms];
	struct rpmh_ipa_vote votes[count_bcms];
	unsigned count = 0;
	uint32_t wait_mask = 0;
	uint8_t last_vcd = 0;
	enum rpmh_tcs_result result = RPMH_TCS_NOT_SUBMITTED;

	for (unsigned i = 0; i < count_bcms; i++) {
		const uint8_t *data = NULL;
		uint32_t len = 0;
		addresses[i] = annibale_cmd_db_lookup(bcms[i].name, &data, &len);
		if (((addresses[i] >> 16) & 7u) != 5u || data == NULL || len != 8u || data[6] != bcms[i].vcd) {
			return ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED;
		}
		if (i == mc0_index && data[4] == 0 && data[5] == 0) {
			return ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED;
		}
		for (unsigned j = 0; j < i; j++) {
			if (addresses[j] == addresses[i]) {
				return ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED;
			}
		}
	}

	uint32_t mc0_peak = 0;
	if (acquire) {
		/* llcc_to_ebi1, 1,300,000 kB/s peak. SLAVE_EBI1 is 4 bytes wide. */
		mc0_peak = annibale_rpmh_bcm_kbps("MC0", 1300000u, 4u);
		if (mc0_peak == 0) {
			return ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED;
		}
	}

	lck_mtx_lock(&annibale_rpmh_request_lock);
	for (unsigned i = 0; i < count_bcms; i++) {
		struct rpmh_request *request = rpmh_request_of(addresses[i]);
		if (request == NULL || request->addr == 0) {
			/* A firmware vote can precede our first locally managed request. */
			if (bcms[i].kind == RPMH_IPA_NONE) {
				continue;
			}
			goto out;
		}
		struct rpmh_request updated = *request;
		updated.ipa = (struct rpmh_ipa_vote){ 0 };
		if (acquire) {
			updated.ipa.kind = bcms[i].kind;
			updated.ipa.y = i == mc0_index ? mc0_peak : bcms[i].kind == RPMH_IPA_MASK;
		}
		if (count != 0 && bcms[i].vcd != last_vcd) {
			values[count - 1u] |= BCM_CMD_COMMIT;
			wait_mask |= 1u << (count - 1u);
		}
		last_vcd = bcms[i].vcd;
		addresses_to_send[count] = addresses[i];
		values[count] = rpmh_bcm_value(&updated);
		requests[count] = request;
		votes[count++] = updated.ipa;
	}
	values[count - 1u] |= BCM_CMD_COMMIT;
	wait_mask |= 1u << (count - 1u);
	result = rpmh_tcs_send_slots(addresses_to_send, values, count, wait_mask,
	    (1u << RSC_ACTIVE_SLOTS) - 1u, 200u, 50u, 25u);
	/* On a late response, retain the intent until a later transaction can complete. */
	if (result == RPMH_TCS_COMPLETED || result == RPMH_TCS_UNCONFIRMED) {
		for (unsigned i = 0; i < count; i++) {
			requests[i]->ipa = votes[i];
		}
	}
out:
	lck_mtx_unlock(&annibale_rpmh_request_lock);
	if (result == RPMH_TCS_COMPLETED) {
		return ANNIBALE_RPMH_IPA_ICC_COMPLETED;
	}
	return result == RPMH_TCS_UNCONFIRMED ?
	       ANNIBALE_RPMH_IPA_ICC_UNCONFIRMED : ANNIBALE_RPMH_IPA_ICC_NOT_SUBMITTED;
}
