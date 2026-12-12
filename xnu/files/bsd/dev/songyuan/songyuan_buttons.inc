/* songyuan PMK8850 PON input, read-only SPMI arbiter v8/v8.5 observer.
 * Layout: live Android FDT (canoe-spmi-pmic-arb, EE0, bus0), Linux
 * drivers/spmi/spmi-pmic-arb.c v8 and pm8941-pwrkey.c GEN3 HLOS.
 * No PMIC writes, interrupt programming, or power/reset configuration.
 */
#include <kern/sched_prim.h>
#include <sys/errno.h>
static vm_offset_t syb_core, syb_map, syb_observer, syb_owner;
static unsigned syb_apid;
static bool syb_started;

struct syb_key { unsigned mask, code; bool live, last, down; unsigned stable; };
static void
syb_update(struct syb_key *key, unsigned status)
{
    bool pressed = (status & key->mask) != 0;
    if (pressed != key->last) { key->last = pressed; key->stable = 1; return; }
    if (key->stable < 2) key->stable++;
    if (key->stable < 2) return;
    if (!key->live) { if (!pressed) key->live = true; return; }
    if (pressed == key->down) return;
    key->down = pressed;
    annibale_touch_post(pressed ? ANNIBALE_BUTTON_DOWN : ANNIBALE_BUTTON_UP, key->code, 0, 0);
    annibale_tl("songyuan buttons: code %u %s\n", key->code, pressed ? "down" : "up");
}

static int
syb_read(unsigned reg, uint8_t *out)
{
    vm_offset_t channel = syb_observer + 0x20UL * syb_apid; /* EE=0 */
    uint64_t deadline;
    clock_interval_to_deadline(2000, NSEC_PER_USEC, &deadline);
    extern void annibale_spmi_lock(void), annibale_spmi_unlock(void);
    annibale_spmi_lock();
    /* EXT_READL, one byte; only this observer command register is written. */
    wr(channel, (1u << 27) | ((reg & 255u) << 4));
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t status;
    do { status = rd(channel + 8); } while (!(status & 1u) && mach_absolute_time() < deadline);
    int error = !(status & 1u) ? ETIMEDOUT : (status & 14u) ? EIO : 0;
    if (!error) *out = (uint8_t)rd(channel + 0x18);
    annibale_spmi_unlock();
    return error;
}

static void
syb_thread(void *arg __unused, wait_result_t result __unused)
{
    syb_core = ml_io_map(0x0c400000UL, 0x3000);
    syb_map = ml_io_map(0x0c403000UL, 0x8000);
    syb_observer = ml_io_map(0x0c4c0000UL, 0x40000);
    syb_owner = ml_io_map(0x0c42a000UL, 0x8000);
    if (!syb_core || !syb_map || !syb_observer || !syb_owner) goto end;
    unsigned version = rd(syb_core), count = rd(syb_core + 4) & 0x1fff;
    annibale_tl("songyuan buttons: arbiter %#x bus0 channels %u\n", version, count);
    if (version < 0x80000000u || version >= 0x90000000u || !count || count > 8192) goto end;
    bool found = false;
    for (unsigned i = 0; i < count; i++) {
        unsigned entry = rd(syb_map + 4u * i);
        /* v8 PPID starts at bit 0; v7's bit-8 mapping is different. */
        if (entry && (entry & 0x1fff) == 0x13) {
            if (!found || (rd(syb_owner + 4u * i) & 7u) == 0) syb_apid = i;
            found = true;
        }
    }
    if (!found) goto end;
    uint8_t type = 0, subtype = 0;
    if (syb_read(4, &type) || syb_read(5, &subtype) || type != 1 || subtype != 9) goto end;
    annibale_tl("songyuan buttons: PMK8850 GEN3 HLOS apid=%u ready\n", syb_apid);
    struct syb_key power = { .mask = 0x80, .code = ANNIBALE_BUTTON_LOCK };
    struct syb_key resin = { .mask = 0x40, .code = ANNIBALE_BUTTON_VOLUME_DOWN };
    unsigned failed = 0;
    for (;;) {
        uint8_t status = 0;
        int error = syb_read(0x10, &status);
        if (error) {
            annibale_tl("songyuan buttons: read error %d (%u/3)\n", error, failed + 1);
            if (++failed >= 3) break;
        } else { failed = 0; syb_update(&power, status); syb_update(&resin, status); }
        /* No busy-loop polling: let application and writeback threads run. */
        uint64_t deadline;clock_interval_to_deadline(20, NSEC_PER_MSEC, &deadline);
        assert_wait_deadline((event_t)&syb_started, THREAD_UNINT, deadline);
        thread_block(THREAD_CONTINUE_NULL);
    }
    if (power.down) annibale_touch_post(ANNIBALE_BUTTON_UP, power.code, 0, 0);
    if (resin.down) annibale_touch_post(ANNIBALE_BUTTON_UP, resin.code, 0, 0);
end:
    annibale_tl("songyuan buttons: stopped, no PMIC configuration changed\n");
    thread_terminate(current_thread());
}

void
songyuan_buttons_init(void)
{
    uint32_t enabled = 0;thread_t thread;
    PE_parse_boot_argn("songyuan_buttons", &enabled, sizeof(enabled));
    if (enabled != 1 || syb_started) return;
    syb_started = true;
    if (kernel_thread_start(syb_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else annibale_tl("songyuan buttons: cannot start worker\n");
}
