/* ------------------------------------------------------------------------ */
/* Running the kernel                                                       */

static efi_gop *GOP;
/* The display handed to the kernel: the firmware's, or one we set up ourselves (QEMU). base 0 = none. */
static struct {
	uint64_t base;
	uint32_t width, height, stride;
} SCREEN;
static uint64_t win_base, win_size; /* XNU's physical memory window, claimed once */
/*
 * Memory below 4 GB for the Wi-Fi card, which takes 32-bit addresses only: its stream passes the
 * apps SMMU untranslated and the kernel's window is above 4 GB. Claimed once, on the first run
 * whose arguments ask for the card's firmware (pcie=7 or more), and handed to the kernel as
 * lowdma=<address> lowdma_mb=<size>. The block is asked for at LOW_DMA_AT first: the Wi-Fi firmware
 * (WLAN.HMT.2.0-02977) takes host memory only inside the window Android's cnss2 declares to it,
 * 0x98000000 to 0xb0010000, and this block lies inside it, clear of the loader's own image at
 * 0xA1000000 and of the device tree's two lost_reg_mem regions. If UEFI has it in use, the highest
 * free block below 4 GB is taken as before.
 */
#define LOW_DMA_SIZE        0x8000000ULL
#define LOW_DMA_AT          0xA8000000ULL
static uint64_t low_dma;
static uint64_t resident_rd_size;   /* root image kept at win_base + RESIDENT_RD_OFFSET, 0 if none */
static char last_result[64] = "idle";
static int usb_run_requested;
static uint64_t kernel_return_intent;   /* LOADER_INTENT_*: what the last kernel asked for when it ended, 0 none */

static void
set_result(const char *what, uint64_t a, uint64_t b)
{
	uint32_t saved = log_len;
	char saved_tail[64];
	uint32_t start = sizeof(log_buf) - sizeof(saved_tail);
	memcpy(saved_tail, log_buf + start, sizeof(saved_tail));
	log_len = start;
	print("%s %d %x", what, a, b);
	uint32_t n = log_len - start;
	if (n > sizeof(last_result) - 1) {
		n = sizeof(last_result) - 1;
	}
	memcpy(last_result, log_buf + start, n);
	last_result[n] = 0;
	memcpy(log_buf + start, saved_tail, sizeof(saved_tail));
	log_len = saved;
}

/* Every range of the firmware's memory map of 1 MB or more, and the total of each type. */
static void
print_memory_map(void)
{
	static uint8_t map_buf[65536];
	uint64_t map_size = sizeof(map_buf), map_key, desc_size, totals[16];
	uint32_t desc_ver;

	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return;
	}
	memset(totals, 0, sizeof(totals));
	print("memory map (type 7 = free, 1/2 = loader, 3/4 = boot services, 5/6 = runtime, 0 = reserved):\n");
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);

		if (d->type < 16) {
			totals[d->type] += d->pages << 12;
		}
		if (d->pages >= 256) {
			print("  %x - %x  type %d  %d MB\n", d->phys_start, d->phys_start + (d->pages << 12), (uint64_t)d->type,
			    d->pages >> 8);
		}
	}
	for (int t = 0; t < 16; t++) {
		if (totals[t] != 0) {
			print("  total of type %d: %d MB\n", (uint64_t)t, totals[t] >> 20);
		}
	}
}

static int
choose_window(const struct payload_info *pi)
{
	static uint8_t map_buf[65536];
	uint64_t map_size = sizeof(map_buf), map_key, desc_size;
	uint32_t desc_ver;
	uint64_t best_base = 0, best_size = 0;
	uint64_t pay_lo = PAYLOAD_BASE, pay_hi = PAYLOAD_BASE + PAYLOAD_RESERVE_SIZE;

	if (win_size != 0) {
		return 1;
	}
	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return 0;
	}
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
		if (d->type != EfiConventionalMemory) {
			continue;
		}
		uint64_t lo = d->phys_start, hi = d->phys_start + (d->pages << 12);
		/* the payload sits in RAM that UEFI may consider free: stay clear of it */
		if (lo < pay_hi && hi > pay_lo) {
			if (pay_lo - lo > hi - pay_hi && pay_lo > lo) {
				hi = pay_lo;
			} else {
				lo = pay_hi;
			}
		}
		lo = (lo + BASE_ALIGN - 1) & ~(BASE_ALIGN - 1);
		hi &= ~(BASE_ALIGN - 1);
		if (hi > lo && hi - lo > best_size) {
			best_base = lo;
			best_size = hi - lo;
		}
	}
	print("largest free block %x size %x\n", best_base, best_size);
	uint64_t max_mem = pi->max_mem != 0 ? pi->max_mem : MAX_MEM_SIZE;
	if (pi->forced_base != 0) {
		best_base = pi->forced_base;
		best_size = max_mem;
	}
	if (best_size > max_mem) {
		best_size = max_mem;
	}
	/* UEFI stays alive while the kernel runs, so the kernel must own all of its window. */
	uint64_t claim = best_base;
	efi_status s = BS->allocate_pages(AllocateAddress, EfiLoaderData, best_size >> 12, &claim);
	print("phys window %x size %x, claim status %x\n", best_base, best_size, s);
	if (EFI_ERROR(s)) {
		return 0;
	}
	win_base = best_base;
	win_size = best_size;
	return 1;
}

/* F10-PLAN-BEGIN -- host-extracted verbatim by /tmp/task19/plan_harness.c */
/*
 * All of the run's memory layout, and every check that can reject it, computed in one place
 * before a single byte is cleared, read from disk or copied (review F10: the staged rdfile was
 * memset at its target and read in from the partition first, and only then did the window-size
 * check print "not enough contiguous RAM" -- a window smaller than the staged system image had
 * already been written over). Image length, addition overflow, the window the firmware gave us,
 * and where every target region lands, including the staged image, are all decided here; the
 * loader's own read stays behind, in rdfile_load(), reached only once this returned 1.
 */
struct run_layout {
	uint64_t kern_lo, kern_hi;
	uint64_t rd_pa, rd_size;
	uint64_t rd1_pa, rd1_size;   /* a second ramdisk when the resident one is not the payload's */
	uint64_t res_pa, res_size;   /* where the resident image (and with it the staged rdfile) sits */
	uint64_t dt_pa, ba_pa, top;
	int rd_resident;
};

static int
plan_layout(uint64_t phys_base, uint64_t win_size, uint64_t vm_lo, uint64_t vm_hi, uint64_t ramdisk_size,
	    uint64_t resident_rd, uint64_t resident_source_size, struct run_layout *L)
{
	uint64_t slide = phys_base - KERNEL_VIRT_BASE; /* pa = va + slide */
	uint64_t dt_max = 0x10000;

	L->kern_lo = vm_lo + slide;
	L->kern_hi = (vm_hi + slide + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);
	/* The ramdisk must sit inside the kernel's static mapping, i.e. below topOfKernelData. */
	L->rd_pa = L->kern_hi;
	L->rd_size = (ramdisk_size + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);
	L->rd1_pa = 0;
	L->rd1_size = 0;
	L->res_pa = 0;
	L->res_size = 0;
	L->rd_resident = 0;
	if (PLAT == &platform_annibale &&
	    (resident_rd > MAX_RESIDENT_BOOT_SIZE || resident_source_size > MAX_RESIDENT_BOOT_SIZE)) {
		print("resident boot image exceeds the %d-byte limit\n", (uint64_t)MAX_RESIDENT_BOOT_SIZE);
		return 0;
	}

	/* A resident image next to a payload ramdisk: two disks (which is which is decided where the device tree is written). */
	if (resident_rd != 0) {
		uint64_t res_pa = phys_base + RESIDENT_RD_OFFSET;
		uint64_t res_size = (resident_rd + PAGE_SIZE_MAX - 1) & ~(PAGE_SIZE_MAX - 1);

		if (res_pa < phys_base || res_pa + res_size < res_pa || res_size > win_size - RESIDENT_RD_OFFSET) {
			print("layout: resident image escapes the window\n");
			return 0;
		}
		if (L->kern_hi + L->rd_size > res_pa) {
			print("kernel and ramdisk overlap the resident image\n");
			return 0;
		}
		/* An image copied or read into the resident area must fit before any memory is changed. */
		if (resident_source_size > res_size || resident_source_size > win_size - RESIDENT_RD_OFFSET) {
			print("resident image: %x bytes do not fit the window (resident span %x at %x)\n", resident_source_size, res_size,
			    res_pa - phys_base);
			return 0;
		}
		L->res_pa = res_pa;
		L->res_size = res_size;
		if (L->rd_size == 0) {
			L->rd_pa = res_pa;
			L->rd_size = res_size;
			L->rd_resident = 1;
		} else {
			L->rd1_pa = res_pa;
			L->rd1_size = res_size;
		}
	}
	/* everything up to topOfKernelData is the kernel's static region: it must cover both images */
	L->dt_pa = L->rd1_size != 0 ? L->rd1_pa + L->rd1_size : L->rd_pa + L->rd_size;
	L->ba_pa = L->dt_pa + dt_max;
	L->top = L->ba_pa + PAGE_SIZE_MAX;
	if (L->ba_pa < L->dt_pa || L->top < L->ba_pa || L->top - phys_base > win_size) {
		print("not enough contiguous RAM\n");
		return 0;
	}
	/* and room to spare under the window's top, as before: 64 MiB of slack */
	if (win_size - (L->top - phys_base) < 0x4000000ULL) {
		print("not enough contiguous RAM\n");
		return 0;
	}
	return 1;
}
/* F10-PLAN-END */

/*
 * Load and run the kernel from the payload. Returns when the kernel comes
 * back (panic, checkpoint, early exception); the combined log is staged and
 * written to the log partition. Returns 0 if the kernel could not be started.
 */
static int starts_with(const char *s, const char *prefix);

/* LC-RETURN-BEGIN -- extracted verbatim by tools/test-loader-lifecycle.py: what happens
 * the moment the kernel is back. Both run kinds consume the core answers (ruling
 * 2026-10-25): the cores asked are the ones this run handed to XNU (cpu_mpidr[0..]), the
 * loader's own core excluded. Memory and devices release only on a return without a
 * device-held reason plus an explicit off from every core; hc_take_back and the interrupt restore follow
 * that decision, never precede it. (host coverage: hc_take_back and psci_call counted
 * through stubs; the interrupt-restore instructions themselves stay asm, wiring-checked.) */
static void
lc_after_return(int ran_other_core, const uint64_t *cpu_mpidr, int cpu_count, uint64_t reason)
{
	/* A returning core publishes done before its CPU_OFF call, so an answer of on seen
	 * right after the return is the settled race, not yet a fault. How long this firmware
	 * takes to settle is unmeasured, so the whole decision shares one budget of 100 ms,
	 * an implementation value: answers are polled in rounds over the cores not yet seen
	 * off, an off answer is cached and asked once, on and being-started are asked again
	 * while the budget stands. A negative error, a value outside the three documented
	 * answers, or a counter without a frequency cannot be polled and holds at once. The
	 * budget gates only the issuing of the next query: a query already inside the
	 * firmware is not preemptible, so the time it is in flight stays outside the gate. */
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began = READ_SYSREG(CNTVCT_EL0);
	uint64_t budget = freq / 10;   /* 100 ms of counter ticks, shared: never a per-core timer */
	uint8_t off_seen[8] = { 0 }, told[8] = { 0 };
	int first = ran_other_core ? 0 : 1, cores_off = 1, polling = freq != 0;

	if (!polling && cpu_count > first) {
		print("the counter runs at no frequency: cannot tell whether the cores are off\n");
		cores_off = 0;
	}
	while (cores_off) {
		int waiting = 0;

		for (int i = first; i < cpu_count; i++) {
			int64_t state;

			if (off_seen[i]) {
				continue;   /* an off core is never asked again */
			}
			if (READ_SYSREG(CNTVCT_EL0) - began > budget) {
				waiting = 1;   /* the budget stands on no further query */
				continue;
			}
			state = psci_call(PSCI_AFFINITY_INFO, cpu_mpidr[i], 0, 0);
			if (lc_core_off(state)) {
				off_seen[i] = 1;
				continue;
			}
			if (state == 0 || state == 2) {   /* on, or being started: the race may still settle */
				waiting = 1;
				if (!told[i]) {
					told[i] = 1;
					print("core %x: the firmware answers %d to the question whether it is off: restart before running another\n",
					    cpu_mpidr[i], (uint64_t)state);
				}
				continue;
			}
			print("core %x: the firmware answers %d to the question whether it is off: restart before running another\n",
			    cpu_mpidr[i], (uint64_t)state);
			cores_off = 0;   /* a negative error or an undocumented answer holds at once */
			break;
		}
		if (!cores_off || !waiting) {
			break;
		}
		if (READ_SYSREG(CNTVCT_EL0) - began > budget) {
			cores_off = 0;   /* the shared budget ran out on cores that never answered off */
		}
	}
	kernel_resources_held = !cores_off || reason == LOADER_RETURN_DEVICE_HELD;
	if (!kernel_resources_held && !hc_take_back("the kernel came back")) {
		kernel_resources_held = 1;
	}
	if (!kernel_resources_held && held_irq_masked) {
		__asm__ volatile ("msr S3_0_C12_C12_7, %0\nisb" : : "r" (held_group1));
		__asm__ volatile ("msr daif, %0" : : "r" (held_daif));
		held_irq_masked = 0;
	}
	if (!kernel_resources_held) {
		if (hc_known) {
			flush_dcache((uint64_t)(uintptr_t)&block_shared.kernel_native,
			    (uint64_t)(uintptr_t)&block_shared.kernel_native + sizeof(block_shared.kernel_native));
			print("ufs: the kernel put its own list in %d times and took it out %d times\n",
			    (uint64_t)block_shared.kernel_native.switched_in, (uint64_t)block_shared.kernel_native.switched_out);
		}
	} else {
		print("ufs: kernel memory and devices stay held until reset\n");
	}
}

/* What the kernel left behind for the host. While memory is held its own records are not
 * read: a core that did not answer off may still be writing them. The log metadata the
 * return stub copied into loader_ctx is loader memory: that stays (run_kernel below). */
static void
lc_after_return_collect(const struct kernel_live *live, uint64_t slide, uint64_t checkpoint)
{
	recording_data = NULL;
	recording_len = 0;
	sound_data = NULL;
	sound_len = 0;
	if (kernel_resources_held || live == NULL) {
		return;
	}
	if (live->recording != 0 && checkpoint != CHECKPOINT_SELFTEST) {
		const uint64_t *recording = (const uint64_t *)(live->recording + slide);

		if (recording[0] != 0 && recording[1] > 24 && recording[1] <= (1ULL << 30)) {
			recording_data = (const char *)recording[0];
			recording_len = recording[1];
			print("the kernel left a screen recording: %d bytes at %x\n", recording_len, recording[0]);
		}
	}
	if (live->magic2 == KERNEL_LIVE_MAGIC2 && live->sound != 0 && checkpoint != CHECKPOINT_SELFTEST) {
		const uint64_t *sound = (const uint64_t *)(live->sound + slide);

		if (sound[0] != 0 && sound[1] > 24 && sound[1] <= (1ULL << 30)) {
			sound_data = (const char *)sound[0];
			sound_len = sound[1];
			print("the kernel left a sound recording: %d bytes at %x\n", sound_len, sound[0]);
		}
	}
}
/* LC-RETURN-END */

static void usb_command_loop(void);
static int usb_start(void);
static void ui_stage(const char *word);
static void ui_boot_progress(int pct, const char *stage, const char *klog, uint32_t klog_len);

static int
run_kernel(int have_checkpoint, uint64_t checkpoint)
{
	static uint8_t map_buf[65536];
	uint64_t map_size, map_key, desc_size;
	uint32_t desc_ver;
	struct payload_info pi;

	if (!parse_payload(&pi, 1) || pi.kernel == NULL) {
		print("no kernel in payload: entering Fastboot debug mode\n");
		ui_stage("NO KERNEL - FASTBOOT MODE");
		if (usb_start()) {
			usb_command_loop();
		}
		for (;;) {
			__asm__ volatile("wfe");
		}
		return 0;
	}
	if (!have_checkpoint) {
		checkpoint = pi.checkpoint;
	}
	const uint8_t *kernel = pi.kernel;
	const struct mach_header_64 *mh = (const struct mach_header_64 *)kernel;
	if (mh->magic != MH_MAGIC_64) {
		print("kernel is not a 64-bit Mach-O\n");
		return 0;
	}

	/* --- kernel extent -------------------------------------------------- */
	uint64_t vm_lo = ~0ULL, vm_hi = 0, entry_va = 0;
	const struct load_command *lc = (const struct load_command *)(mh + 1);
	for (uint32_t i = 0; i < mh->ncmds; i++, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
		if (lc->cmd == LC_SEGMENT_64) {
			const struct segment_command_64 *sg = (const void *)lc;
			if (sg->vmsize == 0) {
				continue;
			}
			if (sg->vmaddr < vm_lo) {
				vm_lo = sg->vmaddr;
			}
			if (sg->vmaddr + sg->vmsize > vm_hi) {
				vm_hi = sg->vmaddr + sg->vmsize;
			}
		} else if (lc->cmd == LC_UNIXTHREAD) {
			/* cmd, cmdsize, flavor, count, x0..x28, fp, lr, sp, pc */
			entry_va = ((const uint64_t *)((const uint8_t *)lc + 16))[32];
		}
	}
	print("kernel va %x..%x entry %x\n", vm_lo, vm_hi, entry_va);
	if (vm_lo < KERNEL_VIRT_BASE + KERNEL_LINK_OFFSET || entry_va == 0) {
		print("unexpected kernel layout\n");
		return 0;
	}
	if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(8, "Allocating physical memory window...", log_buf, log_len);
	if (!choose_window(&pi)) {
		return 0;
	}

	uint64_t phys_base = win_base;
	uint64_t slide = phys_base - KERNEL_VIRT_BASE; /* pa = va + slide */

	if (pi.resident_rd != 0) {
		resident_rd_size = pi.resident_rd;
	}
	/* Every check that can reject this run happens in plan_layout(), before any memory of
	 * the window is cleared and before the staged image is read from its partition (F10). */
	struct run_layout L;

	uint64_t resident_source_size = pi.rdfile_size != 0 ? pi.rdfile_size : pi.resident_image_size;
	if (!plan_layout(phys_base, win_size, vm_lo, vm_hi, pi.ramdisk_size, resident_rd_size,
	    resident_rd_size != 0 ? resident_source_size : 0, &L)) {
		return 0;
	}
	uint64_t kern_lo = L.kern_lo, kern_hi = L.kern_hi;
	uint64_t rd_pa = L.rd_pa, rd_size = L.rd_size;
	int rd_resident = L.rd_resident;
	uint64_t rd1_pa = L.rd1_pa, rd1_size = L.rd1_size;
	uint64_t dt_pa = L.dt_pa;
	uint64_t ba_pa = L.ba_pa, top = L.top;

	if (L.res_pa != 0 && pi.rdfile_size != 0) {
		if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(12, "Loading resident boot volume (md0)...", log_buf, log_len);
		print("rdfile: loading %x bytes to %x\n", pi.rdfile_size, L.res_pa);
		if (!rdfile_load(pi.rdfile_part, pi.rdfile_off, pi.rdfile_size, L.res_pa)) {
			print("rdfile: giving up on the staged system image\n");
			return 0;
		}
	} else if (L.res_pa != 0 && pi.resident_image_size != 0) {
		if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(12, "Loading resident boot volume (md0)...", log_buf, log_len);
		print("rdimage: copying %x bytes to %x\n", pi.resident_image_size, L.res_pa);
		memset((void *)L.res_pa, 0, L.res_size);
		memcpy((void *)L.res_pa, pi.resident_image, pi.resident_image_size);
	}

	/* --- load segments -------------------------------------------------- */
	if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(18, "Loading Darwin XNU kernel segments...", log_buf, log_len);
	lc = (const struct load_command *)(mh + 1);
	for (uint32_t i = 0; i < mh->ncmds; i++, lc = (const void *)((const uint8_t *)lc + lc->cmdsize)) {
		const struct segment_command_64 *sg = (const void *)lc;
		if (lc->cmd != LC_SEGMENT_64 || sg->vmsize == 0) {
			continue;
		}
		memset((void *)(sg->vmaddr + slide), 0, sg->vmsize);
		memcpy((void *)(sg->vmaddr + slide), kernel + sg->fileoff, sg->filesize);
	}
	print("kernel loaded at pa %x..%x\n", kern_lo, kern_hi);
	if (rd_resident) {
		print("resident ramdisk at pa %x size %x\n", rd_pa, rd_size);
	} else if (rd_size != 0) {
		if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(23, "Staging helper ramdisk (md1)...", log_buf, log_len);
		memset((void *)rd_pa, 0, rd_size);
		memcpy((void *)rd_pa, pi.ramdisk, pi.ramdisk_size);
		print("ramdisk at pa %x size %x\n", rd_pa, rd_size);
	}
	if (rd1_size != 0) {
		print("resident image at pa %x size %x: it is the root (md0), the payload ramdisk is md1\n", rd1_pa, rd1_size);
	}

	/* "bootcpu=N" among the kernel's arguments: run it on core N (see run_on_other_cpu) */
	uint64_t this_mpidr = READ_SYSREG(MPIDR_EL1) & 0xFFFFFF, kernel_mpidr = this_mpidr;
	/* "cpus=N" or "cpumask=M" there too: the kernel may have more cores than the one it starts on */
	int more_cores = 0, battery_requested = 0, ufs_requested = 0, low_dma_requested = 0;
	/* "torch=N" (not 0) there too: the phone's flashlight is the kernel's (bsd/dev/annibale/annibale_torch.c) */
	int torch_requested = 0;
	/* "cam=5" there too: the phone's wide camera is iOS's (bsd/dev/annibale/annibale_camera.c) */
	int camera_requested = 0;
	/* (the loader stays for run after run: what the last run's arguments said must not hold for this one) */
	gamut_p3 = 0;
	front_cam_rotation_isp = 0;     /* K90's measured mounting angle; frontcamrot= overrides */
	hc_requested = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		if (starts_with(c, "bootcpu=") && (c == pi.cmdline || c[-1] == ' ') && c[8] >= '0' && c[8] <= '7') {
			kernel_mpidr = PLAT->core_mpidr[c[8] - '0'];
		}
		more_cores |= (starts_with(c, "cpus=") || starts_with(c, "cpumask=")) && (c == pi.cmdline || c[-1] == ' ');
		battery_requested |= starts_with(c, "battery=1") && (c == pi.cmdline || c[-1] == ' ') &&
		    (c[9] == 0 || c[9] == ' ');
		torch_requested |= starts_with(c, "torch=") && (c == pi.cmdline || c[-1] == ' ') && c[6] >= '1' && c[6] <= '9';
		camera_requested |= starts_with(c, "cam=5") && (c == pi.cmdline || c[-1] == ' ') && (c[5] == 0 || c[5] == ' ');
		gamut_p3 |= starts_with(c, "gamut=p3") && (c == pi.cmdline || c[-1] == ' ');
		if (starts_with(c, "frontcamrot=") && (c == pi.cmdline || c[-1] == ' ')) {
			const char *p = c + sizeof("frontcamrot=") - 1;
			int value = 0, digits = 0;

			while (*p >= '0' && *p <= '9') {
				value = value * 10 + *p++ - '0';
				digits++;
			}
			if (digits && (*p == 0 || *p == ' ') &&
			    (value == 0 || value == 90 || value == 180 || value == 270)) {
				front_cam_rotation_isp = value;
			} else {
				print("frontcamrot: only 0, 90, 180 or 270 is a mounting angle here\n");
			}
		}
		low_dma_requested |= starts_with(c, "pcie=") && (c == pi.cmdline || c[-1] == ' ') &&
		    ((c[5] >= '7' && c[5] <= '9' && (c[6] == 0 || c[6] == ' ')) ||
		    (c[5] == '1' && c[6] == '0' && (c[7] == 0 || c[7] == ' ')));
		if (starts_with(c, "ufs=") && (c == pi.cmdline || c[-1] == ' ') && c[4] >= '1' && c[4] <= '2' &&
		    (c[5] == 0 || c[5] == ' ')) {
			ufs_requested = c[4] - '0';
		}
		block_probe_requested |= starts_with(c, "ufs_probe=1") && (c == pi.cmdline || c[-1] == ' ');
		hc_requested |= starts_with(c, "ufs_native=") && (c == pi.cmdline || c[-1] == ' ') && c[11] >= '1' &&
		    c[11] <= '9';
	}
	if (battery_requested) {
		charger_start();
	}
	if (low_dma_requested && low_dma == 0) {
		uint64_t at = LOW_DMA_AT;

		if (EFI_ERROR(BS->allocate_pages(AllocateAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
			print("low DMA memory: %x is in use\n", LOW_DMA_AT);
			at = 0xFFFFFFFFULL;
			if (EFI_ERROR(BS->allocate_pages(AllocateMaxAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
				at = 0;
			}
		}
		low_dma = at;
		print("low DMA memory %x size %x\n", low_dma, LOW_DMA_SIZE);
	}
	if (ufs_requested >= 2 && !skip_ufs_arbitration && !hc_init()) {
		kernel_resources_held = 1;
		print("ufs: UEFI transfer list unconfirmed; reset before starting another payload\n");
		set_result("returned-held", 0, 0);
		compose_logs(NULL, 0);
		return 1;
	}
	if (ufs_requested == 1) {
		ufs_survey();
	}
	if (ufs_requested >= 2) {
		block_start();
	}
	if (checkpoint == CHECKPOINT_SELFTEST) {
		kernel_mpidr = this_mpidr;
	}

	/* where the kernel will show its signs of life, and how long it has said it will run */
	const struct kernel_live *kernel_live = NULL;
	uint64_t kernel_budget = 0;
	for (uint64_t *q = (uint64_t *)kern_lo; q < (uint64_t *)kern_hi; q++) {
		if (*q == KERNEL_LIVE_MAGIC) {
			kernel_live = (const struct kernel_live *)q;
			break;
		}
	}
	for (const char *c = pi.cmdline; *c; c++) {
		if (starts_with(c, "loader_return_after=")) {
			for (c += 20; *c >= '0' && *c <= '9'; c++) {
				kernel_budget = kernel_budget * 10 + (uint64_t)(*c - '0');
			}
			break;
		}
	}

	/* Give the kernel the address of our return stub and the checkpoint to stop at. */
	for (uint64_t *q = (uint64_t *)kern_lo; q < (uint64_t *)kern_hi; q++) {
		if (*q == 0x545352444C554E58ULL /* "XNULDRST" */) {
			q[1] = kernel_mpidr != this_mpidr ? (uint64_t)(uintptr_t)&other_cpu_return_stub :
			    (uint64_t)(uintptr_t)&loader_return_stub;
			q[2] = checkpoint;
			q[3] = slide;
			print("return slot patched at %x, checkpoint %d\n", (uint64_t)(uintptr_t)q, checkpoint);
			break;
		}
	}

	/* --- boot_args ------------------------------------------------------ */
	struct boot_args *ba = (struct boot_args *)ba_pa;
	memset(ba, 0, sizeof(*ba));
	ba->revision = 2;
	ba->version = 2;
	ba->virtBase = KERNEL_VIRT_BASE;
	ba->physBase = phys_base;
	ba->memSize = win_size;
	ba->memSizeActual = win_size;
	ba->topOfKernelData = top;
	/* any display the firmware has set up: the phone's panel, or QEMU's ramfb */
	if (SCREEN.base != 0) {
		/*
		 * v_display is how iBoot says "graphics mode": the kernel then keeps
		 * its text off the screen. A verbose boot (-v) wants the text.
		 */
		int verbose = 0;
		for (const char *c = pi.cmdline; *c; c++) {
			verbose |= starts_with(c, "-v") && (c[2] == ' ' || c[2] == 0) && (c == pi.cmdline || c[-1] == ' ');
		}
		ba->video.v_baseAddr = SCREEN.base;
		ba->video.v_display = verbose ? 0 : 1;
		ba->video.v_rowBytes = SCREEN.stride;
		ba->video.v_width = SCREEN.width;
		ba->video.v_height = SCREEN.height;
		ba->video.v_depth = 32;
	}
	/*
	 * No "-v" by default: on the phone the verbose console is a text
	 * framebuffer that scrolls 10 MB per line and slows boot to a crawl.
	 * The log comes back through the loader instead. Add -v via the
	 * payload's cmdline entry to watch the boot on screen.
	 */
	/*
	 * serial=3 sends the console to the UART. Where there is none it would
	 * only silence the screen; and a "serial=" in the payload's own
	 * arguments must win, which means ours must not come first.
	 */
	int own_serial = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		own_serial |= starts_with(c, "serial=");
	}
	const char *base_cmdline = (PLAT->uart != 0 && !own_serial) ? "debug=0x8 serial=3 " : "debug=0x8 ";
	uint32_t n = 0;
	for (const char *c = base_cmdline; *c && n < BOOT_LINE_LENGTH - 1; c++) {
		ba->commandLine[n++] = *c;
	}
	/* one processor unless the payload asks for more (of two "cpus=" the kernel takes the first) */
	if (!more_cores) {
		for (const char *c = "cpus=1 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	/* the root is the first RAM disk unless the payload says otherwise */
	int own_root = 0;
	for (const char *c = pi.cmdline; *c; c++) {
		own_root |= (starts_with(c, "rd=") || starts_with(c, "rootdev=")) && (c == pi.cmdline || c[-1] == ' ');
	}
	if (rd_size != 0 && !own_root) {
		for (const char *c = "rootdev=md0 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	if (wdt_armed) {
		for (const char *c = "hv_wdt_pet=1 "; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
	}
	if (block_enabled) {
		static const char prefix[] = "ufs_shared_pa=0x";
		static const char hex[] = "0123456789abcdef";
		uint64_t address = (uint64_t)(uintptr_t)&block_shared;

		for (const char *c = prefix; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		for (int shift = 60; shift >= 0 && n < BOOT_LINE_LENGTH - 1; shift -= 4) {
			ba->commandLine[n++] = hex[(address >> shift) & 0xf];
		}
		if (n < BOOT_LINE_LENGTH - 1) ba->commandLine[n++] = ' ';
	}
	if (battery_requested) {
		static const char prefix[] = "battery_shared_pa=0x";
		static const char hex[] = "0123456789abcdef";
		uint64_t address = (uint64_t)(uintptr_t)&charger_shared;

		for (const char *c = prefix; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		for (int shift = 60; shift >= 0 && n < BOOT_LINE_LENGTH - 1; shift -= 4) {
			ba->commandLine[n++] = hex[(address >> shift) & 0xf];
		}
		if (n < BOOT_LINE_LENGTH - 1) ba->commandLine[n++] = ' ';
	}
	if (low_dma_requested && low_dma != 0) {
		static const char prefix[] = "lowdma=0x";
		static const char hex[] = "0123456789abcdef";
		char size[16];
		unsigned digits = 0;

		for (const char *c = prefix; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		for (int shift = 60; shift >= 0 && n < BOOT_LINE_LENGTH - 1; shift -= 4) {
			ba->commandLine[n++] = hex[(low_dma >> shift) & 0xf];
		}
		for (uint64_t mb = LOW_DMA_SIZE >> 20; mb != 0; mb /= 10) {
			size[digits++] = (char)('0' + mb % 10);
		}
		for (const char *c = " lowdma_mb="; *c && n < BOOT_LINE_LENGTH - 1; c++) {
			ba->commandLine[n++] = *c;
		}
		while (digits != 0 && n < BOOT_LINE_LENGTH - 1) {
			ba->commandLine[n++] = size[--digits];
		}
		if (n < BOOT_LINE_LENGTH - 1) ba->commandLine[n++] = ' ';
	}
	for (const char *c = pi.cmdline; *c && n < BOOT_LINE_LENGTH - 1; c++) {
		ba->commandLine[n++] = *c;
	}
	if (usb_run_requested) {
		int own_autounlock = 0;
		for (const char *c = pi.cmdline; *c; c++) {
			own_autounlock |= starts_with(c, "autounlock=") && (c == pi.cmdline || c[-1] == ' ');
		}
		if (!own_autounlock) {
			for (const char *c = " autounlock=1"; *c && n < BOOT_LINE_LENGTH - 1; c++) {
				ba->commandLine[n++] = *c;
			}
		}
	}

	/* --- device tree ---------------------------------------------------- */
	const struct platform *plat = PLAT;
	const struct identity *id = &identities[0];
	for (unsigned i = 0; pi.identity != NULL && i < sizeof(identities) / sizeof(identities[0]); i++) {
		if (str_eq(pi.identity, identities[i].name)) {
			id = &identities[i];
		}
	}
	print("identity %s\n", id->name);
	if (front_cam_rotation_isp >= 0) {
		print("front-cam-rotation-isp %d (K90 mounting angle)\n", front_cam_rotation_isp);
	}
	struct dt_writer w = { .base = (uint8_t *)dt_pa, .cur = (uint8_t *)dt_pa, .depth = 0 };
	uint64_t cntfrq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t ranges[3] = { 0, plat->io_base, plat->io_size };
	uint64_t reg2[2];
	uint8_t seed[64];

	for (unsigned i = 0; i < sizeof(seed); i++) {
		seed[i] = (uint8_t)(READ_SYSREG(CNTVCT_EL0) >> (i & 7)) ^ (uint8_t)(i * 37);
	}

	dt_begin(&w, "device-tree");
	/*
	 * The identity is the iPhone's (model, compatible, target-type ...): iOS user space looks
	 * its device up by these, and its files -- the dyld shared cache to begin with -- are
	 * those of that phone. XNU itself does not care; the hardware is described further down.
	 */
	dt_identity(&w, &id->root);
	dt_prop_str(&w, "platform-name", id->platform);
	/* what iBoot takes from the factory configuration of a real phone; fixed size fields */
	dt_prop_padded(&w, "serial-number", "ANN00K900001", 32);
	dt_prop_padded(&w, "mlb-serial-number", "ANN00K900001MLB00", 32);
	dt_prop_padded(&w, "model-number", "MQAC2", 32);
	dt_prop_padded(&w, "region-info", "LL/A", 32);
	dt_prop_padded(&w, "regulatory-model-number", "A1865", 32);
	dt_prop_u32(&w, "#address-cells", 2);
	dt_prop_u32(&w, "#size-cells", 2);

	dt_begin(&w, "chosen");
	dt_prop(&w, "random-seed", seed, sizeof(seed));
	dt_prop_u64(&w, "dram-base", phys_base);
	dt_prop_u64(&w, "dram-size", win_size);
	dt_prop_u32(&w, "debug-enabled", 1);
	/* what MobileGestalt answers "main screen scale" from: 3 device pixels per point */
	dt_prop_u32(&w, "display-scale", 3);
	dt_prop_u32(&w, "display-rotation", 0);
	/* how the kernel is to ask the firmware for more cores (PSCI) */
	dt_prop_str(&w, "psci-method", plat->psci_hvc ? "hvc" : "smc");
	/* the time now, by the firmware's clock (the kernel has no real-time clock driver) */
	uint64_t epoch = firmware_epoch();
	if (epoch != 0) {
		dt_prop_u64(&w, "boot-epoch", epoch);
	}
	/*
	 * More of what iBoot reports about the phone. MobileGestalt builds the device identifier
	 * (UDID) from the serial number, the chip ID and the two addresses; when one is missing it
	 * asks its helper for the factory data, is refused and waits forever (and lsd with it).
	 */
	static const uint8_t wifi_address[6] = { 0x02, 0x41, 0x4e, 0x4e, 0x00, 0x01 };
	static const uint8_t bluetooth_address[6] = { 0x02, 0x41, 0x4e, 0x4e, 0x00, 0x02 };
	static const uint8_t manifest_hash[48] = { 0x61, 0x6e, 0x6e, 0x69, 0x62, 0x61, 0x6c, 0x65 };
	static const uint8_t no_behavior[16];
	dt_prop_u64(&w, "unique-chip-id", 0x0000414e4e30001ULL);
	dt_prop_u32(&w, "chip-id", id->chip_id);
	dt_prop_u32(&w, "board-id", id->board_id);
	dt_prop(&w, "mac-address-wifi0", wifi_address, sizeof(wifi_address));
	dt_prop(&w, "mac-address-bluetooth0", bluetooth_address, sizeof(bluetooth_address));
	dt_prop(&w, "boot-manifest-hash", manifest_hash, sizeof(manifest_hash));
	dt_prop(&w, "software-behavior", no_behavior, sizeof(no_behavior));
	dt_prop_str(&w, "firmware-version", "iBoot-8422.100.650");
	dt_prop_u32(&w, "certificate-production-status", 1);
	dt_prop_u32(&w, "certificate-security-mode", 1);
	dt_prop_u32(&w, "effective-production-status-ap", 1);
	dt_prop_u32(&w, "effective-security-mode-ap", 1);
	dt_prop_u32(&w, "secure-boot", 1);
	dt_prop_u32(&w, "production-cert", 1);
	dt_prop_u32(&w, "development-cert", 0);
	dt_prop_u32(&w, "embedded-panic-log-size", PANIC_LOG_SIZE);
	/* NVRAM from darwin_nvram, or an empty but well-formed image: IOKit refuses to start without one. */
	static uint8_t nvram_image[NVRAM_BANK_SIZE];
	uint32_t nvram_banks, nvram_bank = nvram_load(nvram_image, &nvram_banks);
	dt_prop_u32(&w, "nvram-bank-size", NVRAM_BANK_SIZE);
	dt_prop_u32(&w, "nvram-bank-count", nvram_banks);
	dt_prop_u32(&w, "nvram-current-bank", nvram_bank);
	dt_prop(&w, "nvram-proxy-data", nvram_image, sizeof(nvram_image));
	dt_begin(&w, "memory-map");
	/*
	 * "RAMDisk" becomes /dev/md0, the root (the kernel and launchd treat
	 * only md0 as a RAM disk boot); "RAMDisk1" becomes /dev/md1. With both
	 * images present the big resident one is the root and the payload's
	 * small one is the second disk.
	 */
	if (rd_size != 0 || rd1_size != 0) {
		uint64_t first[2] = { rd1_size != 0 ? rd1_pa : rd_pa, rd1_size != 0 ? rd1_size : rd_size };
		dt_prop(&w, "RAMDisk", first, sizeof(first));
	}
	if (rd_size != 0 && rd1_size != 0) {
		uint64_t second[2] = { rd_pa, rd_size };
		dt_prop(&w, "RAMDisk1", second, sizeof(second));
	}
	dt_end(&w);
	if (more_cores && plat->timeout_scale != 0) {
		/* multiplies every "machine timeout" of the kernel (machine_timeout_init_with_suffix()) */
		dt_begin(&w, "machine-timeouts");
		dt_prop_u32(&w, "global-scale", plat->timeout_scale);
		dt_end(&w);
	}
	dt_end(&w);

	/*
	 * What iBoot's device tree tells the kernel to do unless told otherwise. The compressor: an
	 * embedded kernel left to itself keeps it for the freezer alone, and with nothing being
	 * compressed the memory is gone twice as fast (2 = VM_PAGER_COMPRESSOR_NO_SWAP, as on a phone).
	 */
	dt_begin(&w, "defaults");
	dt_prop_u32(&w, "kern.vm_compressor", 2);
	dt_end(&w);

	/* the product: screen class, artwork scale, name ... as on the real phone */
	dt_begin(&w, "product");
	dt_identity(&w, &id->product);
	/*
	 * and its haptics: "closed-loop" (MobileGestalt's DeviceSupportsClosedLoopHaptics) makes iOS play
	 * its vibrations and feedbacks as waveforms on the "Actuator" audio device (the audio plug-in
	 * hands them to the kernel's motor driver); without it iOS looks for an IOKit vibration motor
	 * that the iPhone X does not have, and nothing vibrates.
	 */
	dt_begin(&w, "haptics");
	dt_identity(&w, &id->haptics);
	dt_end(&w);
	/*
	 * and of its audio the acoustic id alone (MobileGestalt's AcousticID), as the firmware's device
	 * tree has it: the number of the phone's tunings in the system image (/Library/Audio/Tunings/
	 * AID<n>), which iOS's audio stack chooses its virtual audio devices by. An identity without it
	 * (d22) gets no audio node.
	 */
	if (id->audio.count) {
		const unsigned char *a = id->audio.data + id->audio.props[0].offset;

		dt_begin(&w, "audio");
		dt_identity(&w, &id->audio);
		dt_end(&w);
		print("product/audio: %s %d\n", id->audio.props[0].name,
		    (uint64_t)(a[0] | a[1] << 8 | a[2] << 16 | (uint32_t)a[3] << 24));
	}
	/*
	 * and of its camera what is here: with torch=N the flash (MobileGestalt's camera-flash; without
	 * it Control Center has no flashlight); with cam=5 the node itself, for a camera there is (with it
	 * MobileGestalt's video-camera). The rest of the iPhone's camera is not here, nor said to be.
	 */
	if (torch_requested || camera_requested) {
		dt_begin(&w, "camera");
		if (torch_requested) {
			dt_identity_one(&w, &id->camera, "flash");
		}
		dt_end(&w);
	}
	dt_end(&w);

	/* MobileGestalt reads the home-button type from this identity node. */
	if (id->buttons.count) {
		dt_begin(&w, "buttons");
		dt_identity(&w, &id->buttons);
		dt_end(&w);
	}

	/* IOKit publishes its NVRAM object on this node; without it IOKit asserts. */
	dt_begin(&w, "options");
	dt_end(&w);

	/* Panic log region: RAM outside XNU's window, inside the payload reservation,
	 * right after the container bound; the tail of the reservation stays reserved. */
	uint64_t pram_reg[2] = { PANIC_LOG_BASE, PANIC_LOG_SIZE };
	memset((void *)PANIC_LOG_BASE, 0, PANIC_LOG_SIZE);
	dt_begin(&w, "pram");
	dt_prop(&w, "reg", pram_reg, sizeof(pram_reg));
	dt_end(&w);

	/*
	 * The processors. The first is the one the kernel starts on. With "cpus=N" in its
	 * arguments the kernel takes that one and the next N-1 of this list and starts them
	 * itself (PSCI CPU_ON); "cpumask=M" picks by position, bit 0 being the first. So the
	 * order matters: after the boot core come those whose numbers are nearest to its own
	 * (on the phone, where the kernel boots on the biggest core, 7: the other big ones
	 * 6, 5, 4, then the small ones 3, 2, 1). Only cores that are off are listed: the one
	 * this loader stays on while it watches is not the kernel's, nor any the firmware runs.
	 */
	uint64_t cpu_mpidr[8] = { kernel_mpidr };
	int cpu_count = 1, boot_core = platform_core_index(plat, kernel_mpidr);

	if (more_cores) {
		for (int distance = 1; distance < plat->cores; distance++) {
			for (int side = 0; side < 2; side++) {
				int core = side == 0 ? boot_core + distance : boot_core - distance;
				uint64_t mpidr;
				int64_t state;

				if (core < 0 || core >= plat->cores) {
					continue;
				}
				mpidr = plat->core_mpidr[core];
				if (mpidr == this_mpidr) { continue; }
				state = psci_call(PSCI_AFFINITY_INFO, mpidr, 0, 0);
				if (state == 1 || state == PSCI_NOT_SUPPORTED) {
					cpu_mpidr[cpu_count++] = mpidr;
				} else if (state >= 0) {
					print("core %x is not off (the firmware says %d): not the kernel's to take\n", mpidr, (uint64_t)state);
				}
			}
		}
		print("cores for the kernel, in the order it takes them:");
		for (int i = 0; i < cpu_count; i++) {
			print(" %x", cpu_mpidr[i]);
		}
		print("\n");
	}

	dt_begin(&w, "cpus");
	for (int i = 0; i < cpu_count; i++) {
		char name[5] = { 'c', 'p', 'u', (char)('0' + i), 0 };

		dt_begin(&w, name);
		dt_prop_str(&w, "device_type", "cpu");
		dt_prop_str(&w, "state", i == 0 ? "running" : "waiting");
		dt_prop_u32(&w, "reg", (uint32_t)cpu_mpidr[i]);
		dt_prop_u32(&w, "cpu-id", (uint32_t)i);
		dt_prop_u64(&w, "timebase-frequency", cntfrq);
		dt_prop_u64(&w, "fixed-frequency", cntfrq);
		dt_prop_u64(&w, "clock-frequency", 1800000000ULL);
		dt_prop_u64(&w, "bus-frequency", 100000000ULL);
		dt_prop_u64(&w, "memory-frequency", 100000000ULL);
		dt_prop_u64(&w, "peripheral-frequency", 24000000ULL);
		if (plat->small_cores & (1u << platform_core_index(plat, cpu_mpidr[i]))) {
			dt_prop_u32(&w, "small-core", 1);
		}
		dt_end(&w);
	}
	dt_end(&w);

	dt_begin(&w, "arm-io");
	dt_prop_str(&w, "device_type", plat->name);
	dt_prop(&w, "ranges", ranges, sizeof(ranges));
	dt_prop_u32(&w, "#address-cells", 2);
	dt_prop_u32(&w, "#size-cells", 2);
	/*
	 * With cam=5, where MobileGestalt looks for the cameras (IODeviceTree:/arm-io/isp, its still-camera and
	 * rear-facing-camera, by which SpringBoard shows Camera.app): the iPhone's ISP node, of its
	 * properties only the camera at the back. Neither a compatible nor a device_type: no driver matches it.
	 */
	if (camera_requested) {
		dt_begin(&w, "isp");
		dt_prop_u32(&w, "camera-rear", 1);
		dt_end(&w);
	}
	dt_begin(&w, "gic");
	dt_prop_str(&w, "device_type", "interrupt-controller");
	dt_prop_str(&w, "compatible", "arm,gic-v3");
	uint64_t gic_reg[4] = { plat->gic_dist - plat->io_base, 0x10000, plat->gic_redist - plat->io_base,
	    plat->gic_redist_size ? plat->gic_redist_size : 0x100000 };
	dt_prop(&w, "reg", gic_reg, sizeof(gic_reg));
	dt_prop_u64(&w, "redistributor-stride", plat->gic_redist_stride ? plat->gic_redist_stride : 0x20000);
	dt_end(&w);
	if (plat->uart != 0) {
		dt_begin(&w, "uart0");
		dt_prop_str(&w, "device_type", "uart");
		dt_prop_str(&w, "compatible", "arm,pl011");
		reg2[0] = plat->uart - plat->io_base;
		reg2[1] = 0x1000;
		dt_prop(&w, "reg", reg2, sizeof(reg2));
		dt_prop_u32(&w, "boot-console", 1);
		dt_end(&w);
	}
	dt_end(&w);

	dt_end(&w);

	uint32_t dt_len = (uint32_t)(w.cur - w.base);
	ba->deviceTreeP = dt_pa - slide;
	ba->deviceTreeLength = dt_len;
	print("device tree %x len %x, boot_args %x, top %x\n", dt_pa, (uint64_t)dt_len, ba_pa, top);
	print("cmdline: %s\n", ba->commandLine);
	if (kernel_mpidr != this_mpidr) {
		print("the kernel will run on core %x (this is core %x)\n", kernel_mpidr, this_mpidr);
	}
	print("jumping to %x\n", entry_va + slide);
	if (checkpoint != CHECKPOINT_SELFTEST) ui_boot_progress(28, "Building Apple DeviceTree & starting Core 7...", log_buf, log_len);
	flush_log();
	/* From here on the kernel feeds the watchdog (boot-arg hv_wdt_pet, see loader_return.c in XNU). */
	wdt_set_ms(60000);

	/* --- hand off (UEFI is left resident, see loader_save_ctx) ------------ */
	int ran_other_core = 0;
	/* Standalone and USB boots must report the same state before a kernel can run. */
	set_result("running", checkpoint, 0);
	if (loader_save_ctx() == 0) {
		/* from the handoff on, memory and devices count as held until the return check has
		 * proof; the write sits before the map clean so the MMU-off round trip cannot lose
		 * it, and SELFTEST hands off through this same door */
		kernel_resources_held = 1;
		/*
		 * On real hardware (under the Qualcomm hypervisor) dirty data-cache
		 * lines do not survive the MMU-off round trip. UEFI stays resident,
		 * so everything it owns must be written back to RAM first: clean
		 * every allocated region in the memory map, then this stack again.
		 */
		map_size = sizeof(map_buf);
		if (!EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
			for (uint64_t off = 0; off < map_size; off += desc_size) {
				efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
				/* loader/boot-services/runtime code and data, ACPI tables; XNU's own window is handled below */
				if (d->phys_start >= win_base && d->phys_start < win_base + win_size) {
					continue;
				}
				if ((d->type >= 1 && d->type <= 6) || d->type == 9 || d->type == 10) {
					clean_dcache(d->phys_start, d->phys_start + (d->pages << 12));
				}
			}
		}
		uint64_t sp_now = (uint64_t)(uintptr_t)__builtin_frame_address(0);
		clean_dcache(sp_now - 0x2000, sp_now + 0x2000);
		flush_dcache(phys_base, top);
		if (checkpoint == CHECKPOINT_SELFTEST) {
			/* Do not enter the kernel at all: exercise only the return path. */
			jump_to_kernel((uint64_t)(uintptr_t)&loader_return_stub, 0);
		}
		if (kernel_mpidr != this_mpidr) {
			int64_t status;

			ran_other_core = 1;
			status = run_on_other_cpu(kernel_mpidr, entry_va + slide, ba_pa, kernel_live, slide, kernel_budget);

			wdt_set_ms(WDT_BITE_MS);
			if (status != 0) {
				if (kernel_resources_held) {
					/* started and unproven: the controller and the memory may answer to the kernel */
					print("ufs: left as the kernel left it (memory and devices held)\n");
				} else {
					kernel_resources_held = !hc_take_back("the kernel did not start");
				}
			}
			if (status == OTHER_CPU_HUNG) {
				/* the kernel still has that core; what it logged can be had all the same */
				print("THE KERNEL HUNG on core %x: no sign of life for %d seconds; its log follows\n", kernel_mpidr,
				    (uint64_t)SILENCE_SECONDS);
				set_result(kernel_resources_held ? "hung-held" : "hung", loader_ctx[CTX_LOG_LEN], 0);
				write_logs((const char *)loader_ctx[CTX_LOG_PA], loader_ctx[CTX_LOG_LEN]);
				return 1;
			} else if (status != 0) {
				/* the kernel was told it would be on that core (return path, device tree): no second try */
				if (status == OTHER_CPU_NOT_STARTED) {
					print("core %x was started but never arrived\n", kernel_mpidr);
				} else {
					print("core %x did not start: PSCI error %d\n", kernel_mpidr, (uint64_t)-status);
				}
				set_result(kernel_resources_held ? "no-such-core-held" : "no-such-core", (uint64_t)(status < 0 ? -status : status), 0);
				write_logs(NULL, 0);
				return 1;
			}
		} else {
			jump_to_kernel(entry_va + slide, ba_pa);
		}
	}

	/* --- the kernel came back ------------------------------------------- */
	/* the stub left DAIF masked; a watch that stopped before masking leaves interrupts
	 * live, and either way the pre-kernel values are the ones loader_save_ctx recorded.
	 * Record them for the restore only when no snapshot exists yet: the current value is
	 * masked or already restored here, and must never overwrite the original. */
	if (!held_irq_masked) {
		held_daif = loader_ctx[CTX_DAIF];
		held_group1 = loader_ctx[CTX_ICC_IGRPEN1];
		__asm__ volatile ("msr daifset, #0xf\nmsr S3_0_C12_C12_7, %0\nisb" : : "r" ((uint64_t)0));
		held_irq_masked = 1;
	}
	wdt_set_ms(WDT_BITE_MS);
	/* CPU_OFF does not stop device DMA. Read the return reason before deciding whether
	 * this run's memory and devices can be reused. */
	uint64_t reason = loader_ctx[CTX_REASON];
	lc_after_return(ran_other_core, cpu_mpidr, cpu_count, reason);
	lc_after_return_collect(kernel_live, slide, checkpoint);
	/* LC-RESULT-BEGIN -- host-extracted return status and diagnostic formatting. */
	const char *klog = (const char *)loader_ctx[CTX_LOG_PA];
	uint64_t klog_len = loader_ctx[CTX_LOG_LEN];
	if (checkpoint == CHECKPOINT_SELFTEST) {
		print("return-path self test passed\n");
		set_result(kernel_resources_held ? "selftest-ok-held" : "selftest-ok", 0, 0);
		klog = NULL;
		klog_len = 0;
	} else {
		print("kernel returned: log at %x, %d bytes\n", (uint64_t)(uintptr_t)klog, klog_len);
		if (reason == 2) {
			print("STOPPED AT CHECKPOINT %d\n", loader_ctx[CTX_ESR]);
			set_result(kernel_resources_held ? "checkpoint-held" : "checkpoint", loader_ctx[CTX_ESR], 0);
		} else if (reason == 1) {
			print("EARLY KERNEL EXCEPTION: esr=%x elr=%x far=%x lr=%x sp=%x\n", loader_ctx[CTX_ESR], loader_ctx[CTX_ELR],
			    loader_ctx[CTX_FAR], loader_ctx[CTX_LR], loader_ctx[CTX_KSP]);
			print("  (pa-va slide %x: subtract it from physical addresses to symbolicate)\n", slide);
			set_result(kernel_resources_held ? "early-exception-held" : "early-exception", 0, loader_ctx[CTX_ELR]);
			klog_len = klog_len > (1u << 20) ? 0 : klog_len;
		} else {
			if (reason == LOADER_RETURN_DEVICE_HELD) {
				print("KERNEL DEVICE SHUTDOWN FAILED: device %d; memory and devices stay held until reset\n", loader_ctx[CTX_ESR]);
			}
			if ((reason == 0 || reason == LOADER_RETURN_DEVICE_HELD) &&
			    (loader_ctx[CTX_ELR] & ~0xffULL) == LOADER_INTENT_MAGIC) {
				kernel_return_intent = loader_ctx[CTX_ELR] & 0xff;
				print("iOS asked to %s\n", kernel_return_intent == LOADER_INTENT_POWEROFF ? "power off" :
				    kernel_return_intent == LOADER_INTENT_GESTURE ? "wait here (five fingers on the screen)" : "restart");
			}
			set_result(kernel_resources_held ? "returned-held" : "returned", klog_len, 0);
		}
	}
	/* LC-RESULT-END */
	write_logs(klog, klog_len);
	return 1;
}
