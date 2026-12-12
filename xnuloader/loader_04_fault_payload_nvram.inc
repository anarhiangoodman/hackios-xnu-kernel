/* ------------------------------------------------------------------------ */
/* Hypervisor watchdog (Qualcomm "Haven" virtual watchdog, SMC interface as  */
/* used by Linux drivers/virt/haven/hh_virt_wdt.c). Armed for the whole stay */
/* in the loader and the kernel: any hang ends in a reset without a human.   */

/*
 * Explicit Fastboot residency feeds the watchdog while resources are idle and USB endpoints
 * remain usable, including with the cable unplugged. So does the fallback after a five-finger
 * return (boot_fallback_stay): only a person can make that gesture, and they restart the phone
 * themselves or from the computer. Other states retain the host-silence deadline. A running
 * kernel feeds it on its own (hv_wdt_pet), whatever the host does.
 */
#define HOST_SILENCE_SECONDS 180
static uint64_t host_last_cmd;
static int boot_fallback_stay;
static int fastboot_idle_resident(void);

#define VIRT_WDT_CONTROL   0x86000005u
#define VIRT_WDT_STATUS    0x86000006u
#define VIRT_WDT_PET       0x86000007u
#define VIRT_WDT_SET_TIME  0x86000008u
#define WDT_BITE_MS        30000u

static const struct platform *PLAT;
static int wdt_armed;

static uint64_t smc_x3;             /* the fourth argument register, for the one call that has one */

static uint64_t
smc_call(uint64_t id, uint64_t a1, uint64_t a2, uint64_t *r1, uint64_t *r2)
{
	register uint64_t x0 __asm__("x0") = id;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = smc_x3;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
	if (r1 != NULL) {
		*r1 = x1;
	}
	if (r2 != NULL) {
		*r2 = x2;
	}
	return x0;
}

static void
wdt_pet(void)
{
#ifdef SONGYUAN_STAGE1
    if(wdt_armed && !firmware_fault &&
       READ_SYSREG(CNTVCT_EL0)-host_last_cmd < 120*READ_SYSREG(CNTFRQ_EL0))
        smc_call(VIRT_WDT_PET,0,0,NULL,NULL);
    return;
#endif

	if (running_live != NULL) {
		host_last_cmd = READ_SYSREG(CNTVCT_EL0);
	}
	if (wdt_armed && (fastboot_idle_resident() || boot_fallback_stay ||
	    READ_SYSREG(CNTVCT_EL0) - host_last_cmd < HOST_SILENCE_SECONDS * READ_SYSREG(CNTFRQ_EL0))) {
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

/* Change the time to the bite, and start counting again. The hypervisor takes 16 bits of milliseconds. */
static void
wdt_set_ms(uint64_t ms)
{
	if (ms > 65000) {
		ms = 65000;
	}
	if (wdt_armed) {
		smc_call(VIRT_WDT_SET_TIME, ms, ms, NULL, NULL);
		smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	}
}

static void
wdt_arm(void)
{
	uint64_t ctl = 0, since = 0;

	if (PLAT != &platform_annibale && PLAT != &platform_songyuan) {
		return; /* SMC is not routed anywhere useful on QEMU virt */
	}
	uint64_t st = smc_call(VIRT_WDT_STATUS, 0, 0, &ctl, &since);
	uint64_t r_time = smc_call(VIRT_WDT_SET_TIME, WDT_BITE_MS, WDT_BITE_MS, NULL, NULL);
	uint64_t r_ctl = smc_call(VIRT_WDT_CONTROL, 3, 0, NULL, NULL);
	uint64_t r_pet = smc_call(VIRT_WDT_PET, 0, 0, NULL, NULL);
	print("watchdog: status ret=%x ctl=%x since_pet=%x; set_time=%x enable=%x pet=%x\n", st, ctl, since, r_time,
	    r_ctl, r_pet);
	wdt_armed = (r_pet == 0);
	host_last_cmd = READ_SYSREG(CNTVCT_EL0);
}

/* ------------------------------------------------------------------------ */
/* UEFI exception hook: put the fault into the log instead of on the screen  */

extern char __ImageBase;

/* LC-EXC-BEGIN -- extracted verbatim by tools/test-loader-lifecycle.py. */
static void EFIAPI
exception_handler(int64_t type, uint64_t *ctx)
{
	/* first act: revoke the watch exemption; a fault leaves no proof that the storage or
	 * the other core is in a state to take new requests. A held kernel may still own the
	 * interrupt controller, so this path masks before the log work below and records the
	 * state the release point would have handed back. */
	active_watch = 0;
	if (kernel_resources_held) {
		held_irq_mask();
		firmware_fault = 1;
		running_live = NULL;
	}
	print("\nUEFI EXCEPTION type=%d elr=%x esr=%x far=%x lr=%x sp=%x spsr=%x\n", (uint64_t)type, ctx[EXC_CTX_ELR],
	    ctx[EXC_CTX_ESR], ctx[EXC_CTX_FAR], ctx[EXC_CTX_LR], ctx[EXC_CTX_SP], ctx[EXC_CTX_SPSR]);
	print("loader image base %x (elr offset %x)\n", (uint64_t)(uintptr_t)&__ImageBase,
	    ctx[EXC_CTX_ELR] - (uint64_t)(uintptr_t)&__ImageBase);
	if (PLAT == &platform_annibale && screen_quiet) {
		/*
		 * Preserve the fault for USB retrieval; a new kernel needs a host-requested reboot.
		 * This branch is the fault state itself, so it records one before it starts serving.
		 * The staged text is assembled here, not written: compose_logs touches no storage.
		 * The serve window is bounded, so a host that never comes back cannot keep this CPU
		 * here for ever; when it runs out the fault stays recorded and the CPU ends masked.
		 */
		firmware_fault = 1;
		running_live = NULL;
		set_result("firmware-fault", (uint64_t)type, ctx[EXC_CTX_ELR]);
		compose_logs(NULL, 0);
		uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began = READ_SYSREG(CNTVCT_EL0);

		if (freq == 0) {
			/* Without a counter there is nothing to bound the service with: no round count
			 * stands in for the missing clock (its wall time would be a guess), so the fault
			 * is recorded and staged and this CPU goes straight to the reset attempt. */
			print("no counter frequency: the USB fault window cannot be bounded, not served\n");
		} else {
			uint64_t served = 0;

			while (READ_SYSREG(CNTVCT_EL0) - began <= FAULT_SERVE_SECONDS * freq) {
				usb_poll_command();
				served++;
			}
			print("USB fault service window closed after %d rounds: memory and devices stay held\n", served);
		}
	}
	if (kernel_resources_held || firmware_fault) {
		/* the same rule as reboot: no flush, no UEFI reset callback while the kernel may own
		 * the storage; a return keeps the fault recorded and ends this CPU, masked */
		int64_t status = psci_reset_attempt();

		print("PSCI SYSTEM_RESET returned %d: the fault stays recorded, memory and devices stay held\n",
		    (uint64_t)status);
		set_result("reset-failed", (uint64_t)status, 0);
	} else {
		/* nothing was handed over: the original cold-reset path, log flush included */
		flush_log();
		ST->rt->reset_system(0 /* EfiResetCold */, 0, 0, NULL);
	}
	__asm__ volatile ("msr daifset, #0xf");
	for (;;) {
	}
}
/* LC-EXC-END */

static void
install_exception_hook(void)
{
	static const efi_guid cpu_guid = EFI_CPU_ARCH_GUID;
	efi_cpu_arch *cpu;

	if (EFI_ERROR(BS->locate_protocol(&cpu_guid, NULL, (void **)&cpu))) {
		return;
	}
	for (int64_t type = 0; type <= 3; type += 3) { /* synchronous, SError */
		cpu->register_interrupt_handler(cpu, type, NULL);
		efi_status s = cpu->register_interrupt_handler(cpu, type, exception_handler);
		if (EFI_ERROR(s)) {
			print("exception hook %d: status %x\n", (uint64_t)type, s);
		}
	}
}

/* ------------------------------------------------------------------------ */
/* Payload                                                                  */

struct payload_info {
	const uint8_t *kernel;
	uint64_t kernel_size;
	const uint8_t *ramdisk;
	uint32_t ramdisk_size;
	const uint8_t *resident_image;
	uint64_t resident_image_size;
	const char *cmdline;
	uint64_t checkpoint;
	uint64_t forced_base;
	uint64_t max_mem;               /* "memsize": the window's largest size, if not MAX_MEM_SIZE */
	const char *identity;           /* "identity": which iPhone iOS is told it runs on (identities[]) */
	uint64_t resident_rd;           /* size of a root image the host put at the resident address */
	char rdfile_part[40];           /* a staged system image to read from a real GPT partition (k90-port) */
	uint64_t rdfile_size;
	uint64_t rdfile_off;            /* from the partition start; ~0 means aligned to its end */
	int resident_source;
	int usb_mode;
};

static uint64_t
parse_number(const char *c, unsigned base)
{
	uint64_t v = 0;
	for (; *c; c++) {
		uint64_t d = (*c >= '0' && *c <= '9') ? (uint64_t)(*c - '0') : (*c >= 'a' && *c <= 'f') ? (uint64_t)(*c - 'a' + 10) : 16;
		if (d >= base) {
			break;
		}
		v = v * base + d;
	}
	return v;
}

/*
 * Actual bytes the last normal (payload-area) download received. A transfer that ends
 * early or is cancelled writes this on the way out, so the header it left behind cannot
 * be parsed until a complete container replaces it; 0 means no such download this boot.
 */
static uint64_t payload_bytes;

static int
nul_within(const char *s, uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) {
		if (s[i] == 0) {
			return 1;
		}
	}
	return 0;
}

static int
parse_payload(struct payload_info *pi, int verbose)
{
	struct payload_header *ph = (struct payload_header *)PAYLOAD_BASE;
	int bad = 0, ended = 0;   /* ended: an all-zero record landed exactly at the body end */

	memset(pi, 0, sizeof(*pi));
	pi->cmdline = "";
	if (ph->magic != PAYLOAD_MAGIC) {
		print("no payload at %x (magic %x)\n", PAYLOAD_BASE, (uint64_t)ph->magic);
		return 0;
	}
	/*
	 * A magic match alone is not consumable: the declared body must fit inside the
	 * container bound (review U1), and once the loader has downloaded anything, the
	 * recorded real byte count must equal the declared file exactly: a smaller
	 * record marks a transfer that stopped on the way, a larger one leaves content
	 * past the declared end. Images preloaded by QEMU or the shim never went
	 * through a download, so the recorded-count gate only guards downloads.
	 */
	if (ph->size > PAYLOAD_CONTAINER_MAX - sizeof(struct payload_header)
	    || (payload_bytes != 0 && payload_bytes != sizeof(struct payload_header) + ph->size)) {
		print("payload size %x is not a container received in full (body bound %x)\n",
		      (uint64_t)ph->size, (uint64_t)(PAYLOAD_CONTAINER_MAX - sizeof(struct payload_header)));
		return 0;
	}
	const uint8_t *p = (const uint8_t *)(ph + 1), *pend = p + ph->size;
	while (p + sizeof(struct payload_entry) <= pend) {
		const struct payload_entry *e = (const struct payload_entry *)p;
		const char *text = (const char *)(p + sizeof(*e));
		uint64_t pad = ((uint64_t)e->size + 15) & ~15ull;

		if (e->name[0] == 0) {
			/*
			 * The body ends only at a record that is all zero for its whole 24
			 * bytes and whose last byte is the body's last byte: a partial tail,
			 * a nonzero terminator byte, or bytes past the terminator leave the
			 * consumer without proof of where the container stopped.
			 */
			const uint8_t *raw = (const uint8_t *)e;

			ended = p + sizeof(*e) == pend;
			for (unsigned z = 0; z < sizeof(*e); z++) {
				if (raw[z] != 0) {
					ended = 0;
				}
			}
			bad = !ended;
			break;
		}
		/* entry data stays inside the declared body and the name gets its NUL
		 * inside the 16 name bytes, or no consumer may read any of it */
		if (p + sizeof(*e) + pad > pend || !nul_within(e->name, sizeof(e->name))) {
			bad = 1;
			break;
		}
		if (verbose) {
			print("payload entry '%s' size %x\n", e->name, (uint64_t)e->size);
		}
		if (str_eq(e->name, "ramdisk")) {
			pi->ramdisk = p + sizeof(*e);             /* becomes /dev/md0, the root device */
			pi->ramdisk_size = e->size;
		} else if (str_eq(e->name, "kernel")) {
			pi->kernel = p + sizeof(*e);
			pi->kernel_size = e->size;
		} else if (str_eq(e->name, "cmdline")) {
			if (!nul_within(text, e->size)) {
				bad = 1;
				break;
			}
			pi->cmdline = text;
		} else if (str_eq(e->name, "physbase")) {
			if (!nul_within(text, e->size)) {
				bad = 1;
				break;
			}
			pi->forced_base = parse_number(text, 16); /* testing aid; must be free RAM */
		} else if (str_eq(e->name, "memsize")) {
			if (!nul_within(text, e->size)) {
				bad = 1;
				break;
			}
			pi->max_mem = parse_number(text, 16) & ~(BASE_ALIGN - 1);
			if (pi->max_mem > MAX_MEM_SIZE_LIMIT) {
				bad = 1;
				break;
			}
		} else if (str_eq(e->name, "identity")) {
			if (!nul_within(text, e->size)) {
				bad = 1;
				break;
			}
			pi->identity = text;
		} else if (str_eq(e->name, "rdres")) {
			if (!nul_within(text, e->size) || pi->resident_source) {
				bad = 1;
				break;
			}
			pi->resident_source = 1;
			pi->resident_rd = parse_number(text, 16); /* e.g. loaded there by QEMU; see RESIDENT_RD_OFFSET */
		} else if (str_eq(e->name, "checkpoint")) {
			if (!nul_within(text, e->size)) {
				bad = 1;
				break;
			}
			pi->checkpoint = parse_number(text, 10);  /* where the kernel should stop and come back */
		} else if (str_eq(e->name, "rdfile")) {
			if (!nul_within(text, e->size) || pi->resident_source) {
				bad = 1;
				break;
			}
			/*
			 * "<partition>:<bytes>[:<offset>|tail]": the resident root disk is staged on a
			 * real GPT partition instead of being left in RAM by the host (k90-port; the
			 * QEMU milestone preloads it into guest RAM, docs/analysis/rootfs-strategy.md).
			 */
			const char *q = text;
			unsigned n = 0;

			while (*q && *q != ':' && n < sizeof(pi->rdfile_part) - 1) {
				pi->rdfile_part[n++] = *q++;
			}
			pi->rdfile_part[n] = 0;
			if (!pi->rdfile_part[0] || *q != ':') {
				bad = 1;
				break;
			}
			pi->rdfile_size = parse_number(++q, 10);
			while (*q && *q != ':') {
				q++;
			}
			pi->rdfile_off = ~0ull;
			if (*q == ':' && !str_eq(++q, "tail")) {
				pi->rdfile_off = parse_number(q, 10);
			}
			if (pi->rdfile_size == 0) {
				bad = 1;
				break;
			}
			if (PLAT == &platform_annibale) {
				print("rdfile is disabled on annibale: mount the system volume from UFS\n");
				bad = 1;
				break;
			}
			pi->resident_source = 2;
			pi->resident_rd = pi->rdfile_size;    /* same delivery path as QEMU's rdres */
		} else if (str_eq(e->name, "rdimage")) {
			if (pi->resident_source || e->size == 0) {
				bad = 1;
				break;
			}
			pi->resident_source = 3;
			pi->resident_image = p + sizeof(*e);
			pi->resident_image_size = e->size;
			pi->resident_rd = e->size;
		} else if (str_eq(e->name, "usb")) {
			pi->usb_mode = 1;                         /* stay in the loader and take commands over USB */
		}
		p += sizeof(*e) + pad;
	}
	if (!bad && !ended) {
		bad = 1;   /* the entries ran to the body end with no terminator record */
	}
	if (bad) {
		print("payload container lost its entry bound, name NUL, or end terminator\n");
		memset(pi, 0, sizeof(*pi));
		pi->cmdline = "";
		return 0;
	}
	return 1;
}

/* ------------------------------------------------------------------------ */
/* NVRAM image                                                              */
/*                                                                          */
/* iBoot hands the kernel a copy of the NVRAM contents in CHRP format       */
/* (iokit/Kernel/IONVRAMCHRPHandler.cpp): the newest whole bank of the      */
/* banks at the start of darwin_nvram, which the kernel's AnnibaleNVRAM     */
/* writes back in turn. Without them, an image with a valid header and one  */
/* empty "common" partition, kept for the run only.                         */

#define NVRAM_BANKS 2u

/* The CHRP header checksum: signature, length and name, folded to 8 bits */
static uint8_t
nvram_chrp_sum(const uint8_t *h)
{
	uint16_t sum = h[0];

	for (int i = 2; i < 16; i++) {
		sum += h[i];
	}
	while (sum > 0xff) {
		sum = (sum & 0xff) + (sum >> 8);
	}
	return (uint8_t)sum;
}

static void
nvram_chrp_header(uint8_t *h, uint8_t sig, uint32_t bytes, const char *name)
{
	uint16_t blocks = (uint16_t)(bytes / 16);

	memset(h, 0, 16);
	h[0] = sig;
	h[2] = (uint8_t)blocks;
	h[3] = (uint8_t)(blocks >> 8);
	memcpy(h + 4, name, str_len(name));
	h[1] = nvram_chrp_sum(h);
}

/* Adler-32 over everything after the checksum field itself (from the generation on) */
static uint32_t
nvram_adler(const uint8_t *image)
{
	uint32_t lo = 1, hi = 0;

	for (uint32_t i = 20; i < NVRAM_BANK_SIZE; i++) {
		lo = (lo + image[i]) % 65521;
		hi = (hi + lo) % 65521;
	}
	return (hi << 16) | lo;
}

static void
build_nvram_image(uint8_t *image)
{
	uint32_t generation = 1, adler;

	memset(image, 0, NVRAM_BANK_SIZE);
	nvram_chrp_header(image, 0x5a, 0x20, "nvram");                           /* Apple header: 32 bytes */
	nvram_chrp_header(image + 0x20, 0x70, NVRAM_BANK_SIZE - 0x20, "common"); /* the rest: common partition */
	memcpy(image + 20, &generation, 4);
	adler = nvram_adler(image);
	memcpy(image + 16, &adler, 4);
}

/* A whole bank: the Apple header (signature, "nvram", its checksum) and the Adler-32 of the rest. */
static int
nvram_bank_whole(const uint8_t *bank, uint32_t *generation)
{
	uint32_t adler;

	if (bank[0] != 0x5a || memcmp(bank + 4, "nvram", 5) != 0 || bank[1] != nvram_chrp_sum(bank)) {
		return 0;
	}
	memcpy(&adler, bank + 16, 4);
	memcpy(generation, bank + 20, 4);
	return adler == nvram_adler(bank);
}

/*
 * The image for the kernel into image: returns the bank it was read from and sets *banks to the
 * number of banks for nvram-bank-count -- 1 without darwin_nvram, which tells the kernel to leave
 * the partition alone (AnnibaleNVRAM.cpp).
 */
static uint32_t
nvram_load(uint8_t *image, uint32_t *banks)
{
	int part = block_darwin_nvram_part;
	uint32_t best = 0, best_gen = 0, found = 0;
	uint64_t bs = part >= 0 ? block_shared.part[part].block_size : 0;
	efi_block_io *bio = part >= 0 ? block_bios[part] : NULL;

	build_nvram_image(image);
	*banks = 1;
	if (!block_enabled || bio == NULL || bs == 0 || NVRAM_BANK_SIZE % bs != 0 || !hc_list_is_uefis() ||
	    block_shared.part[part].blocks * bs < NVRAM_BANKS * NVRAM_BANK_SIZE) {
		print("nvram: no darwin_nvram: an empty image, for this run only\n");
		return 0;
	}
	*banks = NVRAM_BANKS;
	for (uint32_t b = 0; b < NVRAM_BANKS; b++) {
		uint32_t gen = 0;
		efi_status s = bio->read_blocks(bio, bio->media->media_id, (uint64_t)b * NVRAM_BANK_SIZE / bs,
		    NVRAM_BANK_SIZE, block_buffer);

		flush_dcache((uint64_t)(uintptr_t)block_buffer, (uint64_t)(uintptr_t)block_buffer + NVRAM_BANK_SIZE);
		if (EFI_ERROR(s) || !nvram_bank_whole(block_buffer, &gen)) {
			print("nvram: bank %d: %s\n", (uint64_t)b, EFI_ERROR(s) ? "not read" : "not a whole bank");
			continue;
		}
		print("nvram: bank %d: generation %d\n", (uint64_t)b, (uint64_t)gen);
		if (!found || gen > best_gen) {
			memcpy(image, block_buffer, NVRAM_BANK_SIZE);
			best = b;
			best_gen = gen;
			found = 1;
		}
	}
	if (!found) {
		print("nvram: darwin_nvram has no whole bank yet: an empty image\n");
	}
	return best;
}

#define NVRAM_FASTBOOT_AT    (NVRAM_BANKS * NVRAM_BANK_SIZE)
#define NVRAM_FASTBOOT_MAGIC 0x31545341464e4e41ULL /* "ANNFAST1" */
#define SPLASH_REGION_BYTES  0x2b00000ULL

/*
 * One-shot Fastboot entry marker in the block after the two CHRP NVRAM banks
 * ([0x4000, 0x5000) of darwin_nvram, well below the panic log at 16 MiB).
 * Written only when no kernel is live, held or faulted and UEFI owns the UFS
 * transfer list; consumed and cleared once before the boot menu runs.
 */
static int
nvram_fastboot_set(void)
{
	int part = block_darwin_nvram_part;
	uint64_t bs = part >= 0 ? block_shared.part[part].block_size : 0;
	efi_block_io *bio = part >= 0 ? block_bios[part] : NULL;
	uint64_t magic = NVRAM_FASTBOOT_MAGIC;

	if (running_live != NULL || kernel_resources_held || firmware_fault || !block_enabled ||
	    bio == NULL || bio->media == NULL || bio->media->read_only || bs != 4096 ||
	    !hc_list_is_uefis() || block_shared.part[part].blocks * bs < NVRAM_FASTBOOT_AT + bs) {
		return 0;
	}
	memset(block_buffer, 0, bs);
	memcpy(block_buffer, &magic, sizeof(magic));
	if (EFI_ERROR(bio->write_blocks(bio, bio->media->media_id, NVRAM_FASTBOOT_AT / bs, bs, block_buffer))) {
		return 0;
	}
	if (bio->flush_blocks != NULL) {
		(void)bio->flush_blocks(bio);
	}
	return 1;
}

static int
nvram_fastboot_consume(void)
{
	int part = block_darwin_nvram_part;
	uint64_t bs = part >= 0 ? block_shared.part[part].block_size : 0;
	efi_block_io *bio = part >= 0 ? block_bios[part] : NULL;
	uint64_t magic = 0;

	if (running_live != NULL || kernel_resources_held || firmware_fault || !block_enabled ||
	    bio == NULL || bio->media == NULL || bs != 4096 || !hc_list_is_uefis() ||
	    block_shared.part[part].blocks * bs < NVRAM_FASTBOOT_AT + bs) {
		return 0;
	}
	if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, NVRAM_FASTBOOT_AT / bs, bs, block_buffer))) {
		return 0;
	}
	flush_dcache((uint64_t)(uintptr_t)block_buffer, (uint64_t)(uintptr_t)block_buffer + bs);
	memcpy(&magic, block_buffer, sizeof(magic));
	if (magic != NVRAM_FASTBOOT_MAGIC) {
		return 0;
	}
	if (!bio->media->read_only) {
		memset(block_buffer, 0, bs);
		(void)bio->write_blocks(bio, bio->media->media_id, NVRAM_FASTBOOT_AT / bs, bs, block_buffer);
		if (bio->flush_blocks != NULL) {
			(void)bio->flush_blocks(bio);
		}
	}
	print("nvram: consumed one-shot Fastboot marker\n");
	return 1;
}

static void
screenshot_info(const struct kernel_live *live, uint64_t fb_base,
    uint32_t def_w, uint32_t def_h, uint32_t def_stride,
    uint32_t *w_out, uint32_t *h_out, uint32_t *stride_out, uint32_t *fmt_out)
{
	*w_out = def_w;
	*h_out = def_h;
	*stride_out = def_stride;
	*fmt_out = 0x42475241u; /* 'BGRA' */
	if (fb_base == 0 || live == NULL || live->magic2 != KERNEL_LIVE_MAGIC2 ||
	    live->magic3 != KERNEL_LIVE_MAGIC3 || live->magic4 != KERNEL_LIVE_MAGIC4 ||
	    live->magic5 != KERNEL_LIVE_MAGIC5 || live->magic6 != KERNEL_LIVE_MAGIC6) {
		return;
	}
	flush_dcache((uint64_t)(uintptr_t)&live->scanout_pa,
	    (uint64_t)(uintptr_t)(&live->scanout_format + 1));
	uint64_t pa = *(const volatile uint64_t *)&live->scanout_pa;
	uint32_t w = *(const volatile uint32_t *)&live->scanout_width;
	uint32_t h = *(const volatile uint32_t *)&live->scanout_height;
	uint32_t stride = *(const volatile uint32_t *)&live->scanout_stride;
	uint32_t fmt = *(const volatile uint32_t *)&live->scanout_format;

	if (w == 0 || h == 0 || w > 4096u || h > 4096u || (stride & 3u) != 0 || stride < w * 4u) {
		return;
	}
	uint64_t bytes = (uint64_t)stride * (uint64_t)h;
	if (bytes > SPLASH_REGION_BYTES || pa < fb_base || (pa & 0xfffULL) != 0 ||
	    pa - fb_base > SPLASH_REGION_BYTES - bytes) {
		return;
	}
	if (fmt != 0 && fmt != 0x42475241u && fmt != 0x6c313072u) {
		return;
	}
	*w_out = w;
	*h_out = h;
	*stride_out = stride;
	*fmt_out = fmt != 0 ? fmt : 0x42475241u;
}

static uint64_t
screenshot_base(const struct kernel_live *live, uint64_t fb_base, uint64_t fb_bytes)
{
	uint64_t pa = fb_base;

	if (fb_base == 0 || fb_bytes == 0 || fb_bytes > SPLASH_REGION_BYTES) {
		return fb_base;
	}
	if (live != NULL && live->magic2 == KERNEL_LIVE_MAGIC2 && live->magic3 == KERNEL_LIVE_MAGIC3 &&
	    live->magic4 == KERNEL_LIVE_MAGIC4 && live->magic5 == KERNEL_LIVE_MAGIC5) {
		uint64_t candidate;

		flush_dcache((uint64_t)(uintptr_t)&live->scanout_pa,
		    (uint64_t)(uintptr_t)&live->scanout_pa + sizeof(live->scanout_pa));
		candidate = *(const volatile uint64_t *)&live->scanout_pa;
		if (candidate >= fb_base && (candidate & 0xfffULL) == 0 &&
		    candidate - fb_base <= SPLASH_REGION_BYTES - fb_bytes) {
			pa = candidate;
		}
	}
	flush_dcache(pa, pa + fb_bytes);
	return pa;
}

static uint64_t
screenshot_stage(const struct kernel_live *live, uint64_t fb_base,
    uint32_t def_w, uint32_t def_h, uint32_t def_stride, uint64_t *bytes_out)
{
	uint32_t w, h, stride, fmt;

	screenshot_info(live, fb_base, def_w, def_h, def_stride, &w, &h, &stride, &fmt);
	*bytes_out = (uint64_t)stride * (uint64_t)h;
	return screenshot_base(live, fb_base, *bytes_out);
}
