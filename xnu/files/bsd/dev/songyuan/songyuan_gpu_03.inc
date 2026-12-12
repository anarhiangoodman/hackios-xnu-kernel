void
hakios_gen8_quiesce(void)
{
	if (!gen8_cx_up) {
		return;
	}
	if (gen8_core_up && gen8_gpu && gen8_gmu && !(gmu_rd(GMU_PWR_CLK_STATUS) & 3u)) {
		gw(GBIF_HALT, 3u);
		gw(G8_RBBM_GBIF_HALT, 1u);
		gw(G8_CP_SQE_CNTL, 0u);
		gen8_core_up = false;
	}
	if (gen8_gmu_up && gen8_gmu) {
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gen8_gmu_up = false;
	}
	smmu_ctx_down(&gpu_smmu);
	smmu_ctx_down(&gmu_smmu);
}

void
hakios_gen8_gpu_stop(void)
{
	if (!gen8_kept) {
		return;
	}
	gen8_kept = false;
	uint32_t waited = 0;
	while (!hakios_gen8_done(gen8_fence) && waited < 5000) {
		delay(100);
		waited++;
	}
	annibale_tl("adreno-gen8: stopping GPU (%s after %u us)\n",
	    hakios_gen8_done(gen8_fence) ? "idle" : "busy", waited * 100u);
	gen8_block_stop();
}

void
hakios_gen8_stop(void)
{
	if (gen8_kept) {
		HakiosGPUStop();
	}
}

void
hakios_gen8_minute(void)
{
	if (!gen8_kept) {
		return;
	}
	uint32_t fsr = g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x58u);
	if (fsr & 0xc00001feu) {
		annibale_tl("adreno-gen8: SMMU fault fsr=%08x far=%08x%08x fsynr0=%08x\n", fsr,
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x64u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x60u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x68u));
		g8_wr(gen8_smmu_va, gpu_smmu.cb + 0x58u, fsr);
		gen8_faults++;
	}
}

uint32_t
hakios_gen8_core_mhz(void)
{
	if (!gen8_kept || gen8_cur_perf == 0 || gen8_cur_perf >= NGPU_OPP) {
		return 0;
	}
	return gen8_gpu_opps[gen8_cur_perf - 1].hz / 1000000u;
}

/* ---- HakiosGPU backend (BoardGPU.cpp contract) -------------------------------------------------------- */

bool
hakios_gen8_ready(void)
{
	return gen8_kept;
}

bool
hakios_gen8_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01:                              /* GPU_ID */
	case 0x08:                              /* PP_PGTABLE */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
		*value = 0;
		return true;
	case 0x02:                              /* GMEM_SIZE (18 MiB) */
		*value = GEN8_GMEM_BYTES;
		return true;
	case 0x03:                              /* CHIP_ID (0x44050a31 | speed_bin << 32) */
		*value = (uint64_t)gen8_chip_id | ((uint64_t)gen8_speed_bin << 32);
		return true;
	case 0x04:                              /* MAX_FREQ (1200 MHz) */
		*value = gen8_gpu_opps[NGPU_OPP - 2].hz;
		return true;
	case 0x05:                              /* TIMESTAMP */
		if (gen8_kept && gen8_gpu) {
			uint32_t hi = gr(G8_CP_ALWAYS_ON_COUNTER + 1u);
			uint32_t lo = gr(G8_CP_ALWAYS_ON_COUNTER);
			uint32_t hi2 = gr(G8_CP_ALWAYS_ON_COUNTER + 1u);
			if (hi2 != hi) {
				lo = gr(G8_CP_ALWAYS_ON_COUNTER);
			}
			*value = ((uint64_t)hi2 << 32) | lo;
		} else {
			*value = mach_absolute_time();
		}
		return true;
	case 0x06:                              /* GMEM_BASE (64 MiB on A840) */
		*value = GEN8_GMEM_BASE;
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x09:                              /* FAULTS */
		*value = gen8_faults;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = 16;
		return true;
	case 0x12:                              /* UBWC_SWIZZLE (levels 2 & 3) */
		*value = 6;
		return true;
	case 0x13:                              /* MACROTILE_MODE */
		*value = 1;
		return true;
	case 0x0e:                              /* VA_START */
	case 0x0f:                              /* VA_SIZE */
		if (gpu_va == 0) {
			return false;
		}
		*value = (which == 0x0e) ? GEN8_VA_START : GEN8_VA_SIZE;
		return true;
	default:
		return false;
	}
}

static uint64_t
gen8_va_span(uint64_t size)
{
	uint64_t rounded = (size + GEN8_VA_GRANULE - 1ull) & ~(GEN8_VA_GRANULE - 1ull);
	return gpu_va >= 2 ? (rounded + GEN8_VA_GRANULE) : rounded;
}

uint64_t
hakios_gen8_address(uint64_t size)
{
	if (size == 0 || size > UINT64_MAX - 2ull * GEN8_VA_GRANULE) {
		gen8_va_refused++;
		return 0;
	}
	size = gen8_va_span(size);
	for (unsigned i = 0; i < gen8_va_free_count; i++) {
		if (gen8_va_free[i].size >= size) {
			uint64_t addr = gen8_va_free[i].start;
			gen8_va_free[i].start += size;
			gen8_va_free[i].size -= size;
			if (gen8_va_free[i].size == 0) {
				memmove(&gen8_va_free[i], &gen8_va_free[i + 1],
				    (--gen8_va_free_count - i) * sizeof(gen8_va_free[0]));
			}
			gen8_va_used += size;
			gen8_va_live++;
			return addr;
		}
	}
	gen8_va_refused++;
	return 0;
}

void
hakios_gen8_address_free(uint64_t address, uint64_t size)
{
	unsigned at;
	size = gen8_va_span(size);
	for (at = 0; at < gen8_va_free_count && gen8_va_free[at].start < address; at++) {
	}
	if ((at > 0 && gen8_va_free[at - 1].start + gen8_va_free[at - 1].size > address) ||
	    (at < gen8_va_free_count && address + size > gen8_va_free[at].start)) {
		annibale_tl("adreno-gen8: double free of VA %#llx (%#llx)\n", address, size);
		return;
	}
	gen8_va_used -= size;
	gen8_va_live--;
	if (at > 0 && gen8_va_free[at - 1].start + gen8_va_free[at - 1].size == address) {
		gen8_va_free[at - 1].size += size;
		if (at < gen8_va_free_count && address + size == gen8_va_free[at].start) {
			gen8_va_free[at - 1].size += gen8_va_free[at].size;
			memmove(&gen8_va_free[at], &gen8_va_free[at + 1],
			    (--gen8_va_free_count - at) * sizeof(gen8_va_free[0]));
		}
	} else if (at < gen8_va_free_count && address + size == gen8_va_free[at].start) {
		gen8_va_free[at].start = address;
		gen8_va_free[at].size += size;
	} else if (gen8_va_free_count < sizeof(gen8_va_free) / sizeof(gen8_va_free[0])) {
		memmove(&gen8_va_free[at + 1], &gen8_va_free[at],
		    (gen8_va_free_count++ - at) * sizeof(gen8_va_free[0]));
		gen8_va_free[at].start = address;
		gen8_va_free[at].size = size;
	} else {
		gen8_va_lost += size;
	}
	if (gen8_va_free_count > gen8_va_holes_max) {
		gen8_va_holes_max = gen8_va_free_count;
	}
}

void
hakios_gen8_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < gen8_va_free_count; i++) {
		if (gen8_va_free[i].size > *largest) {
			*largest = gen8_va_free[i].size;
		}
	}
	*used = gen8_va_used;
	*live = gen8_va_live;
	*holes = gen8_va_free_count;
	*most = gen8_va_holes_max;
	*lost = gen8_va_lost;
	*refused = gen8_va_refused;
}

bool
hakios_gen8_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (!gpu_smmu.active) {
		return false;
	}
	uint64_t attr = smmu_leaf_attr(GEN8_PERM_R | (read_only ? 0u : GEN8_PERM_W));
	return smmu_map_4k(&gpu_smmu, address, phys, attr);
}

void
hakios_gen8_mapped(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

bool
hakios_gen8_unmap(uint64_t address, uint64_t size)
{
	if (!gpu_smmu.active) {
		return true;
	}
	for (uint64_t off = 0; off < size; off += 0x1000u) {
		(void)smmu_map_4k(&gpu_smmu, address + off, 0, 0);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	if (!gen8_kept) {
		return true;
	}
	if (!smmu_tlb_sync(&gpu_smmu, false)) {
		annibale_tl("adreno-gen8: SMMU TLB sync failed on unmap %#llx..%#llx\n", address, address + size);
		return false;
	}
	return true;
}

void
hakios_gen8_to_memory(void *start, uint64_t size)
{
	g8_cache_sync((vm_offset_t)start, size);
}

bool
hakios_gen8_done(uint32_t fence)
{
	if (fence == 0) {
		return true;
	}
	volatile uint32_t *mem = (volatile uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	g8_cache_sync((vm_offset_t)mem, 16);
	return (int32_t)(mem[1] - fence) >= 0;
}

uint32_t
hakios_gen8_last(void)
{
	return gen8_fence;
}

static void
gen8_collect_times(void)
{
	volatile uint64_t *times = (volatile uint64_t *)(gpu_bufs[2].va + GEN8_TIMES_OFF);
	volatile uint32_t *mem = (volatile uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	g8_cache_sync(gpu_bufs[2].va, 4096);
	uint32_t done = mem[1];
	if (done - gen8_timed > GEN8_TIMES_COUNT) {
		gen8_timed = done - GEN8_TIMES_COUNT;
	}
	while (gen8_timed != done) {
		uint32_t slot = ++gen8_timed % GEN8_TIMES_COUNT;
		if (gen8_timed != 0 && times[2u * slot + 1u] > times[2u * slot]) {
			static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };
			uint64_t ticks = times[2u * slot + 1u] - times[2u * slot];
			unsigned by = 0;
			if (gpu_log) {
				hakios_tl("tl: q %u took %llu from %llu\n", gen8_timed,
				    ticks * 10ull / 192ull, times[2u * slot] * 10ull / 192ull);
			}
			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			gen8_timed_by[by]++;
			gen8_ticks += ticks;
			gen8_timed_count++;
		}
	}
}

void
hakios_gen8_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	gen8_collect_times();
	*microseconds = gen8_ticks * 10ull / 192ull;
	*submissions = gen8_timed_count;
	memcpy(by, gen8_timed_by, sizeof(gen8_timed_by));
	bzero(gen8_timed_by, sizeof(gen8_timed_by));
	gen8_ticks = 0;
	gen8_timed_count = 0;
}

uint32_t
hakios_gen8_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	if (!gen8_kept || count == 0 || count > GEN8_RING_WORDS / 8u) {
		return 0;
	}
	const uint32_t wanted = 128u + 4u * count;
	uint32_t room = 0;
	for (unsigned i = 0; i < 20000; i++) {
		room = (gr(G8_CP_RB_RPTR) + GEN8_RING_WORDS - gen8_ring_wptr - 1u) % GEN8_RING_WORDS;
		if (room >= wanted) {
			break;
		}
		delay(100);
	}
	if (room < wanted) {
		return 0;
	}
	gen8_collect_times();

	/*
	 * Linux upstream a7xx_submit / a8xx_submit always executes userland IBs on BOTH (BR | BV = 3):
	 * Mesa 26.2.5 Gallium Freedreno A8xx begins IBs with CP_SET_MARKER (0x70e30001) and synchronizes
	 * BR and BV inside the IB; running BR-only (1) leaves BV idle and stalls BR at its first BV sync.
	 */
	uint32_t seq = gen8_submit_framed(addresses, words, count, 3u, gen8_need_ctx_reset, false);
	gen8_need_ctx_reset = false;

	/* Wake DCVS governor after an idle gap (>= 50 ms) */
	uint64_t now = mach_absolute_time(), gap = 0;
	if (gen8_last_submit_abs != 0) {
		absolutetime_to_nanoseconds(now - gen8_last_submit_abs, &gap);
		if (gap >= 50ull * NSEC_PER_MSEC) {
			__atomic_store_n(&gen8_dcvs_kick, 1, __ATOMIC_RELAXED);
			thread_wakeup(&gen8_dcvs_chan);
		}
	}
	gen8_last_submit_abs = now;
	return seq;
}

void
hakios_gen8_report(const char *why)
{
	if (!gen8_kept) {
		hakios_tl("adreno-gen8: %s: GPU already stopped\n", why);
		return;
	}
	g8_cache_sync(gpu_bufs[2].va, 0x200);
	const uint32_t *mem = (const uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	hakios_tl("adreno-gen8: %s: fence issued %u done %u bv %u; rptr %u bv_rptr %u wptr %u; "
	    "rbbm %08x int0 %08x cp_int %08x\n",
	    why, gen8_fence, mem[1], mem[3], gr(G8_CP_RB_RPTR), gr(G8_CP_RB_RPTR_BV), gen8_ring_wptr,
	    gr(G8_RBBM_STATUS), gr(G8_RBBM_INT_0_STATUS), gr(G8_CP_INTERRUPT_STATUS_GLOBAL));
	for (uint32_t pipe = PIPE_BR; pipe <= PIPE_BV; pipe++) {
		gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
		hakios_tl("adreno-gen8:   %s IB1 %08x%08x rem %u init %u; IB2 %08x%08x rem %u; fault %08x int %08x sqe %08x prot %08x\n",
		    pipe == PIPE_BR ? "BR" : "BV",
		    gr(G8_CP_IB1_BASE + 1), gr(G8_CP_IB1_BASE), gr(G8_CP_IB1_REM_SIZE), gr(G8_CP_IB1_INIT_SIZE),
		    gr(G8_CP_IB2_BASE + 1), gr(G8_CP_IB2_BASE), gr(G8_CP_IB2_REM_SIZE),
		    gr(G8_CP_HW_FAULT_STATUS_PIPE), gr(G8_CP_INTERRUPT_STATUS_PIPE), gr(G8_CP_SQE_STATUS_PIPE),
		    gr(G8_CP_PROTECT_STATUS_PIPE));
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	uint32_t fsr = g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x58u);
	if (fsr & 0xc00001feu) {
		hakios_tl("adreno-gen8:   SMMU fault fsr=%08x far=%08x%08x fsynr0=%08x\n", fsr,
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x64u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x60u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x68u));
		g8_wr(gen8_smmu_va, gpu_smmu.cb + 0x58u, fsr);
	}
	gen8_faults++;
}

bool
hakios_gen8_recover(void)
{
	/*
	 * On SM8850 (Adreno 840v2), asserting RBBM_SW_RESET_CMD and restarting CP after
	 * TrustZone has locked PAS 13 triggers a SoC-level reset. Report the fault cleanly
	 * via hakios_gen8_report() without resetting the host.
	 */
	if (!gen8_kept || !gen8_gpu_recover || gen8_recoveries >= GEN8_RECOVERIES_MAX) {
		return false;
	}
	gen8_recoveries++;
	annibale_tl("adreno-gen8: in-place CP reset unsupported after PAS 13 lock on SM8850 (attempt %u)\n", gen8_recoveries);
	return false;
}

/* ---- Main initialization entry point ------------------------------------------------------------------ */

void
hakios_gen8_init(void)
{
	uint32_t level = 0, gpu_arg = 0, keep = 0, ret_after = 0;


	if (!PE_parse_boot_argn("adreno", &level, sizeof(level))) {
		if (!(PE_parse_boot_argn("gpu", &gpu_arg, sizeof(gpu_arg)) && gpu_arg != 0)) {
			return;
		}
		level = 15;
		keep = 1;
	}
	if (level == 0) {
		return;
	}
	if (level > 14) {
		annibale_tl("songyuan GPU: DMA/service levels disabled pending handback validation\n");
		return;
	}
	(void)PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	(void)PE_parse_boot_argn("adreno_return", &ret_after, sizeof(ret_after));
	(void)PE_parse_boot_argn("gpu_exact", &gen8_gpu_exact, sizeof(gen8_gpu_exact));
	(void)PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));
	(void)PE_parse_boot_argn("gpu_recover", &gen8_gpu_recover, sizeof(gen8_gpu_recover));
	(void)PE_parse_boot_argn("gpu_va", &gpu_va, sizeof(gpu_va));

	annibale_tl("adreno-gen8: starting SM8850 Adreno 840v2 bring-up (target level %u, keep=%u)\n", level, keep);

	bool ok = gen8_level1();
	if (level >= 2 && level <= 14) {
		if (ok) ok = songyuan_gpu_power_probe(level);
		annibale_tl("songyuan GPU: L2 experiment %s\n", ok ? "PASSED" : "FAILED");
		if (level == 14 && gen8_kept) return;
		loader_return();
	}
	if (ok && level >= 2) ok = gen8_level2();
	if (ok && level >= 3) ok = gen8_level3();
	if (ok && level >= 4) ok = gen8_level4();
	if (ok && level >= 5) ok = gen8_level5();
	if (ok && level >= 6) ok = gen8_level6();
	if (ok && level >= 7) ok = gen8_level7();
	if (ok && level >= 8) ok = gen8_level8();
	if (ok && level >= 9) ok = gen8_level9();
	if (ok && level >= 10) ok = gen8_level10();
	if (ok && level >= 11) ok = gen8_level11();
	if (ok && level >= 12) ok = gen8_level12();
	if (ok && level >= 13) ok = gen8_level13();

	if (ok && level >= 14) {
		ok = gmu_oob_set();
		if (ok && level >= 15) {
			gen8_hw_init_rest();
		}
		if (ok) {
			/* L14 live dynamic map + translate + ml_phys_read_word + framed IB + unmap self-test */
			uint64_t dyn_pa = 0;
			vm_offset_t dyn_va = g8_contig(0x1000u, &dyn_pa);
			if (dyn_va && hakios_gen8_map(GEN8_VA_START, dyn_pa, false)) {
				hakios_gen8_mapped();
				uint32_t *ib = (uint32_t *)dyn_va;
				uint64_t target = gpu_bufs[2].iova + 0x28u;
				ib[0] = pkt7(0x3d, 3);
				ib[1] = (uint32_t)target;
				ib[2] = (uint32_t)(target >> 32);
				ib[3] = 0x1414cafeu;
				g8_cache_sync(dyn_va, 64);
				uint64_t tr = smmu_translate(&gpu_smmu, GEN8_VA_START);
				uint32_t w0 = tr ? ml_phys_read_word(tr) : 0;
				uint64_t ibva = GEN8_VA_START;
				uint32_t ibdw = 4u;
				uint32_t seq = gen8_submit_framed(&ibva, &ibdw, 1, 1u, false, false);
				bool done = false;
				for (unsigned t = 0; t < 10000; t++) {
					if (hakios_gen8_done(seq)) {
						done = true;
						break;
					}
					delay(100);
				}
				g8_cache_sync(gpu_bufs[2].va, 64);
				uint32_t got = ((const volatile uint32_t *)gpu_bufs[2].va)[10];
				gen8_kept = true;
				bool unm = hakios_gen8_unmap(GEN8_VA_START, 0x1000u);
				gen8_kept = false;
				annibale_tl("adreno-gen8: L14: dyn map %#llx->%#llx w0=%08x fence=%u done=%u word=%08x unmap=%u\n",
				    GEN8_VA_START, tr, w0, seq, done, got, unm);
				ok = done && got == 0x1414cafeu && unm;
			} else {
				annibale_tl("adreno-gen8: L14: dyn map failed\n");
				ok = false;
			}
		}
	}

	if (ok && level >= 14 && keep) {
		gen8_va_free[0].start = GEN8_VA_START;
		gen8_va_free[0].size = GEN8_VA_SIZE;
		gen8_va_free_count = 1;
		gen8_va_used = gen8_va_lost = 0;
		gen8_va_live = gen8_va_refused = 0;
		gen8_va_holes_max = 1;

		/* Zero scratch fence/timestamps (keep power-up list zeroed) */
		bzero((void *)gpu_bufs[2].va, 0x800);
		g8_cache_sync(gpu_bufs[2].va, 0x800);
		gen8_fence = 0;
		gen8_timed = 0;
		gen8_need_ctx_reset = true;
		gen8_kept = true;

		/* Start DCVS unless gpu_perf pinned a fixed OPP */
		uint32_t fixed = 0;
		if (!PE_parse_boot_argn("gpu_perf", &fixed, sizeof(fixed))) {
			__atomic_store_n(&gen8_dcvs_stop, 0, __ATOMIC_RELEASE);
			__atomic_store_n(&gen8_dcvs_running, 1, __ATOMIC_RELEASE);
			thread_t dcvs = NULL;
			if (kernel_thread_start(gen8_dcvs_thread, NULL, &dcvs) == KERN_SUCCESS) {
				thread_deallocate(dcvs);
			} else {
				__atomic_store_n(&gen8_dcvs_running, 0, __ATOMIC_RELEASE);
			}
		}

		annibale_tl("adreno-gen8: READY (chip %#x, GMEM %u MiB @ %#llx, VA %#llx+%#llx) -> starting HakiosGPU\n",
		    gen8_chip_id, GEN8_GMEM_BYTES >> 20, GEN8_GMEM_BASE, GEN8_VA_START, GEN8_VA_SIZE);
		if (!HakiosGPUStart()) {
			annibale_tl("songyuan GPU: service registration failed\n");
			hakios_gen8_gpu_stop();
		}
		return;
	}

	annibale_tl("adreno-gen8: bring-up %s at target level %u (not kept)\n", ok ? "PASSED" : "FAILED", level);
	if (level > 1) gen8_block_stop();
	if (ret_after) {
		annibale_tl("adreno-gen8: returning to loader (adreno_return=1)\n");
		loader_return();
	}
}
