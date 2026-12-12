/* Bounded CX-only experiment. No GMU firmware, SMMU context or GPU DMA.
 * Only take a domain that firmware left collapsed with both branch votes clear.
 * Mark ownership before the first write, including panic/early-return cases.
 */
static bool songyuan_gpu_power_owned;
static uint32_t songyuan_gpu_saved_gdscr;
static uint32_t songyuan_saved_ahb, songyuan_saved_smmu, songyuan_saved_pll;
static bool songyuan_gpu_service_stop(void);

bool
songyuan_gpu_return_safe(void)
{
	/* This stage must finish its rollback before returning to loader memory. */
	if (gen8_kept && !songyuan_gpu_service_stop()) return false;
	return !songyuan_gpu_power_owned && !gmu_smmu.active && !gpu_smmu.active;
}

/* Called only after other CPUs are stopped on loader return, or under GPU lock. */
static bool
songyuan_gpu_service_stop(void)
{
	gen8_kept = false;
	if (!gmu_oob_set()) { annibale_tl("songyuan GPU: stop failed: OOB acknowledge\n"); return false; }
	gw(G8_CP_SQE_CNTL, 0u); gw(GBIF_HALT, 3u);
	bool halted = false;
	(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 3u, 3u, 10000, &halted);
	if (!halted) { annibale_tl("songyuan GPU: stop failed: GBIF halt acknowledge\n"); return false; }
	if (!smmu_ctx_down(&gpu_smmu)) { annibale_tl("songyuan GPU: stop failed: GPU SMMU shutdown\n"); return false; }
	gen8_core_up = false; gw(GBIF_HALT, 0u); gmu_oob_clear();
	uint32_t slumber[3] = {0,0,0};
	bool ack = hfi_send(HFI_H2F_MSG_PREPARE_SLUMBER,slumber,3,true), off = false;
	(void)g8_poll(gen8_gmu,GMU_REG(GMU_PWR_CLK_STATUS),3u,3u,100000,&off);
	if (!off) { annibale_tl("songyuan GPU: stop failed: GMU slumber ack=%u\n",ack); return false; }
	gmu_wr(GMU_CM3_SYSRESET,1); gmu_wr(GMU_HFI_CTRL_INIT,0);
	if (gmu_rd(GMU_CM3_SYSRESET)!=1) { annibale_tl("songyuan GPU: stop failed: CM3 reset readback\n"); return false; }
	if (!smmu_ctx_down(&gmu_smmu)) { annibale_tl("songyuan GPU: stop failed: GMU SMMU shutdown\n"); return false; }
	gen8_gmu_up = false;
	g8_wr(gen8_gpucc,GPUCC_SMMU_VOTE,(g8_rd(gen8_gpucc,GPUCC_SMMU_VOTE)&~1u)|(songyuan_saved_smmu&1u));
	g8_wr(gen8_gpucc,GPUCC_AHB,(g8_rd(gen8_gpucc,GPUCC_AHB)&~1u)|(songyuan_saved_ahb&1u));
	uint32_t mask=(1u<<15)|(1u<<16);
	g8_wr(gen8_gcc52,GCC_GPLL0_VOTE&0xfffu,(g8_rd(gen8_gcc52,GCC_GPLL0_VOTE&0xfffu)&~mask)|(songyuan_saved_pll&mask));
	g8_wr(gen8_gpucc,GPUCC_CX_GDSCR,(g8_rd(gen8_gpucc,GPUCC_CX_GDSCR)&~1u)|(songyuan_gpu_saved_gdscr&1u));
	(void)g8_poll(gen8_gpucc,GPUCC_CX_GDS_HW,GDSCR_PWR_ON,0,50000,&off);
	bool restored=off && ((g8_rd(gen8_gpucc,GPUCC_AHB)&1u)==(songyuan_saved_ahb&1u)) &&
	    ((g8_rd(gen8_gpucc,GPUCC_SMMU_VOTE)&1u)==(songyuan_saved_smmu&1u));
	if (restored) songyuan_gpu_power_owned=false;
	annibale_tl("songyuan GPU: service stop %s (slumber_ack=%u)\n",restored?"PASS":"FAIL",ack);
	return restored;
}

/* First prove the inherited authenticated GPU can execute non-secure commands.
 * No PAS failure is accepted as evidence and no protected ZAP carveout is written.
 */
static bool
songyuan_gpu_nonsecure_probe(void)
{
	if (!gmu_oob_set()) return false;
	ring_put(pkt7(0x66, 1)); ring_put(0u);
	ring_put(pkt7(0x3d, 3));
	ring_put((uint32_t)(gpu_bufs[2].iova + 4u)); ring_put(0u); ring_put(0x5ec0ff00u);
	ring_put(pkt7(0x12, 0)); ring_kick(true);
	bool idle = ring_idle(1000, true);
	g8_cache_sync(gpu_bufs[2].va, 64);
	uint32_t value = ((const volatile uint32_t *)gpu_bufs[2].va)[1];
	bool passed = idle && value == 0x5ec0ff00u;
	annibale_tl("songyuan GPU: nonsecure CP memory %s word=%08x\n", passed ? "PASS" : "FAIL", value);
	gmu_oob_clear(); return passed;
}

static bool
songyuan_gpu_power_probe(unsigned stage)
{
	uint32_t g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	uint32_t hw = g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW);
	uint32_t pll_saved = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
	uint32_t ahb = g8_rd(gen8_gpucc, GPUCC_AHB);
	uint32_t smmu = g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE);
	if ((g & GDSCR_PWR_ON) || (hw & GDSCR_PWR_ON) ||
	    !(g & GDSCR_SW_COLLAPSE) || ((ahb | smmu) & CBCR_CLK_ENABLE)) {
		annibale_tl("songyuan GPU: L2 refused inherited power/branch ownership\n");
		return false;
	}
	songyuan_gpu_saved_gdscr = g;
	songyuan_saved_ahb=ahb; songyuan_saved_smmu=smmu; songyuan_saved_pll=pll_saved;
	songyuan_gpu_power_owned = true;
	__asm__ volatile ("dsb sy" ::: "memory");
	g8_wr(gen8_gpucc, GPUCC_CX_GDSCR, g & ~GDSCR_SW_COLLAPSE);
	bool on = false, off = false;
	hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON,
	    GDSCR_PWR_ON, 50000, &on);
	annibale_tl("songyuan GPU: L2 CX power-on %s gdscr=%08x hw=%08x\n",
	    on ? "PASS" : "FAIL", g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), hw);
	bool branches = true;
	if (on && stage >= 3) {
		/* The masters stay untouched: no reset release, firmware or translation. */
		branches = gen8_branch_on(GPUCC_AHB, "probe AHB") &&
		    gen8_branch_on(GPUCC_SMMU_VOTE, "probe SMMU");
		if (branches) {
			vm_offset_t gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
			vm_offset_t sm = ml_io_map(gen8_smmu_pa, SMMU_SIZE);
			branches = gmu && sm;
			if (branches) {
				annibale_tl("songyuan GPU: register probe GMU reset=%08x version=%08x SMMU id0=%08x id1=%08x id2=%08x\n",
				    g8_rd(gmu, GMU_REG(GMU_CM3_SYSRESET)), g8_rd(gmu, GMU_REG(GMU_CORE_FW_VERSION)),
				    g8_rd(sm, SMMU_ID0), g8_rd(sm, SMMU_ID1), g8_rd(sm, SMMU_ID2));
			}
		}
		if (branches && stage == 4) {
			/* CM3 must remain held throughout context programming. */
			vm_offset_t gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
			branches = gmu && g8_rd(gmu, GMU_REG(GMU_CM3_SYSRESET)) == 1;
			if (branches) {
				static struct gen8_buf probe = { "translation-probe", 0x60000000u,
				    0x1000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 };
				branches = gen8_alloc_bufs("probe", &probe, 1) &&
				    smmu_ctx_up("probe", &gmu_smmu, &probe, 1, GMU_BANK,
				    GMU_ASID, GMU_SLOT, GMU_SID, GMU_TABLE_PAGES, 32);
				if (branches) {
					uint64_t translated = smmu_translate(&gmu_smmu, probe.iova);
					branches = translated == probe.pa;
					annibale_tl("songyuan GPU: SMMU page-table walk %s iova=%#llx pa=%#llx got=%#llx (not DMA)\n",
					    branches ? "PASS" : "FAIL", probe.iova, probe.pa, translated);
				}
				if (gmu_smmu.id0 & (1u << 26))
					annibale_tl("songyuan GPU: ATOSNS=1; no hardware translation proof claimed\n");

				bool down = smmu_ctx_down(&gmu_smmu);
				annibale_tl("songyuan GPU: SMMU context shutdown %s\n", down ? "PASS" : "FAIL");
				if (!down) return false; /* Keep clock/power/memory owned. */
				branches = branches && down;
			}
		}

		if (branches && stage >= 10) branches = gen8_level3();
		if (branches && stage >= 5) {
			gen8_gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
			branches = gen8_gmu && gmu_rd(GMU_CM3_SYSRESET) == 1;
			if (branches) {
				branches = gen8_level4();
				uint64_t length = 0;
				const uint8_t *firmware = hakios_image_file("fw", "gen80200_gmu.bin", &length, NULL);
				if (branches) branches = firmware && length == 112570 && gmu_fw_load(firmware, length);
				annibale_tl("songyuan GPU: GMU firmware load under reset %s\n", branches ? "PASS" : "FAIL");
				if (branches && stage >= 6) {
					branches = gen8_level5();
					annibale_tl("songyuan GPU: GMU boot/HFI %s\n", branches ? "PASS" : "FAIL");
					if (branches && stage >= 7) {
						branches = gen8_level6() && gen8_level7();
						annibale_tl("songyuan GPU: HFI perf/BW/start %s\n", branches ? "PASS" : "FAIL");
						if (branches && stage >= 8) {
							branches = gen8_level8();
							annibale_tl("songyuan GPU: GX power %s\n", branches ? "PASS" : "FAIL");
						}

						if (branches && stage >= 9) {
							branches = gen8_level9();
							annibale_tl("songyuan GPU: GPU SQE/context %s\n", branches ? "PASS" : "FAIL");
						}
						if (branches && stage >= 10) {
							branches = gen8_level10();
							annibale_tl("songyuan GPU: CP memory self-test %s\n", branches ? "PASS" : "FAIL");
							if (branches && stage >= 11) branches = gen8_zap_load_auth() && songyuan_gpu_nonsecure_probe();
							if (branches && stage >= 12) branches = gen8_level12();
							if (branches && stage >= 13) branches = gen8_level13();

							if (branches && stage == 14) {
								if (!gmu_oob_set()) return false;
								gen8_hw_init_rest(); gmu_oob_clear();
								branches = gen8_level13();
								if (branches) {
									gen8_va_free[0].start=GEN8_VA_START; gen8_va_free[0].size=GEN8_VA_SIZE;
									gen8_va_free_count=1; gen8_va_holes_max=1;
									bzero((void *)gpu_bufs[2].va,0x800); g8_cache_sync(gpu_bufs[2].va,0x800);
									gen8_fence=0; gen8_timed=0; gen8_need_ctx_reset=true; gen8_kept=true;
									if (AnnibaleGPUStart()) {
										annibale_tl("songyuan GPU: AnnibaleGPU READY (single context, fixed OPP)\n");
										return true;
									}
									(void)songyuan_gpu_service_stop(); return false;
								}
							}

							if (!gmu_oob_set()) return false;
							gw(G8_CP_SQE_CNTL, 0u);
							gw(GBIF_HALT, 3u);
							bool halted = false;
							(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 3u, 3u, 10000, &halted);
							annibale_tl("songyuan GPU: CP bus halt %s\n", halted ? "PASS" : "FAIL");
							if (!halted) return false;
							gen8_core_up = false;
						}
						if (stage >= 9) {
							bool detached = smmu_ctx_down(&gpu_smmu);
							annibale_tl("songyuan GPU: GPU context detach %s\n", detached ? "PASS" : "FAIL");
							if (!detached) return false;
						}
						if (stage >= 10) {
							gw(GBIF_HALT, 0u);
							gmu_oob_clear();
						}

						uint32_t slumber[3] = {0, 0, 0};
						bool slept = hfi_send(HFI_H2F_MSG_PREPARE_SLUMBER, slumber, 3, true);
						annibale_tl("songyuan GPU: HFI slumber %s\n", slept ? "ACK" : "NO ACK");
						branches = branches && slept;
						if (stage >= 8) {
							bool off = false;
							uint32_t power = g8_poll(gen8_gmu, GMU_REG(GMU_PWR_CLK_STATUS), 3u, 3u, 100000, &off);
							annibale_tl("songyuan GPU: GX shutdown %s status=%08x\n", off ? "PASS" : "FAIL", power);
							if (!off) return false;
						}

					}

					/* Stop the only enabled master before detaching its translation. */
					gmu_wr(GMU_CM3_SYSRESET, 1u);
					gmu_wr(GMU_HFI_CTRL_INIT, 0u);
					__asm__ volatile ("dsb sy" ::: "memory");
					if (gmu_rd(GMU_CM3_SYSRESET) != 1u) return false;
					gen8_gmu_up = false;
				}
				bool down = smmu_ctx_down(&gmu_smmu);
				annibale_tl("songyuan GPU: GMU memory detach %s\n", down ? "PASS" : "FAIL");
				if (!down) return false;
				branches = branches && down;
			}
		}

		/* Restore only our enable bits, preserving hardware status fields. */
		g8_wr(gen8_gpucc, GPUCC_SMMU_VOTE,
		    (g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE) & ~CBCR_CLK_ENABLE) | (smmu & CBCR_CLK_ENABLE));
		g8_wr(gen8_gpucc, GPUCC_AHB,
		    (g8_rd(gen8_gpucc, GPUCC_AHB) & ~CBCR_CLK_ENABLE) | (ahb & CBCR_CLK_ENABLE));
	}
	if (stage >= 10) {
		uint32_t now_pll = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
		g8_wr(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu,
		    (now_pll & ~((1u << 15) | (1u << 16))) | (pll_saved & ((1u << 15) | (1u << 16))));
	}
	/* Restore only the collapse bit we changed. */
	uint32_t now = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	g8_wr(gen8_gpucc, GPUCC_CX_GDSCR,
	    (now & ~GDSCR_SW_COLLAPSE) | (songyuan_gpu_saved_gdscr & GDSCR_SW_COLLAPSE));
	hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON, 0, 50000, &off);
	bool restored = off &&
	    ((g8_rd(gen8_gpucc, GPUCC_CX_GDSCR) & GDSCR_SW_COLLAPSE) ==
	    (songyuan_gpu_saved_gdscr & GDSCR_SW_COLLAPSE)) &&
	    ((g8_rd(gen8_gpucc, GPUCC_AHB) & CBCR_CLK_ENABLE) == (ahb & CBCR_CLK_ENABLE)) &&
	    ((g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE) & CBCR_CLK_ENABLE) == (smmu & CBCR_CLK_ENABLE));
	__asm__ volatile ("dsb sy" ::: "memory");
	if (restored) songyuan_gpu_power_owned = false;
	annibale_tl("songyuan GPU: L2 rollback %s hw=%08x; resources restored\n",
	    restored ? "PASS" : "FAIL (loader resources held)", hw);
	return on && branches && restored;
}
