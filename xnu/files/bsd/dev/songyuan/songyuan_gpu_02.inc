static bool
gen8_level1(void)
{
	gen8_gcc_pa = 0x00100000UL;
	gen8_gpu_pa = 0x03d00000UL;
	gen8_gmu_pa = 0x03d37000UL;
	gen8_gpucc_pa = 0x03d90000UL;
	gen8_cx_misc_pa = 0x03d9e000UL;
	gen8_rscc_pa = 0x03d50000UL;
	gen8_smmu_pa = 0x03da0000UL;
	gen8_qfprom_pa = 0UL;

	gen8_cmd_db_size = 0x20000U;
	gen8_cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(0x81c60000UL, gen8_cmd_db_size);
	gen8_gcc71 = ml_io_map(gen8_gcc_pa + (GCC_GPU_CFG_AHB & ~0xfffu), 0x1000);
	gen8_gcc52 = ml_io_map(gen8_gcc_pa + (GCC_GPLL0_VOTE & ~0xfffu), 0x1000);
	if (!gen8_cmd_db || !gen8_gcc71 || !gen8_gcc52) {
		annibale_tl("adreno-gen8: L1: failed to map cmd-db or GCC\n");
		return false;
	}

	/* Read speed-bin fuse (qfprom + 0x142, bits 3..11) */
	if (gen8_qfprom_pa) {
		vm_offset_t qf = ml_io_map(gen8_qfprom_pa, 0x1000);
		if (qf) {
			uint32_t w = g8_rd(qf, 0x140);
			uint32_t bin = (w >> 19) & 0x1ffu;      /* byte 0x142 bits 3..11 = word 0x140 bits 19..27 */
			if (bin != 0) {
				gen8_speed_bin = bin;
			}
			annibale_tl("adreno-gen8: L1: qfprom[0x140]=%08x speed_bin=%#x\n", w, gen8_speed_bin);
		}
	}

	uint32_t cfg_ahb = g8_rd(gen8_gcc71, GCC_GPU_CFG_AHB & 0xfffu);
	uint32_t gemnoc = g8_rd(gen8_gcc71, GCC_GEMNOC_GFX & 0xfffu);
	uint32_t gpll0 = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
	annibale_tl("adreno-gen8: L1: GCC cfg_ahb=%08x gemnoc=%08x gpll0=%08x\n", cfg_ahb, gemnoc, gpll0);
	/* L1 never takes a clock vote: reject a powered-down access path. */
	if (!(cfg_ahb & CBCR_CLK_ENABLE) || (cfg_ahb & CBCR_CLK_OFF)) {
		annibale_tl("songyuan GPU: L1 cfg AHB is off; GPUCC reads skipped, no clock votes changed\n");
		return false;
	}

	gen8_gpucc = ml_io_map(gen8_gpucc_pa, GPUCC_SIZE);
	if (!gen8_gpucc) {
		annibale_tl("adreno-gen8: L1: GPUCC not mapped\n");
		return false;
	}
	annibale_tl("adreno-gen8: L1: GPUCC cx_gdscr=%08x hw=%08x ahb=%08x cx_gmu=%08x smmu_vote=%08x\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW),
	    g8_rd(gen8_gpucc, GPUCC_AHB), g8_rd(gen8_gpucc, GPUCC_CX_GMU),
	    g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE));
	return true;
}

static void
gen8_cx_collapse(void)
{
	if (!gen8_gpucc) {
		return;
	}
	uint32_t g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	if (!(g & GDSCR_PWR_ON) && !(g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW) & GDSCR_PWR_ON)) {
		gen8_cx_up = false;
		return;
	}
	/* Clear our branch votes and collapse CX GDSC so GMU/SMMU power-cycle cleanly. */
	g8_wr(gen8_gpucc, GPUCC_SMMU_VOTE, g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE) & ~CBCR_CLK_ENABLE);
	g8_wr(gen8_gpucc, GPUCC_AHB, g8_rd(gen8_gpucc, GPUCC_AHB) & ~CBCR_CLK_ENABLE);
	g8_wr(gen8_gpucc, GPUCC_CX_GDSCR, g | GDSCR_SW_COLLAPSE);
	bool off = false;
	uint32_t hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON, 0, 50000, &off);
	annibale_tl("adreno-gen8: CX collapse: gdscr=%08x hw=%08x (%s)\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), hw, off ? "OFF" : "STILL ON");
	delay(2000);
	gen8_cx_up = !off;
}

static bool
gen8_level2(void)
{
	uint32_t g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	if ((g & GDSCR_PWR_ON) || (g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW) & GDSCR_PWR_ON)) {
		annibale_tl("adreno-gen8: L2: CX already on (%08x): resetting stale GMU/SMMU/RSCC and collapsing CX\n", g);
		if (!gen8_gmu) {
			gen8_gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
		}
		if (!gen8_smmu_va) {
			gen8_smmu_va = ml_io_map(gen8_smmu_pa, SMMU_SIZE);
		}
		if (gen8_branch_on(GPUCC_AHB, "gpu_cc_ahb") && gen8_gmu) {
			gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
			gmu_wr(GMU_CM3_SYSRESET, 1u);
			gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		}
		if (gen8_branch_on(GPUCC_SMMU_VOTE, "gpu_cc_smmu_vote") && gen8_smmu_va) {
			uint32_t id1 = g8_rd(gen8_smmu_va, SMMU_ID1);
			uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
			uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
			g8_wr(gen8_smmu_va, SMMU_S2CR(GMU_SLOT), SMMU_S2CR_FAULT);
			g8_wr(gen8_smmu_va, SMMU_SMR(GMU_SLOT), 0);
			g8_wr(gen8_smmu_va, SMMU_S2CR(GPU_SLOT), SMMU_S2CR_FAULT);
			g8_wr(gen8_smmu_va, SMMU_SMR(GPU_SLOT), 0);
			g8_wr(gen8_smmu_va, (uint32_t)((numpage + GMU_BANK) * page), 0);
			g8_wr(gen8_smmu_va, (uint32_t)((numpage + GPU_BANK) * page), 0);
		}
		gen8_cx_collapse();
		g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	}
	if (!(g & GDSCR_PWR_ON)) {
		bool ok = false;
		g8_wr(gen8_gpucc, GPUCC_CX_GDSCR, g & ~GDSCR_SW_COLLAPSE);
		uint32_t hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON, GDSCR_PWR_ON, 2000, &ok);
		if (!ok) {
			annibale_tl("adreno-gen8: L2: CX GDSC failed (gdscr=%08x hw=%08x)\n",
			    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), hw);
			return false;
		}
	}
	if (!gen8_branch_on(GPUCC_AHB, "gpu_cc_ahb") || !gen8_branch_on(GPUCC_SMMU_VOTE, "gpu_cc_smmu_vote")) {
		return false;
	}
	gen8_cx_up = true;
	annibale_tl("adreno-gen8: L2: CX powered on (gdscr=%08x ahb=%08x smmu=%08x)\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), g8_rd(gen8_gpucc, GPUCC_AHB), g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE));
	return true;
}

static bool
gen8_level3(void)
{
	uint32_t v = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
	g8_wr(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu, v | (1u << 15) | (1u << 16));
	delay(50);

	uint64_t ans = 0;
	int st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_CALL(SCM_SVC_GPU, SCM_GPU_INIT_REGS),
	    SCM_ONE_VALUE, GPU_ALWAYS_EN_REQ | GPU_TSENSE_EN_REQ, 0, 0, &ans);
	annibale_tl("adreno-gen8: L3: GPLL0=%08x SCM GPU_INIT_REGS -> st=%d ans=%#llx\n",
	    g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu), st, ans);
	return st == 0;
}

static bool
gen8_alloc_bufs(const char *who, struct gen8_buf *bufs, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		if (bufs[i].va == 0) {
			bufs[i].va = g8_contig(bufs[i].bytes, &bufs[i].pa);
			if (!bufs[i].va) {
				annibale_tl("adreno-gen8: %s %s (%#llx bytes) alloc failed\n", who, bufs[i].name, bufs[i].bytes);
				return false;
			}
		} else {
			bzero((void *)bufs[i].va, (size_t)bufs[i].bytes);
			g8_cache_sync(bufs[i].va, bufs[i].bytes);
		}
	}
	return true;
}

static bool
gen8_level4(void)
{
	return gen8_alloc_bufs("GMU", gmu_bufs, GMU_NBUFS) &&
	       smmu_ctx_up("GMU", &gmu_smmu, gmu_bufs, GMU_NBUFS, GMU_BANK, GMU_ASID, GMU_SLOT, GMU_SID,
	           GMU_TABLE_PAGES, 32);
}

static struct gen8_buf *
gmu_buf_for(uint32_t addr, uint32_t size)
{
	for (unsigned i = 0; i < GMU_NBUFS; i++) {
		if (addr >= gmu_bufs[i].iova && size <= gmu_bufs[i].bytes &&
		    addr - gmu_bufs[i].iova <= gmu_bufs[i].bytes - size) {
			return &gmu_bufs[i];
		}
	}
	return NULL;
}

static bool
gmu_fw_load(const uint8_t *fw, uint64_t len)
{
	unsigned itcm = 0, dtcm = 0, mem = 0, bad = 0;
	for (uint64_t off = 0; off < len;) {
		if (len - off < 16) return false;
		uint32_t h[4];
		memcpy(h, fw + off, 16);
		uint32_t addr = h[0], size = h[1];
		const uint8_t *data = fw + off + 16;
		if (size > len - off - 16) {
			annibale_tl("adreno-gen8: GMU fw block at %#llx overflows (%#x)\n", off, size);
			return false;
		}
		off += 16 + (uint64_t)size;
		if (size == 0) {
			continue;
		}
		bool tcm = addr < 0x4000u || (addr >= GMU_DTCM_BASE && addr - GMU_DTCM_BASE < 0x4000u);
		if (tcm) {
			/* One-byte version metadata at addr=0 is not executable TCM. */
			if (size < 4 && addr == 0 && (h[2] == 2 || h[2] == 3)) continue;
			uint32_t relative = addr < 0x4000u ? addr : addr - GMU_DTCM_BASE;
			if ((size & 3u) || (addr & 3u) || size > 0x4000u - relative) {
				annibale_tl("adreno-gen8: GMU fw unaligned TCM block %#x+%#x\n", addr, size);
				return false;
			}
			uint32_t reg = addr < 0x4000u ? (GMU_CM3_ITCM_START + (addr >> 2)) :
			    (GMU_CM3_DTCM_START + ((addr - GMU_DTCM_BASE) >> 2));
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4);
				gmu_wr(reg + k, w);
			}
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4);
				if (gmu_rd(reg + k) != w) {
					bad++;
				}
			}
			if (addr < 0x4000u) {
				itcm += size;
			} else {
				dtcm += size;
			}
			continue;
		}
		struct gen8_buf *b = gmu_buf_for(addr, size);
		if (!b) {
			annibale_tl("adreno-gen8: GMU fw block %#x+%#x matches no buffer\n", addr, size);
			return false;
		}
		memcpy((void *)(b->va + (addr - b->iova)), data, size);
		g8_cache_sync(b->va + (addr - b->iova), size);
		mem += size;
	}
	annibale_tl("adreno-gen8: L5: GMU fw loaded (ITCM %#x DTCM %#x mem %#x bad %u ver %08x)\n",
	    itcm, dtcm, mem, bad, gmu_rd(GMU_CORE_FW_VERSION));
	return bad == 0;
}

static void
gmu_hfi_table_init(void)
{
	struct gen8_buf *h = &gmu_bufs[3];
	uint32_t *t = (uint32_t *)h->va;
	bzero(t, (size_t)h->bytes);
	t[0] = 0;
	t[1] = 24u + 3u * 48u;
	t[2] = 24u >> 2;
	t[3] = 48u >> 2;
	t[4] = 3u;
	t[5] = 3u;
	for (uint32_t q = 0; q < 3; q++) {
		uint32_t *qh = t + 6u + 12u * q;
		qh[0] = 1u;
		qh[1] = (uint32_t)h->iova + 0x1000u * (q + 1u);
		qh[2] = (10u << 8) | q;
		qh[3] = 0x1000u >> 2;
		qh[6] = 1u;
		qh[7] = 1u;
		qh[8] = 1u;
	}
	g8_cache_sync(h->va, h->bytes);
	gen8_hfi_seq = 0;
}

static bool
gen8_level5(void)
{
	if (!gen8_gmu) {
		gen8_gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
	}
	if (!gen8_gbif) {
		gen8_gbif = ml_io_map(gen8_gpu_pa + GBIF_CX_CONFIG * 4u, 0x1000);
	}
	if (!gen8_gmu || !gen8_gbif) {
		annibale_tl("adreno-gen8: L5: failed to map GMU or GBIF\n");
		return false;
	}

	/* Ensure GMU CM3 is held in reset before loading firmware (handles dirty reboot/return). */
	if (gmu_rd(GMU_CM3_SYSRESET) != 1u) {
		annibale_tl("adreno-gen8: L5: GMU was running, asserting CM3 reset\n");
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		delay(1000);
	}

	uint64_t fwlen = 0;
	const uint8_t *fw = hakios_image_file("fw", "gen80200_gmu.bin", &fwlen, NULL);
	if (!fw || fwlen < 32) {
		annibale_tl("adreno-gen8: L5: fw/gen80200_gmu.bin missing in RAM disk\n");
		return false;
	}

	gmu_wr(GMU_CX_FALNEXT_INTF, 1u);
	gmu_wr(GMU_CX_FAL_INTF, 1u);
	if (!gmu_fw_load(fw, fwlen)) {
		return false;
	}
	gmu_hfi_table_init();
	gmu_wr(GMU_CM3_FW_INIT_RESULT, 0);
	gmu_wr(GMU_CM3_BOOT_CONFIG, 0x02u);
	gmu_wr(GMU_HFI_QTBL_ADDR, (uint32_t)gmu_bufs[3].iova);
	gmu_wr(GMU_HFI_QTBL_INFO, 1u);
	gmu_wr(GMU_AHB_FENCE_RANGE_0, (1u << 31) | (0x32u << 18) | 0x8c0u);
	gmu_wr(GMU_CM3_CFG, 0x4052u);
	gmu_wr(GMU_GENERAL_10, GMU_CHIPID);
	gmu_wr(GMU_GENERAL_8, ((uint32_t)gmu_bufs[2].iova & 0xfffff000u) |
	    ((uint32_t)(gmu_bufs[2].bytes / 0x1000u - 1u) & 0xffu));
	for (uint32_t i = 0; i < 4; i++) {
		g8_wr(gen8_gbif, 4u * (GBIF_QSB_SIDE0 + i - GBIF_CX_CONFIG), 0x00071e20u);
	}
	g8_wr(gen8_gbif, 0, 0x20023000u);
	g8_wr(gen8_gbif, 0, 0x20023000u);
	gmu_wr(GMU_MRC_GBIF_QOS_CTRL, 0x33u);
	gmu_wr(GMU_SYS_BUS_CONFIG, 1u);
	gmu_wr(GMU_ICACHE_CONFIG, 1u);
	gmu_wr(GMU_DCACHE_CONFIG, 1u);

	uint32_t ver = gmu_rd(GMU_CORE_FW_VERSION);
	uint32_t mask = ver <= 0x20010004u ? 0xffffffffu : 0x1ffu;
	uint32_t want = ver <= 0x20010004u ? 0xbabefaceu : 0x100u;
	gmu_wr(GMU_CM3_SYSRESET, 1u);
	gmu_wr(GMU_GENERAL_9, 0u);
	gmu_wr(GMU_CM3_SYSRESET, 0u);
	bool ok = false;
	uint32_t r = g8_poll(gen8_gmu, GMU_REG(GMU_CM3_FW_INIT_RESULT), mask, want, 100000, &ok);
	if (!ok) {
		annibale_tl("adreno-gen8: L5: GMU boot timed out (result=%08x ao_irq=%08x)\n",
		    r, gmu_rd(GMU_AO_HOST_INTR_STATUS));
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		return false;
	}
	gen8_gmu_up = true;

	gmu_wr(GMU_HFI_CTRL_INIT, 1u);
	r = g8_poll(gen8_gmu, GMU_REG(GMU_HFI_CTRL_STATUS), 1u, 1u, 10000, &ok);
	annibale_tl("adreno-gen8: L5: GMU booted (fw_init=%08x hfi_status=%08x %s)\n",
	    gmu_rd(GMU_CM3_FW_INIT_RESULT), r, ok ? "READY" : "NOT READY");
	return ok;
}

static unsigned
gen8_cmd_db_levels(const char *res, uint16_t *out, unsigned max)
{
	unsigned count = 0;
	if (!hakios_cmd_db_levels(gen8_cmd_db, gen8_cmd_db_size, res, out, max, &count)) {
		return 0;
	}
	return count;
}

static bool
gen8_arc_vote(uint32_t level, const uint16_t *pri, unsigned np, const uint16_t *sec, unsigned ns, uint32_t *vote)
{
	unsigned p = 0, s = 0, j;
	for (j = 0; j < np; j++) {
		if (pri[j] >= level) {
			p = j;
			break;
		}
	}
	if (j == np) {
		return false;
	}
	for (j = 0; j < ns; j++) {
		if (sec[j] >= level) {
			s = j;
			break;
		} else if (sec[j]) {
			s = j;
		}
	}
	*vote = ((uint32_t)pri[p] << 16) | (s << 8) | p;
	return true;
}

static bool
gen8_level6(void)
{
	uint16_t gfx[32], gmxc[32], mx[32], cx[32];
	unsigned ngfx = gen8_cmd_db_levels("gfx.lvl", gfx, 32);
	unsigned ngmxc = gen8_cmd_db_levels("gmxc.lvl", gmxc, 32);
	unsigned nmx = gen8_cmd_db_levels("mx.lvl", mx, 32);
	unsigned ncx = gen8_cmd_db_levels("cx.lvl", cx, 32);
	const uint16_t *sec = ngmxc ? gmxc : mx;
	unsigned nsec = ngmxc ? ngmxc : nmx;
	if (!ngfx || !nmx || !ncx || !nsec) {
		annibale_tl("adreno-gen8: L6: cmd-db missing levels (gfx=%u gmxc=%u mx=%u cx=%u)\n", ngfx, ngmxc, nmx, ncx);
		return false;
	}

	static uint32_t msg[7 + 3 * NGPU_OPP + 2 * NGMU_OPP];
	uint32_t *g = msg + 5;
	bzero(msg, sizeof(msg));
	msg[1] = 0;
	msg[2] = HFI_TABLE_GPU_PERF;
	msg[3] = NGPU_OPP;
	msg[4] = 3u;
	for (unsigned i = 0; i < NGPU_OPP; i++) {
		uint32_t level = i ? gen8_gpu_opps[i - 1].level : 0;
		uint32_t gxv = 0, dep = 0xffffffffu;
		if (!gen8_arc_vote(level, gfx, ngfx, sec, nsec, &gxv)) {
			annibale_tl("adreno-gen8: L6: gfx level %#x not in cmd-db\n", level);
			return false;
		}
		if (i) {
			unsigned j;
			for (j = 0; j < nmx && mx[j] < level; j++) {
			}
			if (j == nmx) {
				annibale_tl("adreno-gen8: L6: mx level %#x not in cmd-db\n", level);
				return false;
			}
			dep = (0x3fffu << 14) | (j << 8) | 0xffu;
		}
		g[3u * i] = gxv;
		g[3u * i + 1u] = dep;
		g[3u * i + 2u] = i ? (gen8_gpu_opps[i - 1].hz / 1000u) : 0u;
	}
	uint32_t *c = g + 3u * NGPU_OPP;
	c[0] = NGMU_OPP;
	c[1] = 2u;
	for (unsigned i = 0; i < NGMU_OPP; i++) {
		uint32_t level = i ? gen8_gmu_opps[i - 1].level : 0;
		uint32_t cxv = 0;
		if (!gen8_arc_vote(level, cx, ncx, mx, nmx, &cxv)) {
			annibale_tl("adreno-gen8: L6: cx level %#x not in cmd-db\n", level);
			return false;
		}
		c[2u + 2u * i] = cxv;
		c[3u + 2u * i] = i ? (gen8_gmu_opps[i - 1].hz / 1000u) : 0u;
	}

	bool ok = hfi_send(HFI_H2F_MSG_TABLE, msg, (uint32_t)(sizeof(msg) / 4u), true);
	annibale_tl("adreno-gen8: L6: HFI perf table (%u GPU + %u GMU opps) %s\n", NGPU_OPP - 1, NGMU_OPP - 1,
	    ok ? "ACKED" : "FAILED");
	return ok;
}

static bool
gen8_level7(void)
{
	static uint32_t bw[160];
	uint32_t *cnoc_addrs = bw + 6, *cnoc_data = bw + 12, *ddr_addrs = bw + 24, *ddr_data = bw + 32;
	uint32_t unit[NBCM], width[NBCM], vcd[NBCM];
	bzero(bw, sizeof(bw));
	for (unsigned j = 0; j < NBCM; j++) {
		unsigned slave = 0, len = 0;
		const struct cmd_db_entry *e = hakios_cmd_db_find(gen8_cmd_db, gen8_cmd_db_size, gen8_bcms[j].name, CMD_DB_ANY, &slave);
		const uint8_t *aux = e ? hakios_cmd_db_data(gen8_cmd_db, gen8_cmd_db_size, slave, e, &len) : NULL;
		if (!e || !aux || len < 8) {
			annibale_tl("adreno-gen8: L7: cmd-db %s missing\n", gen8_bcms[j].name);
			return false;
		}
		memcpy(&unit[j], aux, 4);
		width[j] = (uint32_t)(aux[4] | ((uint32_t)aux[5] << 8));
		vcd[j] = aux[6];
		ddr_addrs[j] = e->address;
	}
	for (unsigned i = 0; i < NBW_LVL; i++) {
		for (unsigned j = 0; j < NBCM; j++) {
			bool commit = (j == NBCM - 1) || (vcd[j] != vcd[j + 1]);
			uint32_t v;
			if (!gen8_ddr_kbps[i]) {
				v = BCM_CMD(commit, 0, 0, 0);
			} else if (gen8_bcms[j].fixed) {
				v = BCM_CMD(commit, 1, 0, gen8_bcms[j].perfmode);
			} else {
				uint64_t peak = (uint64_t)gen8_ddr_kbps[i] * width[j] / gen8_bcms[j].buswidth;
				peak = peak * 1000ull / unit[j];
				uint32_t vote = (uint32_t)MAX(1ull, MIN(peak, 0x3fffull));
				v = BCM_CMD(commit, 1, vote, vote);
			}
			ddr_data[8u * i + j] = v;
		}
	}
	bw[1] = NBW_LVL;
	bw[3] = NBCM;
	for (unsigned j = 0; j < NBCM; j++) {
		if (ddr_data[j] & (1u << 30)) {
			bw[5] |= 1u << j;
		}
	}
	uint32_t cn0 = hakios_cmd_db_address(gen8_cmd_db, gen8_cmd_db_size, "CN0");
	if (cn0 == 0) {
		annibale_tl("adreno-gen8: L7: cmd-db CN0 missing\n");
		return false;
	}
	cnoc_addrs[0] = cn0;
	bw[2] = 1u;
	cnoc_data[0] = BCM_CMD(1, 0, 0, 0);
	cnoc_data[6] = BCM_CMD(1, 1, 0, 1);
	bw[4] = 1u;

	if (!hfi_send(HFI_H2F_MSG_BW_TABLE, bw, 160, true)) {
		annibale_tl("adreno-gen8: L7: HFI BW table FAILED\n");
		return false;
	}
	uint32_t fw_start[2] = { 0, 0 }, start[1] = { 0 };
	if (!hfi_send(HFI_H2F_MSG_CORE_FW_START, fw_start, 2, true)) {
		annibale_tl("adreno-gen8: L7: HFI CORE_FW_START FAILED\n");
		return false;
	}
	if (!hfi_send(HFI_H2F_MSG_START, start, 1, true)) {
		annibale_tl("adreno-gen8: L7: HFI START FAILED\n");
		return false;
	}
	annibale_tl("adreno-gen8: L7: HFI started (pwr_clk=%08x rpmh=%08x)\n",
	    gmu_rd(GMU_PWR_CLK_STATUS), gmu_rd(GMU_RPMH_POWER_STATE));
	return true;
}

static bool
gen8_level8(void)
{
	if (!gen8_gpu) {
		gen8_gpu = ml_io_map(gen8_gpu_pa, GPU_SIZE);
		if (!gen8_gpu) {
			annibale_tl("adreno-gen8: L8: GPU window not mapped\n");
			return false;
		}
	}
	gmu_wr(GMU_GMU2HOST_INTR_CLR, ~0u);
	gmu_wr(GMU_GMU2HOST_INTR_MASK, ~(1u << 23));

	uint32_t perf = DCVS_INITIAL;
	(void)PE_parse_boot_argn("gpu_perf", &perf, sizeof(perf));
	perf = MAX(1u, MIN(perf, NGPU_OPP - 1u));
	uint32_t bwi = gen8_gpu_opps[perf - 1].bw;
	if (!gmu_vote_perf(perf, bwi, true)) {
		annibale_tl("adreno-gen8: L8: GX perf vote failed\n");
		return false;
	}
	gen8_cur_perf = perf;
	if (!gmu_oob_set()) {
		annibale_tl("adreno-gen8: L8: OOB GPU_SET not acked\n");
		return false;
	}
	bool ok = false;
	uint32_t st = g8_poll(gen8_gmu, GMU_REG(GMU_PWR_CLK_STATUS), 3u, 0u, 100000, &ok);
	if (!ok) {
		annibale_tl("adreno-gen8: L8: GX still off (pwr_clk=%08x)\n", st);
		gmu_oob_clear();
		return false;
	}
	uint32_t rbbm = gr(G8_RBBM_STATUS);
	annibale_tl("adreno-gen8: L8: GX ON at %u MHz (pwr_clk=%08x rbbm_status=%08x)\n",
	    gen8_gpu_opps[perf - 1].hz / 1000000u, st, rbbm);
	gmu_oob_clear();
	return true;
}

static bool
gen8_level9(void)
{
	uint64_t len = 0;
	const uint8_t *sqe = hakios_image_file("fw", "gen80200_sqe.fw", &len, NULL);
	if (!sqe || len <= 4 || len - 4 > gpu_bufs[1].bytes) {
		annibale_tl("adreno-gen8: L9: fw/gen80200_sqe.fw missing or bad size (%llu)\n", len);
		return false;
	}
	if (!gen8_alloc_bufs("GPU", gpu_bufs, GPU_NBUFS)) {
		return false;
	}
	memcpy((void *)gpu_bufs[1].va, sqe + 4, (size_t)(len - 4));
	g8_cache_sync(gpu_bufs[1].va, gpu_bufs[1].bytes);
	annibale_tl("adreno-gen8: L9: SQE %llu bytes loaded at iova %#llx\n", len - 4, gpu_bufs[1].iova);
	return smmu_ctx_up("GPU", &gpu_smmu, gpu_bufs, GPU_NBUFS, GPU_BANK, GPU_ASID, GPU_SLOT, GPU_SID,
	    GPU_TABLE_PAGES, GPU_INPUT_BITS);
}

static bool
gen8_cp_start(bool do_self_test)
{
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(GBIF_HALT, 0);
	(void)gr(GBIF_HALT);
	gw(G8_RBBM_GBIF_HALT, 0);
	(void)gr(G8_RBBM_GBIF_HALT);
	/* Do not write RBBM_SECVID_TSB_* here: reset default is 0, and once TZ authenticates
	 * PAS_GPU on a first run it locks SECVID_TSB so EL1 writes trigger an XPU reset. */

	static const uint32_t pipes[] = { 1, 2, 4, 5, 6, 7 };
	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gw_pipe(pipes[i], G8_CP_APRIV_CNTL_PIPE, pipes[i] == 1 ? 0x6fu : 0x0fu);
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);

	gw64(G8_CP_SQE_INSTR_BASE, gpu_bufs[1].iova);
	gw64(G8_CP_RB_BASE, gpu_bufs[0].iova);
	gw(G8_CP_RB_CNTL, 0x20cu);
	gw64(G8_CP_RB_RPTR_ADDR, gpu_bufs[2].iova + GEN8_MEMPTRS_OFF);
	gw64(G8_CP_RB_RPTR_ADDR_BV, gpu_bufs[2].iova + GEN8_MEMPTRS_OFF + 8u);
	gw(G8_CP_SQE_CNTL, 1u);
	delay(1000);

	gen8_ring_wptr = 0;
	ring_put(pkt7(0x17, 1));                /* CP_THREAD_CONTROL */
	ring_put(0x08000000u);                  /* concurrent binning off */
	ring_put(pkt7(0x48, 7));                /* CP_ME_INIT */
	ring_put(0x0000014bu);
	ring_put(0x00000003u);
	ring_put(0x20000000u);
	ring_put(0x00000002u);
	ring_put((uint32_t)(gpu_bufs[2].iova + GEN8_PWRLIST_OFF));
	ring_put(0u);
	ring_put(0x80000000u);
	ring_kick(do_self_test);
	if (!ring_idle(1000, do_self_test)) {
		annibale_tl("adreno-gen8: CP_ME_INIT timed out\n");
		return false;
	}
	gen8_core_up = true;
	if (!do_self_test) {
		return true;
	}

	ring_put(pkt7(0x3d, 3));                /* CP_MEM_WRITE */
	ring_put((uint32_t)gpu_bufs[2].iova);
	ring_put(0u);
	ring_put(0xc0ffee00u);
	ring_put(pkt7(0x12, 0));                /* CP_WAIT_MEM_WRITES */
	ring_kick(true);
	bool idle = ring_idle(1000, true);
	g8_cache_sync(gpu_bufs[2].va, 64);
	uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[0];
	annibale_tl("adreno-gen8: L10: CP_ME_INIT + secure CP_MEM_WRITE -> %08x (%s)\n",
	    v, (idle && v == 0xc0ffee00u) ? "OK" : "FAIL");
	return idle && v == 0xc0ffee00u;
}

static bool
gen8_level10(void)
{
	if (!gmu_oob_set()) {
		annibale_tl("adreno-gen8: L10: OOB GPU_SET failed\n");
		return false;
	}
	bool ok = gen8_cp_start(true);
	gmu_oob_clear();
	return ok;
}

/* Load single-file ELF MBN (gen80200_zap.mbn) via TrustZone PAS 13 into GPU_ZAP_PA (0x9959a000). */
static bool
gen8_zap_load_auth(void)
{
	uint64_t len = 0;
	const uint8_t *mbn = hakios_image_file("fw", "gen80200_zap.mbn", &len, NULL);
	if (!mbn || len < 52 + 3 * 32 || memcmp(mbn, "\177ELF\1\1", 6) != 0) {
		annibale_tl("adreno-gen8: L11: fw/gen80200_zap.mbn missing or invalid ELF\n");
		return false;
	}
	uint32_t phoff = 0;
	memcpy(&phoff, mbn + 28, 4);
	uint16_t phentsize = (uint16_t)(mbn[42] | ((uint16_t)mbn[43] << 8));
	uint16_t phnum = (uint16_t)(mbn[44] | ((uint16_t)mbn[45] << 8));
	if (phentsize != 32 || phnum < 3 || phoff + (uint64_t)phnum * 32u > len) {
		annibale_tl("adreno-gen8: L11: zap.mbn bad phdr table\n");
		return false;
	}

	struct { uint32_t type, off, va, pa, fsz, msz, flags, align; } ph[16];
	if (phnum > 16) {
		return false;
	}
	memcpy(ph, mbn + phoff, (size_t)phnum * 32u);

	int hash_idx = -1;
	uint64_t min_pa = ~0ull, max_pa = 0;
	for (unsigned i = 0; i < phnum; i++) {
		uint32_t segtype = (ph[i].flags >> 24) & 7u;
		if (segtype == 2u && hash_idx < 0) {
			hash_idx = (int)i;
		}
		if (ph[i].type == 1u && segtype != 2u && ph[i].msz != 0) {
			if (ph[i].pa < min_pa) {
				min_pa = ph[i].pa;
			}
			uint64_t end = ((uint64_t)ph[i].pa + ph[i].msz + 0xfffu) & ~0xfffull;
			if (end > max_pa) {
				max_pa = end;
			}
		}
	}
	if (hash_idx < 0 || min_pa >= max_pa || max_pa - min_pa > GPU_ZAP_SIZE) {
		annibale_tl("adreno-gen8: L11: zap.mbn bad segments (hash=%d range=%#llx..%#llx)\n", hash_idx, min_pa, max_pa);
		return false;
	}
	/* Validate every copied segment before authentication or carveout writes. */
	for (unsigned i = 0; i < phnum; i++) {
		uint32_t segtype = (ph[i].flags >> 24) & 7u;
		if (ph[i].type == 1u && segtype != 2u && ph[i].fsz) {
			if (ph[i].fsz > ph[i].msz || ph[i].off > len || ph[i].fsz > len - ph[i].off ||
			    ph[i].pa < min_pa || ph[i].pa - min_pa > GPU_ZAP_SIZE ||
			    ph[i].fsz > GPU_ZAP_SIZE - (ph[i].pa - min_pa)) return false;
		}
	}
	uint32_t hdr_bytes = phoff + (uint32_t)phnum * 32u;
	uint32_t hash_bytes = ph[hash_idx].fsz;
	uint64_t meta_bytes = (uint64_t)hdr_bytes + hash_bytes;
	if (ph[hash_idx].off + (uint64_t)hash_bytes > len || meta_bytes > 0x4000u) {
		annibale_tl("adreno-gen8: L11: zap.mbn hash segment out of bounds\n");
		return false;
	}

	/*
	 * Do not call SCM_PAS_SHUTDOWN(PAS_GPU): on SM8850 TrustZone keeps PAS 13
	 * authenticated for the boot lifetime and protects GPU_ZAP_PA with XPU.
	 * On a second kernel run within the same boot, PAS_INIT_IMAGE returns non-zero;
	 * skip touching GPU_ZAP_PA and let CP_SET_SECURE_MODE 0 verify non-secure access.
	 */
	uint64_t ans = 0;

	/* Contiguous metadata buffer: [ELF header + phdrs] + [hash segment] */
	uint64_t meta_pa = 0;
	vm_offset_t meta_va = g8_contig(0x4000u, &meta_pa);
	if (!meta_va) {
		return false;
	}
	memcpy((void *)meta_va, mbn, hdr_bytes);
	memcpy((void *)(meta_va + hdr_bytes), mbn + ph[hash_idx].off, hash_bytes);
	g8_cache_sync(meta_va, meta_bytes);

	int st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER,
	    PAS_GPU, meta_pa, 0, &ans);
	annibale_tl("adreno-gen8: L11: PAS_INIT_IMAGE -> st=%d ans=%#llx\n", st, ans);
	if (st != 0 || ans != 0) {
		annibale_tl("songyuan GPU: PAS_INIT_IMAGE failed; authentication not established\n");
		return false;
	}

	st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES,
	    PAS_GPU, GPU_ZAP_PA, max_pa - min_pa, &ans);
	annibale_tl("adreno-gen8: L11: PAS_MEM_SETUP(%#llx, %#llx) -> st=%d ans=%#llx\n",
	    GPU_ZAP_PA, max_pa - min_pa, st, ans);
	if (st != 0 || ans != 0) {
		annibale_tl("songyuan GPU: PAS_MEM_SETUP failed; authentication not established\n");
		return false;
	}

	volatile uint8_t *zap_mem = (volatile uint8_t *)ml_io_map_wcomb((vm_offset_t)GPU_ZAP_PA, (vm_size_t)GPU_ZAP_SIZE);
	if (!zap_mem) {
		return false;
	}
	/* Byte-wise writes on write-combined I/O mapping (bzero's dc zva faults on Device/WCOMB memory). */
	for (uint64_t k = 0; k < max_pa - min_pa; k++) {
		zap_mem[k] = 0;
	}
	for (unsigned i = 0; i < phnum; i++) {
		uint32_t segtype = (ph[i].flags >> 24) & 7u;
		if (ph[i].type == 1u && segtype != 2u && ph[i].fsz != 0) {
			if (ph[i].off + (uint64_t)ph[i].fsz > len) {
				return false;
			}
			uint64_t dst_off = (uint64_t)ph[i].pa - min_pa;
			const uint8_t *src = mbn + ph[i].off;
			for (uint32_t k = 0; k < ph[i].fsz; k++) {
				zap_mem[dst_off + k] = src[k];
			}
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");

	st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0, 0, &ans);
	annibale_tl("adreno-gen8: L11: PAS_AUTH_AND_RESET -> st=%d ans=%#llx\n", st, ans);
	if (st != 0 || ans != 0) {
		return false;
	}
	gen8_zap_up = true;
	return true;
}

static bool
gen8_level11(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	bool ok = gen8_zap_load_auth();
	if (ok) {
		ring_put(pkt7(0x66, 1));        /* CP_SET_SECURE_MODE 0 */
		ring_put(0u);
		ring_kick(true);
		ok = ring_idle(1000, true);
		if (ok) {
			ring_put(pkt7(0x3d, 3));
			ring_put((uint32_t)(gpu_bufs[2].iova + 4u));
			ring_put(0u);
			ring_put(0x5ec0ff00u);
			ring_put(pkt7(0x12, 0));
			ring_kick(true);
			ok = ring_idle(1000, true);
			g8_cache_sync(gpu_bufs[2].va, 64);
			uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[1];
			annibale_tl("adreno-gen8: L11: non-secure CP_MEM_WRITE -> %08x (%s)\n",
			    v, (ok && v == 0x5ec0ff00u) ? "OK" : "FAIL");
			ok = ok && (v == 0x5ec0ff00u);
		}
	}
	gmu_oob_clear();
	return ok;
}

static bool
gen8_level12(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	uint32_t *ib = (uint32_t *)gpu_bufs[3].va;
	ib[0] = pkt7(0x3d, 3);
	ib[1] = (uint32_t)(gpu_bufs[2].iova + 8u);
	ib[2] = 0u;
	ib[3] = 0x1b000012u;
	g8_cache_sync(gpu_bufs[3].va, 64);

	ring_put(pkt7(0x3f, 3));                /* CP_INDIRECT_BUFFER */
	ring_put((uint32_t)gpu_bufs[3].iova);
	ring_put(0u);
	ring_put(4u);
	ring_put(pkt7(0x12, 0));
	ring_kick(true);
	bool idle = ring_idle(1000, true);
	g8_cache_sync(gpu_bufs[2].va, 64);
	uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[2];
	annibale_tl("adreno-gen8: L12: CP_INDIRECT_BUFFER -> %08x (%s)\n", v, (idle && v == 0x1b000012u) ? "OK" : "FAIL");
	gmu_oob_clear();
	return idle && v == 0x1b000012u;
}

static void
gen8_ring_time(uint32_t fence, uint32_t end)
{
	uint64_t addr = gpu_bufs[2].iova + GEN8_TIMES_OFF + 16ull * (fence % GEN8_TIMES_COUNT) + 8ull * end;
	ring_put(pkt7(0x3e, 3));                /* CP_REG_TO_MEM */
	ring_put(G8_CP_ALWAYS_ON_COUNTER | (2u << 18) | (1u << 30));
	ring_put((uint32_t)addr);
	ring_put((uint32_t)(addr >> 32));
}

static uint32_t
gen8_submit_framed(const uint64_t *ib, const uint32_t *dwords, uint32_t n, uint32_t thread, bool reset, bool verbose)
{
	const uint64_t mem = gpu_bufs[2].iova + GEN8_MEMPTRS_OFF;
	const uint64_t fence_addr = mem + 4u, bv_addr = mem + 12u;
	if (++gen8_fence == 0) {
		gen8_fence = 1;
	}
	const uint32_t seq = gen8_fence;
	uint32_t v;

	v = 0x80000001u; ring_put_n(0x17, &v, 1);       /* CP_THREAD_CONTROL SYNC|BR */
	if (reset) {
		const uint32_t wait[4] = { 0, (uint32_t)fence_addr, (uint32_t)(fence_addr >> 32), seq - 1u };
		ring_put_n(0x14, wait, 4);              /* CP_WAIT_TIMESTAMP */
		v = 0x80000003u; ring_put_n(0x17, &v, 1);
		v = 0xfu; ring_put_n(0x1f, &v, 1);      /* CP_RESET_CONTEXT_STATE */
		v = 0x80000003u; ring_put_n(0x17, &v, 1);
		v = 0x26u; ring_put_n(0x46, &v, 1);     /* LRZ_FLUSH_INVALIDATE */
		v = 0x80000001u; ring_put_n(0x17, &v, 1);
		ring_put(pkt4(G8_RBBM_PERFCTR_SRAM_INIT_CMD, 1));
		ring_put(1u);
		ring_put(pkt4(G8_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1));
		ring_put(1u);
		v = 0x31u; ring_put_n(0x46, &v, 1);     /* CACHE_INVALIDATE */
		const uint32_t sram[6] = { 3u, G8_RBBM_PERFCTR_SRAM_INIT_STATUS, 0u, 1u, 1u, 0u };
		ring_put_n(0x3c, sram, 6);              /* CP_WAIT_REG_MEM */
	}
	gen8_ring_time(seq, 0);
	v = 0x32u; ring_put_n(0x46, &v, 1);             /* CACHE_FLUSH7 */
	v = 0x33u; ring_put_n(0x46, &v, 1);             /* CACHE_INVALIDATE7 */
	ring_put_n(0x26, NULL, 0);                      /* CP_WAIT_FOR_IDLE */
	ring_put_n(0x17, &thread, 1);
	v = 0x101u; ring_put_n(0x65, &v, 1);            /* CP_SET_MARKER: IFPC off */
	for (uint32_t i = 0; i < n; i++) {
		const uint32_t ibp[3] = { (uint32_t)ib[i], (uint32_t)(ib[i] >> 32), dwords[i] };
		ring_put_n(0x3f, ibp, 3);               /* CP_INDIRECT_BUFFER */
	}
	if (gen8_gpu_exact) {
		ring_put_n(0x26, NULL, 0);              /* CP_WAIT_FOR_IDLE */
	}
	v = 1u; ring_put_n(0x17, &v, 1);                /* BR */
	gen8_ring_time(seq, 1);
	ring_put(pkt4(G8_CP_SCRATCH_GLOBAL(2), 1));
	ring_put(seq);
	v = 0x18u; ring_put_n(0x46, &v, 1);             /* CCU_INVALIDATE_DEPTH */
	v = 0x19u; ring_put_n(0x46, &v, 1);             /* CCU_INVALIDATE_COLOR */
	v = 2u; ring_put_n(0x17, &v, 1);                /* BV */
	const uint32_t bvw[4] = { 0x31u | (1u << 27), (uint32_t)bv_addr, (uint32_t)(bv_addr >> 32), seq };
	ring_put_n(0x46, bvw, 4);                       /* BV timestamp */
	v = 1u; ring_put_n(0x17, &v, 1);                /* BR */
	const uint32_t bvwait[4] = { 0u, (uint32_t)bv_addr, (uint32_t)(bv_addr >> 32), seq };
	ring_put_n(0x14, bvwait, 4);                    /* BR waits for BV */
	const uint32_t fw[4] = { 0x31u | (1u << 27) | (1u << 31), (uint32_t)fence_addr, (uint32_t)(fence_addr >> 32), seq };
	ring_put_n(0x46, fw, 4);                        /* ring timestamp */
	v = 3u; ring_put_n(0x17, &v, 1);                /* BOTH */
	v = 0x100u; ring_put_n(0x65, &v, 1);            /* IFPC on */
	ring_kick(verbose);
	return seq;
}

static bool
gen8_level13(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	static const uint32_t threads[2] = { 1u, 3u };
	bool ok = true;
	for (unsigned k = 0; k < 2 && ok; k++) {
		uint32_t *ib = (uint32_t *)(gpu_bufs[3].va + 0x100u * k);
		uint64_t target = gpu_bufs[2].iova + 0x20u + 4u * k;
		ib[0] = pkt7(0x3d, 3);
		ib[1] = (uint32_t)target;
		ib[2] = (uint32_t)(target >> 32);
		ib[3] = 0x13130000u + k;
		g8_cache_sync(gpu_bufs[3].va + 0x100u * k, 64);

		uint64_t ibva = gpu_bufs[3].iova + 0x100u * k;
		uint32_t ibdw = 4u;
		uint32_t seq = gen8_submit_framed(&ibva, &ibdw, 1, threads[k], k == 0, true);
		bool done = false;
		for (unsigned t = 0; t < 10000; t++) {
			if (hakios_gen8_done(seq)) {
				done = true;
				break;
			}
			delay(100);
		}
		g8_cache_sync(gpu_bufs[2].va, 64);
		uint32_t w = ((const volatile uint32_t *)gpu_bufs[2].va)[8u + k];
		annibale_tl("adreno-gen8: L13: framed %s fence %u -> %s word=%08x\n",
		    k ? "BOTH" : "BR", seq, done ? "OK" : "TIMEOUT", w);
		ok = done && (w == 0x13130000u + k);
	}
	gmu_oob_clear();
	return ok;
}

static void
gen8_hw_init_rest(void)
{
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(G8_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
	gw64(0xf08u, GEN8_GMEM_BASE);           /* UCHE_CCHE_GC_GMEM_RANGE_MIN */
	gw64(0xae10u, GEN8_GMEM_BASE);          /* SP_HLSQ_GC_GMEM_RANGE_MIN */
	gw64(0xe08u, GEN8_UCHE_TRAP_BASE);      /* UCHE_TRAP_BASE */
	gw64(0xe06u, GEN8_UCHE_TRAP_BASE);      /* UCHE_WRITE_THRU_BASE */
	gw64(0xf06u, GEN8_UCHE_TRAP_BASE);      /* UCHE_CCHE_TRAP_BASE */
	gw64(0xf04u, GEN8_UCHE_TRAP_BASE);      /* UCHE_CCHE_WRITE_THRU_BASE */
	gw(G8_RBBM_PERFCTR_CNTL, 1u);
	gw(G8_RBBM_SLICE_PERFCTR_CNTL, 1u);
	gw(G8_CP_PERFCTR_CP_SEL(0), 1u);

	/* UBWC 6.0 (highest_bank_bit=16, swizzle levels 2+3) */
	gw_pipe(PIPE_BV, 0x8700u, 0x60u);       /* GRAS_NC_MODE_CNTL */
	gw_pipe(PIPE_BR, 0x8700u, 0x60u);
	gw_pipe(PIPE_BR, 0x8e08u, 0x46u);       /* RB_CCU_NC_MODE_CNTL */
	gw_pipe(PIPE_BR, 0x8f00u, 0x28046u);    /* RB_CMP_NC_MODE_CNTL */
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(0xae02u, 0x26u);                     /* SP_NC_MODE_CNTL */
	gw(0xb604u, 0x06u);                     /* TPL1_NC_MODE_CNTL */

	for (unsigned i = 0; i < 20; i++) {
		gw(0xb606u + i, a8xx_bicubic[i]);
	}
	gw(0xe11u, (1u << 7) | 1u);             /* UCHE_CLIENT_PF */

	for (uint32_t pipe = PIPE_NONE; pipe <= PIPE_BV; pipe++) {
		gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
		for (unsigned i = 0; i < sizeof(a840_nonctxt) / sizeof(a840_nonctxt[0]); i++) {
			if (a840_nonctxt[i].pipes & (1u << pipe)) {
				gw(a840_nonctxt[i].off, a840_nonctxt[i].val);
			}
		}
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);

	gw(G8_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
	gw(G8_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);

	const uint32_t cntl = 0xffff000bu;
	const unsigned nprot = (unsigned)(sizeof(a840_protect) / sizeof(a840_protect[0]));
	gw_pipe(PIPE_BR, G8_CP_PROTECT_CNTL_PIPE, cntl);
	gw_pipe(PIPE_BV, G8_CP_PROTECT_CNTL_PIPE, cntl);
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	for (unsigned i = 0; i < nprot; i++) {
		gw(G8_CP_PROTECT_GLOBAL(i), a840_protect[i]);
	}
	gw_pipe(PIPE_BR, G8_CP_PROTECT_PIPE(15), a840_protect[nprot - 1]);
	gw_pipe(PIPE_BV, G8_CP_PROTECT_PIPE(15), a840_protect[nprot - 1]);

	gw_pipe(PIPE_BR, 0x8e50u, 1u);          /* RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE */
	static const uint32_t pipes[] = { 1, 2, 4, 5, 6, 7 };
	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gw_pipe(pipes[i], G8_CP_INTERRUPT_STATUS_MASK_PIPE, 0x7e83f7fu);
		gw_pipe(pipes[i], G8_CP_HW_FAULT_STATUS_MASK_PIPE, 0x77fu);
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(G8_CP_INTERRUPT_STATUS_MASK_GLOBAL, 0x7f007fu);
	gw(G8_RBBM_INT_0_MASK, 0x33d283c2u);

	gw_pipe(PIPE_BR, 0x8e09u, 0x12000000u); /* RB_GC_GMEM_PROTECT */
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(GBIF_CX_CONFIG, gr(GBIF_CX_CONFIG) & ~1u);

	/* Read slice count from CX_MISC_SLICE_ENABLE_FINAL (0x87 * 4) -> 0x44050a31 */
	uint32_t slices = g8_rd(gen8_gmu, gen8_cx_misc_pa + 0x87u * 4u - gen8_gmu_pa) & 7u;
	gen8_chip_id = 0x44050a01u | ((uint32_t)__builtin_popcount(slices) << 4);
	annibale_tl("adreno-gen8: L15: a8xx hw_init complete (slices=%x chip_id=%#x ubwc_sp=%#x ubwc_tpl1=%#x)\n",
	    slices, gen8_chip_id, gr(0xae02u), gr(0xb604u));
}

/* ---- DCVS frequency governor (16 ms tick, 160..1200 MHz) ---------------------------------------------- */

static uint64_t
gen8_busy_ticks(void)
{
	uint32_t hi = gmu_rd(GMU_POWER_COUNTER_XO0_H), lo = gmu_rd(GMU_POWER_COUNTER_XO0_L);
	uint32_t hi2 = gmu_rd(GMU_POWER_COUNTER_XO0_H);
	if (hi2 != hi) {
		lo = gmu_rd(GMU_POWER_COUNTER_XO0_L);
	}
	return ((uint64_t)hi2 << 32) | lo;
}

static uint32_t
gen8_level_for(uint64_t hz, uint32_t top)
{
	uint32_t l = 1;
	while (l < top && gen8_gpu_opps[l - 1].hz < hz) {
		l++;
	}
	return l;
}

static void
gen8_dcvs_thread(void *arg, wait_result_t result)
{
	(void)arg;
	(void)result;
	thread_set_thread_name(current_thread(), "hakios-gpu-dcvs");
	uint32_t top = NGPU_OPP - 1u, cur = gen8_cur_perf;
	(void)PE_parse_boot_argn("gpu_perf_max", &top, sizeof(top));
	top = MAX(1u, MIN(top, NGPU_OPP - 1u));

	gmu_wr(GMU_AO_GPU_CX_BUSY_MASK, 0xff000000u);
	gmu_wr(GMU_POWER_COUNTER_SELECT_XO0, (gmu_rd(GMU_POWER_COUNTER_SELECT_XO0) & ~0xffu) | (1u << 5));
	gmu_wr(GMU_POWER_COUNTER_ENABLE_A8, 1u);

	const uint32_t initial = MIN(DCVS_INITIAL, top);
	if (cur != initial && gmu_vote_perf(initial, gen8_gpu_opps[initial - 1].bw, false)) {
		cur = initial;
		gen8_cur_perf = cur;
	}
	annibale_tl("adreno-gen8: DCVS active (%u..%u MHz, initial %u MHz)\n",
	    gen8_gpu_opps[0].hz / 1000000u, gen8_gpu_opps[top - 1].hz / 1000000u,
	    gen8_gpu_opps[cur - 1].hz / 1000000u);

	uint64_t last_busy = gen8_busy_ticks(), last_t = mach_absolute_time(), idle_since = last_t;
	uint64_t run_ns = 0, boost_until = 0, boost_hz = 0;
	uint32_t down = 0, hold = 0;

	while (!__atomic_load_n(&gen8_dcvs_stop, __ATOMIC_ACQUIRE)) {
		uint64_t deadline;
		clock_interval_to_deadline(DCVS_TICK_MS, NSEC_PER_MSEC, &deadline);
		(void)assert_wait_deadline(&gen8_dcvs_chan, THREAD_UNINT, deadline);
		thread_block(THREAD_CONTINUE_NULL);
		if (__atomic_load_n(&gen8_dcvs_stop, __ATOMIC_ACQUIRE) || !gen8_kept) {
			break;
		}
		uint64_t busy = gen8_busy_ticks(), t = mach_absolute_time(), ns = 0, now_ns = 0;
		absolutetime_to_nanoseconds(t - last_t, &ns);
		uint64_t busy_ns = MIN(ns, (busy - last_busy) * 625ull / 12ull);
		last_busy = busy;
		last_t = t;
		if (ns == 0) {
			continue;
		}
		bool pending = !hakios_gen8_done(gen8_fence);
		bool active = (busy_ns > 0) || pending;
		if (__atomic_exchange_n(&gen8_dcvs_kick, 0, __ATOMIC_RELAXED)) {
			boost_hz = MAX(2ull * gen8_gpu_opps[cur - 1].hz, (uint64_t)DCVS_BOOST_MIN_HZ);
			absolutetime_to_nanoseconds(t, &now_ns);
			boost_until = now_ns + DCVS_BOOST_NS;
		}
		absolutetime_to_nanoseconds(t, &now_ns);
		uint32_t floor_lvl = now_ns < boost_until ? gen8_level_for(boost_hz, top) : 1u;
		uint64_t need = busy_ns * gen8_gpu_opps[cur - 1].hz * 2ull / ns;
		run_ns = (busy_ns * 100ull >= ns * 95ull) ? (run_ns + ns) : 0;
		uint32_t want = cur;
		if (busy_ns * 100ull > ns * 85ull || run_ns >= DCVS_CEILING_NS) {
			want = top;
		} else if (gen8_level_for(need * 11ull / 10ull, top) > cur) {
			want = gen8_level_for(need * 11ull / 10ull, top);
		} else if (active) {
			if (cur > 1 && need * 10ull <= (uint64_t)gen8_gpu_opps[cur - 2].hz * 8ull) {
				if (++down >= 4u + hold) {
					want = cur - 1u;
				}
			} else {
				down = 0;
			}
		} else {
			uint64_t idle_ns = 0;
			absolutetime_to_nanoseconds(t - idle_since, &idle_ns);
			if (idle_ns >= DCVS_IDLE_NS && cur != initial) {
				want = initial;
			}
		}
		if (active) {
			idle_since = t;
		}
		want = MAX(want, floor_lvl);
		if (want != cur) {
			if (gmu_vote_perf(want, gen8_gpu_opps[want - 1].bw, false)) {
				hold = want > cur ? 1u : 0u;
				cur = want;
				gen8_cur_perf = cur;
				gen8_dcvs_changes++;
			}
			down = 0;
		}
	}
	__atomic_store_n(&gen8_dcvs_running, 0, __ATOMIC_RELEASE);
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

/* ---- Shutdown & quiesce ------------------------------------------------------------------------------- */

static void
gen8_block_stop(void)
{
	/* Stop DCVS thread first */
	if (__atomic_load_n(&gen8_dcvs_running, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&gen8_dcvs_stop, 1, __ATOMIC_RELEASE);
		thread_wakeup(&gen8_dcvs_chan);
		for (unsigned t = 0; t < 100 && __atomic_load_n(&gen8_dcvs_running, __ATOMIC_ACQUIRE); t++) {
			IOSleep(5);
		}
	}
	if (gen8_core_up && gen8_gpu && gen8_gmu && !(gmu_rd(GMU_PWR_CLK_STATUS) & 3u)) {
		bool ok = false;
		/* Drain pending GBIF transactions, then lift GBIF_HALT immediately so GMU can read HFI slumber. */
		gw(GBIF_HALT, 1u);
		(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 1u, 1u, 5000, &ok);
		gw(GBIF_HALT, 2u);
		(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 2u, 2u, 5000, &ok);
		gw(GBIF_HALT, 0u);
		(void)gr(GBIF_HALT);
		gen8_core_up = false;
	}
	if (gen8_gmu) {
		gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
		gen8_oob_held = false;
	}
	if (gen8_gmu_up && gen8_gmu) {
		uint32_t slumber[3] = { 0, 0, 0 };
		bool sl_ok = hfi_send(HFI_H2F_MSG_PREPARE_SLUMBER, slumber, 3, true);
		bool ok = false;
		uint32_t busy = g8_poll(gen8_gmu, GMU_REG(GMU_AO_GPU_CX_BUSY_STATUS), 1u << 23, 0, 100000, &ok);
		uint32_t rscc_busy = gen8_rscc_pa ? g8_rd(gen8_gmu, (gen8_rscc_pa - gen8_gmu_pa) + 4u * 0x101u) : 0u;
		annibale_tl("adreno-gen8: slumber %s (busy=%08x pwr_clk=%08x rpmh=%08x rscc_busy=%08x)\n",
		    sl_ok ? "ACKED" : "TIMEOUT", busy, gmu_rd(GMU_PWR_CLK_STATUS), gmu_rd(GMU_RPMH_POWER_STATE), rscc_busy);
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		gen8_gmu_up = false;
	}
	bool gpu_down = smmu_ctx_down(&gpu_smmu);
	bool gmu_down = smmu_ctx_down(&gmu_smmu);
	if (!gpu_down || !gmu_down) {
		annibale_tl("songyuan GPU: SMMU teardown failed; retain power and memory\n");
		return;
	}
	gen8_zap_up = false;
	gen8_cx_collapse();
}

