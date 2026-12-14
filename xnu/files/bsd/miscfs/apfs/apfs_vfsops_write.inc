/*
 * A writable mount: the device's write and flush, and when the open transaction is committed.
 *
 * Changes collect in one transaction (apfs_write.c, apfs_wtx.h) and are committed
 *   - a second after the first change (wm_tick), once the files written since the last commit
 *     have sent their dirty pages to the device;
 *   - at once when the transaction holds more than APFS_WDIRTY_MAX metadata blocks;
 *   - by fsync(2), F_FULLFSYNC, F_BARRIERFSYNC, IO_SYNC writes, sync(2) and unmount.
 * A commit ends with flush, container superblock, flush (apfs_wtx_commit), so every commit is
 * a full sync of what it covers.
 *
 * Data blocks are given to a file when its pages go to the device (vnop_blockmap), and a
 * commit waits for every data write mapped before it (wm_map, then wm_io) before it writes the
 * checkpoint.  The cluster layer may send part of a mapping and the rest only after its next
 * vnop_blockmap (cluster_io cuts a buffer at a page boundary), so the commit lets the exclusive
 * lock go while mappings are unsent (apfs_wio_drain); it writes the checkpoint with the lock held
 * and every mapping sent.  So a checkpoint never names a block whose contents are still on their
 * way, and the engine frees data blocks only at the commit that took them away from their file
 * (wsp_free_later), by which time no write to them is outstanding: a block cannot be written
 * for its old file and its new one at once.
 */
#pragma once

#include <sys/ubc.h>
#include "apfs_write.h"

static void apfs_fill_statfs(struct apfs_mount *am, struct vfsstatfs *sp);

#define APFS_WMAP_MAX     256           /* mappings for writing whose buffers are not yet sent */
#define APFS_WPUSH_MAX    512           /* files written since the last commit */
#define APFS_WDIRTY_MAX   4096          /* metadata blocks in one transaction */
#define APFS_WCOMMIT_MS   1000
#define APFS_WDRAIN_MS    2000          /* fail after this long with no completed data I/O */
#define APFS_WDRAIN_TOTAL_MS 30000     /* bounded fairness ceiling during sustained traffic */

struct apfs_wmount {
	struct apfs_wtx   *wm_wtx;
	thread_call_t      wm_tick;
	bool               wm_armed;            /* wm_tick is entered; under am_lock */
	bool               wm_closing;          /* unmount: wm_tick is not entered again */
	bool               wm_data_dirty;       /* data blocks mapped since last flush; under wm_spin */
	uint64_t           wm_base;             /* the container's first byte on the device */
	uint32_t           wm_devblock;
	uint32_t           wm_bs;
	lck_spin_t         wm_spin;             /* the map, wm_io and wm_waiting */
	struct {
		uint64_t   addr, end;           /* container blocks [addr, end) */
		uint64_t   left;                /* blocks of it not yet sent */
		uint64_t   id, off;             /* for the slow-drain report: the file and the byte in it */
	}                  wm_map[APFS_WMAP_MAX];
	uint32_t           wm_nmap;
	uint32_t           wm_io;               /* data writes sent and not yet done */
	uint64_t           wm_io_completed;     /* monotonic progress, not new submissions */
	int                wm_io_error;         /* first data completion error, never hidden by a checkpoint */
	uint32_t           wm_waiting;          /* threads in apfs_wio_drain */
	uint64_t           wm_push[APFS_WPUSH_MAX];     /* object ids; under am_lock */
	uint32_t           wm_npush;
	bool               wm_push_all;         /* more files than wm_push holds */
	uint64_t           wm_commits, wm_errors, wm_slow_drains;
	uint64_t           wm_why[APFS_WHY_N];  /* commits made, by what asked for them */
	uint64_t           wm_drain_ticks, wm_drain_max, wm_commit_max;    /* mach ticks */
	uint64_t           wm_drain_free_ticks, wm_drain_held_max;         /* of the waits: lock let go, held */
};

/* The writable data volume, for the container's space (apfs_container_space); apfs_pool_lock. */
static struct apfs_mount *apfs_data_mount;

static int
apfs_dev_write(void *ctx, uint64_t off, const void *buf, size_t len)
{
	struct apfs_devctx *dc = ctx;
	const char *in = buf;

	off += dc->dc_base;
	if ((off % dc->dc_devblock) != 0 || (len % dc->dc_devblock) != 0) {
		return EINVAL;
	}
	while (len > 0) {
		size_t n = len < APFS_DATA_MAX ? len : APFS_DATA_MAX;
		buf_t bp = buf_alloc(dc->dc_devvp);
		int error;

		if (bp == NULL) {
			return ENOMEM;
		}
		buf_reset(bp, B_WRITE);
		buf_setblkno(bp, (daddr64_t)(off / dc->dc_devblock));
		buf_setlblkno(bp, (daddr64_t)(off / dc->dc_devblock));
		buf_setcount(bp, (uint32_t)n);
		buf_setdataptr(bp, (uintptr_t)in);
		vnode_startwrite(dc->dc_devvp);
		error = VNOP_STRATEGY(bp);
		if (error == 0) {
			error = (int)buf_biowait(bp);
		}
		if (error == 0 && (buf_resid(bp) != 0 || buf_count(bp) != n)) {
			error = EIO;
		}
		buf_free(bp);
		if (error) {
			return error;
		}
		in += n;
		off += n;
		len -= n;
	}
	return 0;
}

/* What the device has been sent is on the medium: the commit's barriers. */
static int
apfs_dev_flush(void *ctx)
{
	struct apfs_devctx *dc = ctx;
	int error = VNOP_IOCTL(dc->dc_devvp, DKIOCSYNCHRONIZECACHE, NULL, FWRITE, vfs_context_kernel());

	return (error == ENOTTY || error == ENOTSUP) ? 0 : error;
}

/* Before the container is opened: a mount without MNT_RDONLY writes, unless boot-arg apfs_rw=0. */
static void
apfs_mount_check_rw(mount_t mp, struct apfs_dev *dev)
{
	uint32_t rw = 1;

	(void)PE_parse_boot_argn("apfs_rw", &rw, sizeof(rw));
	if (rw == 0) {
		vfs_setflags(mp, MNT_RDONLY);
	}
	if (!vfs_isrdonly(mp)) {
		dev->write = apfs_dev_write;
		dev->flush = apfs_dev_flush;
	}
}

/* ------------------------------------------------------------------ data writes */

struct apfs_wtx *
apfs_wtx_of(struct apfs_mount *am)
{
	return am->am_w != NULL ? am->am_w->wm_wtx : NULL;
}

/* The device block vnop_blockmap gives for container block `addr` and byte `in` of it. */
daddr64_t
apfs_wdevblock(struct apfs_mount *am, uint64_t addr, uint64_t in)
{
	struct apfs_wmount *wm = am->am_w;

	return (daddr64_t)((addr * wm->wm_bs + in + wm->wm_base) / wm->wm_devblock);
}

/* A mapping vnop_blockmap gave for writing; with the exclusive lock held. */
int
apfs_wmap_reserve(struct apfs_mount *am)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t deadline;

	clock_interval_to_deadline(APFS_WDRAIN_MS, NSEC_PER_MSEC, &deadline);
	lck_spin_lock(&wm->wm_spin);
	while (wm->wm_nmap == APFS_WMAP_MAX) {
		if (lck_spin_sleep_deadline(&wm->wm_spin, LCK_SLEEP_DEFAULT, (event_t)&wm->wm_nmap,
		    THREAD_UNINT, deadline) == THREAD_TIMED_OUT && wm->wm_nmap == APFS_WMAP_MAX) {
			wm->wm_slow_drains++;
			lck_spin_unlock(&wm->wm_spin);
			return EBUSY; /* retain all unsent mappings */
		}
	}
	lck_spin_unlock(&wm->wm_spin);
	return 0;
}

/* BLOCKMAP can query an overlapping range again after cluster trims its buffer.
 * Outstanding coverage is a set of physical intervals, not a count of queries. */
int
apfs_wmap_add(struct apfs_mount *am, uint64_t addr, uint64_t blocks, uint64_t id, uint64_t off)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t end = addr + blocks;
	lck_spin_lock(&wm->wm_spin);
	for (uint32_t i = 0; i < wm->wm_nmap;) {
		if (wm->wm_map[i].id == id && addr < wm->wm_map[i].end && end > wm->wm_map[i].addr) {
			addr = MIN(addr, wm->wm_map[i].addr);
			end = MAX(end, wm->wm_map[i].end);
			off = MIN(off, wm->wm_map[i].off);
			wm->wm_map[i] = wm->wm_map[--wm->wm_nmap];
			i = 0;
		} else i++;
	}
	if (wm->wm_nmap >= APFS_WMAP_MAX) { lck_spin_unlock(&wm->wm_spin); return EBUSY; }
	wm->wm_map[wm->wm_nmap].addr = addr;
	wm->wm_map[wm->wm_nmap].end = end;
	wm->wm_map[wm->wm_nmap].left = end - addr;
	wm->wm_map[wm->wm_nmap].id = id;
	wm->wm_map[wm->wm_nmap].off = off;
	wm->wm_nmap++;
	wm->wm_data_dirty = true;
	lck_spin_unlock(&wm->wm_spin);
	return 0;
}

/* With wm_spin held. Subtract actual strategy coverage once; repeated partial
 * I/O must not consume a different, still-unsent part of an interval. */
static int
apfs_wmap_sent(struct apfs_wmount *wm, uint64_t a0, uint64_t a1)
{
	uint32_t splits = 0, removed = 0;
	for (uint32_t i = 0; i < wm->wm_nmap; i++) {
		uint64_t lo = MAX(a0, wm->wm_map[i].addr), hi = MIN(a1, wm->wm_map[i].end);
		if (lo >= hi) continue;
		if (lo == wm->wm_map[i].addr && hi == wm->wm_map[i].end) removed++;
		else if (lo > wm->wm_map[i].addr && hi < wm->wm_map[i].end) splits++;
	}
	if (wm->wm_nmap + splits > APFS_WMAP_MAX + removed) return EBUSY;
	/* Remove fully covered ranges first to make room for splits. */
	for (uint32_t i = 0; i < wm->wm_nmap;) {
		if (a0 <= wm->wm_map[i].addr && a1 >= wm->wm_map[i].end) {
			wm->wm_map[i] = wm->wm_map[--wm->wm_nmap];
		} else i++;
	}
	uint32_t n = wm->wm_nmap;
	for (uint32_t i = 0; i < n; i++) {
		uint64_t lo = MAX(a0, wm->wm_map[i].addr), hi = MIN(a1, wm->wm_map[i].end);
		if (lo >= hi) continue;
		if (lo > wm->wm_map[i].addr && hi < wm->wm_map[i].end) {
			uint32_t j = wm->wm_nmap++;
			wm->wm_map[j] = wm->wm_map[i];
			wm->wm_map[j].addr = hi;
			wm->wm_map[j].off += (hi - wm->wm_map[i].addr) * wm->wm_bs;
			wm->wm_map[j].left = wm->wm_map[j].end - hi;
			wm->wm_map[i].end = lo;
		} else if (lo == wm->wm_map[i].addr) {
			wm->wm_map[i].off += (hi - lo) * wm->wm_bs;
			wm->wm_map[i].addr = hi;
		} else wm->wm_map[i].end = lo;
		wm->wm_map[i].left = wm->wm_map[i].end - wm->wm_map[i].addr;
	}
	wakeup((caddr_t)&wm->wm_nmap);
	return 0;
}

bool
apfs_wdata_dirty(struct apfs_mount *am)
{
	struct apfs_wmount *wm = am->am_w;
	bool dirty;

	if (wm == NULL) {
		return false;
	}
	lck_spin_lock(&wm->wm_spin);
	dirty = wm->wm_nmap > 0 || wm->wm_io > 0 || wm->wm_data_dirty;
	lck_spin_unlock(&wm->wm_spin);
	return dirty;
}

/* Keep the previous completion and filesystem-private state separate from our filter. */
struct apfs_wio_context {
	struct apfs_wmount *wm;
	void (*next)(buf_t, void *);
	void *next_arg;
};

static void
apfs_wio_done(buf_t bp, void *arg)
{
	struct apfs_wio_context *ctx = arg;
	struct apfs_wmount *wm = ctx->wm;
	void (*next)(buf_t, void *) = ctx->next;
	void *next_arg = ctx->next_arg;
	int error = buf_error(bp);
	if (!error && buf_resid(bp)) error = EIO;
	lck_spin_lock(&wm->wm_spin);
	assert(wm->wm_io > 0);
	wm->wm_io--;
	wm->wm_io_completed++;
	if (error && !wm->wm_io_error) wm->wm_io_error = error;
	if (wm->wm_waiting) wakeup((caddr_t)&wm->wm_io);
	lck_spin_unlock(&wm->wm_spin);
	kfree_type(struct apfs_wio_context, ctx);
	/* buf_fsprivate is untouched, including for the chained callback. */
	if (next != NULL) next(bp, next_arg);
}

/*
 * vnop_strategy, a data write on its way to the device: what it covers of the mappings is
 * sent, and the write counts until it is done.
 */
int
apfs_wio_start(struct apfs_mount *am, buf_t bp)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t at = (uint64_t)buf_blkno(bp) * wm->wm_devblock;
	uint64_t a0 = at >= wm->wm_base ? (at - wm->wm_base) / wm->wm_bs : 0;
	uint64_t a1 = at >= wm->wm_base ? (at - wm->wm_base + buf_count(bp) + wm->wm_bs - 1) / wm->wm_bs : 0;
	struct apfs_wio_context *ctx = kalloc_type(struct apfs_wio_context, Z_NOWAIT | Z_ZERO);
	if (ctx == NULL) return ENOMEM;
	ctx->wm = wm;

	lck_spin_lock(&wm->wm_spin);
	int error = apfs_wmap_sent(wm, a0, a1);
	if (error) {
		if (!wm->wm_io_error) wm->wm_io_error = error;
		lck_spin_unlock(&wm->wm_spin);
		kfree_type(struct apfs_wio_context, ctx);
		return error;
	}
	wm->wm_io++;
	if (wm->wm_nmap == 0 && wm->wm_waiting) {
		wakeup((caddr_t)&wm->wm_io);
	}
	lck_spin_unlock(&wm->wm_spin);
	buf_setfilter(bp, apfs_wio_done, ctx, &ctx->next, &ctx->next_arg);
	return 0;
}

/* Drop unsent block mappings for file ID at or past FROM_OFF (rounded up to block size)
 * when a file is truncated, unlinked, or reaped after VNOP_BLOCKMAP and before VNOP_STRATEGY. */
void
apfs_wmap_drop(struct apfs_mount *am, uint64_t id, uint64_t from_off)
{
	struct apfs_wmount *wm = am ? am->am_w : NULL;
	if (wm == NULL) return;
	uint64_t bs = wm->wm_bs ? wm->wm_bs : 4096;
	uint64_t keep_off = from_off == 0 ? 0 : ((from_off + bs - 1) / bs) * bs;
	bool changed = false;

	lck_spin_lock(&wm->wm_spin);
	for (uint32_t i = 0; i < wm->wm_nmap;) {
		if (wm->wm_map[i].id != id) { i++; continue; }
		uint64_t map_off = wm->wm_map[i].off;
		uint64_t map_end_off = map_off + (wm->wm_map[i].end - wm->wm_map[i].addr) * bs;
		if (map_off >= keep_off) {
			wm->wm_map[i] = wm->wm_map[--wm->wm_nmap];
			changed = true;
		} else if (map_end_off > keep_off) {
			uint64_t keep_blocks = (keep_off - map_off) / bs;
			wm->wm_map[i].end = wm->wm_map[i].addr + keep_blocks;
			wm->wm_map[i].left = keep_blocks;
			changed = true;
			i++;
		} else {
			i++;
		}
	}
	if (changed) {
		wakeup((caddr_t)&wm->wm_nmap);
		if (wm->wm_nmap == 0 && wm->wm_waiting) {
			wakeup((caddr_t)&wm->wm_io);
		}
	}
	lck_spin_unlock(&wm->wm_spin);
}

/*
 * Before a checkpoint, with the exclusive lock held: every data write mapped so far is sent and
 * done. Every sleep releases the mount locks so producers and completions can advance.
 * The stall deadline follows completed I/O only; submissions cannot hide a stuck device.
 * Returns with the exclusive mount lock held and the time it was released (mach ticks).
 */
static uint64_t
apfs_wio_drain(struct apfs_mount *am, int *err_out)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t deadline, total_deadline, free = 0, gone, completed, entry_completed;
	if (err_out != NULL) *err_out = 0;
	clock_interval_to_deadline(APFS_WDRAIN_MS, NSEC_PER_MSEC, &deadline);
	clock_interval_to_deadline(APFS_WDRAIN_TOTAL_MS, NSEC_PER_MSEC, &total_deadline);
	lck_spin_lock(&wm->wm_spin);
	completed = entry_completed = wm->wm_io_completed;
	wm->wm_waiting++;
	while (wm->wm_nmap > 0 || wm->wm_io > 0) {
		uint64_t now = mach_absolute_time();
		if (wm->wm_io_completed != completed) {
			completed = wm->wm_io_completed;
			clock_interval_to_deadline(APFS_WDRAIN_MS, NSEC_PER_MSEC, &deadline);
		}
		if (wm->wm_io_error || now >= deadline || now >= total_deadline) {
			printf("apfs: drain owner: pid=%d tid=%llu waiters=%u progress_at_entry=%llu progress_now=%llu\n",
			    proc_pid(current_proc()),(unsigned long long)thread_tid(current_thread()),
			    wm->wm_waiting,(unsigned long long)entry_completed,(unsigned long long)wm->wm_io_completed);
			printf("apfs: drain: %u mappings, %u writes, completed %llu, error %d (%s)\n",
			    wm->wm_nmap, wm->wm_io, completed, wm->wm_io_error,
			    wm->wm_io_error ? "I/O error" : now >= total_deadline ? "traffic deadline" : "no I/O progress");
			for (uint32_t i = 0; i < wm->wm_nmap && i < 4; i++) {
				printf("apfs:   file %llu at byte %llu: %llu of %llu blocks (from %llu) unsent\n",
				    wm->wm_map[i].id, wm->wm_map[i].off, wm->wm_map[i].left,
				    wm->wm_map[i].end - wm->wm_map[i].addr, wm->wm_map[i].addr);
			}
			wm->wm_slow_drains++;
			if (err_out != NULL) *err_out = wm->wm_io_error ? wm->wm_io_error : ETIMEDOUT;
			break;
		}
		/* No mount locks across an I/O wait, even when all mappings were already sent.
		 * Reacquire before observing quiescence and publishing a checkpoint. */
		lck_spin_unlock(&wm->wm_spin);
		gone = mach_absolute_time();
		apfs_unlock_exclusive(am);
		lck_spin_lock(&wm->wm_spin);
		/* Recheck under the event lock: completion before sleep must not lose a wakeup. */
		if ((wm->wm_nmap || wm->wm_io) && !wm->wm_io_error && wm->wm_io_completed == completed) {
			(void)lck_spin_sleep_deadline(&wm->wm_spin, LCK_SLEEP_DEFAULT, (event_t)&wm->wm_io,
			    THREAD_UNINT, MIN(deadline, total_deadline));
		}
		lck_spin_unlock(&wm->wm_spin);
		apfs_lock_exclusive(am);
		free += mach_absolute_time() - gone;
		lck_spin_lock(&wm->wm_spin);
	}
	/* An error remains a barrier failure even if the failing write was the last in flight. */
	if (err_out != NULL && wm->wm_io_error) *err_out = wm->wm_io_error;
	wm->wm_waiting--;
	lck_spin_unlock(&wm->wm_spin);
	return free;
}

/* ------------------------------------------------------------------ commits */

/* With the exclusive lock held. */
int
apfs_wcommit_locked(struct apfs_mount *am, enum apfs_wwhy why)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t t0, t1, t2, free;
	int error;

	wm->wm_armed = false;
	if (!apfs_wtx_dirty(wm->wm_wtx)) {
		if (apfs_wtx_broken(wm->wm_wtx)) {
			return EIO;
		}
		if (!apfs_wdata_dirty(am)) {
			return 0;
		}
		/* MAP_SHARED in-place writes leave metadata untouched, so drain I/O and flush cache. */
		int drain_err = 0;
		(void)apfs_wio_drain(am, &drain_err);
		if (drain_err != 0) {
			return drain_err;
		}
		error = am->am_nx.dev.flush != NULL ? am->am_nx.dev.flush(am->am_nx.dev.ctx) : 0;
		if (error == 0) {
			lck_spin_lock(&wm->wm_spin);
			wm->wm_data_dirty = wm->wm_nmap > 0 || wm->wm_io > 0;
			lck_spin_unlock(&wm->wm_spin);
		}
		return error;
	}
	int drain_err = 0;
	t0 = mach_absolute_time();
	free = apfs_wio_drain(am, &drain_err);
	t1 = mach_absolute_time();
	wm->wm_drain_ticks += t1 - t0;
	wm->wm_drain_max = MAX(wm->wm_drain_max, t1 - t0);
	wm->wm_drain_free_ticks += free;
	wm->wm_drain_held_max = MAX(wm->wm_drain_held_max, t1 - t0 - free);
	if (drain_err != 0) {
		wm->wm_errors++;
		return drain_err;
	}
	if (!apfs_wtx_dirty(wm->wm_wtx)) {       /* committed by another thread while the lock was let go */
		return apfs_wtx_broken(wm->wm_wtx) ? EIO : 0;
	}
	wm->wm_why[why]++;
	error = apfs_wtx_commit(wm->wm_wtx);
	t2 = mach_absolute_time();
	wm->wm_commit_max = MAX(wm->wm_commit_max, t2 - t1);
	if (error) {
		wm->wm_errors++;
		printf("apfs: commit of volume \"%s\" failed (%d): the volume is read only from now on\n",
		    am->am_vol.name, error);
		vfs_setflags(am->am_mp, MNT_RDONLY);
	} else {
		wm->wm_commits++;
		lck_spin_lock(&wm->wm_spin);
		wm->wm_data_dirty = wm->wm_nmap > 0 || wm->wm_io > 0;
		lck_spin_unlock(&wm->wm_spin);
	}
	return error;
}

/* A file's dirty pages to the device; `ctx` may wait and record the first error across vnodes. */
int
apfs_wpush_vnode(vnode_t vp, void *arg)
{
	struct apfs_wpush_ctx *ctx = arg;
	bool wait = ctx != NULL && ctx->wait;

	if (vnode_isreg(vp) && ubc_getsize(vp) > 0) {
		int err = ubc_msync(vp, 0, ubc_getsize(vp), NULL,
		    UBC_PUSHDIRTY | (wait ? UBC_SYNC : 0));

		if (err != 0 && ctx != NULL && ctx->error == 0) {
			ctx->error = err;
		}
	}
	return VNODE_RETURNED;
}

static void
apfs_wpush(struct apfs_mount *am)
{
	struct apfs_wmount *wm = am->am_w;
	uint64_t *ids = kalloc_data(APFS_WPUSH_MAX * sizeof(*ids), Z_WAITOK);
	uint32_t n = 0;
	bool all;

	apfs_lock(am);
	all = wm->wm_push_all || ids == NULL;
	if (!all) {
		n = wm->wm_npush;
		memcpy(ids, wm->wm_push, n * sizeof(*ids));
	}
	wm->wm_npush = 0;
	wm->wm_push_all = false;
	apfs_unlock(am);
	if (all) {
		vnode_iterate(am->am_mp, 0, apfs_wpush_vnode, NULL);
	}
	for (uint32_t i = 0; i < n; i++) {
		vnode_t vp = NULLVP;
		uint32_t vid = 0;

		apfs_lock(am);
		for (struct apfs_node *an = am->am_hash[apfs_hash_index(ids[i])]; an != NULL; an = an->an_next) {
			if (an->an_id == ids[i] && an->an_attached) {
				vp = an->an_vp;
				vid = vnode_vid(vp);
				break;
			}
		}
		apfs_unlock(am);
		if (vp != NULLVP && vnode_getwithvid(vp, vid) == 0) {
			(void)apfs_wpush_vnode(vp, NULL);
			vnode_put(vp);
		}
	}
	if (ids != NULL) {
		kfree_data(ids, APFS_WPUSH_MAX * sizeof(*ids));
	}
}

/*
 * push: send the written files' pages first (sync(2), the periodic commit).  upto: a commit is
 * needed only while fewer than that many have been made (fsync of a file whose last change
 * went out with commit `upto`; waiting for the lock, it may have); 0: whenever there are changes.
 */
int
apfs_wcommit(struct apfs_mount *am, bool push, uint64_t upto, enum apfs_wwhy why)
{
	int error;

	if (am->am_w == NULL) {
		return 0;
	}
	if (push) {
		apfs_wpush(am);
	}
	apfs_lock_exclusive(am);
	error = upto != 0 && am->am_w->wm_commits >= upto ? 0 : apfs_wcommit_locked(am, why);
	apfs_unlock_exclusive(am);
	return error;
}

/* F_FULLFSYNC and F_BARRIERFSYNC: what is open is committed; with nothing open, a flush. */
int
apfs_wflush(struct apfs_mount *am)
{
	int error;

	if (am->am_w == NULL) {
		return 0;
	}
	apfs_lock_exclusive(am);
	if (apfs_wtx_dirty(am->am_w->wm_wtx)) {
		error = apfs_wcommit_locked(am, APFS_WHY_FULLFSYNC);
	} else {
		struct apfs_wmount *wm = am->am_w;
		int drain_err = 0;

		(void)apfs_wio_drain(am, &drain_err);
		if (drain_err != 0) {
			apfs_unlock_exclusive(am);
			return drain_err;
		}
		error = am->am_nx.dev.flush != NULL ? am->am_nx.dev.flush(am->am_nx.dev.ctx) : 0;
		if (error == 0) {
			lck_spin_lock(&wm->wm_spin);
			wm->wm_data_dirty = wm->wm_nmap > 0 || wm->wm_io > 0;
			lck_spin_unlock(&wm->wm_spin);
		}
	}
	apfs_unlock_exclusive(am);
	return error;
}

uint64_t
apfs_wcommits(struct apfs_mount *am)
{
	return am->am_w != NULL ? am->am_w->wm_commits : 0;
}

static void
apfs_wtick(thread_call_param_t p0, __unused thread_call_param_t p1)
{
	(void)apfs_wcommit((struct apfs_mount *)p0, true, 0, APFS_WHY_TICK);
}

/* The periodic commit, a second from now unless it is due already; with am_lock held. */
static void
apfs_warm(struct apfs_wmount *wm)
{
	uint64_t deadline;

	if (!wm->wm_armed && !wm->wm_closing) {
		wm->wm_armed = true;
		clock_interval_to_deadline(APFS_WCOMMIT_MS, NSEC_PER_MSEC, &deadline);
		thread_call_enter_delayed(wm->wm_tick, deadline);
	}
}

/*
 * After a change, with the exclusive lock held: the commit is due in a second, or now.  A full
 * transaction is committed here when `here` is set; the commit may let the lock go, so the
 * caller's change must be complete.  vnop_blockmap passes false (its own mapping is sent only
 * after it returns) and has wm_tick run at once instead.
 */
void
apfs_wdirty(struct apfs_mount *am, bool here)
{
	struct apfs_wmount *wm = am->am_w;

	if (apfs_wtx_dirty_blocks(wm->wm_wtx) <= APFS_WDIRTY_MAX) {
		if (apfs_wtx_dirty(wm->wm_wtx)) {
			apfs_warm(wm);
		}
	} else if (here) {
		(void)apfs_wcommit_locked(am, APFS_WHY_FULL);
	} else if (!wm->wm_closing) {
		wm->wm_armed = true;
		thread_call_enter(wm->wm_tick);
	}
}

/* A file whose pages the next commit sends first; with am_lock held. */
void
apfs_wnote(struct apfs_mount *am, uint64_t id)
{
	struct apfs_wmount *wm = am->am_w;

	uint32_t i;

	for (i = 0; i < wm->wm_npush && wm->wm_push[i] != id; i++) {
	}
	if (i == wm->wm_npush) {
		if (wm->wm_npush < APFS_WPUSH_MAX) {
			wm->wm_push[wm->wm_npush++] = id;
		} else {
			wm->wm_push_all = true;
		}
	}
	apfs_warm(wm);
}

/* ------------------------------------------------------------------ mount and unmount */

/*
 * After the volume is open: the transaction, and what a crash left in the private directory.
 * A volume the engine cannot write (apfs_wtx_attach says why) is mounted read only.
 */
static void
apfs_wmount_attach(struct apfs_mount *am, struct apfs_devctx *dc)
{
	struct apfs_wmount *wm;
	int error;

	if (vfs_isrdonly(am->am_mp)) {
		vfs_setflags(am->am_mp, MNT_RDONLY);
		return;
	}
	wm = kalloc_type(struct apfs_wmount, Z_WAITOK | Z_ZERO);
	if (wm == NULL) {
		vfs_setflags(am->am_mp, MNT_RDONLY);
		return;
	}
	lck_spin_init(&wm->wm_spin, &apfs_lck_grp, LCK_ATTR_NULL);
	wm->wm_base = dc->dc_base;
	wm->wm_devblock = dc->dc_devblock;
	wm->wm_bs = am->am_nx.block_size;
	wm->wm_tick = thread_call_allocate_with_priority(apfs_wtick, am, THREAD_CALL_PRIORITY_KERNEL);
	apfs_lock_exclusive(am);
	error = wm->wm_tick == NULL ? ENOMEM : apfs_wtx_attach(&am->am_vol, &wm->wm_wtx);
	if (error == 0) {
		am->am_w = wm;
		error = apfs_w_reap_orphans(wm->wm_wtx);
		if (error == 0) {
			error = apfs_wcommit_locked(am, APFS_WHY_OTHER);
		}
		if (error) {
			apfs_wtx_detach(wm->wm_wtx);
			am->am_w = NULL;
		}
	}
	apfs_unlock_exclusive(am);
	if (error) {
		printf("apfs: volume \"%s\" is mounted read only: it cannot be written here (%d)\n",
		    am->am_vol.name, error);
		if (wm->wm_tick != NULL) {
			thread_call_free(wm->wm_tick);
		}
		lck_spin_destroy(&wm->wm_spin, &apfs_lck_grp);
		kfree_type(struct apfs_wmount, wm);
		vfs_setflags(am->am_mp, MNT_RDONLY);
		return;
	}
	(void)vfs_init_io_attributes(am->am_devvp, am->am_mp);
	lck_mtx_lock(&apfs_pool_lock);
	apfs_data_mount = am;
	lck_mtx_unlock(&apfs_pool_lock);
	printf("apfs: volume \"%s\" is writable: %llu blocks free\n", am->am_vol.name,
	    (unsigned long long)apfs_wtx_free_blocks(wm->wm_wtx));
}

/* At unmount, once vflush has pushed every file: the last commit, then the transaction goes. */
static int
apfs_wmount_detach(struct apfs_mount *am)
{
	struct apfs_wmount *wm = am->am_w;
	int error;

	if (wm == NULL) {
		return 0;
	}
	apfs_lock(am);
	wm->wm_closing = true;
	apfs_unlock(am);
	thread_call_cancel_wait(wm->wm_tick);
	error = apfs_wcommit(am, true, 0, APFS_WHY_OTHER);
	lck_mtx_lock(&apfs_pool_lock);
	if (apfs_data_mount == am) {
		apfs_data_mount = NULL;
	}
	lck_mtx_unlock(&apfs_pool_lock);
	apfs_lock_exclusive(am);
	apfs_wtx_detach(wm->wm_wtx);
	am->am_w = NULL;
	apfs_unlock_exclusive(am);
	thread_call_free(wm->wm_tick);
	lck_spin_destroy(&wm->wm_spin, &apfs_lck_grp);
	kfree_type(struct apfs_wmount, wm);
	return error;
}

/*
 * Everything written to the data volume onto the device, files' pages included and waited for:
 * the end of a run (bsd/dev/annibale/annibale_ufs.c, annibale_var_save_on_return).
 */
int apfs_data_flush(void);

int
apfs_data_flush(void)
{
	mount_t mp = NULL;
	int error = 0;

	lck_mtx_lock(&apfs_pool_lock);
	if (apfs_data_mount != NULL) {
		int busy_err = vfs_busy(apfs_data_mount->am_mp, LK_NOWAIT);
		if (busy_err == 0) {
			mp = apfs_data_mount->am_mp;
		} else {
			error = busy_err;
		}
	}
	lck_mtx_unlock(&apfs_pool_lock);
	if (mp != NULL) {
		struct apfs_mount *am = vfs_fsprivate(mp);
		struct apfs_wpush_ctx ctx = { .wait = true };

		vnode_iterate(mp, 0, apfs_wpush_vnode, &ctx);
		error = apfs_wcommit(am, false, 0, APFS_WHY_OTHER);
		if (error == 0) {
			error = ctx.error;
		}
		vfs_unbusy(mp);
	}
	return error;
}

/* sysctl kern.apfs_wstats: what the writable volume has done since it was mounted. */
static int
sysctl_apfs_wstats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char line[768] = "no writable APFS volume";

	lck_mtx_lock(&apfs_pool_lock);
	if (apfs_data_mount != NULL) {
		struct apfs_wmount *wm = apfs_data_mount->am_w;
		uint64_t commits, blocks, ticks;

		apfs_wtx_stats(wm->wm_wtx, &commits, &blocks, &ticks);
		snprintf(line, sizeof(line), "\"%s\": %llu commits, %llu blocks written in %llu ms, %llu failed, "
		    "%llu slow drains, %llu blocks free; commits by tick %llu, fsync %llu, IO_SYNC %llu, "
		    "full/barrier fsync %llu, sync %llu, full transaction %llu, other %llu; waits for data writes "
		    "%llu ms in all (%llu with the lock let go), longest %llu ms, longest with the lock held %llu ms; "
		    "longest commit %llu ms; data completions %llu, pending maps %u, pending I/O %u, data error %d",
		    apfs_data_mount->am_vol.name,
		    (unsigned long long)commits, (unsigned long long)blocks, (unsigned long long)apfs_ticks_ms(ticks),
		    (unsigned long long)wm->wm_errors, (unsigned long long)wm->wm_slow_drains,
		    (unsigned long long)apfs_wtx_free_blocks(wm->wm_wtx),
		    wm->wm_why[APFS_WHY_TICK], wm->wm_why[APFS_WHY_FSYNC], wm->wm_why[APFS_WHY_IOSYNC],
		    wm->wm_why[APFS_WHY_FULLFSYNC], wm->wm_why[APFS_WHY_SYNC], wm->wm_why[APFS_WHY_FULL],
		    wm->wm_why[APFS_WHY_OTHER], apfs_ticks_ms(wm->wm_drain_ticks), apfs_ticks_ms(wm->wm_drain_free_ticks),
		    apfs_ticks_ms(wm->wm_drain_max), apfs_ticks_ms(wm->wm_drain_held_max), apfs_ticks_ms(wm->wm_commit_max), wm->wm_io_completed, wm->wm_nmap, wm->wm_io, wm->wm_io_error);
	}
	lck_mtx_unlock(&apfs_pool_lock);
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}

SYSCTL_PROC(_kern, OID_AUTO, apfs_wstats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    0, 0, sysctl_apfs_wstats, "A", "the writable APFS volume: commits, blocks written, failures");
