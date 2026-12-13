/*
 * Command buffer diagnostics: stalled threads, global or selected draw waits, thumbnails,
 * and retained shader modules for failures in global sync mode.
 * Included by annibalemetal.m after air_dump and before the pipelines and command buffers that
 * call these.
 */
#include <mach/mach.h>
#include <pthread.h>
#include <notify.h>
#include <dispatch/dispatch.h>
#include <stdatomic.h>
#include "annibalemetal_work_private.h"

/*
 * kern.annibale.env (bsd/dev/annibale_threads.c, written by annsh "setenv"/"addenv"): the words
 * PROCESS:NAME=VALUE and PROCESS:-NAME for this process go into its environment before the first
 * device is made, so a process restarted with annsh "restart" runs with the new settings without a
 * new image. Its launchd plist's EnvironmentVariables are already set by then and are overridden by
 * these. The +load methods run before this; only the ANNIBALE_DIAG address line there reads one.
 */
__attribute__((constructor)) static void
rw_runtime_env(void)
{
	char value[4096], *rest;
	size_t size = sizeof(value) - 1;
	const char *self = getprogname();
	size_t self_length = strlen(self);

	if (sysctlbyname("kern.annibale.env", value, &size, NULL, 0) != 0) {
		if (errno != ENOENT)   /* a sandbox may refuse the read; an older kernel has no such name */
			rw_print("kern.annibale.env: %s\n", strerror(errno));
		return;
	}
	if (size == 0)
		return;
	value[size] = '\0';
	for (char *word = strtok_r(value, " ", &rest); word != NULL; word = strtok_r(NULL, " ", &rest)) {
		char *setting, *equals;

		if (strncmp(word, self, self_length) != 0 || word[self_length] != ':')
			continue;
		setting = word + self_length + 1;
		rw_print("kern.annibale.env: %s\n", word);
		equals = strchr(setting, '=');
		if (setting[0] == '-')
			unsetenv(setting + 1);
		else if (equals != NULL) {
			*equals = '\0';
			setenv(setting, equals + 1, 1);
		}
	}
}

/* The stock PosterBoard compositor samples ordinary colour intermediates that
 * some private QuartzCore descriptors omit ShaderRead from. Request a sampler
 * binding at allocation; keep the descriptor's reported usage and the normal
 * AIR validation. Memoryless and framebuffer-only targets cannot be sampled. */
static void
rw_poster_sampleable_texture(MTLTextureDescriptor *descriptor, struct rwa_texture_shape *shape)
{
	const char *process = getprogname();
	if (!process || strcmp(process, "PosterBoard") || !shape->usage ||
	    (shape->usage & MTLTextureUsageShaderRead) ||
	    shape->type != MTLTextureType2D || shape->sample_count != 1 ||
	    descriptor.storageMode == MTLStorageModeMemoryless)
		return;

	SEL framebufferOnly = sel_registerName("framebufferOnly");
	if ([descriptor respondsToSelector:framebufferOnly] &&
	    ((BOOL (*)(id, SEL))objc_msgSend)(descriptor, framebufferOnly))
		return;

	switch (shape->pixel_format) {
	case MTLPixelFormatRGBA8Unorm:
	case MTLPixelFormatRGBA8Unorm_sRGB:
	case MTLPixelFormatBGRA8Unorm:
	case MTLPixelFormatBGRA8Unorm_sRGB:
	case MTLPixelFormatRGB10A2Unorm:
	case MTLPixelFormatBGR10A2Unorm:
	case MTLPixelFormatRGBA16Float:
		break;
	default:
		return;
	}

	shape->usage |= MTLTextureUsageShaderRead;
	static atomic_uint promoted;
	if (atomic_fetch_add_explicit(&promoted, 1, memory_order_relaxed) < 8)
		rw_print("PosterBoard texture: added sampler binding for format %u, %ux%u, usage %#x\n",
		    shape->pixel_format, shape->width, shape->height, shape->usage);
}

/*
 * ANNIBALE_SYNC_DRAWS=1 (package.py SYNC_JOBS): every draw is flushed and waited for before the
 * next one is recorded. A GPU hang closes submissions for the rest of the boot and the kernel names
 * only the process and its submission, which holds dozens of draws; waiting after each one names
 * the draw that did not finish. Slow, so it is for the process under suspicion only.
 */
static bool
rw_sync_draws(void)
{
	static int on = -1;

	if (on < 0)
		on = getenv("ANNIBALE_SYNC_DRAWS") != NULL;
	return on != 0;
}

/*
 * GPU YIELDING, on unless ANNIBALE_GPU_NO_YIELD is set. The GPU is one timeline shared by
 * every process, a submission once handed over cannot be interrupted, and the camera's
 * still-image kernels run one dispatch for as long as a photograph's width times height
 * times taps takes them -- measured at 17 and 41.7 ms on device (round7 s024, fences 21982
 * and 21869), while the compositor needs the GPU every 8.3 ms at the panel's 120 Hz. A
 * compositor submission that lands behind one of those waits the whole of it, which is the
 * preview gap after a shutter press. With this on, a large compute dispatch is recorded as
 * several pieces of the same grid (annibalemetal_compute_argencoder.inc) and a commit whose
 * compute work is large hands the pieces over one at a time, waiting for each piece's fence
 * before the next piece is submitted (annibalemetal_commandbuffer_submit.inc), so the queue
 * the compositor's work lands in is never longer than one piece. Ordering inside the grid
 * does not change: the pieces are the same threadgroups in the same order, and Metal has
 * never promised any other ordering than the one a serial execution is.
 */
static bool
rw_gpu_yield(void)
{
	static int on = -1;

	if (on < 0)
		on = getenv("ANNIBALE_GPU_NO_YIELD") == NULL;
	return on != 0;
}

/* A dispatch smaller than this is never cut into pieces, and a commit whose compute
 * dispatches total less than it does not pace: the compositor's own work is several
 * hundred microseconds a submission, and a piece of this size is measured at one to five
 * milliseconds for the camera's kernels -- small enough not to hold a frame off, large
 * enough that the fence round trip between pieces is a few percent of it. */
#define RW_YIELD_THREADS (768ull * 1024ull)
/* At most this many pieces for one dispatch: every piece of a grid is a shader variant of
 * its own at dispatch time (the grid offset is compiled in, tools/mesa/air/air_metal_compute.inc),
 * and the compiler library keeps the last eight per kernel. */
#define RW_YIELD_MAX_PIECES 8u

/* ANNIBALE_SYNC_MATCHED_DRAWS=1..16 selects THUMB_MATCH names; the old global switch wins.
 * The process-wide attempt budget is consumed under rw_commit_lock and never replenished.
 * A selected finish also waits for preceding work; it does not isolate that draw's failure. */
static unsigned rw_matched_left;
static const char *rw_matched_text;
static int rw_thumbs_left = -1, rw_thumbs_total;
static bool
rw_matched_sync(void)
{
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		const char *value = getenv("ANNIBALE_SYNC_MATCHED_DRAWS");
		const char *match = getenv("ANNIBALE_THUMB_MATCH");
		char *end = NULL;
		unsigned long count = value ? strtoul(value, &end, 10) : 0;
		if (value == NULL)
			return;
		if (rw_sync_draws()) {
			rw_print("sync matched: ANNIBALE_SYNC_DRAWS takes precedence\n");
		} else if (value[0] < '1' || value[0] > '9' || *end || count > 16 ||
		    match == NULL || match[0] == '\0') {
			rw_print("sync matched: require count 1..16 and nonempty ANNIBALE_THUMB_MATCH\n");
		} else {
			rw_matched_text = strdup(match);
			rw_matched_left = rw_matched_text ? (unsigned)count : 0;
		}
		/* ANNIBALE_THUMB_ARM=1 holds the budgets at zero until "com.annibale.thumbs.arm"
		 * (annsh notify): a game's broken frame comes minutes in, at a camera position the
		 * user reaches, long after the first matched draws */
		if (rw_matched_text != NULL && getenv("ANNIBALE_THUMB_ARM") != NULL) {
			unsigned armed = rw_matched_left;
			int token;

			rw_matched_left = 0;
			notify_register_dispatch("com.annibale.thumbs.arm", &token,
			    dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^(int t) {
				(void)t;
				rw_matched_left = armed;
				if (rw_thumbs_left >= 0)
					rw_thumbs_left = rw_thumbs_total;
				rw_print("sync matched: armed, %u draws and %d samples\n", armed, rw_thumbs_left);
			});
		}
	});
	return rw_matched_text != NULL;
}

/*
 * Without ANNIBALE_MSAA, -supportsSampleCount:4 answers NO, and an application that asks for four
 * samples anyway gets one: the library makes the multisample texture and the render pipeline with
 * one sample, and a pass whose multisample colour attachment names a resolve texture draws straight
 * into the resolve texture. MercuryPosterExtension draws the wallpaper that way; with four samples
 * its resolve textures read all zero (bo36), with one the wallpaper shows (bo37). The texture object
 * still answers the sample count it was asked for: that is how the encoder tells such an attachment
 * from CoreAnimation's one-sample attachments, which also name a resolve texture and must leave it
 * untouched (air_metal.c, the resolve).
 */
static bool
rw_one_sample(void)
{
	static int on = -1;

	if (on < 0)
		on = getenv("ANNIBALE_MSAA") == NULL;
	return on != 0;
}

/* Global sync retains the vertex/fragment modules passed to the compiler for failure dumps.
 * Linked graph nodes are separate inputs and are not retained here. Matched sync retains only
 * matching handles and names. Vertex replay also retains the selected vertex modules. */
#define RW_KEPT_PIPELINES 256
static struct rw_kept_pipeline {
	const void *render;
	NSData *vertex, *fragment;
	char vertex_name[96], fragment_name[96];
	/* the descriptor's label: Unity names every function xlatMtlMain, its pipelines by shader */
	char label[96];
} rw_kept[RW_KEPT_PIPELINES];
static unsigned rw_kept_count;
static pthread_mutex_t rw_kept_lock = PTHREAD_MUTEX_INITIALIZER;

static void
rw_keep_air(const void *render, NSData *vertex, const char *vertex_name, NSData *fragment,
	    const char *fragment_name, const char *label)
{
	unsigned i = 0;

	bool matched = rw_matched_sync();
	if ((!rw_sync_draws() && !matched) || render == NULL)
		return;
	pthread_mutex_lock(&rw_kept_lock);
	/* A later pipeline can get the address of one that was freed; its entry replaces the old
	 * one, which otherwise answered for it (render81 sampled the wrong draws that way). */
	while (i < rw_kept_count && rw_kept[i].render != render)
		i++;
	if (matched && !(vertex_name && strstr(vertex_name, rw_matched_text)) &&
	    !(fragment_name && strstr(fragment_name, rw_matched_text)) &&
	    !(label && strstr(label, rw_matched_text))) {
		if (i < rw_kept_count) {
			[rw_kept[i].vertex release];
			[rw_kept[i].fragment release];
			unsigned last = --rw_kept_count;
			if (i != last)
				rw_kept[i] = rw_kept[last];
			memset(&rw_kept[last], 0, sizeof(rw_kept[last]));
		}
		goto done;
	}
	if (i >= RW_KEPT_PIPELINES) {
		RW_ONCE("sync: pipeline name table full; further handles are not tracked\n");
		goto done;
	}
	[rw_kept[i].vertex release];
	[rw_kept[i].fragment release];
	rw_kept[i].render = render;
	rw_kept[i].vertex = !matched || getenv("ANNIBALE_REPLAY_VERTEX") != NULL ? [vertex copy] : nil;
	rw_kept[i].fragment = matched ? nil : [fragment copy];
	snprintf(rw_kept[i].vertex_name, sizeof(rw_kept[0].vertex_name), "%s",
		 vertex_name ? vertex_name : "(none)");
	snprintf(rw_kept[i].fragment_name, sizeof(rw_kept[0].fragment_name), "%s",
		 fragment_name ? fragment_name : "(none)");
	snprintf(rw_kept[i].label, sizeof(rw_kept[0].label), "%s", label ? label : "");
	if (i == rw_kept_count)
		rw_kept_count++;
done:
	pthread_mutex_unlock(&rw_kept_lock);
}

/*
 * ANNIBALE_THUMBS=N, with ANNIBALE_SYNC_DRAWS: from commit ANNIBALE_THUMB_FROM on (default 1), a
 * 32x32 sample of every texture a commit drew into or sampled, once each when the commit ends
 * (reported as work 0), N samples in all. ANNIBALE_THUMB_DRAWS=1 samples each draw instead: its
 * attachments before it ("pre"), its attachments and textures after it; ANNIBALE_THUMB_MATCH=TEXT
 * limits that to pipelines whose vertex or fragment function name contains TEXT.
 * Each sample is a header line and 32 lines of 32 texels (ANNIBALE_THUMB_SIZE=N for N, 8 to 192),
 * four characters a texel: R, G, B and A in their top six bits, as digits of rw_thumb_digits.
 * tools/k90auto/thumbs.py turns them back into images. Each line waits N/32 milliseconds after it
 * is printed, about 128 KB a second: the log ring holds about 1.3 MB between two pulls, and a
 * commit's samples printed at once overran it. ANNIBALE_THUMB_ONLY=out0,in0 keeps only the
 * samples named by role and slot, for a larger N inside the same log.
 */
#define RW_THUMB_MAX 192
static unsigned rw_thumb_size = 32;
static const char rw_thumb_digits[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static unsigned rw_thumb_from;
static bool rw_thumb_draws;
static const char *rw_thumb_text;
static const char *rw_thumb_only;

static bool
rw_thumbs_wanted(unsigned commit)
{
	if (rw_thumbs_left < 0) {
		const char *count = getenv("ANNIBALE_THUMBS"), *from = getenv("ANNIBALE_THUMB_FROM");

		rw_thumbs_total = count != NULL ? atoi(count) : 0;
		rw_thumbs_left = getenv("ANNIBALE_THUMB_ARM") != NULL ? 0 : rw_thumbs_total;
		rw_thumb_from = from != NULL ? (unsigned)atoi(from) : 1;
		rw_thumb_draws = getenv("ANNIBALE_THUMB_DRAWS") != NULL;
		rw_thumb_text = getenv("ANNIBALE_THUMB_MATCH");
		rw_thumb_only = getenv("ANNIBALE_THUMB_ONLY");
		if (getenv("ANNIBALE_THUMB_SIZE") != NULL) {
			int size = atoi(getenv("ANNIBALE_THUMB_SIZE"));
			rw_thumb_size = size < 8 ? 8 : size > RW_THUMB_MAX ? RW_THUMB_MAX : (unsigned)size;
		}
	}
	return (rw_sync_draws() || rw_matched_sync()) && rw_thumbs_left > 0 && commit >= rw_thumb_from;
}

/* The first words of a buffer a sampled draw binds, in hex, 24 a line: RenderBox's uniforms hold
 * half4 colours, which a print of floats does not show. ANNIBALE_THUMB_WORDS=N prints N words
 * (default 24, at most 4096); each line names its own offset. */
static void
rw_thumb_words(const char *stage, unsigned slot, id buffer, size_t offset, unsigned commit,
	       unsigned work)
{
	static int words = -1;
	const uint8_t *base = buffer != nil ? (const uint8_t *)[(id<MTLBuffer>)buffer contents] : NULL;
	size_t length = buffer != nil ? [(id<MTLBuffer>)buffer length] : 0;

	if (words < 0) {
		const char *env = getenv("ANNIBALE_THUMB_WORDS");

		words = env != NULL ? atoi(env) : 24;
		words = words < 1 ? 24 : words > 4096 ? 4096 : words;
	}
	if (base == NULL || offset >= length)
		return;
	for (size_t line = 0; line < (size_t)words && offset + 4 * line < length; line += 24) {
		char text[24 * 9 + 1] = "";
		size_t at = 0, from = offset + 4 * line;

		for (size_t k = 0; k < 24 && line + k < (size_t)words && from + 4 * k + 4 <= length; k++) {
			uint32_t word;

			memcpy(&word, base + from + 4 * k, sizeof(word));
			at += (size_t)snprintf(text + at, sizeof(text) - at, " %08x", word);
		}
		rw_print("thumb %s buffer %u of commit %u work %u at %zu:%s\n", stage, slot, commit,
		    work, from, text);
		usleep(1000);
	}
}

/* Whether a draw of this pipeline is sampled under ANNIBALE_THUMB_MATCH; the names are the ones
 * rw_keep_air kept, so a pipeline that was not kept does not match. */
static bool
rw_thumb_match(const void *render)
{
	bool matched = rw_matched_sync(), found = false;
	if (!matched && rw_thumb_text == NULL)
		return true;
	pthread_mutex_lock(&rw_kept_lock);
	for (unsigned i = 0; i < rw_kept_count; i++)
		if (rw_kept[i].render == render)
			found = matched || strstr(rw_kept[i].vertex_name, rw_thumb_text) != NULL ||
			    strstr(rw_kept[i].fragment_name, rw_thumb_text) != NULL ||
			    strstr(rw_kept[i].label, rw_thumb_text) != NULL;
	pthread_mutex_unlock(&rw_kept_lock);
	return found;
}

/* ANNIBALE_THUMB_WHOLE=1 widens ANNIBALE_THUMB_MATCH from a draw to its commit: every draw of a
 * commit that has a matching draw is sampled, so what consumes a path's winding is seen too.
 * Asked once per commit, before its first draw runs. */
static unsigned rw_thumb_whole_commit;

static void
rw_thumb_commit(NSArray *works, unsigned commit)
{
	static int whole = -1;

	if (whole < 0)
		whole = getenv("ANNIBALE_THUMB_WHOLE") != NULL;
	if (rw_matched_sync() || !whole || !rw_thumbs_wanted(commit))
		return;
	for (AnnibaleMetalWork *work in works)
		if (work->render != nil && rw_thumb_match(((void *(*)(id, SEL))objc_msgSend)(
		    work->render, sel_registerName("render")))) {
			rw_thumb_whole_commit = commit;
			return;
		}
}

/* ANNIBALE_THUMB_SCISSOR=x,y,w,h[,minw,minh] selects scissors inside a pixel rectangle,
 * optionally requiring a minimum size. Missing and empty scissors are excluded. */
static bool
rw_thumb_scissor_wanted(AnnibaleMetalWork *work)
{
	static int enabled = -1;
	static uint64_t bounds[6];

	if (enabled < 0) {
		const char *env = getenv("ANNIBALE_THUMB_SCISSOR");
		unsigned long long x, y, w, h, minw = 1, minh = 1;
		char extra;

		enabled = 0;
		if (env != NULL) {
			int fields = sscanf(env, "%llu,%llu,%llu,%llu,%llu,%llu%c",
			    &x, &y, &w, &h, &minw, &minh, &extra);
			if (fields == 4)
				fields = sscanf(env, "%llu,%llu,%llu,%llu%c", &x, &y, &w, &h, &extra);
			enabled = 2;
			if ((fields == 4 || fields == 6) &&
			    x <= UINT32_MAX && y <= UINT32_MAX && w > 0 && w <= UINT32_MAX - x &&
			    h > 0 && h <= UINT32_MAX - y && minw > 0 && minw <= w &&
			    minh > 0 && minh <= h) {
				bounds[0] = x;
				bounds[1] = y;
				bounds[2] = x + w;
				bounds[3] = y + h;
				bounds[4] = minw;
				bounds[5] = minh;
				enabled = 1;
			} else {
				rw_print("thumb: invalid ANNIBALE_THUMB_SCISSOR; sampling disabled\n");
			}
		}
	}
	if (enabled == 0)
		return true;
	return enabled == 1 && work->hasScissorRect && work->scissorRect[2] >= bounds[4] &&
	    work->scissorRect[3] >= bounds[5] && work->scissorRect[0] >= bounds[0] &&
	    work->scissorRect[1] >= bounds[1] &&
	    (uint64_t)work->scissorRect[0] + work->scissorRect[2] <= bounds[2] &&
	    (uint64_t)work->scissorRect[1] + work->scissorRect[3] <= bounds[3];
}

/* ANNIBALE_THUMB_TEXTURE=WxH[,WxH...] further limits the sampled draws to those that bind a
 * fragment texture of one of those sizes, such as SpringBoard's reads of an icon layer (194x194). */
static bool
rw_thumb_work_wanted(AnnibaleMetalWork *work, unsigned commit)
{
	if (!rw_thumb_scissor_wanted(work))
		return false;
	const char *size = getenv("ANNIBALE_THUMB_TEXTURE");
	bool bound = size == NULL;

	for (unsigned i = 0; !bound && i < work->textureCount; i++) {
		char text[32];

		snprintf(text, sizeof(text), ",%lux%lu,",
		    (unsigned long)[(id<MTLTexture>)work->textures[i] width],
		    (unsigned long)[(id<MTLTexture>)work->textures[i] height]);
		bound = work->textures[i] != nil &&
		    [[NSString stringWithFormat:@",%s,", size] containsString:@(text)];
	}
	if (!bound)
		return false;
	if (rw_thumb_whole_commit != 0)
		return rw_thumb_whole_commit == commit;
	return rw_thumb_match(((void *(*)(id, SEL))objc_msgSend)(work->render,
	    sel_registerName("render")));
}

static bool
rw_thumb_role(const char *role, unsigned slot)
{
	if (rw_thumb_only != NULL) {
		char name[16];
		size_t length = (size_t)snprintf(name, sizeof(name), "%s%u", role, slot);
		const char *at = rw_thumb_only;

		while ((at = strstr(at, name)) != NULL && at[length] != '\0' && at[length] != ',')
			at += length;
		if (at == NULL)
			return false;
	}
	return true;
}

static bool
rw_take_matched_draw(AnnibaleMetalWork *work, unsigned commit, unsigned index)
{
	(void)rw_thumbs_wanted(commit); /* Initialize the shared filters even without thumbnails. */
	if (!rw_matched_sync() || !rw_matched_left || commit < rw_thumb_from ||
	    !rw_thumb_work_wanted(work, commit))
		return false;
	if (mesa.flush == NULL || mesa.finish == NULL) {
		RW_ONCE("sync matched: unavailable flush/finish; no draw selected\n");
		return false;
	}
	rw_matched_left--;
	rw_print("sync matched: commit %u work %u pipeline %p, %u attempts left; waits for preceding work\n",
	    commit, index, ((void *(*)(id, SEL))objc_msgSend)(work->render, sel_registerName("render")), rw_matched_left);
	return true;
}

/* Called after the preceding GPU work has finished. Preserve bytes from the bound
 * offset to the end: a sprite index can select records far beyond the first page. */
static void
rw_capture_vertex(AnnibaleMetalWork *work, const void *render, unsigned commit, unsigned index)
{
	@autoreleasepool {
		NSMutableDictionary *buffers = [NSMutableDictionary dictionary];
		NSData *vertex = nil;
		NSString *entry = nil;
		pthread_mutex_lock(&rw_kept_lock);
		for (unsigned i = 0; i < rw_kept_count; i++) {
			if (rw_kept[i].render == render) {
				vertex = [[rw_kept[i].vertex retain] autorelease];
				entry = [NSString stringWithUTF8String:rw_kept[i].vertex_name];
				break;
			}
		}
		pthread_mutex_unlock(&rw_kept_lock);
		if (!vertex || !entry) {
			rw_print("vertex capture: missing module for commit %u work %u\n", commit, index);
			return;
		}
		for (unsigned i = 0; i < work->vertexBufferCount; i++) {
			id<MTLBuffer> buffer = work->vertexBuffers[i];
			if (!buffer)
				continue;
			const uint8_t *bytes = [buffer contents];
			size_t offset = work->vertexBufferOffsets[i], size = [buffer length];
			if (!bytes || offset > size) {
				rw_print("vertex capture: unreadable buffer %u of commit %u work %u\n", i, commit, index);
				return;
			}
			buffers[[@(i) stringValue]] = [NSData dataWithBytesNoCopy:(void *)(bytes + offset)
			    length:size - offset freeWhenDone:NO];
		}
		NSDictionary *capture = @{@"entry":entry, @"vertex":vertex, @"buffers":buffers,
		    @"primitive":@(work->primitive), @"indexed":@(work->indexBuffer != nil),
		    @"start":@(work->vertexStart), @"count":@(work->vertexCount),
		    @"baseInstance":@(work->baseInstance), @"instances":@(work->instanceCount)};
		NSString *name = [NSString stringWithFormat:@"rv-%d-%u-%u.plist", getpid(), commit, index];
		NSString *path = [NSTemporaryDirectory() stringByAppendingPathComponent:name];
		NSError *error = nil;
		NSData *plist = [NSPropertyListSerialization dataWithPropertyList:capture
		    format:NSPropertyListBinaryFormat_v1_0 options:0 error:&error];
		if (plist && [plist writeToFile:path options:NSDataWritingAtomic error:&error])
			rw_print("vertex capture: %lu bytes at %s\n", (unsigned long)[plist length],
			    [path fileSystemRepresentation]);
		else
			rw_print("vertex capture: write failed: %s\n", [[error description] UTF8String]);
	}
}

/* No other draw can spend the thumbnail budget while rw_commit_lock is held. */
static bool
rw_thumb_group_fits(AnnibaleMetalWork *work, unsigned commit, unsigned index)
{
	unsigned need = 0;
	if (!rw_thumbs_wanted(commit) || !rw_thumb_draws)
		return false;
	for (unsigned i = 0; i < work->colorCount; i++)
		if (work->color[i])
			need += rw_thumb_role("pre", i) + rw_thumb_role("out", i);
	if (work->depth)
		need += rw_thumb_role("pre", 8) + rw_thumb_role("out", 8);
	for (unsigned i = 0; i < work->textureCount; i++)
		if (work->textures[i])
			need += rw_thumb_role("in", i);
	if (need > (unsigned)rw_thumbs_left)
		rw_print("thumb group: commit %u work %u skipped, need %u samples have %d\n",
		    commit, index, need, rw_thumbs_left);
	return need > 0 && need <= (unsigned)rw_thumbs_left;
}

static void
rw_thumb(struct rwa_texture *texture, id object, unsigned commit, unsigned work, const char *role,
	 unsigned slot)
{
	static unsigned seq;
	static uint8_t rgba[RW_THUMB_MAX * RW_THUMB_MAX * 4];
	char row[RW_THUMB_MAX * 4 + 1];
	const unsigned n = rw_thumb_size;

	if (!rw_thumb_role(role, slot) || (rw_matched_sync() && object == nil))
		return;
	if (texture == NULL || rw_thumbs_left <= 0 || mesa.texture_thumbnail == NULL ||
	    mesa.texture_thumbnail(texture, n, n, rgba) != 0) {
		if (rw_matched_sync())
			rw_print("thumb group: commit %u work %u incomplete, %s%u read failed\n",
			    commit, work, role, slot);
		return;
	}
	rw_thumbs_left--;
	rw_print("thumb %u: commit %u work %u %s %u: format %lu %lux%lu %p%s\n", seq, commit, work,
	    role, slot, (unsigned long)[(id<MTLTexture>)object pixelFormat],
	    (unsigned long)[(id<MTLTexture>)object width],
	    (unsigned long)[(id<MTLTexture>)object height], (void *)texture,
	    [(id<MTLTexture>)object buffer] != nil ? " buffer" :
	    [(id<MTLTexture>)object iosurface] != NULL ? " surface" : "");
	for (unsigned y = 0; y < n; y++) {
		for (unsigned x = 0; x < n * 4; x++)
			row[x] = rw_thumb_digits[rgba[y * n * 4 + x] >> 2];
		row[n * 4] = '\0';
		rw_print("thumb %u %02u: %s\n", seq, y, row);
		usleep(1000 * n / 32);
	}
	seq++;
}

/* One attachment: Metal pixel format, size, sample count, whether it is over an IOSurface (linear)
 * or the driver's own memory, and whether the pass clears it. */
static size_t
rw_describe_attachment(id texture, BOOL clears, char *out, size_t size)
{
	if (texture == nil)
		return (size_t)snprintf(out, size, " -");
	return (size_t)snprintf(out, size, " %lu %lux%lu s%lu %s%s",
	    (unsigned long)[(id<MTLTexture>)texture pixelFormat],
	    (unsigned long)[(id<MTLTexture>)texture width],
	    (unsigned long)[(id<MTLTexture>)texture height],
	    (unsigned long)[(id<MTLTexture>)texture sampleCount],
	    [(id<MTLTexture>)texture iosurface] != NULL ? "surface" : "own",
	    clears ? " clear" : "");
}

/* What a draw was, in sync mode: kept for the draw that does not finish, and said before it is
 * handed to the GPU when `say` -- with ANNIBALE_SYNC_LOG, or for a commit ANNIBALE_THUMB_DRAWS samples.
 * Saying it for every draw was 35838 lines and 10 MB of iconservicesagent's log in render62, more
 * than the 1.3 MB ring holds between two pulls, and the start of the icon work was lost. */
static char rw_last_draw[768];

static bool
rw_sync_log_wanted(unsigned commit)
{
	static int wanted = -1;

	if (wanted < 0)
		wanted = getenv("ANNIBALE_SYNC_LOG") != NULL;
	return wanted || (rw_thumbs_wanted(commit) && rw_thumb_draws);
}

static void
rw_describe_draw(AnnibaleMetalWork *work, const void *render, unsigned commit, unsigned index,
		 bool say)
{
	char text[768];
	size_t at = (size_t)snprintf(text, sizeof(text),
	    "sync: commit %u work %u: pipeline %p prim %u vertices %u+%u instances %u%s, colour",
	    commit, index, render, work->primitive, work->vertexStart,
	    work->vertexCount, work->instanceCount, work->indexBuffer != nil ? " indexed" : "");
	for (unsigned i = 0; i < work->colorCount && at < sizeof(text); i++) {
		bool clears = (work->discards & (1u << (8 + i))) != 0;
		at += rw_describe_attachment(work->color[i], clears, text + at, sizeof(text) - at);
		if (clears && at < sizeof(text))
			at += (size_t)snprintf(text + at, sizeof(text) - at, ", clear colour %u %g %g %g %g",
			    i, work->clearColor[i][0], work->clearColor[i][1],
			    work->clearColor[i][2], work->clearColor[i][3]);
	}
	if (at < sizeof(text)) {
		at += (size_t)snprintf(text + at, sizeof(text) - at, ", depth");
	}
	if (at < sizeof(text))
		at += rw_describe_attachment(work->depth, work->clearsDepth, text + at, sizeof(text) - at);
	if (at < sizeof(text) && work->clearsDepth)
		at += (size_t)snprintf(text + at, sizeof(text) - at, ", clear depth %g", work->clearDepth);
	if (at < sizeof(text) && work->depthStencilState != nil) {
		/* the four answers of <MTLDepthStencilStateSPI>, sent by name because the class is
		 * declared after this file */
		BOOL (*ask)(id, SEL) = (BOOL (*)(id, SEL))objc_msgSend;
		id state = work->depthStencilState;
		at += (size_t)snprintf(text + at, sizeof(text) - at, " test %s%s%s%s",
		    ask(state, sel_registerName("readsDepth")) ? "r" : "-",
		    ask(state, sel_registerName("writesDepth")) ? "w" : "-",
		    ask(state, sel_registerName("readsStencil")) ? "r" : "-",
		    ask(state, sel_registerName("writesStencil")) ? "w" : "-");
		if ([state respondsToSelector:sel_registerName("annibaleDepthCompare")])
			at += (size_t)snprintf(text + at, sizeof(text) - at, " cmp %u",
			    ((unsigned (*)(id, SEL))objc_msgSend)(state,
			    sel_registerName("annibaleDepthCompare")));
	}
	if (at < sizeof(text) && work->hasViewportRect)
		at += (size_t)snprintf(text + at, sizeof(text) - at, ", viewport %.0f,%.0f %.0fx%.0f",
		    work->viewportRect[0], work->viewportRect[1], work->viewportRect[2],
		    work->viewportRect[3]);
	if (at < sizeof(text) && work->hasScissorRect)
		at += (size_t)snprintf(text + at, sizeof(text) - at, ", scissor %u,%u %ux%u",
		    work->scissorRect[0], work->scissorRect[1], work->scissorRect[2],
		    work->scissorRect[3]);
	if (at < sizeof(text) && work->indexBuffer != nil) {
		/* the first indices as drawn: Metal's index type 0 is 16-bit, 1 is 32-bit */
		const uint8_t *base = (const uint8_t *)[(id<MTLBuffer>)work->indexBuffer contents];
		unsigned size = work->indexType == 0 ? 2 : 4;
		at += (size_t)snprintf(text + at, sizeof(text) - at, ", indices at %zu:",
		    work->indexBufferOffset);
		for (unsigned i = 0; base != NULL && i < work->vertexCount && i < 12 && at < sizeof(text); i++) {
			const uint8_t *p = base + work->indexBufferOffset + (size_t)i * size;
			unsigned v = size == 2 ? (unsigned)(p[0] | p[1] << 8) :
			    (unsigned)(p[0] | p[1] << 8 | p[2] << 16 | (unsigned)p[3] << 24);
			at += (size_t)snprintf(text + at, sizeof(text) - at, " %u", v);
		}
	}
	if (at < sizeof(text))
		snprintf(text + at, sizeof(text) - at, ", %u textures, %u buffers", work->textureCount,
		    work->count);
	strlcpy(rw_last_draw, text, sizeof(rw_last_draw));
	if (say)
		rw_print("%s\n", text);
}

/* `why` names the dump: "hung" for the draw the GPU did not finish, "refused" for a draw the
 * library would not run (stage names "hung-fragment", "refused-fragment" and so on). */
static void
rw_dump_kept_air(const void *render, const char *why)
{
	if (!rw_sync_draws())
		return;
	pthread_mutex_lock(&rw_kept_lock);
	for (unsigned i = 0; i < rw_kept_count; i++) {
		if (rw_kept[i].render != render)
			continue;
		char fragment[32], vertex[32];
		struct rw_kept_pipeline kept = rw_kept[i];
		[kept.vertex retain];
		[kept.fragment retain];
		pthread_mutex_unlock(&rw_kept_lock);
		snprintf(fragment, sizeof(fragment), "%s-fragment", why);
		snprintf(vertex, sizeof(vertex), "%s-vertex", why);
		/* Fragment first: the process can be killed before the dump ends, and the hangs
		 * so far came down to the fragment shader. */
		air_dump([kept.fragment bytes], [kept.fragment length], fragment, kept.fragment_name, false);
		air_dump([kept.vertex bytes], [kept.vertex length], vertex, kept.vertex_name, false);
		[kept.vertex release];
		[kept.fragment release];
		return;
	}
	pthread_mutex_unlock(&rw_kept_lock);
	rw_print("sync: pipeline %p was not kept, so its shaders cannot be printed\n", render);
}

/* The shaders of a pipeline whose draw the library refused, once per pipeline: the refusal names
 * a binding, and only the module says how the shader declares it. */
static void
rw_dump_refused_air(const void *render)
{
	static const void *dumped[16];
	static unsigned count;

	if (!rw_sync_draws())
		return;
	for (unsigned i = 0; i < count; i++)
		if (dumped[i] == render)
			return;
	if (count == sizeof(dumped) / sizeof(dumped[0]))
		return;
	dumped[count++] = render;
	rw_dump_kept_air(render, "refused");
}

/* "image+0xoffset" for an address inside a loaded image, the bare address otherwise. The offset is
 * from the image's own load address, so a library of ours is read with atos -l 0 and a shared cache
 * image by adding the base dsc.py images prints. */
static int
rw_where(char *out, size_t size, uintptr_t address)
{
	Dl_info where;
	int n;

	if (address != 0 && dladdr((void *)address, &where) != 0 && where.dli_fname != NULL) {
		const char *name = strrchr(where.dli_fname, '/');

		n = snprintf(out, size, " %s+0x%lx", name != NULL ? name + 1 : where.dli_fname,
		    (unsigned long)(address - (uintptr_t)where.dli_fbase));
	} else {
		n = snprintf(out, size, " %p", (void *)address);
	}
	/* the count written, so the caller's position never passes the end of its buffer */
	return n < 0 ? 0 : n >= (int)size ? (int)size - 1 : n;
}

/* Where the threads of this process were when a draw had run for a third of a second, or when a
 * commit stopped moving. The kernel's kern.annibale.thread_dump refuses a write from backboardd and
 * SpringBoard, which run as mobile; a process may read its own threads' registers without that, so
 * the snapshot is taken here instead. Per thread one line with the registers and one with pc, lr and
 * up to 16 return addresses from the frame chain. The chain is followed only inside the thread's own
 * stack, which is mapped for as long as the thread exists, and the thread keeps running while it is
 * read, so the deepest entries can belong to a frame that has already returned. */
static void
rw_print_threads(void)
{
	thread_act_array_t threads = NULL;
	mach_msg_type_number_t count = 0;

	if (task_threads(mach_task_self(), &threads, &count) != KERN_SUCCESS) {
		rw_print("annibale: stall: cannot list the threads of this process\n");
		return;
	}
	for (mach_msg_type_number_t i = 0; i < count; i++) {
		arm_thread_state64_t state;
		mach_msg_type_number_t state_count = ARM_THREAD_STATE64_COUNT;
		thread_identifier_info_data_t ident;
		mach_msg_type_number_t ident_count = THREAD_IDENTIFIER_INFO_COUNT;
		uintptr_t pc = 0, lr = 0, fp = 0, sp = 0;
		const char *image = "?";
		unsigned long long tid = 0;
		char frames[768];
		int used = 0;

		frames[0] = '\0';
		/* arm64e keeps the pointer fields opaque, so they come out through the accessors. */
		if (thread_get_state(threads[i], ARM_THREAD_STATE64, (thread_state_t)&state,
		    &state_count) == KERN_SUCCESS) {
			Dl_info where;
			pthread_t posix = pthread_from_mach_thread_np(threads[i]);
			uintptr_t top = posix != NULL ? (uintptr_t)pthread_get_stackaddr_np(posix) : 0;
			uintptr_t bottom = posix != NULL ? top - pthread_get_stacksize_np(posix) : 0;

			pc = (uintptr_t)__darwin_arm_thread_state64_get_pc(state);
			lr = (uintptr_t)__darwin_arm_thread_state64_get_lr(state);
			fp = (uintptr_t)__darwin_arm_thread_state64_get_fp(state);
			sp = (uintptr_t)__darwin_arm_thread_state64_get_sp(state);
			if (pc != 0 && dladdr((void *)pc, &where) != 0 && where.dli_fname != NULL)
				image = where.dli_fname;
			used += rw_where(frames + used, sizeof(frames) - (size_t)used, pc);
			used += rw_where(frames + used, sizeof(frames) - (size_t)used, lr);
			for (uintptr_t at = fp, depth = 0; depth < 16 && (at & 7) == 0 && at >= bottom &&
			    at + 16 <= top && used < (int)sizeof(frames) - 64; depth++) {
				uintptr_t next = ((const uintptr_t *)at)[0];
				uintptr_t back = (uintptr_t)ptrauth_strip(((void *const *)at)[1],
				    ptrauth_key_return_address);

				used += rw_where(frames + used, sizeof(frames) - (size_t)used, back);
				if (next <= at)
					break;
				at = next;
			}
		}
		if (thread_info(threads[i], THREAD_IDENTIFIER_INFO, (thread_info_t)&ident, &ident_count) ==
		    KERN_SUCCESS)
			tid = (unsigned long long)ident.thread_id;
		rw_print("annibale: stall pc %p lr %p fp %p sp %p (%s) tid %llu\n", (void *)pc, (void *)lr,
		    (void *)fp, (void *)sp, image, tid);
		rw_print("annibale: stall frames tid %llu:%s\n", tid, frames);
		mach_port_deallocate(mach_task_self(), threads[i]);
	}
	vm_deallocate(mach_task_self(), (vm_address_t)threads, count * sizeof(thread_t));
}

/*
 * ANNIBALE_DUMP_AIR=TEXT[,TEXT...]: the bitcode -[_MTLFunction bitcodeData] gives this driver for
 * the functions of a render pipeline whose name contains one of the TEXTs, once per function object
 * (NAME@ADDRESS, so each specialized variant) and at most 16 of them, base64 in lines of 96 characters: `air dump NAME: N bytes`, then
 * `air dump NAME K: ...`. A function the fragment stage links (RenderBox's custom_fn) is named
 * after the pipeline's fragment function, `FRAGMENT.custom_fn`. A specialized function's bitcode
 * is what _MTLLibrary made in process, which no file on disk holds; tools/k90auto/airdump.py
 * writes the modules back out for llvm-dis. The lines are paced at one per 2 ms: dumping 48
 * modules at once in render59 lost the first 38 pipelines' log lines.
 */
static void
rw_dump_air(id function, NSString *owner)
{
	static NSMutableSet *seen;
	static unsigned left = 16;
	enum { LINE = 96 };
	const char *text_wanted = getenv("ANNIBALE_DUMP_AIR");
	SEL bitcode = sel_getUid("bitcodeData");

	if (function == nil || ![function respondsToSelector:bitcode])
		return;
	@synchronized ([NSData class]) {
		/* Specialized variants share a name; the object address tells them apart. */
		NSString *name = owner != nil ? [NSString stringWithFormat:@"%@.%@@%p", owner, [function name], function]
					      : [NSString stringWithFormat:@"%@@%p", [function name], function];
		NSData *air = ((NSData *(*)(id, SEL))objc_msgSend)(function, bitcode);

		BOOL named = NO;

		for (NSString *text in [@(text_wanted ? text_wanted : "") componentsSeparatedByString:@","])
			named = named || (text.length > 0 && name != nil && [name containsString:text]);
		if (left == 0 || name == nil || air == nil || !named || [seen containsObject:name])
			return;
		if (seen == nil)
			seen = [[NSMutableSet alloc] init];
		[seen addObject:name];
		left--;

		const char *text = [[air base64EncodedStringWithOptions:0] UTF8String];
		size_t length = strlen(text);

		rw_print("air dump %s: %lu bytes\n", [name UTF8String], (unsigned long)[air length]);
		for (size_t at = 0; at < length; at += LINE) {
			rw_print("air dump %s %zu: %.*s\n", [name UTF8String], at / LINE,
			    (int)MIN((size_t)LINE, length - at), text + at);
			usleep(2000);
		}
	}
}

static void
rw_dump_pipeline_air(MTLRenderPipelineDescriptor *descriptor)
{
	if (getenv("ANNIBALE_DUMP_AIR") == NULL)
		return;
	/* a labelled pipeline's functions go under its label, which TEXT can then name; the label
	 * becomes one word of letters, digits, '.', '-' and '_' (airdump.py's NAME, a file name) */
	NSString *owner = nil;
	if ([descriptor label] != nil) {
		NSMutableString *word = [[descriptor label] mutableCopy];
		NSCharacterSet *other = [[NSCharacterSet characterSetWithCharactersInString:
		    @"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789.-_"] invertedSet];

		for (NSRange r = [word rangeOfCharacterFromSet:other]; r.location != NSNotFound;
		     r = [word rangeOfCharacterFromSet:other])
			[word replaceCharactersInRange:r withString:@"_"];
		owner = [word autorelease];
	}
	rw_dump_air([descriptor vertexFunction], owner);
	rw_dump_air([descriptor fragmentFunction], owner);
	id linked = [descriptor respondsToSelector:@selector(fragmentLinkedFunctions)]
	    ? [descriptor fragmentLinkedFunctions] : nil;
	for (id function in [linked privateFunctions])
		rw_dump_air(function, [[descriptor fragmentFunction] name]);
	for (id function in [linked functions])
		rw_dump_air(function, [[descriptor fragmentFunction] name]);
}

/*
 * Single-frame Render Pass Audit.
 * Triggered via ANNIBALE_AUDIT_FRAME (e.g. "1", "all", or commit number)
 * or via Darwin notification "com.annibale.audit.pass".
 * Audits attachments, pixel formats, dimensions, sample counts, memory type, load/store actions,
 * and checks for pure black store actions.
 */
static _Atomic int rw_audit_wanted_frame = -1;
static _Atomic bool rw_audit_active = false;

static void
rw_audit_setup_notify(void)
{
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		int token;
		notify_register_dispatch("com.annibale.audit.pass", &token, dispatch_get_main_queue(), ^(int t) {
			(void)t;
			atomic_store_explicit(&rw_audit_active, true, memory_order_release);
			rw_print("audit: single-frame pass audit requested via notification\n");
		});
	});
}

static bool
rw_audit_frame_active(unsigned commit)
{
	rw_audit_setup_notify();
	int wanted = atomic_load_explicit(&rw_audit_wanted_frame, memory_order_acquire);
	if (wanted < 0) {
		const char *env = getenv("ANNIBALE_AUDIT_FRAME");
		int parsed = -2;
		if (env != NULL) {
			if (strcmp(env, "all") == 0)
				parsed = 0;
			else
				parsed = atoi(env);
		}
		int expected = wanted;
		atomic_compare_exchange_strong_explicit(&rw_audit_wanted_frame, &expected, parsed,
							memory_order_acq_rel, memory_order_acquire);
		wanted = atomic_load_explicit(&rw_audit_wanted_frame, memory_order_acquire);
	}
	if (wanted >= 0) {
		if (wanted == 0 || commit == (unsigned)wanted)
			return true;
	}
	return atomic_load_explicit(&rw_audit_active, memory_order_acquire);
}

static void
rw_audit_commit_begin(NSArray *works, unsigned commit)
{
	if (!rw_audit_frame_active(commit))
		return;
	rw_print("audit-pass begin: commit %u total_works %lu\n", commit, (unsigned long)[works count]);
}

static void
rw_audit_render_work(AnnibaleMetalWork *work, unsigned commit, unsigned index)
{
	if (!rw_audit_frame_active(commit) || work == nil || work->render == nil)
		return;

	void *pipeline_render = ((void *(*)(id, SEL))objc_msgSend)(work->render, sel_registerName("render"));
	rw_print("audit-pass work %u: pipeline %p prim %u vert %u+%u\n",
	    index, pipeline_render, work->primitive, work->vertexStart, work->vertexCount);

	for (unsigned i = 0; i < work->colorCount; i++) {
		id tex = work->color[i];
		if (tex == nil)
			continue;
		BOOL is_surface = [(id<MTLTexture>)tex iosurface] != NULL;
		BOOL is_clear = work->clears;
		BOOL is_discard = (work->discards & (1u << i)) != 0;
		const char *load_str = is_clear ? "clear" : is_discard ? "dontCare" : "load";
		const char *store_str = work->resolve[i] != nil ? "resolve" : "store";

		rw_print("audit-pass color %u: %lux%lu format %lu s%lu mem=%s load=%s store=%s%s\n",
		    i,
		    (unsigned long)[(id<MTLTexture>)tex width],
		    (unsigned long)[(id<MTLTexture>)tex height],
		    (unsigned long)[(id<MTLTexture>)tex pixelFormat],
		    (unsigned long)[(id<MTLTexture>)tex sampleCount],
		    is_surface ? "surface" : "own",
		    load_str, store_str,
		    is_clear ? " [cleared]" : "");

		if (mesa.texture_thumbnail != NULL) {
			uint8_t sample_rgba[16 * 16 * 4];
			SEL mt_sel = sel_registerName("mesaTexture");
			struct rwa_texture *mt = [tex respondsToSelector:mt_sel]
			    ? ((struct rwa_texture *(*)(id, SEL))objc_msgSend)(tex, mt_sel) : NULL;
			if (mt != NULL && mesa.texture_thumbnail(mt, 16, 16, sample_rgba) == 0) {
				bool all_black = true;
				for (int p = 0; p < 16 * 16; p++) {
					if (sample_rgba[p * 4 + 0] > 2 ||
					    sample_rgba[p * 4 + 1] > 2 ||
					    sample_rgba[p * 4 + 2] > 2) {
						all_black = false;
						break;
					}
				}
				if (all_black) {
					rw_print("audit-warn: pass %u work %u color %u drew pure black (size %lux%lu, format %lu)\n",
					    commit, index, i,
					    (unsigned long)[(id<MTLTexture>)tex width],
					    (unsigned long)[(id<MTLTexture>)tex height],
					    (unsigned long)[(id<MTLTexture>)tex pixelFormat]);
				}
			}
		}
	}

	if (work->depth != nil) {
		id dtex = work->depth;
		rw_print("audit-pass depth: %lux%lu format %lu load=%s%s\n",
		    (unsigned long)[(id<MTLTexture>)dtex width],
		    (unsigned long)[(id<MTLTexture>)dtex height],
		    (unsigned long)[(id<MTLTexture>)dtex pixelFormat],
		    work->clearsDepth ? "clear" : "load",
		    work->clearsStencil ? " stencil_clear" : "");
	}
}

static void
rw_audit_commit_end(unsigned commit)
{
	if (!rw_audit_frame_active(commit))
		return;
	rw_print("audit-pass end: commit %u\n", commit);
	atomic_store_explicit(&rw_audit_active, false, memory_order_release);
}


/*
 * A BLEND LINE, deduplicated the way a repeated refusal is -- but on the CONTENT and not on
 * the call site, which is the difference between this and RW_AGAIN above.
 *
 * These lines are the measurement this driver exists to make, and they repeat enormously:
 * the window server built 127 pipelines in logs/080121-run.log and printed 240 attachment
 * lines, and there were THIRTEEN DISTINCT ONES among them. One boot of Resident Evil 4
 * would be a different order of magnitude -- 7 879 modules in its library -- and the
 * loader keeps the first 256 KB of a log and the last megabyte and drops the middle, which
 * is how 862 identical drawable refusals once pushed out the lines saying whether the game
 * had launched at all.
 *
 * So a line is printed the first time its exact content is seen and then on powers of two
 * of that content's own count, carrying the count. RW_AGAIN cannot do this: its counter is
 * per call site, so it would have suppressed twelve of those thirteen as if they were
 * repetitions of the first.
 *
 * Returns whether it printed, so the caller can attach the pipeline's LABEL to a line that
 * is new -- the label is what names the blend mode, and one per distinct configuration is
 * the whole of what it has to say.
 *
 * 32 entries is more than twice the thirteen a whole boot of the compositor produced, and
 * past it every further distinct line shares one counter rather than being dropped: a table
 * that silently stopped reporting would be the same instrument failure as the flood.
 */
static bool
rw_blend_line(unsigned attachment, unsigned format, const struct rwa_color_blend *b)
{
	static struct {
		unsigned attachment, format;
		struct rwa_color_blend b;
		unsigned long times;
	} seen[32];
	static unsigned nseen;
	static unsigned long beyond;
	unsigned long *times = NULL;

	for (unsigned i = 0; i < nseen; i++) {
		if (seen[i].attachment == attachment && seen[i].format == format &&
		    memcmp(&seen[i].b, b, sizeof(*b)) == 0) {
			times = &seen[i].times;
			break;
		}
	}
	if (times == NULL && nseen < sizeof(seen) / sizeof(seen[0])) {
		seen[nseen].attachment = attachment;
		seen[nseen].format = format;
		seen[nseen].b = *b;
		times = &seen[nseen].times;
		nseen++;
	}
	if (times == NULL) {
		times = &beyond;
	}
	if ((++*times & (*times - 1)) != 0) {
		return false;
	}
	rw_print("blend: attachment %u format %u blend %u rgb %u/%u op %u alpha %u/%u op %u "
	         "writeMask 0x%x\n", attachment, format, b->blending_enabled,
	         b->source_rgb_blend_factor, b->destination_rgb_blend_factor,
	         b->rgb_blend_operation, b->source_alpha_blend_factor,
	         b->destination_alpha_blend_factor, b->alpha_blend_operation, b->write_mask);
	if (*times > 1) {
		rw_print("  ... and that is the %lu'th pipeline asking for exactly that%s\n",
		         *times, times == &beyond ? ", counting every configuration past the "
		                                    "thirty-two this keeps apart" : "");
	}
	return true;
}

/* The same, for what the LIBRARY made of it: four distinct lines in that whole boot. */
static void
rw_blend_result(unsigned enabled_mask, unsigned write_masks)
{
	static struct { unsigned enabled, masks; unsigned long times; } seen[16];
	static unsigned nseen;
	static unsigned long beyond;
	unsigned long *times = NULL;

	for (unsigned i = 0; i < nseen; i++) {
		if (seen[i].enabled == enabled_mask && seen[i].masks == write_masks) {
			times = &seen[i].times;
			break;
		}
	}
	if (times == NULL && nseen < sizeof(seen) / sizeof(seen[0])) {
		seen[nseen].enabled = enabled_mask;
		seen[nseen].masks = write_masks;
		times = &seen[nseen].times;
		nseen++;
	}
	if (times == NULL) {
		times = &beyond;
	}
	if ((++*times & (*times - 1)) != 0) {
		return;
	}
	rw_print("blend: the library blends attachments 0x%x and writes 0x%08x (four Gallium "
	         "bits per attachment, R 0x1 .. A 0x8)\n", enabled_mask, write_masks);
	if (*times > 1) {
		rw_print("  ... and that is the %lu'th pipeline it made that of\n", *times);
	}
}

