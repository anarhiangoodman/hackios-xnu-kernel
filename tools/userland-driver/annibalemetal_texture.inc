/* Texture ownership, IOSurface properties and Metal texture operations, and the textures a buffer
 * makes over its own memory. */

/* A texture's descriptor in one line, for the refusals this file makes itself. The compiler
 * library puts the same line in front of its own refusals (texture_shape_summary). */
static const char *
rw_shape_text(const struct rwa_texture_shape *s, char *out, size_t size)
{
	snprintf(out, size, "pixel format %u, type %u, %ux%ux%u, %u levels, arrayLength %u, "
		 "sampleCount %u, usage %#x", s->pixel_format, s->type, s->width, s->height, s->depth,
		 s->mip_levels, s->array_length, s->sample_count, s->usage);
	return out;
}

/* `-replaceRegion:` receives `MTLRegion` by value and reads six NSUInteger fields out of it. The
 * region is printed as six machine words before anything reads a field, because whether those six
 * words hold `origin.{x,y,z}` then `size.{width,height,depth}` is the question: a caller compiled
 * against a different width or packing still lands exactly 48 bytes here, and the only sign would be
 * zeros where a size should be. Eight lines per process, so a run that calls this often still
 * leaves room for everything else in the log ring.
 */
_Static_assert(sizeof(MTLRegion) == 48, "MTLRegion is six 64-bit fields: three origin, three size");

static uint64_t
region_words_now(void)
{
	struct mach_timebase_info tb = { 0, 0 };

	mach_timebase_info(&tb);
	return mach_absolute_time() * tb.numer / tb.denom / 1000;
}

static void
region_words(const void *texture, const uint64_t *word, const void *bytes)
{
	char line[192];
	int n = snprintf(line, sizeof(line),
			 "tl: q %p %llx %llx %llx %llx %llx %llx %llu %p\n", texture,
			 (unsigned long long)word[0], (unsigned long long)word[1],
			 (unsigned long long)word[2], (unsigned long long)word[3],
			 (unsigned long long)word[4], (unsigned long long)word[5],
			 (unsigned long long)region_words_now(), bytes);

	if (n > 0) {
		(void)write(STDOUT_FILENO, line,
			    (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);
	}
}

/* The same six words as `tl: q`, printed only when the caller's byte pointer cannot be a normal
 * address: heap and stack addresses on this target leave the top 16 bits clear, and the value that
 * reaches `rwa_texture_write` as `bytes` in the faulting round has them set. A null pointer is
 * printed too, since that is the other way this call is wrong. `stride` rides along because the
 * pointer and the stride together decide whether the write is a whole level or a bad argument.
 */
static void
region_words_suspect(const void *texture, const uint64_t *word, const void *bytes, size_t stride)
{
	char line[224];
	int n = snprintf(line, sizeof(line),
			 "tl: q2 %p %llx %llx %llx %llx %llx %llx %p %zu %llu\n", texture,
			 (unsigned long long)word[0], (unsigned long long)word[1],
			 (unsigned long long)word[2], (unsigned long long)word[3],
			 (unsigned long long)word[4], (unsigned long long)word[5], bytes, stride,
			 (unsigned long long)region_words_now());

	if (n > 0) {
		(void)write(STDOUT_FILENO, line,
			    (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1);
	}
}

@implementation AnnibaleMetalTexture

+ (instancetype)allocWithZone:(NSZone *)zone
{
	__atomic_add_fetch(&rw_textures_alive, 1, __ATOMIC_RELAXED);
	return [super allocWithZone:zone];
}

+ (void)load
{
	/* MTLTexture is what an application sees. MTLTextureImplementation is what Metal
	 * itself checks: -[MTLRenderPassColorAttachmentDescriptorInternal setTexture:]
	 * (0x181a350a0) asks conformsToProtocol: for it and reports "texture is not a
	 * MTLTextureImplementation." Only the conformance is tested on that path -- nothing
	 * sends its 68 members -- so declaring it is honest and is what lets a texture of ours
	 * be a render target at all. */
	const char *names[] = { "MTLTexture", "MTLTextureImplementation" };

	for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		Protocol *p = objc_getProtocol(names[i]);

		if (p == NULL) {
			continue;
		}
		if (!class_conformsToProtocol(self, p) && !class_addProtocol(self, p)) {
			rw_print("class_addProtocol(%s) refused\n", names[i]);
		}
	}
}

- (instancetype)initWithAnnibaleDevice:(AnnibaleMetalDevice *)device
			      texture:(struct rwa_texture *)texture
				shape:(const struct rwa_texture_shape *)shape
			    iosurface:(CFTypeRef)surface plane:(NSUInteger)plane
{
	self = [super init];
	if (self == nil) {
		mesa.texture_destroy(texture);
		return nil;
	}
	_owner = [device retain];
	_texture = texture;
	_shape = *shape;
	_iosurface = surface ? CFRetain(surface) : NULL;
	_iosurfacePlane = plane;
	if (__builtin_expect(rw_g32_probe_limit() != 0, 0)) {
		rw_g32_probe_tex_create(&_shape, _iosurface != NULL ? 1 : 0);
	}
	return self;
}

- (void)dealloc
{
	__atomic_sub_fetch(&rw_textures_alive, 1, __ATOMIC_RELAXED);
	if (_texture != NULL) {
		mesa.texture_destroy(_texture);
		_texture = NULL;
	}
	if (_rotationStorage != NULL) {
		mesa.texture_destroy(_rotationStorage);
	}
	if (_iosurface != NULL) {
		CFRelease(_iosurface);
	}
	[_parentTexture release];
	[_buffer release];   /* after the texture, whose copy-back reads the buffer */
	[_owner release];    /* AIR resources require the device through destruction. */
	[super dealloc];
}

- (void)annibaleSetBuffer:(id)buffer offset:(NSUInteger)offset bytesPerRow:(NSUInteger)bytesPerRow
{
	[_buffer release];
	_buffer = [buffer retain];
	_bufferOffset = offset;
	_bufferBytesPerRow = bytesPerRow;
}

- (void)annibaleApplyDescriptorSwizzle:(id)descriptor
{
	if (descriptor == nil || ![descriptor respondsToSelector:@selector(swizzle)])
		return;
	MTLTextureSwizzleChannels sw = [(MTLTextureDescriptor *)descriptor swizzle];
	_swizzle = sw;
	_hasSwizzle = YES;
	BOOL identity = sw.red == MTLTextureSwizzleRed && sw.green == MTLTextureSwizzleGreen &&
			sw.blue == MTLTextureSwizzleBlue && sw.alpha == MTLTextureSwizzleAlpha;
	if (!identity && mesa.texture_set_swizzle != NULL && _texture != NULL) {
		mesa.texture_set_swizzle(_texture, (uint8_t)sw.red, (uint8_t)sw.green,
					 (uint8_t)sw.blue, (uint8_t)sw.alpha);
	}
}

/* The surface a texture read through a copy stands for (rw_surface_through_copy), so that
 * -iosurface answers it. */
- (void)annibaleSetSurface:(CFTypeRef)surface plane:(NSUInteger)plane
{
	if (_iosurface != NULL)
		CFRelease(_iosurface);
	_iosurface = surface ? CFRetain(surface) : NULL;
	_iosurfacePlane = plane;
}

- (struct rwa_texture *)mesaTexture { return _texture; }

- (id)device                       { return _owner; }
- (NSUInteger)width                { return _shape.width; }
- (NSUInteger)height               { return _shape.height; }
- (NSUInteger)depth                { return _shape.depth; }
- (NSUInteger)mipmapLevelCount     { return _shape.mip_levels; }
- (NSUInteger)arrayLength          { return _shape.array_length; }
- (NSUInteger)sampleCount          { return _shape.sample_count; }
- (NSUInteger)pixelFormat          { return _shape.pixel_format; }
- (NSUInteger)textureType          { return _shape.type; }
- (NSUInteger)usage                { return _shape.usage; }
- (BOOL)isFramebufferOnly          { return NO; }
- (BOOL)allowGPUOptimizedContents  { return NO; }
- (id)parentTexture                { return _parentTexture; }
- (NSUInteger)parentRelativeLevel  { return _parentRelativeLevel; }
- (NSUInteger)parentRelativeSlice  { return _parentRelativeSlice; }
- (id)buffer                       { return _buffer; }
- (NSUInteger)bufferOffset         { return _bufferOffset; }
- (NSUInteger)bufferBytesPerRow    { return _bufferBytesPerRow; }
- (IOSurfaceRef)iosurface          { return (IOSurfaceRef)_iosurface; }
- (NSUInteger)iosurfacePlane       { return _iosurfacePlane; }
/* MTLStorageModeShared, except for a multisample texture, which Metal does not allow to be
 * one: "MTLTextureDescriptor: Multisample textures cannot be allocated with
 * MTLStorageModeShared on this device" is Metal's own sentence, in the framework's own
 * __cstring and not in the validation layer. Answering Private for one is not bookkeeping
 * -- Shared is what makes -replaceRegion: and -getBytes: legal, and those are exactly the
 * two calls the compiler library refuses on a multisample texture (and refuses because
 * neither side can give the samples of a texel a defined order through a map). So the
 * storage mode this reports and the calls that work on it say the same thing. */
- (NSUInteger)storageMode
{
	return _shape.sample_count > 1 ? 2 : 0;   /* MTLStorageModePrivate : Shared */
}
- (NSUInteger)cpuCacheMode         { return 1; }
- (NSUInteger)resourceOptions      { return 0; }
- (NSUInteger)hazardTrackingMode   { return 0; }
- (NSUInteger)allocatedSize        { return 0; }   /* not accounted for yet, and says so */
- (NSUInteger)setPurgeableState:(NSUInteger)state
{
	char why[256] = { 0 };

	if (_texture == NULL || mesa.texture_set_purgeable == NULL) {
		return 2;   /* MTLPurgeableStateNonVolatile */
	}
	if (state != 1 && state != 2) {
		if (_iosurface != NULL || _parentTexture != NULL || _buffer != NULL ||
		    __atomic_load_n(&commit_in_flight, __ATOMIC_ACQUIRE) != 0) {
			return mesa.texture_set_purgeable(_texture, 1, NULL, 0);
		}
	}
	return mesa.texture_set_purgeable(_texture, (unsigned)state, why, sizeof(why));
}
- (id)heap                         { return rw_resource_heap(self); }
- (NSUInteger)heapOffset           { return rw_resource_heap_offset(self); }
- (BOOL)isAliasable                { return NO; }
- (void)makeAliasable              { }

- (void)replaceRegion:(MTLRegion)region
	  mipmapLevel:(NSUInteger)level
		slice:(NSUInteger)slice
	    withBytes:(const void *)bytes
	  bytesPerRow:(NSUInteger)stride
	bytesPerImage:(NSUInteger)image
{
	char why[256] = { 0 };
	{
		static unsigned printed;

		if (printed < 8) {
			printed++;
			region_words(_texture, (const uint64_t *)&region, bytes);
		}
	}
	unsigned origin[3] = { (unsigned)region.origin.x, (unsigned)region.origin.y,
			       (unsigned)region.origin.z };
	unsigned size[3] = { (unsigned)region.size.width, (unsigned)region.size.height,
			     (unsigned)region.size.depth };

	if (bytes == NULL || (uintptr_t)bytes >> 48)
		region_words_suspect(_texture, (const uint64_t *)&region, bytes, (size_t)stride);

	(void)image;
	/* An Apple GPU reads a PVRTC level here as its blocks in Morton order whatever bytesPerRow
	 * says (Metal's debug layer requires 0: "bytesPerRow must be 0 for %s"), and a stride of 0 is
	 * how rwa_texture_write is told that order; a non-zero one would mean rows of blocks. */
	if (_shape.pixel_format >= 160 && _shape.pixel_format <= 167)
		stride = 0;
	/* Counted here because rwa_texture_write lives in the compiler library, which this round
	 * does not touch; this method is its only caller. */
	__atomic_add_fetch(&hb_texwrite, 1, __ATOMIC_RELAXED);
	int rc = mesa.texture_write(_texture, (unsigned)level, (unsigned)slice, origin, size, bytes,
				    stride, why, sizeof(why));
	if (rc != 0) {
		rw_print("writing texels: %s\n", why);
	}
	if (__builtin_expect(rw_g32_probe_limit() != 0, 0)) {
		rw_g32_probe_tex_write(&_shape, size[0], size[1], bytes, stride, rc);
	}
}

- (void)replaceRegion:(MTLRegion)region
	  mipmapLevel:(NSUInteger)level
	    withBytes:(const void *)bytes
	  bytesPerRow:(NSUInteger)stride
{
	[self replaceRegion:region mipmapLevel:level slice:0 withBytes:bytes bytesPerRow:stride
	      bytesPerImage:0];
}

- (void)getBytes:(void *)bytes
     bytesPerRow:(NSUInteger)stride
   bytesPerImage:(NSUInteger)image
      fromRegion:(MTLRegion)region
     mipmapLevel:(NSUInteger)level
	   slice:(NSUInteger)slice
{
	char why[256] = { 0 };
	unsigned origin[3] = { (unsigned)region.origin.x, (unsigned)region.origin.y,
			       (unsigned)region.origin.z };
	unsigned size[3] = { (unsigned)region.size.width, (unsigned)region.size.height,
			     (unsigned)region.size.depth };

	(void)image;
	if (mesa.texture_read(_texture, (unsigned)level, (unsigned)slice, origin, size, bytes,
			      stride, why, sizeof(why)) != 0) {
		rw_print("reading texels: %s\n", why);
	}
}

- (void)getBytes:(void *)bytes
     bytesPerRow:(NSUInteger)stride
      fromRegion:(MTLRegion)region
     mipmapLevel:(NSUInteger)level
{
	[self getBytes:bytes bytesPerRow:stride bytesPerImage:0 fromRegion:region
	   mipmapLevel:level slice:0];
}

- (BOOL)annibaleReadDepth:(float *)depth
		 stencil:(uint8_t *)stencil
	      fromRegion:(MTLRegion)region
{
	char why[256] = { 0 };
	unsigned origin[3] = { (unsigned)region.origin.x, (unsigned)region.origin.y,
			       (unsigned)region.origin.z };
	unsigned size[3] = { (unsigned)region.size.width, (unsigned)region.size.height,
			     (unsigned)region.size.depth };

	if (mesa.depth_read == NULL) {
		rw_print("this compiler library has no rwa_depth_read, so it is "
		         "older than this driver and cannot say what a depth buffer holds\n");
		return NO;
	}
	if (mesa.depth_read(_texture, 0, 0, origin, size, depth, stencil, why,
			    sizeof(why)) != 0) {
		rw_print("reading the depth of a texture: %s\n", why);
		return NO;
	}
	return YES;
}

/* A view of a texture is another texture over the same resource (rwa_texture_view), read
 * and rendered in its own format, over a run of the texture's levels. It keeps the texture it
 * came from, which -parentTexture answers. */
- (id)annibaleViewWithPixelFormat:(NSUInteger)format
			  levels:(NSRange)levels
			  slices:(NSRange)slices
			    type:(NSUInteger)type
			 swizzle:(MTLTextureSwizzleChannels)swizzle
{
	char why[256] = { 0 };
	struct rwa_texture_shape shape = _shape;
	struct rwa_texture *view;
	AnnibaleMetalTexture *texture;
	unsigned first = (unsigned)levels.location;
	unsigned num_levels = (unsigned)levels.length;

	if (mesa.texture_view == NULL) {
		RW_ONCE("this compiler library has no rwa_texture_view; a texture view is nil\n");
		return nil;
	}
	view = mesa.texture_view(_texture, (unsigned)format, first, num_levels, why,
				 sizeof(why));
	if (view == NULL) {
		char described[192];

		rw_print("texture view as format %lu, type %lu, levels %u+%u of %s: %s\n",
			 (unsigned long)format, (unsigned long)type, first, num_levels,
			 rw_shape_text(&_shape, described, sizeof(described)), why);
		return nil;
	}
	if (mesa.texture_set_view_slices != NULL) {
		mesa.texture_set_view_slices(view, (unsigned)type, (unsigned)slices.location,
					     (unsigned)slices.length);
	}
	BOOL identity = swizzle.red == MTLTextureSwizzleRed &&
			swizzle.green == MTLTextureSwizzleGreen &&
			swizzle.blue == MTLTextureSwizzleBlue &&
			swizzle.alpha == MTLTextureSwizzleAlpha;
	if (mesa.texture_set_swizzle != NULL && (!identity || _hasSwizzle)) {
		mesa.texture_set_swizzle(view, (uint8_t)swizzle.red, (uint8_t)swizzle.green,
					 (uint8_t)swizzle.blue, (uint8_t)swizzle.alpha);
	}
	shape.pixel_format = (unsigned)format;
	shape.type = (unsigned)type;
	shape.width = MAX(shape.width >> first, 1u);
	if (shape.height)
		shape.height = MAX(shape.height >> first, 1u);
	if (shape.depth)
		shape.depth = MAX(shape.depth >> first, 1u);
	shape.mip_levels = num_levels;
	shape.array_length = (type == MTLTextureType1DArray || type == MTLTextureType2DArray)
				? (unsigned)slices.length
				: (type == MTLTextureTypeCubeArray ? MAX((unsigned)slices.length / 6u, 1u) : 1u);
	texture = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:_owner texture:view
							       shape:&shape iosurface:_iosurface plane:_iosurfacePlane];
	if (texture != nil) {
		texture->_parentTexture = [self retain];
		texture->_parentRelativeLevel = levels.location;
		texture->_parentRelativeSlice = slices.location;
		texture->_swizzle = swizzle;
		texture->_hasSwizzle = YES;
	}
	return texture;
}

- (id)annibaleViewWithPixelFormat:(NSUInteger)format levels:(NSRange)levels
{
	NSUInteger layers = _shape.type == MTLTextureTypeCube || _shape.type == MTLTextureTypeCubeArray
				? 6 * MAX(_shape.array_length, 1) : MAX(_shape.array_length, 1);
	return [self annibaleViewWithPixelFormat:format levels:levels slices:NSMakeRange(0, layers)
					   type:_shape.type
					swizzle:[self swizzle]];
}

- (id)newTextureViewWithPixelFormat:(NSUInteger)format
{
	return [self annibaleViewWithPixelFormat:format
					 levels:NSMakeRange(0, MAX(_shape.mip_levels, 1))];
}

/*
 * THE REST OF WHAT <MTLTexture>, <MTLTextureSPI>, <MTLResource> AND <MTLResourceSPI>
 * REQUIRE: 27 methods with no answer anywhere in this chain before this section.
 */
- (id)newTextureViewWithPixelFormat:(NSUInteger)format
			textureType:(NSUInteger)type
			     levels:(NSRange)levels
			     slices:(NSRange)slices
			    swizzle:(MTLTextureSwizzleChannels)swizzle
{
	NSUInteger layers = _shape.type == MTLTextureTypeCube || _shape.type == MTLTextureTypeCubeArray
				? 6 * MAX(_shape.array_length, 1) : MAX(_shape.array_length, 1);

	BOOL type_ok = (type == _shape.type) ||
		(type == MTLTextureType1D && _shape.type == MTLTextureType1DArray) ||
		(type == MTLTextureType1DArray && _shape.type == MTLTextureType1D) ||
		(type == MTLTextureType2D && _shape.type == MTLTextureType2DArray) ||
		(type == MTLTextureType2DArray && _shape.type == MTLTextureType2D) ||
		(type == MTLTextureTypeCube && _shape.type == MTLTextureTypeCubeArray) ||
		(type == MTLTextureTypeCubeArray && _shape.type == MTLTextureTypeCube);

	if (!type_ok) {
		rw_print("texture view: requested type %lu incompatible with texture type %u\n",
			 (unsigned long)type, _shape.type);
		return nil;
	}

	if (slices.location >= layers) {
		rw_print("texture view: slice location %lu >= total slices %lu\n",
			 (unsigned long)slices.location, (unsigned long)layers);
		return nil;
	}
	NSUInteger valid_slices = MIN(MAX(slices.length, 1), layers - slices.location);
	NSRange eff_slices = NSMakeRange(slices.location, valid_slices);

	NSUInteger max_mips = MAX(_shape.mip_levels, 1);
	if (levels.location >= max_mips) {
		rw_print("texture view: level location %lu >= mip levels %lu\n",
			 (unsigned long)levels.location, (unsigned long)max_mips);
		return nil;
	}
	NSUInteger valid_levels = MIN(MAX(levels.length, 1), max_mips - levels.location);
	NSRange eff_levels = NSMakeRange(levels.location, valid_levels);

	return [self annibaleViewWithPixelFormat:format levels:eff_levels slices:eff_slices
					   type:type swizzle:swizzle];
}

- (id)newTextureViewWithPixelFormat:(NSUInteger)format
			textureType:(NSUInteger)type
			     levels:(NSRange)levels
			     slices:(NSRange)slices
{
	return [self newTextureViewWithPixelFormat:format textureType:type levels:levels
					    slices:slices
					   swizzle:[self swizzle]];
}

- (id)newSharedTextureHandle { return nil; }   /* nothing here is shared between processes */

/* Served out of the shape this texture was made with, which is the only place that
 * knowledge exists: a cube is six faces, everything else is one. */
- (NSUInteger)numFaces
{
	return _shape.type == MTLTextureTypeCube || _shape.type == MTLTextureTypeCubeArray ? 6 : 1;
}

- (MTLTextureSwizzleChannels)swizzle
{
	if (_hasSwizzle)
		return _swizzle;
	return MTLTextureSwizzleChannelsMake(MTLTextureSwizzleRed, MTLTextureSwizzleGreen,
					     MTLTextureSwizzleBlue, MTLTextureSwizzleAlpha);
}

- (unsigned int)swizzleKey
{
	MTLTextureSwizzleChannels s = [self swizzle];
	return (unsigned int)(s.red | (s.green << 8) | (s.blue << 16) | (s.alpha << 24));
}
/* Nothing here is a view, so every texture is its own root, and nil is what Apple's own
 * resource answers for one that was allocated rather than derived. */
- (id)rootResource { return nil; }

/*
 * True by construction, and each is a sentence about this driver rather than a shrug:
 *
 *   - nothing aliases: each texture is its own allocation of the compiler library's, a
 *     heap's too, and -makeAliasable does nothing, so "does this overlap that" is NO for
 *     every pair, for certain;
 *   - nothing is compressed: the library allocates surfaces with no lossless-compression
 *     metadata, so there is no compression and nothing to feed back;
 *   - nothing is sparse: there is no tail, so its size and its first mipmap are zero;
 *   - nothing is a drawable: a texture of this driver never comes from a CAMetalLayer, it is
 *     the attachment a pass draws into and -getBytes: reads back;
 *   - nothing is purgeable or incomplete, for the reason written over the buffer's pair.
 */
- (BOOL)doesAliasResource:(id)resource { (void)resource; return NO; }
- (BOOL)doesAliasAnyResources:(const id *)resources count:(NSUInteger)count
{
	(void)resources; (void)count;
	return NO;
}
- (BOOL)doesAliasAllResources:(const id *)resources count:(NSUInteger)count
{
	(void)resources; (void)count;
	return NO;
}
- (BOOL)isCompressed             { return NO; }
- (NSInteger)compressionFeedback { return 0; }
- (BOOL)isSparse                 { return NO; }
- (NSUInteger)firstMipmapInTail  { return 0; }
- (NSUInteger)tailSizeInBytes    { return 0; }
- (BOOL)isShareable              { return NO; }
- (BOOL)isDrawable               { return NO; }
- (BOOL)isComplete               { return YES; }
- (void)waitUntilComplete        { }
- (BOOL)isPurgeable
{
	if (_texture != NULL && mesa.texture_is_purgeable != NULL) {
		return mesa.texture_is_purgeable(_texture) ? YES : NO;
	}
	return NO;
}
- (NSUInteger)protectionOptions  { return 0; }
- (NSUInteger)unfilteredResourceOptions { return [self resourceOptions]; }
/* Rotation is set only for a display attachment with transposed IOSurface storage. */
- (NSUInteger)rotation { return _rotationStorage != NULL ? 3 : 0; }
- (struct rwa_texture *)annibaleRotationStorage { return _rotationStorage; }

- (void)annibaleSetRotationStorage:(struct rwa_texture *)storage
{
	_rotationStorage = storage;
}
/*
 * The identifier an argument buffer would hold for this texture. This driver has no
 * argument buffers -- the device answers no to every tier of them -- and the compiler
 * library hands out no bindless handle, so there is no identifier to give; zero is the one
 * value that cannot be mistaken for a resource, and it is said once because a caller that
 * asks is a caller that was about to write it into a buffer a shader reads.
 */
- (MTLResourceID)gpuResourceID
{
	MTLResourceID resourceID = { 0 };

	RW_ONCE("a GPU resource ID was asked of a texture; this driver has no "
		"argument buffers and no bindless handles, so it answers zero\n");
	return resourceID;
}
- (NSUInteger)gpuHandle { return 0; }
/* Whose allocation this is for the kernel's accounting. We never tell the kernel, so the
 * true answer is this process until somebody says otherwise, and then it is what they said. */
- (int)responsibleProcess
{
	return _responsibleProcess != 0 ? _responsibleProcess : getpid();
}
- (void)setResponsibleProcess:(int)pid { _responsibleProcess = pid; }

@end

@implementation AnnibaleMetalBuffer (Texture)

/*
 * A texture laid over this buffer's memory, which CoreAnimation asks for: 120x120 RGBA8 at
 * 512 bytes a row, once per process.
 *
 * The bytes are copied into a texture of its own rather than shared, because Gallium cannot
 * lay one resource over another's memory. The copies happen when the texture is made and
 * again at every -commit (rwa_buffer_textures_refresh), since the processor may have written
 * the buffer in between and nothing tells this driver when. What the GPU writes into the
 * texture goes back into the buffer at -waitUntilCompleted (rwa_buffer_textures_writeback).
 */
- (id)newTextureWithDescriptor:(id)descriptor offset:(NSUInteger)offset
		   bytesPerRow:(NSUInteger)bytesPerRow
{
	char why[768] = { 0 };   /* the library's refusal starts with the whole descriptor */
	struct rwa_texture_shape shape;
	struct rwa_texture *texture;

	if (_mesa == NULL || mesa.texture_from_buffer == NULL) {
		rw_print("a texture over a buffer needs a buffer the compiler library made\n");
		return nil;
	}
	memset(&shape, 0, sizeof(shape));
	shape.pixel_format = (unsigned)[descriptor pixelFormat];
	shape.type = (unsigned)[descriptor textureType];
	shape.width = (unsigned)[descriptor width];
	shape.height = (unsigned)[descriptor height];
	shape.depth = (unsigned)[descriptor depth];
	shape.array_length = (unsigned)[descriptor arrayLength];
	shape.mip_levels = (unsigned)[descriptor mipmapLevelCount];
	shape.sample_count = (unsigned)[descriptor sampleCount];
	shape.usage = (unsigned)[descriptor usage];
	static unsigned said;
	if (said < 48)
		rw_print("texture over buffer %u: format %u %ux%u, %lu bytes a row at offset %lu\n",
			 said++, shape.pixel_format, shape.width, shape.height,
			 (unsigned long)bytesPerRow, (unsigned long)offset);
	struct rwa_texture_shape made_shape = shape;
	rw_poster_sampleable_texture(descriptor, &made_shape);
	texture = mesa.texture_from_buffer([_owner mesaDevice], &made_shape, _mesa, offset,
					   (unsigned)bytesPerRow, why, sizeof(why));
	if (__builtin_expect(rw_g32_probe_limit() != 0, 0)) {
		rw_g32_probe_buf_tex(&shape, [self contents], (size_t)[self length],
				     (size_t)offset, (size_t)bytesPerRow, texture != NULL ? 1 : 0);
	}
	if (texture == NULL) {
		rw_print("%s\n", why);
		return nil;
	}
	AnnibaleMetalTexture *made = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:_owner
										  texture:texture
										    shape:&shape
										iosurface:NULL plane:0];
	[made annibaleSetBuffer:self offset:offset bytesPerRow:bytesPerRow];
	if ([(id)made respondsToSelector:@selector(annibaleApplyDescriptorSwizzle:)]) {
		[(id)made performSelector:@selector(annibaleApplyDescriptorSwizzle:) withObject:descriptor];
	}
	return made;
}

- (id)newLinearTextureWithDescriptor:(id)descriptor offset:(NSUInteger)offset
			 bytesPerRow:(NSUInteger)bytesPerRow
		       bytesPerImage:(NSUInteger)bytesPerImage
{
	(void)bytesPerImage;
	return [self newTextureWithDescriptor:descriptor offset:offset bytesPerRow:bytesPerRow];
}

@end

/*
 * An IOSurface as a texture. A surface whose rows lie a whole number of 64 bytes apart is imported
 * where it lies (ann_texture_for_surface). One whose rows do not cannot be sampled there: the A830
 * reads a linear texture at a pitch of whole 64-byte units, and SpringBoard writes its glyph
 * surfaces at the 224 or 416 bytes a row it asked for, whatever pitch the surface reports (render84
 * sampled them sheared; render88, with the kernel padding the pitch, read the rows sheared on the
 * processor side as well). Such a surface is read the way a caller's own memory is: through a
 * no-copy buffer over the surface's memory and a texture over that buffer, whose bytes are copied
 * in before each commit and written back once the GPU has written them (rwa_texture_from_buffer,
 * rwa_buffer_set_mirror). The same path serves process-owned IOSurface storage that
 * AnnibaleGPU cannot import directly, including aligned rows and offsets.
 *
 * Textures over one surface share its memory in Metal, and copies made per texture would each hold
 * bytes of their own: a draw into one would not reach a draw that samples another (backboardd made
 * three textures over one 240x240 surface in render89). So one texture of a pixel format and size
 * serves every request for that surface, kept in a table that holds it until nobody else does; a
 * request for a usage it was not made with replaces it with one made for both.
 */
static id
rw_surface_through_copy(AnnibaleMetalDevice *device, MTLTextureDescriptor *d, void *surface,
			NSUInteger plane, const struct ann_surface *selected, void *allocation_base)
{
	static NSMutableDictionary *shared;   /* "surface plane format WxH" -> the retained texture */
	static pthread_mutex_t shared_lock = PTHREAD_MUTEX_INITIALIZER;
	static unsigned said;
	AnnibaleMetalTexture *texture, *before;
	NSUInteger usage = [d usage];
	NSString *key;
	id buffer;
	size_t row;

	MTLTextureSwizzleChannels sw = [d swizzle];
	row = selected->rowBytes;
	key = [NSString stringWithFormat:@"%p %lu %lu %lux%lu %u,%u,%u,%u", surface, (unsigned long)plane,
	       (unsigned long)[d pixelFormat], (unsigned long)[d width], (unsigned long)[d height],
	       sw.red, sw.green, sw.blue, sw.alpha];
	pthread_mutex_lock(&shared_lock);
	if (shared == nil)
		shared = [[NSMutableDictionary alloc] init];
	for (NSString *gone in [shared allKeys])
		if ([[shared objectForKey:gone] retainCount] == 1)
			[shared removeObjectForKey:gone];
	before = [shared objectForKey:key];
	if (before != nil && ([before usage] & usage) == usage) {
		[before retain];
		pthread_mutex_unlock(&shared_lock);
		return before;
	}
	d = [[d copy] autorelease];
	[d setUsage:usage | (before != nil ? [before usage] :
	    (MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget | MTLTextureUsagePixelFormatView))];
	/* the buffer reads and writes the surface's memory for as long as it lives */
	CFRetain(surface);
	buffer = [device newBufferWithBytesNoCopy:allocation_base length:selected->size
					  options:0 deallocator:^(void *bytes, NSUInteger length) {
		(void)bytes; (void)length;
		CFRelease(surface);
	}];
	if (buffer == nil) {
		CFRelease(surface);
		pthread_mutex_unlock(&shared_lock);
		return nil;
	}
	texture = [buffer newTextureWithDescriptor:d offset:selected->offset bytesPerRow:row];
	[buffer release];   /* the texture holds it (annibaleSetBuffer) */
	if (texture != nil) {
		[texture annibaleSetSurface:surface plane:plane];
		[shared setObject:texture forKey:key];
	}
	pthread_mutex_unlock(&shared_lock);
	if (texture != nil && said < 64)
		rw_print("surface %p of %lux%lu format %lu usage %#lx at %zu bytes a row is sampled "
			 "through a copy%s (%u)\n", surface, (unsigned long)[d width],
			 (unsigned long)[d height], (unsigned long)[d pixelFormat], (unsigned long)usage,
			 row, before != nil ? ", replacing one of a narrower usage" : "", said++);
	return texture;
}

#include "annibalemetal_yuv.inc"
#include "annibalemetal_rgb2p.inc"

@implementation AnnibaleMetalDevice (Surface)

/* fdl6_layout_image requires max(64 bytes, 16 pixels) for explicit linear
 * rows. Keep superclass validation and any stronger alignment it returns.
 */
- (NSUInteger)minimumLinearTextureAlignmentForPixelFormat:(MTLPixelFormat)format
{
	NSUInteger alignment = [super minimumLinearTextureAlignmentForPixelFormat:format];

	switch (format) {
	case MTLPixelFormatRG32Uint: case MTLPixelFormatRG32Sint: case MTLPixelFormatRG32Float:
	case MTLPixelFormatRGBA16Unorm: case MTLPixelFormatRGBA16Snorm:
	case MTLPixelFormatRGBA16Uint: case MTLPixelFormatRGBA16Sint: case MTLPixelFormatRGBA16Float:
		return MAX(alignment, 128);
	case MTLPixelFormatRGBA32Uint: case MTLPixelFormatRGBA32Sint: case MTLPixelFormatRGBA32Float:
		return MAX(alignment, 256);
	default:
		return alignment ? MAX(alignment, 64) : 0;
	}
}

/* The linear answer, as on Apple's GPUs: iconservicesagent writes icon rows at it (832 bytes for
 * 194 RGB10A2 texels), and while this answered 16 the icons showed text from other memory. */
- (NSUInteger)minimumTextureBufferAlignmentForPixelFormat:(NSUInteger)format
{
	return [self minimumLinearTextureAlignmentForPixelFormat:format];
}

/*
 * The row and base alignment CoreAnimation gives the images it shares with the window server.
 * QuartzCore starts from 32 bytes (CADeviceInfo init_alignment), raises it to this answer when its
 * Metal renderer starts, and hands the raised value to every process that connects afterwards
 * (CARenderServerGetNeededAlignment). _MTLDevice answers 4 for this device's feature profile, so
 * rows stayed at 32 bytes: SpringBoard's 50x83 BGRA images came as 224 bytes a row, which the
 * A830 cannot sample in place, and rw_surface_through_copy copied them before every submission.
 * A process that connected before the renderer started keeps the old value; those surfaces still
 * go through the copy.
 */
- (NSUInteger)iosurfaceReadOnlyTextureAlignmentBytes
{
	return MAX([super iosurfaceReadOnlyTextureAlignmentBytes], 64);
}

- (NSUInteger)deviceLinearReadOnlyTextureAlignmentBytes
{
	return MAX([super deviceLinearReadOnlyTextureAlignmentBytes], 64);
}

- (id)newRotatedTextureWithShape:(const struct rwa_texture_shape *)logical
                       iosurface:(void *)surface
{
	char why[768] = { 0 };
	struct ann_surface selected;
	struct rwa_texture_shape physical = *logical;
	physical.width = logical->height;
	physical.height = logical->width;
	physical.usage |= MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
	if (ann_surface_plane(surface, 0, (const struct ann_texture_shape *)&physical,
	    &selected, NULL, why, sizeof(why)) != 0 ||
	    selected.width != physical.width || selected.height != physical.height ||
	    selected.planes != 0) {
		rw_print("rotated framebuffer requires matching BGRA8 IOSurface storage: %s\n", why);
		return nil;
	}
	int client_memory = 0;
	struct rwa_texture *storage = ann_texture_for_surface(_mesa, &selected, 0,
	    (const struct ann_texture_shape *)&physical, &client_memory, why, sizeof(why));
	if (storage == NULL) {
		rw_print("rotated framebuffer could not import its IOSurface: %s\n", why);
		return nil;
	}
	struct rwa_texture_shape render = *logical;
	render.usage |= MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
	struct rwa_texture *texture = mesa.texture_create(_mesa, &render, why, sizeof(why));
	if (texture == NULL) {
		mesa.texture_destroy(storage);
		rw_print("rotated framebuffer could not allocate its render texture: %s\n", why);
		return nil;
	}
	AnnibaleMetalTexture *made = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:self
	    texture:texture shape:logical iosurface:surface plane:0];
	if (made == nil) {
		mesa.texture_destroy(storage);
		return nil;
	}
	[made annibaleSetRotationStorage:storage];
	return made;
}

- (id)newTextureWithDescriptor:(MTLTextureDescriptor *)d iosurface:(void *)s plane:(NSUInteger)p
{
	char why[768] = { 0 };
	struct ann_surface took;
	struct rwa_texture_shape shape;   /* this file's own declaration; ann_texture_shape is the
					   * same layout under the other file's name, and the cast
					   * below is the one place the two meet */
	struct rwa_texture *texture;
	id copy;
	int client_memory = 0;
	void *allocation_base = NULL;

	if (_mesa == NULL) {
		rw_print("a drawable's texture needs the compiler library\n");
		return nil;
	}
	memset(&shape, 0, sizeof(shape));
	shape.pixel_format = (unsigned)[d pixelFormat];
	shape.type = (unsigned)[d textureType];
	shape.width = (unsigned)[d width];
	shape.height = (unsigned)[d height];
	shape.depth = (unsigned)[d depth];
	shape.array_length = (unsigned)[d arrayLength];
	shape.mip_levels = (unsigned)[d mipmapLevelCount];
	shape.sample_count = (unsigned)[d sampleCount];
	shape.usage = (unsigned)[d usage];
	SEL rotationSelector = sel_registerName("rotation");
	NSUInteger rotation = [d respondsToSelector:rotationSelector]
	    ? ((NSUInteger (*)(id, SEL))objc_msgSend)(d, rotationSelector) : 0;
	if (rotation != 0) {
		SEL framebufferOnly = sel_registerName("framebufferOnly");
		if (rotation != 3 || p != 0 || shape.pixel_format != MTLPixelFormatBGRA8Unorm ||
		    shape.type != MTLTextureType2D || shape.depth != 1 || shape.array_length != 1 ||
		    shape.mip_levels != 1 || shape.sample_count != 1 || d.width > UINT32_MAX ||
		    d.height > UINT32_MAX || !(shape.usage & MTLTextureUsageRenderTarget) ||
		    ![d respondsToSelector:framebufferOnly] ||
		    !((BOOL (*)(id, SEL))objc_msgSend)(d, framebufferOnly) ||
		    mesa.texture_rotate == NULL || mesa.texture_create == NULL) {
			char described[192];

			rw_print("unsupported rotated IOSurface descriptor: rotation %lu, %s\n",
			    (unsigned long)rotation, rw_shape_text(&shape, described, sizeof(described)));
			return nil;
		}
		return [self newRotatedTextureWithShape:&shape iosurface:s];
	}
	if (shape.pixel_format == 500 || shape.pixel_format == 505)
		return rw_combined_yuv(self, d, s, p, &shape);
	if (shape.pixel_format == 540 || shape.pixel_format == 542 || shape.pixel_format == 543 ||
	    shape.pixel_format == 544)
		return rw_combined_rgb2p(self, d, s, p, &shape);
	if (ann_surface_plane(s, p, (const struct ann_texture_shape *)&shape, &took,
	    &allocation_base, why, sizeof(why)) != 0) {
		char described[192];

		rw_print("surface plane %lu for %s: %s\n", (unsigned long)p,
			 rw_shape_text(&shape, described, sizeof(described)), why);
		return nil;
	}
	if (took.rowBytes % 64 != 0 || took.offset % 64 != 0) {
		copy = rw_surface_through_copy(self, d, s, p, &took, allocation_base);
		if (copy == nil)
			rw_print("surface plane %lu copy allocation failed\n", (unsigned long)p);
		return copy;
	}
	struct rwa_texture_shape made_shape = shape;
	rw_poster_sampleable_texture(d, &made_shape);
	texture = ann_texture_for_surface(_mesa, &took, p, (const struct ann_texture_shape *)&made_shape,
					 &client_memory, why, sizeof(why));
	if (texture == NULL && client_memory) {
		copy = rw_surface_through_copy(self, d, s, p, &took, allocation_base);
		if (copy == nil)
			rw_print("surface plane %lu client-memory copy allocation failed\n", (unsigned long)p);
		return copy;
	}
	if (texture == NULL) {
		static unsigned long refusals;
		unsigned long n = __sync_add_and_fetch(&refusals, 1);

		/* Every one of the first 64, then powers of two: the refusals of one boot have
		 * several reasons, and a count shared by all of them hides which one recurs. */
		if (n <= 64 || (n & (n - 1)) == 0)
			rw_print("no drawable (%lu): format %u usage %#x: %s\n", n,
				 shape.pixel_format, shape.usage, why);
		return nil;
	}
	AnnibaleMetalTexture *surfTex = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:self
									    texture:texture
									      shape:&shape iosurface:s plane:p];
	if ([(id)surfTex respondsToSelector:@selector(annibaleApplyDescriptorSwizzle:)]) {
		[(id)surfTex performSelector:@selector(annibaleApplyDescriptorSwizzle:) withObject:d];
	}
	return surfTex;
}

@end

/*
 * The colour attachment of a pass that names a level other than 0
 * (MTLRenderPassAttachmentDescriptor.level): a view of that one level, released by the
 * autorelease pool that releases the encoder, and kept as long as the work by the work's own
 * retain. CoreAnimation's glass draws its blur pyramid one level a pass; drawing every pass into
 * level 0 cleared the level the next pass reads, and the glass came out empty
 * (kernel-12377-cmd47-bo40). A view that cannot be made leaves the texture itself.
 */
static id
rw_attachment_level(id texture, NSUInteger level)
{
	if (texture == nil || level == 0)
		return texture;
	NSUInteger mips = [texture mipmapLevelCount];
	if (mips > 0 && level >= mips)
		level = mips - 1;
	if (level == 0)
		return texture;
	id view = [texture newTextureViewWithPixelFormat:[texture pixelFormat]
					    textureType:[texture textureType]
						 levels:NSMakeRange(level, 1)
						 slices:NSMakeRange(0, MAX([texture arrayLength], 1))];
	return view != nil ? [view autorelease] : texture;
}
