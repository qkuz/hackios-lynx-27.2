/*
 * The Mali build's shader compiler (src/mali/compile_mali.c): a Metal compute function's AIR bitcode compiled for the
 * Pixel 8a's Mali-G715 -- hakios-kernel's AIR front end (tools/mesa/air) into NIR, Metal's buffers made addresses, Mesa
 * 26.2.5's panfrost compiler for arch 11. The chain of hakios-kernel's tools/mesa/pan/air_pan.c, as a library.
 *
 * What the code expects of the dispatch (src/mali/c_api_mali.cpp), its push constants (FAU, 32-bit words):
 *
 *   words 2s, 2s+1    the address (offset included) of the buffer whose resource says slot s (its index n when
 *                     n < MALI_KERNEL_BUFFERS)
 *   words 32..34      the threadgroup's size (threads_per_threadgroup)
 *   words 35..37      the grid's size in threadgroups (threadgroups_per_grid)
 *   words 38..40      the grid's size in threads (a thread past it returns at once)
 *   word  41          zero
 *   words 42..        the compiler's own constants (consts[], from word MALI_KERNEL_RESERVED on), fau_words in all
 */
#ifndef HAKIOS_METAL_COMPILE_MALI_H
#define HAKIOS_METAL_COMPILE_MALI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MALI_KERNEL_BUFFERS         16
#define MALI_KERNEL_TEXTURES        32      /* textures, images and samplers: indices 0 to 31 (11-20: 16 before -- NRFV3's
                                             * FuseLumaTopBand_Frag binds array<texture2d, 4>s up to [[texture(18)]],
                                             * srlV2FaceSparseHistogramLivePhotos an array<texture2d, 16> from 7 to 22;
                                             * the tables are sized by the count a draw uses, so only its arrays grow) */
#define MALI_TABLE_SAMPLER          3       /* the resource table's tables (gallium panfrost's numbering) */
#define MALI_TABLE_TEXTURE          4
#define MALI_TABLE_IMAGE            5
#define MALI_TABLES                 6
#define MALI_KERNEL_WORKGROUP_WORD  32
#define MALI_KERNEL_GROUPS_WORD     35
#define MALI_KERNEL_GRID_WORD       38
#define MALI_KERNEL_RESERVED        42
/* a draw's push constants (both stages): words 2n, 2n+1 [[buffer(n)]]'s address as a kernel's; then the viewport
 * transform's scale (3 words) and offset (3), the first vertex and the first instance, the blend colour (2) */
#define MALI_DRAW_VIEWPORT_SCALE    32
#define MALI_DRAW_VIEWPORT_OFFSET   35
#define MALI_DRAW_FIRST_VERTEX      38
#define MALI_DRAW_BASE_INSTANCE     39
#define MALI_DRAW_BLEND_COLOR       40      /* (two words: the blend colour's r g, b a as halves) */
#define MALI_KERNEL_MAX_FAU         256
#define MALI_KERNEL_MAX_RESOURCES   64

struct mali_kernel_resource {
	unsigned kind;          /* enum hakios_metal_resource_kind (the front end's numbering, the same) */
	unsigned index;         /* [[buffer(n)]] ... */
	unsigned size;
	unsigned read, write;
	unsigned inline_sampler;        /* a sampler the function declares (constexpr sampler): bound by the driver */
	uint64_t sampler_state;         /* ... its state word (AIR's __air_sampler_state) */
	unsigned slot;                  /* a buffer's: the push constants' words 2 slot, 2 slot + 1 hold its address -- its
	                                 * index when that is under MALI_KERNEL_BUFFERS, else a slot the function's other
	                                 * buffers leave free (11-12: Metal's [[buffer(16)]] .. [[buffer(30)]]) */
	char name[48];                  /* (11-20) the argument's name (air.arg_name; "" when none): a pipeline's reflection */
	unsigned type_size;             /* ... and its type's size (air.arg_type_size; 0 when not given): bufferDataSize */
};

struct mali_kernel_binary {
	void *code;             /* malloc'd */
	size_t size;
	unsigned work_regs;
	uint64_t preload;
	unsigned fau_words;     /* push constant words the code reads: MALI_KERNEL_RESERVED and the constants after */
	uint32_t consts[MALI_KERNEL_MAX_FAU];   /* words MALI_KERNEL_RESERVED .. fau_words - 1 */
	unsigned tls_size, wls_size;    /* bytes a thread spills; bytes of static threadgroup arrays */
	unsigned workgroup[3];  /* fixed by the kernel, or 0 0 0 */
	unsigned threadgroup_bytes;
	unsigned threadgroup_arg_base;  /* where a [[threadgroup(0)]] argument starts; ~0u when there is none */
	unsigned imageblock_bytes, imageblock_base;     /* (11-20) an explicit imageblock: a pixel's bytes (0: none), its start in
	                                                 * threadgroup memory -- a pixel a thread, sized at dispatch */
	char name[128];
	unsigned stage;                 /* 0 compute, 1 vertex, 2 fragment */
	/* a vertex function's: IDVS, the varying shader's offset in CODE (0: none), its registers and preload; the bytes
	 * of varyings a vertex has; the layout the fragment function is compiled against (Mesa's, opaque here) */
	unsigned idvs, secondary_offset, secondary_work_regs, varying_bytes;
	uint64_t secondary_preload;
	/* [[point_size]]: the function writes one (points are drawn with the position FIFO's extended entries and the
	 * size taken from them); where in CODE its variant without that write begins, for everything that is not points
	 * (0: none needed); and whether the entries are extended for another reason */
	unsigned writes_psiz, no_psiz_offset, extended_fifo;
	unsigned writes_layer;          /* a [[render_target_array_index]]: which layer of a layered pass a primitive goes to */
	void *varyings;
	unsigned num_resources;
	struct mali_kernel_resource resources[MALI_KERNEL_MAX_RESOURCES];
	unsigned rt_written;             /* a fragment function's: bit n, [[color(n)]] written */
	unsigned rt_read;                /* ... bit n, [[color(n)]] read (framebuffer fetch: LD_TILE) */
	unsigned helpers;                /* a fragment function's: needs helper threads (derivatives across its 2x2 quads) */
	unsigned writes_depth;           /* a fragment function's: writes [[depth(...)]] (FRAG_RESULT_DEPTH) */
	unsigned writes_stencil;         /* a fragment function's: writes [[stencil]] (FRAG_RESULT_STENCIL) */
};

struct mali_constant {
	unsigned index;
	uint64_t bits;
	uint64_t more[3];
};

/* 0 and *OUT filled, or -1 with the reason in ERROR */
int mali_kernel_compile(const void *bitcode, size_t size, const struct mali_constant *constants, unsigned count,
    struct mali_kernel_binary *out, char *error, size_t error_size);
/* Metal's vertex descriptor, its numbers straight through (MTLVertexFormat, MTLVertexStepFunction): the vertex
 * function's [[stage_in]] attributes fetched in the shader from [[buffer(n)]] (format 0: an attribute not described) */
#define MALI_VERTEX_SLOTS 31
struct mali_vertex_fetch {
	struct { unsigned format, offset, buffer; } attributes[MALI_VERTEX_SLOTS];
	struct { unsigned stride, step_function, step_rate; } layouts[MALI_VERTEX_SLOTS];
};
/* mali_stage_compile's vertex function, with its stage_in attributes fetched as FETCH says (NULL: as mali_stage_compile) */
int mali_vertex_compile(const void *bitcode, size_t size, const struct mali_constant *constants, unsigned count,
    const struct mali_vertex_fetch *fetch, struct mali_kernel_binary *out, char *error, size_t error_size);
/* a vertex function (FRAGMENT 0), or a fragment function (FRAGMENT 1) against VERTEX's varyings; as mali_kernel_compile */
int mali_stage_compile(const void *bitcode, size_t size, const struct mali_constant *constants, unsigned count, int fragment,
    const struct mali_kernel_binary *vertex, struct mali_kernel_binary *out, char *error, size_t error_size);
/* A FRAGMENT STAGE SPECIALISED FOR ONE BUFFER'S BYTES (hakios_metal_program_specialize, 11-11): this thread's fragment
 * compiles read [[buffer(BINDING)]] at constant offsets as these bytes, folded through the shader -- an uber shader
 * (CoreAnimation's fixed_frag_lph_cpf, ~20 000 instructions) keeps only the path the buffer's configuration takes.
 * NULL: none (the default) */
struct mali_known_buffer { unsigned binding; const uint8_t *bytes; const uint8_t *fold; size_t length; };
void mali_compile_known(const struct mali_known_buffer *known);
/* visible functions linked into this thread's compiles (MTLLinkedFunctions: RenderBox custom_fn, etc.) */
struct mali_linked_func { const char *name; const void *bitcode; size_t size; };
void mali_compile_linked(const struct mali_linked_func *linked, unsigned count);
/* which bytes of [[buffer(binding)]] (length bytes) affect control flow or memory offsets in fs_bitcode; 0 or -1 */
int mali_function_control_bytes(const void *bitcode, size_t size, const struct mali_constant *constants, unsigned count,
    unsigned binding, size_t length, uint8_t *mask, char *error, size_t error_size);
/* AIR reflection text (air_module_reflection) into OUT; returns length or -1 */
int mali_function_reflection(const void *bitcode, size_t size, char *out, size_t out_size, char *error, size_t error_size);
/* a fragment function with the blend of the targets in BLEND->MASK done in the shader (Metal's numbers: MTLBlendOperation,
 * MTLBlendFactor, MTLColorWriteMask), from the tile buffer's pixel (framebuffer fetch); otherwise mali_stage_compile's */
struct mali_blend_rt { unsigned rgb_op, alpha_op, src_rgb, dst_rgb, src_alpha, dst_alpha, write_mask; };
/* format[n]: colour attachment n's MTLPixelFormat when it is not an 8-bit one (R16Float 25, R32Float 55, RG16Float 65;
 * 0: RGBA8 in the tile buffer) -- what a framebuffer fetch's conversion and the blend computed in the shader go by */
struct mali_shader_blend { unsigned mask; struct mali_blend_rt rt[4]; unsigned format[4]; };
int mali_fragment_compile(const void *bitcode, size_t size, const struct mali_constant *constants, unsigned count,
    const struct mali_kernel_binary *vertex, const struct mali_shader_blend *blend, struct mali_kernel_binary *out, char *error,
    size_t error_size);
/* the driver's preload draw (compile_mali.c): a triangle over the target, colour attachment n texture n's texel, for
 * TARGETS (1 to 4) attachments */
int mali_preload_compile(struct mali_kernel_binary *vs, struct mali_kernel_binary *fs, unsigned targets, char *error,
    size_t error_size);
/* ... with depth (ZS 1) and/or stencil (ZS 2) loaded too, from textures TARGETS and on (TARGETS may be 0); ZS 4: of
 * multisample attachments, run a sample (txf_ms at the sample id) */
int mali_preload_zs_compile(struct mali_kernel_binary *vs, struct mali_kernel_binary *fs, unsigned targets, unsigned zs,
    char *error, size_t error_size);
/* the driver's blit draw: texture 0 through sampler 0 at (x w0 + y w1 + w2, x w3 + y w4 + w5), normalized, of the
 * fragment's position (x, y) */
int mali_blit_compile(struct mali_kernel_binary *vs, struct mali_kernel_binary *fs, char *error, size_t error_size);
/* a fragment function that writes nothing, compiled against VS's varyings: a pipeline with no fragment function draws
 * depth (and stencil) alone -- a shadow map's */
int mali_depth_only_fragment_compile(const struct mali_kernel_binary *vs, struct mali_kernel_binary *fs, char *error,
    size_t error_size);
/* the driver's resolve draw: the mean of multisample texture 0's SAMPLES samples at the fragment's pixel + (words 0, 1) */
int mali_resolve_compile(struct mali_kernel_binary *vs, struct mali_kernel_binary *fs, unsigned samples, char *error,
    size_t error_size);
void mali_kernel_binary_free(struct mali_kernel_binary *binary);
/* the function constants a module declares (!air.function_constants): a generic shader that is specialised per
 * pipeline has some, an already specialised one none */
unsigned mali_bitcode_constant_count(const void *bitcode, size_t size);

#ifdef __cplusplus
}
#endif

#endif
