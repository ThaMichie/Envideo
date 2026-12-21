// SPDX-License-Identifier: MIT
/*
 * envideo JPEG encode on NVJPG (host1x class E7D0, encoder application 2), v1.
 *
 * Baseline sequential 4:2:0 JPEG from an NV12 picture in dma-bufs, for the libcamera Android HAL
 * (EncoderEnvideo) and test tools. Measured on the Tegra X1 (Pixel C, 12-21): 8 MP in 11.3 ms,
 * 1080p in 3.0 ms, partial MCUs (any even size) encoded to the edge.
 *
 * v1 limits, all refused with -EINVAL by the input checks before any import or submit:
 * - NV12 only. The engine's NV21 mode reads a second chroma pointer; v1 never programs it, so an
 *   NV21 job never reaches the engine (convert to NV12 or use a CPU encoder).
 * - Plane pitches: multiples of 64 bytes (nvjpg_drv.h) and >= width; plane offsets: multiples of
 *   256 bytes (host1x relocations drop the low 8 bits).
 * - Even width and height, 16..16384.
 * - Each plane must lie inside its dma-buf (offset + pitch x rows <= the dma-buf size).
 *
 * A context is not thread-safe: one per encoding thread.
 */
#ifndef ENVIDEO_JPEG_H
#define ENVIDEO_JPEG_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct EnvideoJpegCtx EnvideoJpegCtx;

enum EnvideoJpegFormat {
    ENVIDEO_JPEG_NV12 = 0,   /* Y plane, then interleaved Cb,Cr at half height */
    ENVIDEO_JPEG_NV21 = 1,   /* interleaved Cr,Cb: refused in v1 (-EINVAL) */
};

typedef struct EnvideoJpegPlanes {
    uint32_t format;         /* enum EnvideoJpegFormat */
    uint32_t width, height;  /* visible size */
    int      fd[2];          /* dma-bufs of the Y and CbCr planes (may be the same fd); the caller keeps them */
    uint32_t offset[2];      /* plane starts in their dma-bufs */
    uint32_t pitch[2];       /* bytes per row */
} EnvideoJpegPlanes;

typedef struct EnvideoJpegStats {
    uint64_t encodes;        /* JPEGs written */
    uint64_t submits;        /* engine jobs submitted (refused inputs never submit) */
    uint64_t imports;        /* dma-bufs imported (cached: a buffer pool imports once per buffer) */
    uint64_t refused;        /* calls refused by the input checks (-EINVAL) */
    uint64_t failed;         /* -ENOSPC, -ETIMEDOUT, -ENODEV, -EIO */
    uint32_t last_engine_status; /* NVJPG error_status of the last job, 0 = OK */
    uint32_t last_scan_bytes;
} EnvideoJpegStats;

/* Opens the device, the NVJPG channel and the context's own buffers. NULL on failure (no NVJPG). */
EnvideoJpegCtx *envideo_jpeg_open(void);
void envideo_jpeg_close(EnvideoJpegCtx *ctx);

/*
 * The input checks alone, with no engine access: 0, or -EINVAL if envideo_jpeg_encode() would
 * refuse these planes or this quality. For configure-time checks (EncoderEnvideo::configure()).
 */
int envideo_jpeg_check(const EnvideoJpegPlanes *in, int quality);

/*
 * Encodes one picture and writes the whole JPEG into out: SOI, APP1 (app1/app1_len, the payload
 * after the length field, e.g. libcamera's Exif::data(); none if app1 is NULL), DQT, SOF0, DHT,
 * SOS, the scan and EOI. Blocking, at most timeout_ms for the engine.
 * Returns the JPEG length, or:
 *   -EINVAL     input refused (envideo_jpeg_check), nothing imported or submitted
 *   -ENOSPC     the JPEG does not fit in out_cap
 *   -ETIMEDOUT  the engine did not finish in timeout_ms; the context is unusable afterwards (-ENODEV)
 *   -ENODEV     the channel failed (import, submit or fence error), or an earlier timeout
 *   -EIO        the engine reported an error status or an impossible scan size
 * Only on success does out hold a JPEG; on any error the caller encodes another way.
 */
ssize_t envideo_jpeg_encode(EnvideoJpegCtx *ctx, const EnvideoJpegPlanes *in,
                            const uint8_t *app1, size_t app1_len, int quality,
                            uint8_t *out, size_t out_cap, int timeout_ms);

void envideo_jpeg_get_stats(const EnvideoJpegCtx *ctx, EnvideoJpegStats *stats);

#ifdef __cplusplus
}
#endif
#endif /* ENVIDEO_JPEG_H */
