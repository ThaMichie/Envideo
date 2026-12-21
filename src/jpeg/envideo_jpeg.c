// SPDX-License-Identifier: MIT
/*
 * envideo JPEG encode on NVJPG, v1 (see envideo_jpeg.h). The job sequence is the one measured on
 * the Tegra X1 (Pixel C, December 2026): NV12 4:2:0, pitch-linear, setup + status in one map, the
 * scan in the context's bitstream map, then copied after the headers.
 *
 * Order in envideo_jpeg_encode(): input checks (envideo_jpeg_check + out/app1/timeout), then
 * imports, then the job. A refused call touches neither dma-buf imports nor the channel.
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>

#include <envideo.h>
#include <envideo/classes/cle7d0.h>
#include <envideo/classes/nvjpg_drv.h>

#include "envideo_jpeg.h"
#include "envideo_jpeg_tables.c"

#define EJ_ALIGN(x, a)   (((x) + (a) - 1) / (a) * (a))
#define EJ_SETUP_OFF     0
#define EJ_STATUS_OFF    EJ_ALIGN(sizeof(nvjpg_enc_drv_pic_setup_s), 256)
#define EJ_AUX_SIZE      EJ_ALIGN(EJ_STATUS_OFF + sizeof(nvjpg_enc_status), 4096)
#define EJ_CMD_SIZE      0x10000
#define EJ_IMPORTS       8          /* a camera buffer pool is 4-8 buffers */
#define EJ_MAX_APP1      65533      /* APP1 length field (16 bits) counts itself */
#define EJ_MAX_TIMEOUT   60000

typedef struct EjImport {
    EnvideoMap *map;
    dev_t       dev;
    ino_t       ino;
    size_t      size;
    uint64_t    last_use;
} EjImport;

struct EnvideoJpegCtx {
    EnvideoDevice  *dev;
    EnvideoChannel *chan;
    EnvideoMap     *cmd_map, *aux, *bs;
    EnvideoCmdbuf  *cmd;
    uint8_t        *auxp, *bsp;
    size_t          bs_size;
    int             dead;          /* after a timeout or channel error: every call returns -ENODEV */
    int             tables_q;      /* quality the cached tables were built for, 0 = none */
    EnvideoJpegTables tables;
    EjImport        imp[EJ_IMPORTS];
    uint64_t        use_clock;
    EnvideoJpegStats st;
};

/* ---- input checks: no engine access, no import ---- */

static int fd_size(int fd, size_t *size) {
    struct stat sb;
    if (fd < 0 || fstat(fd, &sb) < 0)
        return -1;
    /* dma-bufs report their size through lseek(SEEK_END) (st_size is 0). The caller's file offset
     * is put back: a dma-buf's llseek leaves it alone and refuses SEEK_CUR, other files get it
     * restored. */
    off_t cur = lseek(fd, 0, SEEK_CUR);
    off_t end = lseek(fd, 0, SEEK_END);
    if (cur >= 0)
        lseek(fd, cur, SEEK_SET);
    if (end <= 0)
        return -1;
    *size = (size_t)end;
    return 0;
}

static int plane_fits(int fd, uint32_t offset, uint32_t pitch, uint32_t rows) {
    size_t size;
    if (fd_size(fd, &size) < 0)
        return 0;
    uint64_t need = (uint64_t)offset + (uint64_t)pitch * rows;
    return need <= size;
}

int envideo_jpeg_check(const EnvideoJpegPlanes *in, int quality) {
    if (!in)
        return -EINVAL;
    if (in->format != ENVIDEO_JPEG_NV12)                      /* NV21 and anything else: v1 is NV12 only */
        return -EINVAL;
    if (quality < 1 || quality > 100)
        return -EINVAL;
    if (in->width < 16 || in->height < 16 || in->width > 16384 || in->height > 16384 ||
        (in->width & 1) || (in->height & 1))
        return -EINVAL;
    for (int p = 0; p < 2; p++) {
        if (in->fd[p] < 0)
            return -EINVAL;
        if (in->pitch[p] < in->width || in->pitch[p] % 64 || in->pitch[p] > 65536)
            return -EINVAL;
        if (in->offset[p] % 256)
            return -EINVAL;
    }
    if (!plane_fits(in->fd[0], in->offset[0], in->pitch[0], in->height) ||
        !plane_fits(in->fd[1], in->offset[1], in->pitch[1], in->height / 2))
        return -EINVAL;
    return 0;
}

/* ---- headers ---- */

static size_t put16(uint8_t *p, unsigned v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; return 2; }

static size_t put_dht(uint8_t *p, int cls_id, const uint8_t bits[16], const uint8_t *vals, int n) {
    size_t k = 0;
    k += put16(p + k, 0xffc4);
    k += put16(p + k, (unsigned)(2 + 1 + 16 + n));
    p[k++] = (uint8_t)cls_id;
    memcpy(p + k, bits, 16); k += 16;
    memcpy(p + k, vals, (size_t)n); k += (size_t)n;
    return k;
}

/* bytes of SOI .. SOS without APP1: SOI 2, DQT 2 x 69, SOF0 19, DHT 2 x 33 + 2 x 183, SOS 14 */
#define EJ_HDR_FIXED (2 + 2 * 69 + 19 + 2 * 33 + 2 * 183 + 14)

static size_t write_headers(uint8_t *p, const EnvideoJpegTables *t, unsigned w, unsigned h,
                            const uint8_t *app1, size_t app1_len) {
    size_t k = 0;
    k += put16(p + k, 0xffd8);
    if (app1) {
        k += put16(p + k, 0xffe1);
        k += put16(p + k, (unsigned)(app1_len + 2));
        memcpy(p + k, app1, app1_len); k += app1_len;
    }
    for (int c = 0; c < 2; c++) {
        k += put16(p + k, 0xffdb);
        k += put16(p + k, 2 + 65);
        p[k++] = (uint8_t)c;
        memcpy(p + k, c ? t->quant_chroma : t->quant_luma, 64); k += 64;
    }
    k += put16(p + k, 0xffc0);
    k += put16(p + k, 8 + 3 * 3);
    p[k++] = 8;
    k += put16(p + k, h);                      /* the true size; the engine pads to whole MCUs */
    k += put16(p + k, w);
    p[k++] = 3;
    p[k++] = 1; p[k++] = 0x22; p[k++] = 0;     /* Y 2x2: 4:2:0 */
    p[k++] = 2; p[k++] = 0x11; p[k++] = 1;
    p[k++] = 3; p[k++] = 0x11; p[k++] = 1;
    k += put_dht(p + k, 0x00, dc_luma_bits,   dc_vals,        12);
    k += put_dht(p + k, 0x10, ac_luma_bits,   ac_luma_vals,   162);
    k += put_dht(p + k, 0x01, dc_chroma_bits, dc_vals,        12);
    k += put_dht(p + k, 0x11, ac_chroma_bits, ac_chroma_vals, 162);
    k += put16(p + k, 0xffda);
    k += put16(p + k, 6 + 2 * 3);
    p[k++] = 3;
    p[k++] = 1; p[k++] = 0x00;
    p[k++] = 2; p[k++] = 0x11;
    p[k++] = 3; p[k++] = 0x11;
    p[k++] = 0; p[k++] = 63; p[k++] = 0;
    return k;
}

/* ---- context ---- */

void envideo_jpeg_close(EnvideoJpegCtx *ctx) {
    if (!ctx)
        return;
    for (int i = 0; i < EJ_IMPORTS; i++)
        if (ctx->imp[i].map)
            envideo_map_destroy(ctx->imp[i].map);
    if (ctx->bs)      envideo_map_destroy(ctx->bs);
    if (ctx->aux)     envideo_map_destroy(ctx->aux);
    if (ctx->cmd)     envideo_cmdbuf_destroy(ctx->cmd);
    if (ctx->cmd_map) envideo_map_destroy(ctx->cmd_map);
    if (ctx->chan)    envideo_channel_destroy(ctx->chan);
    if (ctx->dev)     envideo_device_destroy(ctx->dev);
    free(ctx);
}

EnvideoJpegCtx *envideo_jpeg_open(void) {
    EnvideoJpegCtx *ctx = calloc(1, sizeof(*ctx));
    if (!ctx)
        return NULL;
    if (envideo_device_create(&ctx->dev) < 0 ||
        envideo_channel_create(ctx->dev, &ctx->chan, EnvideoEngine_Nvjpg) < 0 ||
        envideo_map_create(ctx->dev, &ctx->cmd_map, EJ_CMD_SIZE, 0x1000,
            (EnvideoMapFlags)(EnvideoMap_CpuWriteCombine | EnvideoMap_GpuUncacheable |
                              EnvideoMap_LocationHost | EnvideoMap_UsageCmdbuf)) < 0 ||
        envideo_map_pin(ctx->cmd_map, ctx->chan) < 0 ||
        envideo_cmdbuf_create(ctx->chan, &ctx->cmd) < 0 ||
        envideo_cmdbuf_add_memory(ctx->cmd, ctx->cmd_map, 0, (uint32_t)envideo_map_get_size(ctx->cmd_map)) < 0 ||
        envideo_map_create(ctx->dev, &ctx->aux, EJ_AUX_SIZE, ENVIDEO_MAP_ALIGN,
            (EnvideoMapFlags)(EnvideoMap_CpuCacheable | EnvideoMap_GpuCacheable |
                              EnvideoMap_LocationHost | EnvideoMap_UsageEngine)) < 0 ||
        envideo_map_pin(ctx->aux, ctx->chan) < 0 ||
        !(ctx->auxp = envideo_map_get_cpu_addr(ctx->aux))) {
        envideo_jpeg_close(ctx);
        return NULL;
    }
    return ctx;
}

void envideo_jpeg_get_stats(const EnvideoJpegCtx *ctx, EnvideoJpegStats *stats) {
    if (ctx && stats)
        *stats = ctx->st;
    else if (stats)
        memset(stats, 0, sizeof(*stats));
}

/* the context's scan buffer, grown (never shrunk) to at least size */
static int ensure_bs(EnvideoJpegCtx *ctx, size_t size) {
    size = EJ_ALIGN(size, 4096);
    if (ctx->bs && ctx->bs_size >= size)
        return 0;
    if (ctx->bs) {
        envideo_map_destroy(ctx->bs);
        ctx->bs = NULL;
        ctx->bsp = NULL;
        ctx->bs_size = 0;
    }
    if (envideo_map_create(ctx->dev, &ctx->bs, size, 0x1000,
            (EnvideoMapFlags)(EnvideoMap_CpuCacheable | EnvideoMap_GpuCacheable |
                              EnvideoMap_LocationHost | EnvideoMap_UsageEngine)) < 0)
        return -1;
    if (envideo_map_pin(ctx->bs, ctx->chan) < 0 || !(ctx->bsp = envideo_map_get_cpu_addr(ctx->bs))) {
        envideo_map_destroy(ctx->bs);
        ctx->bs = NULL;
        ctx->bsp = NULL;
        return -1;
    }
    ctx->bs_size = size;
    return 0;
}

/* the engine's map of a dma-buf, imported once per buffer (keyed by the dma-buf's inode, which
 * stays unique while the import holds its dup) */
static EnvideoMap *import_fd(EnvideoJpegCtx *ctx, int fd) {
    struct stat sb;
    size_t size;
    if (fstat(fd, &sb) < 0 || fd_size(fd, &size) < 0)
        return NULL;
    int lru = 0;
    for (int i = 0; i < EJ_IMPORTS; i++) {
        EjImport *e = &ctx->imp[i];
        if (e->map && e->dev == sb.st_dev && e->ino == sb.st_ino && e->size == size) {
            e->last_use = ++ctx->use_clock;
            return e->map;
        }
        if (!e->map || (ctx->imp[lru].map && e->last_use < ctx->imp[lru].last_use))
            lru = i;
    }
    EjImport *e = &ctx->imp[lru];
    if (e->map) {
        envideo_map_destroy(e->map);
        e->map = NULL;
    }
    EnvideoMap *m = NULL;
    if (envideo_map_from_fd(ctx->dev, &m, fd, 0,
            (EnvideoMapFlags)(EnvideoMap_CpuUnmapped | EnvideoMap_GpuCacheable |
                              EnvideoMap_LocationHost | EnvideoMap_UsageFramebuffer)) < 0)
        return NULL;
    if (envideo_map_pin(m, ctx->chan) < 0) {
        envideo_map_destroy(m);
        return NULL;
    }
    ctx->st.imports++;
    e->map = m;
    e->dev = sb.st_dev;
    e->ino = sb.st_ino;
    e->size = size;
    e->last_use = ++ctx->use_clock;
    return m;
}

static void fill_setup(EnvideoJpegCtx *ctx, const EnvideoJpegPlanes *in) {
    const EnvideoJpegTables *t = &ctx->tables;
    nvjpg_enc_drv_pic_setup_s *s = (nvjpg_enc_drv_pic_setup_s *)(ctx->auxp + EJ_SETUP_OFF);
    memset(s, 0, sizeof(*s));
    s->bitstream_start_off = 0;
    s->bitstream_buf_size  = (unsigned)ctx->bs_size;
    s->luma_stride         = in->pitch[0];
    s->chroma_stride       = in->pitch[1];
    s->inputType           = 0;          /* YUV */
    s->chromaFormat        = 3;          /* 4:2:0 (the only chroma format the encoder honours, 12-21) */
    s->tilingMode          = 0;          /* pitch linear */
    s->yuvMemoryMode       = 0;          /* NV12: reads CUR_PIC + CHROMA_U only. Never 1 (NV21) in v1. */
    s->imageWidth          = (unsigned short)in->width;
    s->imageHeight         = (unsigned short)in->height;
    s->jpegWidth           = (unsigned short)EJ_ALIGN(in->width, 16);
    s->jpegHeight          = (unsigned short)EJ_ALIGN(in->height, 16);
    s->widthMcu            = EJ_ALIGN(in->width, 16) / 16;
    s->heightMcu           = EJ_ALIGN(in->height, 16) / 16;
    s->totalMcu            = s->widthMcu * s->heightMcu;
    s->restartInterval     = 0;
    s->rateControl         = 0;
    for (int i = 0; i < DCVALUEITEM; i++) {
        s->hfDcLuma[i].length   = t->dc_luma[i].length;   s->hfDcLuma[i].value   = t->dc_luma[i].value;
        s->hfDcChroma[i].length = t->dc_chroma[i].length; s->hfDcChroma[i].value = t->dc_chroma[i].value;
    }
    for (int i = 0; i < ACVALUEITEM; i++) {
        s->hfAcLuma[i].length   = t->ac_luma[i].length;   s->hfAcLuma[i].value   = t->ac_luma[i].value;
        s->hfAcChroma[i].length = t->ac_chroma[i].length; s->hfAcChroma[i].value = t->ac_chroma[i].value;
    }
    memcpy(s->quantLumaFactor,   t->factor_luma,   sizeof(s->quantLumaFactor));
    memcpy(s->quantChromaFactor, t->factor_chroma, sizeof(s->quantChromaFactor));
}

static ssize_t fail(EnvideoJpegCtx *ctx, ssize_t err) {
    if (err == -EINVAL)
        ctx->st.refused++;
    else
        ctx->st.failed++;
    if (err == -ETIMEDOUT || err == -ENODEV)
        ctx->dead = 1;
    return err;
}

ssize_t envideo_jpeg_encode(EnvideoJpegCtx *ctx, const EnvideoJpegPlanes *in,
                            const uint8_t *app1, size_t app1_len, int quality,
                            uint8_t *out, size_t out_cap, int timeout_ms) {
    if (!ctx)
        return -EINVAL;
    /* 1. input checks: nothing below runs for a refused call */
    if (envideo_jpeg_check(in, quality) < 0 || !out ||
        (app1 && (app1_len == 0 || app1_len > EJ_MAX_APP1)) ||
        timeout_ms < 1 || timeout_ms > EJ_MAX_TIMEOUT)
        return fail(ctx, -EINVAL);
    size_t hdr = EJ_HDR_FIXED + (app1 ? 4 + app1_len : 0);
    if (out_cap < hdr + 2 + 4)
        return fail(ctx, -ENOSPC);
    if (ctx->dead)
        return fail(ctx, -ENODEV);

    /* 2. tables (cached per quality) and buffers */
    if (ctx->tables_q != quality) {
        if (envideo_jpeg_make_tables(&ctx->tables, quality) < 0)
            return fail(ctx, -EINVAL);
        ctx->tables_q = quality;
    }
    /* a scan larger than out_cap - hdr - 2 is -ENOSPC anyway; 2 bytes per pixel bounds q100 noise */
    size_t room = out_cap - hdr - 2;
    size_t want = (size_t)in->width * in->height * 2;
    if (ensure_bs(ctx, want < room ? want : room) < 0)
        return fail(ctx, -ENODEV);
    EnvideoMap *ymap = import_fd(ctx, in->fd[0]);
    EnvideoMap *cmap = ymap && in->fd[1] == in->fd[0] ? ymap : (ymap ? import_fd(ctx, in->fd[1]) : NULL);
    if (!ymap || !cmap)
        return fail(ctx, -ENODEV);

    /* 3. the job: every pointer NV12 mode reads is programmed (setup, status, bitstream, Y, CbCr) */
    fill_setup(ctx, in);
    nvjpg_enc_status *st = (nvjpg_enc_status *)(ctx->auxp + EJ_STATUS_OFF);
    memset(st, 0, sizeof(*st));
    EnvideoCmdbuf *c = ctx->cmd;
    if (envideo_map_cache_op(ctx->aux, 0, EJ_AUX_SIZE, EnvideoCache_Writeback) < 0 ||
        envideo_map_cache_op(ctx->bs, 0, ctx->bs_size, EnvideoCache_Writeback | EnvideoCache_Invalidate) < 0 ||
        envideo_cmdbuf_clear(c) < 0 ||
        envideo_cmdbuf_begin(c, EnvideoEngine_Nvjpg) < 0 ||
        envideo_cmdbuf_push_value(c, NVE7D0_SET_APPLICATION_ID, NVE7D0_SET_APPLICATION_ID_ID_NVJPG_ENCODER) < 0 ||
        envideo_cmdbuf_push_value(c, NVE7D0_SET_CONTROL_PARAMS, 0x3) < 0 ||
        envideo_cmdbuf_push_value(c, NVE7D0_SET_PICTURE_INDEX, (uint32_t)ctx->st.submits) < 0 ||
        envideo_cmdbuf_push_reloc(c, NVE7D0_SET_IN_DRV_PIC_SETUP, ctx->aux, EJ_SETUP_OFF, EnvideoRelocType_Default, 8) < 0 ||
        envideo_cmdbuf_push_reloc(c, NVE7D0_SET_OUT_STATUS, ctx->aux, EJ_STATUS_OFF, EnvideoRelocType_Default, 8) < 0 ||
        envideo_cmdbuf_push_reloc(c, NVE7D0_SET_BITSTREAM, ctx->bs, 0, EnvideoRelocType_Default, 8) < 0 ||
        envideo_cmdbuf_push_reloc(c, NVE7D0_SET_CUR_PIC, ymap, in->offset[0], EnvideoRelocType_Default, 8) < 0 ||
        envideo_cmdbuf_push_reloc(c, NVE7D0_SET_CUR_PIC_CHROMA_U, cmap, in->offset[1], EnvideoRelocType_Default, 8) < 0 ||
        envideo_cmdbuf_push_value(c, NVE7D0_EXECUTE, 0x100) < 0 ||
        envideo_cmdbuf_end(c) < 0)
        return fail(ctx, -ENODEV);

    EnvideoFence fence = 0;
    ctx->st.submits++;
    if (envideo_channel_submit(ctx->chan, c, &fence) < 0)
        return fail(ctx, -ENODEV);
    int w = envideo_fence_wait(ctx->dev, fence, (uint64_t)timeout_ms * 1000);
    if (w == ENVIDEO_RC_SYSTEM(EAGAIN) || w == ENVIDEO_RC_SYSTEM(ETIMEDOUT))
        return fail(ctx, -ETIMEDOUT);
    if (w < 0)
        return fail(ctx, -ENODEV);
    if (envideo_map_cache_op(ctx->aux, 0, EJ_AUX_SIZE, EnvideoCache_Invalidate) < 0 ||
        envideo_map_cache_op(ctx->bs, 0, ctx->bs_size, EnvideoCache_Invalidate) < 0)
        return fail(ctx, -ENODEV);

    /* 4. status, then the JPEG */
    ctx->st.last_engine_status = st->error_status;
    ctx->st.last_scan_bytes = st->bitstream_size;
    size_t n = st->bitstream_size;
    if (st->error_status != 0 || n < 4 || n > ctx->bs_size)
        return fail(ctx, -EIO);
    int has_eoi = ctx->bsp[n - 2] == 0xff && ctx->bsp[n - 1] == 0xd9;
    size_t total = hdr + n + (has_eoi ? 0 : 2);
    if (n >= ctx->bs_size || total > out_cap)        /* a full buffer may be a cut scan */
        return fail(ctx, -ENOSPC);
    size_t k = write_headers(out, &ctx->tables, in->width, in->height, app1, app1_len);
    if (k != hdr)
        return fail(ctx, -EIO);
    memcpy(out + k, ctx->bsp, n);
    k += n;
    if (!has_eoi) {
        out[k++] = 0xff;
        out[k++] = 0xd9;
    }
    ctx->st.encodes++;
    return (ssize_t)k;
}
