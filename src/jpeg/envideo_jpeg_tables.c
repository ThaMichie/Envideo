// SPDX-License-Identifier: MIT
/*
 * JPEG baseline tables for NVJPG encode (class E7D0, nvjpg_enc_drv_pic_setup_s): the
 * ITU-T T.81 Annex K example tables, quantisation scaled by quality as libjpeg's
 * jpeg_quality_scaling() does (so a quality setting gives the same tables as the CPU
 * path), and Huffman tables expanded into the per-symbol (length, code) form NVJPG reads.
 *
 * Host-testable: build with -DENVIDEO_JPEG_TABLES_TEST for a self
 * check against Annex K and libjpeg's quality scaling.
 */
#include <stdint.h>
#include <string.h>

#define EJ_DC_ITEMS 12
#define EJ_AC_ITEMS 256

typedef struct EnvideoJpegHuff {
    uint16_t length;  /* code length in bits, 0: symbol not coded */
    uint16_t value;   /* code, right-aligned */
} EnvideoJpegHuff;

typedef struct EnvideoJpegTables {
    uint8_t  quant_luma[64];      /* zigzag order, as written to the DQT segment */
    uint8_t  quant_chroma[64];
    uint16_t factor_luma[64];     /* raster order, (1 << 15) / q, as NVJPG takes */
    uint16_t factor_chroma[64];
    EnvideoJpegHuff dc_luma[EJ_DC_ITEMS], ac_luma[EJ_AC_ITEMS];
    EnvideoJpegHuff dc_chroma[EJ_DC_ITEMS], ac_chroma[EJ_AC_ITEMS];
} EnvideoJpegTables;

/* Annex K.1, raster order */
static const uint8_t k1_luma[64] = {
    16, 11, 10, 16,  24,  40,  51,  61,  12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56,  14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77,  24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,  72, 92, 95, 98, 112, 100, 103,  99,
};
static const uint8_t k1_chroma[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,  18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,  47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,  99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,  99, 99, 99, 99, 99, 99, 99, 99,
};
/* zigzag index -> raster index */
static const uint8_t zigzag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

/* Annex K.3: BITS (counts per length 1..16) and HUFFVAL */
static const uint8_t dc_luma_bits[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t dc_chroma_bits[16] = { 0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0 };
static const uint8_t dc_vals[12] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
static const uint8_t ac_luma_bits[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d };
static const uint8_t ac_luma_vals[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
};
static const uint8_t ac_chroma_bits[16] = { 0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77 };
static const uint8_t ac_chroma_vals[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
};

/* libjpeg jpeg_quality_scaling() + jpeg_add_quant_table(force_baseline) */
static int quality_scale(int quality) {
    if (quality < 1)   quality = 1;
    if (quality > 100) quality = 100;
    return quality < 50 ? 5000 / quality : 200 - quality * 2;
}

static void make_quant(const uint8_t *base, int scale, uint8_t *zz, uint16_t *factor) {
    for (int i = 0; i < 64; i++) {
        long q = ((long)base[zigzag[i]] * scale + 50) / 100;
        if (q < 1)   q = 1;
        if (q > 255) q = 255;   /* baseline: 8-bit tables */
        zz[i] = (uint8_t)q;
        factor[zigzag[i]] = (uint16_t)((1 << 15) / q);
    }
}

/* T.81 Annex C: code lengths and codes in HUFFVAL order, then indexed by symbol */
static int make_huff(const uint8_t bits[16], const uint8_t *vals, int nvals,
                     EnvideoJpegHuff *out, int nout) {
    int k = 0;
    uint16_t code = 0;
    memset(out, 0, sizeof(*out) * nout);
    for (int len = 1; len <= 16; len++) {
        for (int i = 0; i < bits[len - 1]; i++, k++) {
            if (k >= nvals || vals[k] >= nout)
                return -1;
            out[vals[k]].length = (uint16_t)len;
            out[vals[k]].value  = code++;
        }
        code <<= 1;
    }
    return k == nvals ? 0 : -1;
}

int envideo_jpeg_make_tables(EnvideoJpegTables *t, int quality) {
    int scale = quality_scale(quality);
    make_quant(k1_luma, scale, t->quant_luma, t->factor_luma);
    make_quant(k1_chroma, scale, t->quant_chroma, t->factor_chroma);
    if (make_huff(dc_luma_bits, dc_vals, 12, t->dc_luma, EJ_DC_ITEMS) < 0 ||
        make_huff(dc_chroma_bits, dc_vals, 12, t->dc_chroma, EJ_DC_ITEMS) < 0 ||
        make_huff(ac_luma_bits, ac_luma_vals, 162, t->ac_luma, EJ_AC_ITEMS) < 0 ||
        make_huff(ac_chroma_bits, ac_chroma_vals, 162, t->ac_chroma, EJ_AC_ITEMS) < 0)
        return -1;
    return 0;
}

#ifdef ENVIDEO_JPEG_TABLES_TEST
#include <stdio.h>
int main(void) {
    EnvideoJpegTables t;
    int fail = 0;
    if (envideo_jpeg_make_tables(&t, 50) < 0) { puts("FAIL: table build"); return 1; }
    /* quality 50 = Annex K unchanged */
    for (int i = 0; i < 64; i++)
        if (t.quant_luma[i] != k1_luma[zigzag[i]] || t.quant_chroma[i] != k1_chroma[zigzag[i]])
            fail = 1;
    printf("q50 = Annex K: %s\n", fail ? "FAIL" : "ok");
    /* Annex K.3 Table K.3: DC luma category 0 = 00 (2 bits), 11 = 111111110 (9 bits) */
    int f2 = !(t.dc_luma[0].length == 2 && t.dc_luma[0].value == 0 &&
               t.dc_luma[11].length == 9 && t.dc_luma[11].value == 0x1fe);
    /* Table K.5: AC luma EOB (0x00) = 1010 (4 bits), ZRL (0xf0) = 11111111001 (11 bits),
     * 0x01 = 00 (2 bits) */
    f2 |= !(t.ac_luma[0x00].length == 4 && t.ac_luma[0x00].value == 0xa &&
            t.ac_luma[0xf0].length == 11 && t.ac_luma[0xf0].value == 0x7f9 &&
            t.ac_luma[0x01].length == 2 && t.ac_luma[0x01].value == 0);
    /* Table K.6: AC chroma EOB = 00 (2 bits) */
    f2 |= !(t.ac_chroma[0x00].length == 2 && t.ac_chroma[0x00].value == 0);
    printf("Huffman codes vs Annex K.3/K.5/K.6: %s\n", f2 ? "FAIL" : "ok");
    /* libjpeg quality 90: scale 20, luma DC 16 -> 3; quality 95: scale 10 -> 2 */
    envideo_jpeg_make_tables(&t, 90);
    int f3 = t.quant_luma[0] != 3 || t.factor_luma[0] != (1 << 15) / 3;
    envideo_jpeg_make_tables(&t, 95);
    f3 |= t.quant_luma[0] != 2;
    printf("quality scaling (libjpeg): %s\n", f3 ? "FAIL" : "ok");
    return fail || f2 || f3;
}
#endif
