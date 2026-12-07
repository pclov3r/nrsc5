/*
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "config.h"

#include <math.h>
#include <string.h>

#include "hdc.h"

// Bitstream reader and writer

typedef struct
{
    const uint8_t *buf;
    size_t total_bits;
    size_t pos;
} bit_reader_t;

typedef struct
{
    uint8_t *buf;
    size_t cap_bits;
    size_t pos;
} bit_writer_t;

static inline size_t br_remaining(const bit_reader_t *br)
{
    return br->total_bits - br->pos;
}

static inline int br_read_bit(bit_reader_t *br)
{
    if (br->pos >= br->total_bits)
        return -1;
    uint8_t b = (uint8_t)((br->buf[br->pos >> 3] >> (7 - (br->pos & 7))) & 1u);
    br->pos++;
    return b;
}

static int br_read(bit_reader_t *br, unsigned int n, uint32_t *out)
{
    if (n > 24 || br_remaining(br) < n)
        return -1;
    uint32_t v = 0;
    while (n > 0)
    {
        size_t byte_idx = br->pos >> 3;
        unsigned int bit_off = (unsigned int)(br->pos & 7u);
        unsigned int avail = 8u - bit_off;
        unsigned int take = (n < avail) ? n : avail;
        uint8_t mask = (uint8_t)((1u << take) - 1u);
        uint8_t bits = (uint8_t)((br->buf[byte_idx] >> (avail - take)) & mask);
        v = (v << take) | bits;
        br->pos += take;
        n -= take;
    }
    *out = v;
    return 0;
}

static inline int br_skip(bit_reader_t *br, size_t n)
{
    if (br_remaining(br) < n)
        return -1;
    br->pos += n;
    return 0;
}

static int bw_write(bit_writer_t *bw, uint32_t val, unsigned int n)
{
    if (n > 24 || bw->pos + n > bw->cap_bits)
        return -1;
    while (n > 0)
    {
        size_t byte_idx = bw->pos >> 3;
        unsigned int bit_off = (unsigned int)(bw->pos & 7u);
        unsigned int space = 8u - bit_off;
        unsigned int put = (n < space) ? n : space;
        uint8_t chunk = (uint8_t)((val >> (n - put)) & ((1u << put) - 1u));
        if (bit_off == 0)
            bw->buf[byte_idx] = 0;
        bw->buf[byte_idx] |= (uint8_t)(chunk << (space - put));
        bw->pos += put;
        n -= put;
    }
    return 0;
}

static int bw_copy_bits(bit_writer_t *bw, const uint8_t *src, size_t start_bit, size_t nbits)
{
    if (bw->pos + nbits > bw->cap_bits)
        return -1;
    while (nbits > 0)
    {
        unsigned int src_off = (unsigned int)(start_bit & 7u);
        unsigned int dst_off = (unsigned int)(bw->pos & 7u);
        unsigned int src_avail = 8u - src_off;
        unsigned int dst_avail = 8u - dst_off;
        unsigned int take = (src_avail < dst_avail) ? src_avail : dst_avail;
        if (nbits < take)
            take = (unsigned int)nbits;
        uint8_t mask = (uint8_t)((1u << take) - 1u);
        uint8_t bits = (uint8_t)((src[start_bit >> 3] >> (src_avail - take)) & mask);
        if (dst_off == 0)
            bw->buf[bw->pos >> 3] = 0;
        bw->buf[bw->pos >> 3] |= (uint8_t)(bits << (dst_avail - take));
        start_bit += take;
        bw->pos += take;
        nbits -= take;
    }
    return 0;
}

// Canonical prefix-code decoder shared by AAC, SBR, and DRM PS

typedef struct
{
    const uint8_t *cnt;   // codeword count for length 1..max_len
    const uint8_t *meta;  // optional nibble-packed metadata (AAC unsigned books)
    uint8_t max_len;
} huff_table_t;

static int huff_decode(bit_reader_t *br, const huff_table_t *h)
{
    uint32_t code = 0, first = 0, idx = 0;
    for (unsigned int len = 0; len < h->max_len; len++)
    {
        int bit = br_read_bit(br);
        if (bit < 0)
            return -1;
        code = (code << 1) | (uint32_t)bit;
        uint32_t cnt = h->cnt[len];
        if (code >= first && (code - first) < cnt)
            return (int)(idx + (code - first));
        idx += cnt;
        first = (first + cnt) << 1;
    }
    return -1;
}

// ISO/IEC 14496-3 canonical AAC Huffman tables

static const uint8_t hcb_sf_cnt[19] = {1,0,1,3,2,4,3,5,4,6,6,6,5,8,4,7,3,7,46};
static const uint8_t hcb_1_cnt[11]  = {1,0,0,0,8,0,24,0,24,8,16};
static const uint8_t hcb_2_cnt[9]   = {0,0,1,1,7,24,15,19,14};
static const uint8_t hcb_3_cnt[16]  = {1,0,0,4,2,6,3,5,15,15,8,9,3,3,5,2};
static const uint8_t hcb_3_meta[41] = {
    0x10,0x11,0x21,0x22,0x22,0x23,0x43,0x33,0x11,0x22,0x23,0x23,0x33,0x21,0x12,0x22,
    0x34,0x43,0x23,0x23,0x44,0x33,0x32,0x33,0x22,0x23,0x34,0x43,0x24,0x33,0x33,0x33,
    0x44,0x44,0x22,0x33,0x34,0x44,0x34,0x32,0x03,
};
static const uint8_t hcb_4_cnt[12]  = {0,0,0,10,6,0,9,21,8,14,11,2};
static const uint8_t hcb_4_meta[41] = {
    0x34,0x33,0x13,0x02,0x22,0x22,0x21,0x11,0x44,0x44,0x33,0x33,0x33,0x33,0x33,0x33,
    0x22,0x22,0x22,0x22,0x22,0x22,0x11,0x11,0x44,0x44,0x44,0x33,0x33,0x33,0x33,0x43,
    0x33,0x43,0x44,0x22,0x22,0x22,0x34,0x33,0x03,
};
static const uint8_t hcb_5_cnt[13]  = {1,0,0,4,4,0,4,12,12,12,18,10,4};
static const uint8_t hcb_6_cnt[11]  = {0,0,0,9,0,16,13,8,23,8,4};
static const uint8_t hcb_7_cnt[12]  = {1,0,2,1,0,4,5,10,14,15,8,4};
static const uint8_t hcb_7_meta[32] = {
    0x10,0x21,0x22,0x11,0x22,0x12,0x21,0x22,0x22,0x22,0x12,0x21,0x22,0x21,0x21,0x22,
    0x22,0x22,0x22,0x11,0x22,0x22,0x22,0x22,0x22,0x22,0x11,0x22,0x22,0x22,0x22,0x22,
};
static const uint8_t hcb_8_cnt[10]  = {0,0,1,5,7,10,14,15,8,4};
static const uint8_t hcb_8_meta[32] = {
    0x22,0x21,0x21,0x10,0x21,0x22,0x22,0x22,0x22,0x11,0x22,0x22,0x22,0x22,0x22,0x21,
    0x21,0x22,0x22,0x22,0x21,0x21,0x22,0x22,0x22,0x22,0x22,0x21,0x21,0x22,0x12,0x21,
};
static const uint8_t hcb_9_cnt[15]  = {1,0,2,1,0,4,3,8,11,20,31,38,32,14,4};
static const uint8_t hcb_9_meta[85] = {
    0x10,0x21,0x22,0x11,0x22,0x12,0x21,0x22,0x22,0x22,0x12,0x21,0x22,0x22,0x22,0x21,
    0x21,0x22,0x22,0x22,0x12,0x22,0x22,0x22,0x22,0x21,0x22,0x21,0x22,0x12,0x22,0x22,
    0x11,0x22,0x22,0x22,0x22,0x22,0x22,0x12,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x22,0x21,0x12,0x22,0x22,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x12,0x22,0x21,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x22,0x02,
};
static const uint8_t hcb_10_cnt[12] = {0,0,0,3,8,14,17,25,31,41,22,8};
static const uint8_t hcb_10_meta[85] = {
    0x22,0x22,0x11,0x22,0x22,0x12,0x21,0x22,0x02,0x22,0x11,0x22,0x22,0x22,0x22,0x22,
    0x22,0x21,0x21,0x22,0x22,0x22,0x22,0x22,0x12,0x12,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x21,0x22,0x22,0x21,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x21,
    0x21,0x22,0x22,0x22,0x21,0x22,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,
    0x12,0x12,0x12,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x12,0x12,0x22,0x12,0x22,0x12,
    0x22,0x22,0x22,0x21,0x02,
};
static const uint8_t hcb_11_cnt[12] = {0,0,0,2,6,7,16,59,55,95,43,6};
static const uint8_t hcb_11_meta[145] = {
    0x20,0x1a,0x21,0x22,0x22,0x12,0x12,0x22,0x22,0x22,0x12,0x21,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x66,0x66,0x26,0x16,0x12,0x26,0x66,0x66,0x22,0x22,0x62,0x26,0x62,
    0x66,0x22,0x26,0x66,0x26,0x26,0x62,0x26,0x22,0x61,0x26,0x22,0x12,0x62,0x26,0x62,
    0x62,0x22,0x22,0x22,0x62,0x22,0x21,0x22,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x21,0x22,0x22,0x22,0x22,0x22,0x25,0x22,0x22,0x52,0x12,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x21,0x22,0x22,0x22,0x22,
    0x22,0x22,0x22,0x22,0x12,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,
    0x22,0x22,0x12,0x21,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x22,
    0x12,0x22,0x21,0x21,0x22,0x21,0x22,0x22,0x11,0x22,0x22,0x21,0x12,0x12,0x21,0x11,
    0x02,
};

static const huff_table_t hcb_sf_tab = { hcb_sf_cnt, NULL, 19 };
static const huff_table_t hcb_spec_tabs[12] = {
    { NULL, NULL, 0 },
    { hcb_1_cnt,  NULL,        11 },
    { hcb_2_cnt,  NULL,         9 },
    { hcb_3_cnt,  hcb_3_meta,  16 },
    { hcb_4_cnt,  hcb_4_meta,  12 },
    { hcb_5_cnt,  NULL,        13 },
    { hcb_6_cnt,  NULL,        11 },
    { hcb_7_cnt,  hcb_7_meta,  12 },
    { hcb_8_cnt,  hcb_8_meta,  10 },
    { hcb_9_cnt,  hcb_9_meta,  15 },
    { hcb_10_cnt, hcb_10_meta, 12 },
    { hcb_11_cnt, hcb_11_meta, 12 },
};

// ISO/IEC 14496-3 22050 Hz (sf_index = 7) scale-factor band offsets
static const uint16_t swb_off_1024_22[48] = {
    0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 52, 60, 68, 76,
    84, 92, 100, 108, 116, 124, 136, 148, 160, 172, 188, 204, 220, 240, 260, 284,
    308, 336, 364, 396, 432, 468, 508, 552, 600, 652, 704, 768, 832, 896, 960, 1024
};
static const uint16_t swb_off_128_22[16] = {
    0, 4, 8, 12, 16, 20, 24, 28, 36, 44, 52, 64, 76, 92, 108, 128
};

// ISO/IEC 14496-3 canonical SBR Huffman tables (length counts only)

static const uint8_t sbr_t_env_15_cnt[19]      = {0,2,2,2,2,2,2,2,2,2,1,2,3,4,2,7,4,8,72};
static const uint8_t sbr_f_env_15_cnt[20]      = {0,2,2,2,2,2,1,3,3,2,4,4,4,3,2,5,6,13,15,46};
static const uint8_t sbr_t_env_30_cnt[19]      = {1,1,1,1,1,1,1,1,1,0,2,1,2,5,1,4,2,3,34};
static const uint8_t sbr_f_env_30_cnt[20]      = {1,1,1,1,1,1,0,2,2,2,2,2,1,2,3,4,4,7,10,16};
static const uint8_t sbr_t_noise_30_cnt[14]    = {1,1,1,1,1,1,0,2,0,1,1,0,51,2};
static const uint8_t sbr_t_env_bal_15_cnt[17]  = {1,1,1,1,1,1,1,1,1,0,2,2,0,0,1,25,10};
static const uint8_t sbr_f_env_bal_15_cnt[19]  = {1,1,1,1,1,1,1,1,1,0,3,1,0,1,1,2,1,29,2};
static const uint8_t sbr_t_env_bal_30_cnt[14]  = {1,1,1,1,1,1,1,1,1,0,0,1,13,2};
static const uint8_t sbr_f_env_bal_30_cnt[14]  = {1,1,1,1,1,1,1,1,1,0,1,1,6,8};
static const uint8_t sbr_t_noise_bal_30_cnt[8] = {1,1,1,0,1,1,0,20};

static const huff_table_t sbr_t_env_15_tab       = { sbr_t_env_15_cnt,       NULL, 19 };
static const huff_table_t sbr_f_env_15_tab       = { sbr_f_env_15_cnt,       NULL, 20 };
static const huff_table_t sbr_t_env_30_tab       = { sbr_t_env_30_cnt,       NULL, 19 };
static const huff_table_t sbr_f_env_30_tab       = { sbr_f_env_30_cnt,       NULL, 20 };
static const huff_table_t sbr_t_noise_30_tab     = { sbr_t_noise_30_cnt,     NULL, 14 };
static const huff_table_t sbr_t_env_bal_15_tab   = { sbr_t_env_bal_15_cnt,   NULL, 17 };
static const huff_table_t sbr_f_env_bal_15_tab   = { sbr_f_env_bal_15_cnt,   NULL, 19 };
static const huff_table_t sbr_t_env_bal_30_tab   = { sbr_t_env_bal_30_cnt,   NULL, 14 };
static const huff_table_t sbr_f_env_bal_30_tab   = { sbr_f_env_bal_30_cnt,   NULL, 14 };
static const huff_table_t sbr_t_noise_bal_30_tab = { sbr_t_noise_bal_30_cnt, NULL,  8 };

// ETSI ES 201 980 DRM PS canonical Huffman tables

static const uint8_t drm_f_sa_cnt[7]   = {1,0,1,3,3,5,2};
static const int8_t  drm_f_sa_sym[15]  = {0,7,1,-1,-2,2,-3,3,4,5,-4,-5,6,-7,-6};
static const uint8_t drm_t_sa_cnt[9]   = {1,0,2,2,2,2,3,1,2};
static const int8_t  drm_t_sa_sym[15]  = {0,-1,1,-2,2,-3,3,-4,4,-5,5,-6,-7,6,7};
static const uint8_t drm_f_pan_cnt[16] = {1,1,1,0,2,2,2,2,3,1,0,2,1,3,4,4};
static const int8_t  drm_f_pan_sym[29] = {
    0,-1,1,-2,2,-3,3,-4,4,-5,5,-6,6,-7,7,-8,8,-10,-9,9,10,-13,-11,11,13,-14,-12,12,14
};
static const uint8_t drm_t_pan_cnt[18] = {1,1,1,1,1,1,1,1,1,0,2,2,2,2,2,2,0,8};
static const int8_t  drm_t_pan_sym[29] = {
    0,-1,1,-2,2,-3,3,-4,4,-5,5,-6,6,-7,7,-8,8,-10,10,-9,9,-14,-13,-12,-11,11,12,13,14
};

static const huff_table_t drm_f_sa_tab  = { drm_f_sa_cnt,  NULL, 7  };
static const huff_table_t drm_t_sa_tab  = { drm_t_sa_cnt,  NULL, 9  };
static const huff_table_t drm_f_pan_tab = { drm_f_pan_cnt, NULL, 16 };
static const huff_table_t drm_t_pan_tab = { drm_t_pan_cnt, NULL, 18 };

// Core AAC / HDC syntax constants and helpers

#define EIGHT_SHORT_SEQ  2
#define ID_SCE           0
#define ID_CPE           1
#define ID_FIL           6
#define ID_END           7
#define EXT_SBR_DATA     13
#define EXT_ID_DRM_PS    0

#define SBR_FIXFIX       0
#define SBR_FIXVAR       1
#define SBR_VARFIX       2
#define SBR_VARVAR       3

typedef struct
{
    uint8_t window_shape;
    uint8_t window_sequence;
    uint8_t max_sfb;
    uint8_t sf_grouping;
    uint8_t num_windows;
    uint8_t num_groups;
    uint8_t group_len[8];
    uint8_t num_swb;
    const uint16_t *swb_off;

    uint8_t tns_present;
    size_t tns_start;
    size_t tns_bits;

    uint8_t num_sec[8];
    uint8_t sect_cb[8][47];
    uint8_t sect_start[8][47];
    uint8_t sect_end[8][47];
} ics_t;

static int parse_hdc_ics_info(bit_reader_t *br, ics_t *ics)
{
    uint32_t v;
    if (br_read(br, 1, &v) < 0)
        return HDC_ERR_TRUNCATED;
    if (v != 0)
        return HDC_ERR_SYNTAX;

    if (br_read(br, 1, &v) < 0)
        return HDC_ERR_TRUNCATED;
    ics->window_shape = (uint8_t)v;

    if (br_read(br, 2, &v) < 0)
        return HDC_ERR_TRUNCATED;
    ics->window_sequence = (uint8_t)v;

    if (ics->window_sequence == EIGHT_SHORT_SEQ)
    {
        if (br_read(br, 4, &v) < 0)
            return HDC_ERR_TRUNCATED;
        ics->max_sfb = (uint8_t)v;
        if (br_read(br, 7, &v) < 0)
            return HDC_ERR_TRUNCATED;
        ics->sf_grouping = (uint8_t)v;

        ics->num_windows = 8;
        ics->num_swb = 15;
        ics->swb_off = swb_off_128_22;
        ics->num_groups = 1;
        ics->group_len[0] = 1;
        for (int i = 0; i < 7; i++)
        {
            if (ics->sf_grouping & (1u << (6 - i)))
                ics->group_len[ics->num_groups - 1]++;
            else
                ics->group_len[ics->num_groups++] = 1;
        }
    }
    else
    {
        if (br_read(br, 6, &v) < 0)
            return HDC_ERR_TRUNCATED;
        ics->max_sfb = (uint8_t)v;
        ics->sf_grouping = 0;
        ics->num_windows = 1;
        ics->num_swb = 47;
        ics->swb_off = swb_off_1024_22;
        ics->num_groups = 1;
        ics->group_len[0] = 1;
    }

    if (ics->max_sfb > ics->num_swb)
        return HDC_ERR_SYNTAX;
    return 0;
}

static int write_aac_ics_info(bit_writer_t *bw, const ics_t *ics)
{
    if (bw_write(bw, 0, 1) < 0)
        return HDC_ERR_OUT_FULL;
    if (bw_write(bw, ics->window_sequence, 2) < 0)
        return HDC_ERR_OUT_FULL;
    if (bw_write(bw, ics->window_shape, 1) < 0)
        return HDC_ERR_OUT_FULL;
    if (ics->window_sequence == EIGHT_SHORT_SEQ)
    {
        if (bw_write(bw, ics->max_sfb, 4) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(bw, ics->sf_grouping, 7) < 0)
            return HDC_ERR_OUT_FULL;
    }
    else
    {
        if (bw_write(bw, ics->max_sfb, 6) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(bw, 0, 1) < 0) // predictor_data_present
            return HDC_ERR_OUT_FULL;
    }
    return 0;
}

static int parse_hdc_tns(bit_reader_t *br, ics_t *ics)
{
    int present = br_read_bit(br);
    if (present < 0)
        return HDC_ERR_TRUNCATED;
    ics->tns_present = (uint8_t)present;
    ics->tns_start = br->pos;
    ics->tns_bits = 0;
    if (!present)
        return 0;

    int is_short = (ics->window_sequence == EIGHT_SHORT_SEQ);
    unsigned int length_bits = is_short ? 4u : 6u;
    unsigned int order_bits = is_short ? 3u : 5u;

    for (unsigned int w = 0; w < ics->num_windows; w++)
    {
        uint32_t n_filt = 1;
        if (is_short && br_read(br, 1, &n_filt) < 0)
            return HDC_ERR_TRUNCATED;
        if (n_filt)
        {
            int coef_res = br_read_bit(br);
            if (coef_res < 0)
                return HDC_ERR_TRUNCATED;
            unsigned int start_coef_bits = coef_res ? 4u : 3u;
            for (unsigned int f = 0; f < n_filt; f++)
            {
                uint32_t length, order;
                if (br_read(br, length_bits, &length) < 0)
                    return HDC_ERR_TRUNCATED;
                if (br_read(br, order_bits, &order) < 0)
                    return HDC_ERR_TRUNCATED;
                if (order > 0)
                {
                    uint32_t dir_comp;
                    if (br_read(br, 2, &dir_comp) < 0)
                        return HDC_ERR_TRUNCATED;
                    unsigned int coef_bits = start_coef_bits - (dir_comp & 1u);
                    if (br_skip(br, (size_t)order * coef_bits) < 0)
                        return HDC_ERR_TRUNCATED;
                }
            }
        }
    }

    ics->tns_bits = br->pos - ics->tns_start;
    return 0;
}

static int translate_channel_stream(bit_reader_t *br, bit_writer_t *bw,
                                    ics_t *ics, int common_window)
{
    uint32_t global_gain;
    if (br_read(br, 8, &global_gain) < 0)
        return HDC_ERR_TRUNCATED;
    if (bw_write(bw, global_gain, 8) < 0)
        return HDC_ERR_OUT_FULL;

    if (!common_window)
    {
        int rc = write_aac_ics_info(bw, ics);
        if (rc < 0)
            return rc;
    }

    size_t sect_sf_start = br->pos;
    unsigned int sect_bits = (ics->window_sequence == EIGHT_SHORT_SEQ) ? 3u : 5u;
    uint32_t sect_esc = (1u << sect_bits) - 1u;

    for (unsigned int g = 0; g < ics->num_groups; g++)
    {
        unsigned int k = 0, sec = 0;
        while (k < ics->max_sfb)
        {
            uint32_t cb;
            if (br_read(br, 4, &cb) < 0)
                return HDC_ERR_TRUNCATED;
            if (cb == 12)
                return HDC_ERR_SYNTAX;
            unsigned int slen = 0;
            for (;;)
            {
                uint32_t incr;
                if (br_read(br, sect_bits, &incr) < 0)
                    return HDC_ERR_TRUNCATED;
                slen += incr;
                if (k + slen > ics->max_sfb)
                    return HDC_ERR_SYNTAX;
                if (incr != sect_esc)
                    break;
            }
            if (slen == 0)
                return HDC_ERR_SYNTAX;
            ics->sect_cb[g][sec] = (uint8_t)cb;
            ics->sect_start[g][sec] = (uint8_t)k;
            ics->sect_end[g][sec] = (uint8_t)(k + slen);
            k += slen;
            sec++;
        }
        ics->num_sec[g] = (uint8_t)sec;
    }

    int noise_pcm_flag = 1;
    for (unsigned int g = 0; g < ics->num_groups; g++)
    {
        for (unsigned int s = 0; s < ics->num_sec[g]; s++)
        {
            uint8_t cb = ics->sect_cb[g][s];
            if (cb == 0)
                continue;
            for (unsigned int sfb = ics->sect_start[g][s]; sfb < ics->sect_end[g][s]; sfb++)
            {
                if (cb == 13)
                {
                    if (noise_pcm_flag)
                    {
                        noise_pcm_flag = 0;
                        if (br_skip(br, 9) < 0)
                            return HDC_ERR_TRUNCATED;
                    }
                    else if (huff_decode(br, &hcb_sf_tab) < 0)
                    {
                        return HDC_ERR_HUFFMAN;
                    }
                }
                else if (huff_decode(br, &hcb_sf_tab) < 0)
                {
                    return HDC_ERR_HUFFMAN;
                }
            }
        }
    }

    if (bw_copy_bits(bw, br->buf, sect_sf_start, br->pos - sect_sf_start) < 0)
        return HDC_ERR_OUT_FULL;

    if (bw_write(bw, 0, 1) < 0) // pulse_data_present
        return HDC_ERR_OUT_FULL;
    if (bw_write(bw, ics->tns_present, 1) < 0)
        return HDC_ERR_OUT_FULL;
    if (ics->tns_present)
    {
        if (ics->window_sequence != EIGHT_SHORT_SEQ)
        {
            if (bw_write(bw, 1, 2) < 0) // implicit n_filt = 1
                return HDC_ERR_OUT_FULL;
        }
        if (bw_copy_bits(bw, br->buf, ics->tns_start, ics->tns_bits) < 0)
            return HDC_ERR_OUT_FULL;
    }
    if (bw_write(bw, 0, 1) < 0) // gain_control_data_present
        return HDC_ERR_OUT_FULL;

    size_t spec_start = br->pos;
    for (unsigned int g = 0; g < ics->num_groups; g++)
    {
        for (unsigned int s = 0; s < ics->num_sec[g]; s++)
        {
            uint8_t cb = ics->sect_cb[g][s];
            if (cb == 0 || cb >= 13)
                continue;
            unsigned int lines = (unsigned int)(ics->swb_off[ics->sect_end[g][s]] -
                                                ics->swb_off[ics->sect_start[g][s]]) *
                                 ics->group_len[g];
            unsigned int inc = (cb >= 5) ? 2u : 4u;
            const huff_table_t *h = &hcb_spec_tabs[cb];

            for (unsigned int k = 0; k < lines; k += inc)
            {
                int sym = huff_decode(br, h);
                if (sym < 0)
                    return HDC_ERR_HUFFMAN;
                if (h->meta)
                {
                    uint8_t m = (uint8_t)((h->meta[sym >> 1] >> ((sym & 1) ? 4 : 0)) & 0x0fu);
                    if (cb == 11)
                    {
                        if (br_skip(br, m & 3u) < 0)
                            return HDC_ERR_TRUNCATED;
                        for (unsigned int e = 0; e < (unsigned int)(m >> 2); e++)
                        {
                            unsigned int n = 0;
                            for (;;)
                            {
                                int bit = br_read_bit(br);
                                if (bit < 0)
                                    return HDC_ERR_TRUNCATED;
                                if (bit == 0)
                                    break;
                                if (++n > 16)
                                    return HDC_ERR_SYNTAX;
                            }
                            if (br_skip(br, n + 4u) < 0)
                                return HDC_ERR_TRUNCATED;
                        }
                    }
                    else if (br_skip(br, m) < 0)
                    {
                        return HDC_ERR_TRUNCATED;
                    }
                }
            }
        }
    }

    if (bw_copy_bits(bw, br->buf, spec_start, br->pos - spec_start) < 0)
        return HDC_ERR_OUT_FULL;
    return 0;
}

// 44100 Hz dual-rate SBR frequency band table calculation

static void sort_ints(int *a, int n)
{
    for (int i = 1; i < n; i++)
    {
        int key = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > key)
        {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = key;
    }
}

static int sbr_calc_bands(hdc_t *st, uint8_t start_freq, uint8_t stop_freq,
                          uint8_t freq_scale, uint8_t alter_scale,
                          uint8_t xover_band, uint8_t noise_bands)
{
    static const uint8_t k0_tab[16] = {
        8, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 21, 23, 25, 28, 32
    };
    static const uint8_t k2_tab[14] = {
        23, 25, 27, 29, 31, 34, 37, 40, 43, 47, 51, 55, 59, 64
    };

    int k0 = k0_tab[start_freq & 15u];
    int k2;
    if (stop_freq == 15)
        k2 = (k0 * 3 < 64) ? k0 * 3 : 64;
    else if (stop_freq == 14)
        k2 = (k0 * 2 < 64) ? k0 * 2 : 64;
    else
        k2 = k2_tab[stop_freq];

    if (k2 <= k0 || (k2 - k0) > 45)
        return HDC_ERR_SYNTAX;

    uint8_t f_master[65];
    int n_master = 0;

    if (freq_scale == 0)
    {
        int dk = alter_scale ? 2 : 1;
        int nb = alter_scale ? (((k2 - k0 + 2) >> 2) << 1) : (((k2 - k0) >> 1) << 1);
        if (nb <= 0)
            return HDC_ERR_SYNTAX;
        if (nb > 63)
            nb = 63;

        int vdk[64];
        for (int k = 0; k < nb; k++)
            vdk[k] = dk;
        int diff = k2 - (k0 + nb * dk);
        if (diff != 0)
        {
            int incr = (diff > 0) ? -1 : 1;
            int k = (diff > 0) ? (nb - 1) : 0;
            while (diff != 0)
            {
                if (k < 0 || k >= nb)
                    return HDC_ERR_SYNTAX;
                vdk[k] -= incr;
                k += incr;
                diff += incr;
            }
        }
        f_master[0] = (uint8_t)k0;
        for (int k = 1; k <= nb; k++)
        {
            if (vdk[k - 1] <= 0)
                return HDC_ERR_SYNTAX;
            f_master[k] = (uint8_t)(f_master[k - 1] + vdk[k - 1]);
        }
        n_master = nb;
    }
    else
    {
        static const int b_tab[3] = { 6, 5, 4 };
        int bands = b_tab[freq_scale - 1];
        int two_reg = ((double)k2 / (double)k0 > 2.2449);
        int k1 = two_reg ? (k0 * 2) : k2;

        int nb0 = 2 * (int)(bands * log((double)k1 / (double)k0) / log(2.0) + 0.5);
        if (nb0 <= 0)
            return HDC_ERR_SYNTAX;
        if (nb0 > 63)
            nb0 = 63;

        int vdk0[64];
        double q0 = pow((double)k1 / (double)k0, 1.0 / (double)nb0);
        double qk = (double)k0;
        int a1 = k0;
        for (int k = 0; k < nb0; k++)
        {
            int a0 = a1;
            qk *= q0;
            a1 = (int)(qk + 0.5);
            vdk0[k] = a1 - a0;
        }
        sort_ints(vdk0, nb0);
        f_master[0] = (uint8_t)k0;
        for (int k = 1; k <= nb0; k++)
        {
            if (vdk0[k - 1] <= 0)
                return HDC_ERR_SYNTAX;
            f_master[k] = (uint8_t)(f_master[k - 1] + vdk0[k - 1]);
        }
        n_master = nb0;

        if (two_reg)
        {
            double div = log(2.0) * (alter_scale ? 1.3 : 1.0);
            int nb1 = 2 * (int)(bands * log((double)k2 / (double)k1) / div + 0.5);
            if (nb1 <= 0 || nb0 + nb1 > 64)
                return HDC_ERR_SYNTAX;

            int vdk1[64];
            double q1 = pow((double)k2 / (double)k1, 1.0 / (double)nb1);
            qk = (double)k1;
            a1 = k1;
            for (int k = 0; k < nb1; k++)
            {
                int a0 = a1;
                qk *= q1;
                a1 = (int)(qk + 0.5);
                vdk1[k] = a1 - a0;
            }
            sort_ints(vdk1, nb1);
            if (vdk1[0] < vdk0[nb0 - 1])
            {
                int change = vdk0[nb0 - 1] - vdk1[0];
                int max_chg = vdk1[nb1 - 1] - vdk0[nb0 - 1];
                if (change > max_chg && max_chg > 0)
                    change = max_chg;
                vdk1[0] += change;
                vdk1[nb1 - 1] -= change;
                sort_ints(vdk1, nb1);
            }
            for (int k = 1; k <= nb1; k++)
            {
                if (vdk1[k - 1] <= 0)
                    return HDC_ERR_SYNTAX;
                f_master[nb0 + k] = (uint8_t)(f_master[nb0 + k - 1] + vdk1[k - 1]);
            }
            n_master = nb0 + nb1;
        }
    }

    if (xover_band >= n_master)
        return HDC_ERR_SYNTAX;

    int n_high = n_master - xover_band;
    int n_low = (n_high >> 1) + (n_high & 1);
    int kx = f_master[xover_band];
    int m = f_master[n_master] - kx;
    if (kx > 32 || m > 48 || kx + m > 64 || kx <= 0)
        return HDC_ERR_SYNTAX;

    int n_q = 1;
    if (noise_bands > 0)
    {
        n_q = (int)(noise_bands * log((double)k2 / (double)kx) / log(2.0) + 0.5);
        if (n_q < 1)
            n_q = 1;
        if (n_q > 5)
            n_q = 5;
    }

    st->sbr_n_high = (uint8_t)n_high;
    st->sbr_n_low = (uint8_t)n_low;
    st->sbr_n_q = (uint8_t)n_q;
    st->sbr_header_valid = 1;
    return 0;
}

static int parse_sbr_header(bit_reader_t *br, hdc_t *st)
{
    uint32_t amp_res, start_f, stop_f, xover, res;
    if (br_read(br, 1, &amp_res) < 0)
        return HDC_ERR_TRUNCATED;
    if (br_read(br, 4, &start_f) < 0)
        return HDC_ERR_TRUNCATED;
    if (br_read(br, 4, &stop_f) < 0)
        return HDC_ERR_TRUNCATED;
    if (br_read(br, 3, &xover) < 0)
        return HDC_ERR_TRUNCATED;
    if (br_read(br, 2, &res) < 0)
        return HDC_ERR_TRUNCATED;

    int extra1 = br_read_bit(br);
    int extra2 = br_read_bit(br);
    if (extra1 < 0 || extra2 < 0)
        return HDC_ERR_TRUNCATED;

    uint32_t freq_scale = 2, alter_scale = 1, noise_bands = 2;
    if (extra1)
    {
        if (br_read(br, 2, &freq_scale) < 0)
            return HDC_ERR_TRUNCATED;
        if (br_read(br, 1, &alter_scale) < 0)
            return HDC_ERR_TRUNCATED;
        if (br_read(br, 2, &noise_bands) < 0)
            return HDC_ERR_TRUNCATED;
    }
    if (extra2 && br_skip(br, 6) < 0)
        return HDC_ERR_TRUNCATED;

    st->sbr_amp_res = (uint8_t)amp_res;
    return sbr_calc_bands(st, (uint8_t)start_f, (uint8_t)stop_f,
                          (uint8_t)freq_scale, (uint8_t)alter_scale,
                          (uint8_t)xover, (uint8_t)noise_bands);
}

// DRM PS decode and transcode to standard MPEG-4 PS (HE-AAC v2)

static int8_t clamp_i8(int v, int lo, int hi, int *err)
{
    if (v < lo)
    {
        *err = 1;
        return (int8_t)lo;
    }
    if (v > hi)
    {
        *err = 1;
        return (int8_t)hi;
    }
    return (int8_t)v;
}

static int decode_drm_ps(bit_reader_t *br, hdc_t *st,
                         int *out_has_sa, int *out_has_pan,
                         int8_t sa_idx[8], int8_t pan_idx[20])
{
    int en_sa = br_read_bit(br);
    int en_pan = br_read_bit(br);
    if (en_sa < 0 || en_pan < 0)
        return HDC_ERR_TRUNCATED;

    int sa_dt = 0, pan_dt = 0;
    int8_t sa_raw[8] = {0}, pan_raw[20] = {0};

    if (en_sa)
    {
        sa_dt = br_read_bit(br);
        if (sa_dt < 0)
            return HDC_ERR_TRUNCATED;
        const huff_table_t *h = sa_dt ? &drm_t_sa_tab : &drm_f_sa_tab;
        const int8_t *syms = sa_dt ? drm_t_sa_sym : drm_f_sa_sym;
        for (int b = 0; b < 8; b++)
        {
            int s = huff_decode(br, h);
            if (s < 0)
                return HDC_ERR_HUFFMAN;
            sa_raw[b] = syms[s];
        }
    }

    if (en_pan)
    {
        pan_dt = br_read_bit(br);
        if (pan_dt < 0)
            return HDC_ERR_TRUNCATED;
        const huff_table_t *h = pan_dt ? &drm_t_pan_tab : &drm_f_pan_tab;
        const int8_t *syms = pan_dt ? drm_t_pan_sym : drm_f_pan_sym;
        for (int b = 0; b < 20; b++)
        {
            int s = huff_decode(br, h);
            if (s < 0)
                return HDC_ERR_HUFFMAN;
            pan_raw[b] = syms[s];
        }
    }

    int sa_err = 0, pan_err = 0;
    if (en_sa)
    {
        if (sa_dt && !st->ps_last_had_sa)
        {
            en_sa = 0;
        }
        else if (sa_dt)
        {
            for (int b = 0; b < 8; b++)
                sa_idx[b] = clamp_i8(st->ps_prev_sa[b] + sa_raw[b], 0, 7, &sa_err);
        }
        else
        {
            sa_idx[0] = clamp_i8(sa_raw[0], 0, 7, &sa_err);
            for (int b = 1; b < 8; b++)
                sa_idx[b] = clamp_i8(sa_idx[b - 1] + sa_raw[b], 0, 7, &sa_err);
        }
    }
    if (sa_err)
    {
        pan_err = 1;
        en_sa = st->ps_last_had_sa;
        en_pan = st->ps_last_had_pan;
    }
    if (en_sa)
    {
        if (sa_err)
            memcpy(sa_idx, st->ps_last_good_sa, 8);
        else
            memcpy(st->ps_last_good_sa, sa_idx, 8);
        memcpy(st->ps_prev_sa, sa_idx, 8);
        st->ps_last_had_sa = 1;
    }
    else
    {
        st->ps_last_had_sa = 0;
    }

    if (en_pan)
    {
        if (pan_dt && !st->ps_last_had_pan)
        {
            en_pan = 0;
        }
        else if (pan_dt)
        {
            for (int b = 0; b < 20; b++)
                pan_idx[b] = clamp_i8(st->ps_prev_pan[b] + pan_raw[b], -7, 7, &pan_err);
        }
        else
        {
            pan_idx[0] = clamp_i8(pan_raw[0], -7, 7, &pan_err);
            for (int b = 1; b < 20; b++)
                pan_idx[b] = clamp_i8(pan_idx[b - 1] + pan_raw[b], -7, 7, &pan_err);
        }
    }
    if (en_pan)
    {
        if (pan_err)
            memcpy(pan_idx, st->ps_last_good_pan, 20);
        else
            memcpy(st->ps_last_good_pan, pan_idx, 20);
        memcpy(st->ps_prev_pan, pan_idx, 20);
        st->ps_last_had_pan = 1;
    }
    else
    {
        st->ps_last_had_pan = 0;
    }

    *out_has_sa = en_sa;
    *out_has_pan = en_pan;
    return 0;
}

// SBR parsing (SCE and CPE) and MPEG-4 ID_FIL framing

typedef struct
{
    uint8_t frame_class;
    uint8_t l_e;
    uint8_t l_q;
    uint8_t f_res[5];
    uint8_t df_env[5];
    uint8_t df_noise[2];
} sbr_ch_t;

static int parse_sbr_grid(bit_reader_t *br, sbr_ch_t *ch)
{
    static const uint8_t sbr_log2_tab[10] = { 0, 0, 1, 2, 2, 3, 3, 3, 3, 4 };
    uint32_t frame_class;
    if (br_read(br, 2, &frame_class) < 0)
        return HDC_ERR_TRUNCATED;
    ch->frame_class = (uint8_t)frame_class;

    unsigned int l_e = 0;
    if (frame_class == SBR_FIXFIX)
    {
        uint32_t raw_env;
        if (br_read(br, 2, &raw_env) < 0)
            return HDC_ERR_TRUNCATED;
        l_e = 1u << raw_env;
        if (l_e > 4u)
            l_e = 4u;
        int fflag = br_read_bit(br);
        if (fflag < 0)
            return HDC_ERR_TRUNCATED;
        for (unsigned int e = 0; e < l_e; e++)
            ch->f_res[e] = (uint8_t)fflag;
    }
    else if (frame_class == SBR_FIXVAR || frame_class == SBR_VARFIX)
    {
        uint32_t abs_b, num_env_m1;
        if (br_read(br, 2, &abs_b) < 0)
            return HDC_ERR_TRUNCATED;
        if (br_read(br, 2, &num_env_m1) < 0)
            return HDC_ERR_TRUNCATED;
        l_e = num_env_m1 + 1u;
        if (br_skip(br, (size_t)num_env_m1 * 2u) < 0)
            return HDC_ERR_TRUNCATED;
        if (br_skip(br, sbr_log2_tab[l_e + 1u]) < 0)
            return HDC_ERR_TRUNCATED;
        for (unsigned int e = 0; e < l_e; e++)
        {
            int f = br_read_bit(br);
            if (f < 0)
                return HDC_ERR_TRUNCATED;
            if (frame_class == SBR_FIXVAR)
                ch->f_res[l_e - 1u - e] = (uint8_t)f;
            else
                ch->f_res[e] = (uint8_t)f;
        }
    }
    else
    {
        uint32_t a0, a1, nrel0, nrel1;
        if (br_read(br, 2, &a0) < 0 || br_read(br, 2, &a1) < 0 ||
            br_read(br, 2, &nrel0) < 0 || br_read(br, 2, &nrel1) < 0)
            return HDC_ERR_TRUNCATED;
        unsigned int j = nrel0 + nrel1 + 1u;
        l_e = (j > 5u) ? 5u : j;
        if (br_skip(br, (size_t)(nrel0 + nrel1) * 2u) < 0)
            return HDC_ERR_TRUNCATED;
        if (br_skip(br, sbr_log2_tab[j + 1u]) < 0)
            return HDC_ERR_TRUNCATED;
        for (unsigned int e = 0; e < l_e; e++)
        {
            int f = br_read_bit(br);
            if (f < 0)
                return HDC_ERR_TRUNCATED;
            ch->f_res[e] = (uint8_t)f;
        }
    }

    ch->l_e = (uint8_t)l_e;
    ch->l_q = (uint8_t)((l_e > 1u) ? 2u : 1u);
    return 0;
}

static int parse_sbr_dtdf(bit_reader_t *br, sbr_ch_t *ch)
{
    for (unsigned int e = 0; e < ch->l_e; e++)
    {
        int b = br_read_bit(br);
        if (b < 0)
            return HDC_ERR_TRUNCATED;
        ch->df_env[e] = (uint8_t)b;
    }
    for (unsigned int q = 0; q < ch->l_q; q++)
    {
        int b = br_read_bit(br);
        if (b < 0)
            return HDC_ERR_TRUNCATED;
        ch->df_noise[q] = (uint8_t)b;
    }
    return 0;
}

static int parse_sbr_envelope(bit_reader_t *br, const hdc_t *st, const sbr_ch_t *ch, int bal)
{
    uint8_t amp_res = (ch->l_e == 1u && ch->frame_class == SBR_FIXFIX) ? 0u : st->sbr_amp_res;
    const huff_table_t *t_env, *f_env;
    unsigned int init_bits;
    if (bal)
    {
        t_env = amp_res ? &sbr_t_env_bal_30_tab : &sbr_t_env_bal_15_tab;
        f_env = amp_res ? &sbr_f_env_bal_30_tab : &sbr_f_env_bal_15_tab;
        init_bits = amp_res ? 5u : 6u;
    }
    else
    {
        t_env = amp_res ? &sbr_t_env_30_tab : &sbr_t_env_15_tab;
        f_env = amp_res ? &sbr_f_env_30_tab : &sbr_f_env_15_tab;
        init_bits = amp_res ? 6u : 7u;
    }

    uint8_t n_bands[2] = { st->sbr_n_low, st->sbr_n_high };
    for (unsigned int e = 0; e < ch->l_e; e++)
    {
        unsigned int nb = n_bands[ch->f_res[e]];
        if (ch->df_env[e] == 0)
        {
            if (br_skip(br, init_bits) < 0)
                return HDC_ERR_TRUNCATED;
            for (unsigned int b = 1; b < nb; b++)
            {
                if (huff_decode(br, f_env) < 0)
                    return HDC_ERR_HUFFMAN;
            }
        }
        else
        {
            for (unsigned int b = 0; b < nb; b++)
            {
                if (huff_decode(br, t_env) < 0)
                    return HDC_ERR_HUFFMAN;
            }
        }
    }
    return 0;
}

static int parse_sbr_noise(bit_reader_t *br, const hdc_t *st, const sbr_ch_t *ch, int bal)
{
    const huff_table_t *t_noise = bal ? &sbr_t_noise_bal_30_tab : &sbr_t_noise_30_tab;
    const huff_table_t *f_noise = bal ? &sbr_f_env_bal_30_tab : &sbr_f_env_30_tab;

    for (unsigned int q = 0; q < ch->l_q; q++)
    {
        if (ch->df_noise[q] == 0)
        {
            if (br_skip(br, 5u) < 0)
                return HDC_ERR_TRUNCATED;
            for (unsigned int b = 1; b < st->sbr_n_q; b++)
            {
                if (huff_decode(br, f_noise) < 0)
                    return HDC_ERR_HUFFMAN;
            }
        }
        else
        {
            for (unsigned int b = 0; b < st->sbr_n_q; b++)
            {
                if (huff_decode(br, t_noise) < 0)
                    return HDC_ERR_HUFFMAN;
            }
        }
    }
    return 0;
}

static int parse_sbr_sinusoid(bit_reader_t *br, const hdc_t *st)
{
    int add_harm = br_read_bit(br);
    if (add_harm < 0)
        return HDC_ERR_TRUNCATED;
    if (add_harm && br_skip(br, st->sbr_n_high) < 0)
        return HDC_ERR_TRUNCATED;
    return 0;
}

static int translate_sbr_fil(bit_reader_t *br, bit_writer_t *bw, hdc_t *st,
                             int is_stereo, hdc_ps_t *ps)
{
    size_t sbr_start = br->pos;
    if (br_remaining(br) == 0)
        return 0;

    int hdr_flag = br_read_bit(br);
    if (hdr_flag < 0)
        return HDC_ERR_TRUNCATED;
    if (hdr_flag)
    {
        int rc = parse_sbr_header(br, st);
        if (rc < 0)
            return rc;
    }

    int data_extra = br_read_bit(br);
    if (data_extra < 0)
        return HDC_ERR_TRUNCATED;
    if (data_extra && br_skip(br, is_stereo ? 8u : 4u) < 0)
        return HDC_ERR_TRUNCATED;

    size_t prefix_bits = br->pos - sbr_start;
    if (!is_stereo && br_read_bit(br) < 0) // drop HDC-only SCE bit
        return HDC_ERR_TRUNCATED;

    if (!st->sbr_header_valid)
    {
        // Cannot parse SBR bands before first sbr_header; drop SBR on priming frame
        br->pos = br->total_bits;
        return 0;
    }

    size_t core_start = br->pos;
    int rc;
    if (is_stereo)
    {
        int coupling = br_read_bit(br);
        if (coupling < 0)
            return HDC_ERR_TRUNCATED;
        sbr_ch_t ch0, ch1;
        if (coupling)
        {
            if ((rc = parse_sbr_grid(br, &ch0)) < 0)
                return rc;
            ch1 = ch0;
            if ((rc = parse_sbr_dtdf(br, &ch0)) < 0)
                return rc;
            if ((rc = parse_sbr_dtdf(br, &ch1)) < 0)
                return rc;
            if (br_skip(br, (size_t)st->sbr_n_q * 2u) < 0)
                return HDC_ERR_TRUNCATED;
            if ((rc = parse_sbr_envelope(br, st, &ch0, 0)) < 0)
                return rc;
            if ((rc = parse_sbr_noise(br, st, &ch0, 0)) < 0)
                return rc;
            if ((rc = parse_sbr_envelope(br, st, &ch1, 1)) < 0)
                return rc;
            if ((rc = parse_sbr_noise(br, st, &ch1, 1)) < 0)
                return rc;
        }
        else
        {
            if ((rc = parse_sbr_grid(br, &ch0)) < 0)
                return rc;
            if ((rc = parse_sbr_grid(br, &ch1)) < 0)
                return rc;
            if ((rc = parse_sbr_dtdf(br, &ch0)) < 0)
                return rc;
            if ((rc = parse_sbr_dtdf(br, &ch1)) < 0)
                return rc;
            if (br_skip(br, (size_t)st->sbr_n_q * 4u) < 0)
                return HDC_ERR_TRUNCATED;
            if ((rc = parse_sbr_envelope(br, st, &ch0, 0)) < 0)
                return rc;
            if ((rc = parse_sbr_envelope(br, st, &ch1, 0)) < 0)
                return rc;
            if ((rc = parse_sbr_noise(br, st, &ch0, 0)) < 0)
                return rc;
            if ((rc = parse_sbr_noise(br, st, &ch1, 0)) < 0)
                return rc;
        }
        if ((rc = parse_sbr_sinusoid(br, st)) < 0)
            return rc;
        if ((rc = parse_sbr_sinusoid(br, st)) < 0)
            return rc;
    }
    else
    {
        sbr_ch_t ch;
        if ((rc = parse_sbr_grid(br, &ch)) < 0)
            return rc;
        if ((rc = parse_sbr_dtdf(br, &ch)) < 0)
            return rc;
        if (br_skip(br, (size_t)st->sbr_n_q * 2u) < 0)
            return HDC_ERR_TRUNCATED;
        if ((rc = parse_sbr_envelope(br, st, &ch, 0)) < 0)
            return rc;
        if ((rc = parse_sbr_noise(br, st, &ch, 0)) < 0)
            return rc;
        if ((rc = parse_sbr_sinusoid(br, st)) < 0)
            return rc;
    }
    size_t core_bits = br->pos - core_start;

    int ext_present = br_read_bit(br);
    if (ext_present < 0)
        return HDC_ERR_TRUNCATED;

    int got_ps = 0;
    if (ext_present)
    {
        uint32_t ext_cnt;
        if (br_read(br, 4, &ext_cnt) < 0)
            return HDC_ERR_TRUNCATED;
        if (ext_cnt == 15)
        {
            uint32_t esc;
            if (br_read(br, 8, &esc) < 0)
                return HDC_ERR_TRUNCATED;
            ext_cnt += esc;
        }
        size_t ext_bits_left = (size_t)ext_cnt * 8u;
        if (br_remaining(br) < ext_bits_left)
            return HDC_ERR_TRUNCATED;
        size_t ext_end = br->pos + ext_bits_left;

        if (!is_stereo)
        {
            while (ext_end - br->pos > 7u)
            {
                uint32_t ext_id;
                if (br_read(br, 2, &ext_id) < 0)
                    return HDC_ERR_TRUNCATED;
                if (ext_id == EXT_ID_DRM_PS && !got_ps)
                {
                    int has_sa = 0, has_pan = 0;
                    int8_t sa_idx[8] = {0}, pan_idx[20] = {0};
                    rc = decode_drm_ps(br, st, &has_sa, &has_pan, sa_idx, pan_idx);
                    if (rc < 0)
                        return rc;
                    if (br->pos > ext_end)
                        return HDC_ERR_SYNTAX;
                    got_ps = 1;
                    if (ps)
                    {
                        ps->present = 1;
                        ps->has_sa = (uint8_t)has_sa;
                        ps->has_pan = (uint8_t)has_pan;
                        memcpy(ps->sa, sa_idx, sizeof(ps->sa));
                        memcpy(ps->pan, pan_idx, sizeof(ps->pan));
                    }
                }
                else
                {
                    br->pos = ext_end;
                    break;
                }
            }
        }
        br->pos = ext_end;
    }

    if (!got_ps)
    {
        st->ps_last_had_sa = 0;
        st->ps_last_had_pan = 0;
        memset(st->ps_prev_sa, 0, sizeof(st->ps_prev_sa));
        memset(st->ps_prev_pan, 0, sizeof(st->ps_prev_pan));
    }

    size_t sbr_out_bits = prefix_bits + core_bits + 1u; // +1 for bs_extended_data = 0
    size_t total_fil_bits = 4u + sbr_out_bits;          // 4-bit EXT_SBR_DATA + SBR payload
    size_t fil_bytes = (total_fil_bits + 7u) / 8u;
    if (fil_bytes > 269u)
        return HDC_ERR_SYNTAX;
    size_t fil_pad = fil_bytes * 8u - total_fil_bits;

    if (bw_write(bw, ID_FIL, 3) < 0)
        return HDC_ERR_OUT_FULL;
    if (fil_bytes < 15u)
    {
        if (bw_write(bw, (uint32_t)fil_bytes, 4) < 0)
            return HDC_ERR_OUT_FULL;
    }
    else
    {
        if (bw_write(bw, 15u, 4) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(bw, (uint32_t)(fil_bytes - 14u), 8) < 0)
            return HDC_ERR_OUT_FULL;
    }
    if (bw_write(bw, EXT_SBR_DATA, 4) < 0)
        return HDC_ERR_OUT_FULL;
    if (bw_copy_bits(bw, br->buf, sbr_start, prefix_bits) < 0)
        return HDC_ERR_OUT_FULL;
    if (bw_copy_bits(bw, br->buf, core_start, core_bits) < 0)
        return HDC_ERR_OUT_FULL;
    if (bw_write(bw, 0, 1) < 0)
        return HDC_ERR_OUT_FULL;
    if (fil_pad > 0 && bw_write(bw, 0, (unsigned int)fil_pad) < 0)
        return HDC_ERR_OUT_FULL;

    return 0;
}

void hdc_init(hdc_t *st)
{
    if (st)
        memset(st, 0, sizeof(*st));
}

void hdc_reset_ps(hdc_t *st)
{
    if (!st)
        return;
    st->ps_last_had_sa = 0;
    st->ps_last_had_pan = 0;
}

int hdc_to_aac(hdc_t *st, const uint8_t *hdc, size_t hdc_len,
               uint8_t *aac_out, size_t aac_cap, int *is_stereo, hdc_ps_t *ps)
{
    if (!st || !hdc || hdc_len == 0 || !aac_out || aac_cap == 0)
        return HDC_ERR_ARGS;

    if (ps)
        memset(ps, 0, sizeof(*ps));

    bit_reader_t br = { hdc, hdc_len * 8u, 0 };
    bit_writer_t bw = { aac_out, aac_cap * 8u, 0 };

    uint32_t btype;
    if (br_read(&br, 3, &btype) < 0)
        return HDC_ERR_TRUNCATED;

    int stereo;
    switch (btype)
    {
    case 0:
    case 1:
    case 5:
    case 6:
        stereo = 0;
        break;
    case 2:
    case 7:
        stereo = 1;
        break;
    default:
        return HDC_ERR_BLOCK_TYPE;
    }

    ics_t ics1, ics2;
    memset(&ics1, 0, sizeof(ics1));
    int rc = parse_hdc_ics_info(&br, &ics1);
    if (rc < 0)
        return rc;

    if (stereo)
    {
        if (bw_write(&bw, ID_CPE, 3) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(&bw, 0, 4) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(&bw, 1, 1) < 0)
            return HDC_ERR_OUT_FULL;
        rc = write_aac_ics_info(&bw, &ics1);
        if (rc < 0)
            return rc;

        uint32_t ms_present;
        if (br_read(&br, 2, &ms_present) < 0)
            return HDC_ERR_TRUNCATED;
        if (ms_present == 3)
            return HDC_ERR_SYNTAX;
        if (bw_write(&bw, ms_present, 2) < 0)
            return HDC_ERR_OUT_FULL;
        if (ms_present == 1)
        {
            size_t ms_bits = (size_t)ics1.num_groups * ics1.max_sfb;
            size_t ms_start = br.pos;
            if (br_skip(&br, ms_bits) < 0)
                return HDC_ERR_TRUNCATED;
            if (bw_copy_bits(&bw, br.buf, ms_start, ms_bits) < 0)
                return HDC_ERR_OUT_FULL;
        }
        ics2 = ics1;
    }
    else
    {
        if (bw_write(&bw, ID_SCE, 3) < 0)
            return HDC_ERR_OUT_FULL;
        if (bw_write(&bw, 0, 4) < 0)
            return HDC_ERR_OUT_FULL;
    }

    rc = parse_hdc_tns(&br, &ics1);
    if (rc < 0)
        return rc;
    if (stereo)
    {
        rc = parse_hdc_tns(&br, &ics2);
        if (rc < 0)
            return rc;
    }

    rc = translate_channel_stream(&br, &bw, &ics1, stereo);
    if (rc < 0)
        return rc;
    if (stereo)
    {
        rc = translate_channel_stream(&br, &bw, &ics2, 1);
        if (rc < 0)
            return rc;
    }

    hdc_t saved = *st;
    if (br_remaining(&br) >= 4)
    {
        uint32_t next_id;
        size_t save_pos = br.pos;
        if (br_read(&br, 3, &next_id) == 0 && next_id == ID_FIL)
        {
            int sbr_flag = br_read_bit(&br);
            if (sbr_flag == 1)
            {
                rc = translate_sbr_fil(&br, &bw, st, stereo, ps);
                if (rc < 0)
                {
                    *st = saved;
                    return rc;
                }
            }
        }
        else
        {
            br.pos = save_pos;
        }
    }

    if (bw_write(&bw, ID_END, 3) < 0)
    {
        *st = saved;
        return HDC_ERR_OUT_FULL;
    }
    unsigned int align = (unsigned int)((8u - (bw.pos & 7u)) & 7u);
    if (align > 0 && bw_write(&bw, 0, align) < 0)
    {
        *st = saved;
        return HDC_ERR_OUT_FULL;
    }

    if (is_stereo)
        *is_stereo = stereo;

    return (int)(bw.pos >> 3);
}

const char *hdc_strerror(int err)
{
    switch (err)
    {
    case HDC_ERR_ARGS:
        return "Invalid arguments";
    case HDC_ERR_TRUNCATED:
        return "Truncated HDC packet";
    case HDC_ERR_BLOCK_TYPE:
        return "Unknown HDC block type";
    case HDC_ERR_SYNTAX:
        return "Invalid HDC syntax";
    case HDC_ERR_HUFFMAN:
        return "Invalid Huffman codeword";
    case HDC_ERR_OUT_FULL:
        return "AAC output buffer full";
    default:
        return "Unknown error";
    }
}
