#pragma once

#include <stddef.h>
#include <stdint.h>

#define HDC_MAX_AAC_BYTES 2048

#define HDC_ERR_ARGS        (-1)
#define HDC_ERR_TRUNCATED   (-2)
#define HDC_ERR_BLOCK_TYPE  (-3)
#define HDC_ERR_SYNTAX      (-4)
#define HDC_ERR_HUFFMAN     (-5)
#define HDC_ERR_OUT_FULL    (-6)

typedef struct
{
    uint8_t sbr_header_valid;
    uint8_t sbr_amp_res;
    uint8_t sbr_n_low;
    uint8_t sbr_n_high;
    uint8_t sbr_n_q;

    uint8_t ps_last_had_sa;
    uint8_t ps_last_had_pan;
    int8_t  ps_prev_sa[8];
    int8_t  ps_prev_pan[20];
    int8_t  ps_last_good_sa[8];
    int8_t  ps_last_good_pan[20];
} hdc_t;

typedef struct
{
    uint8_t present;
    uint8_t has_sa;
    uint8_t has_pan;
    int8_t  sa[8];
    int8_t  pan[20];
} hdc_ps_t;

void hdc_init(hdc_t *st);
void hdc_reset_ps(hdc_t *st);
int hdc_to_aac(hdc_t *st, const uint8_t *hdc, size_t hdc_len,
               uint8_t *aac_out, size_t aac_cap, int *is_stereo, hdc_ps_t *ps);
const char *hdc_strerror(int err);
