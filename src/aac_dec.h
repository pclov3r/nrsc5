#pragma once

#include <stddef.h>
#include <stdint.h>

typedef struct aac_dec aac_dec_t;

aac_dec_t *aac_dec_open(void);
void aac_dec_close(aac_dec_t *dec);
int aac_dec_decode(aac_dec_t *dec, int is_stereo, const uint8_t *aac, size_t aac_len,
                   int16_t *pcm_out, const char **err_msg);
