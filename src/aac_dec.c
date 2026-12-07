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

#include <nrsc5.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef AUDIO_DECODER_FAAD2
#include <neaacdec.h>
#elif defined(AUDIO_DECODER_FDK_AAC)
#include <fdk-aac/aacdecoder_lib.h>
#else
#error "No AAC decoder backend selected"
#endif

#include "aac_dec.h"

#define PCM_OUT_SAMPLES (NRSC5_AUDIO_FRAME_SAMPLES * 2)

// Normalize decoded PCM in-place to 2048 stereo frames (4096 int16 samples at 44100 Hz)
static int normalize_pcm_stereo(int16_t *pcm, size_t samples_per_ch, unsigned int channels)
{
    if (channels == 1 &&
        (samples_per_ch == NRSC5_AUDIO_FRAME_SAMPLES ||
         samples_per_ch == NRSC5_AUDIO_FRAME_SAMPLES / 2))
    {
        for (size_t i = samples_per_ch; i > 0; i--)
        {
            int16_t s = pcm[i - 1];
            pcm[2 * (i - 1)]     = s;
            pcm[2 * (i - 1) + 1] = s;
        }
        channels = 2;
    }

    if (channels != 2)
        return -1;

    if (samples_per_ch == NRSC5_AUDIO_FRAME_SAMPLES / 2)
    {
        // Pre-SBR 22050 Hz priming frame: 2x upsample to 44100 Hz
        for (size_t i = samples_per_ch; i > 0; i--)
        {
            size_t s = i - 1;
            int16_t l = pcm[2 * s];
            int16_t r = pcm[2 * s + 1];
            pcm[4 * s]     = l;
            pcm[4 * s + 1] = r;
            pcm[4 * s + 2] = l;
            pcm[4 * s + 3] = r;
        }
        return PCM_OUT_SAMPLES;
    }

    if (samples_per_ch == NRSC5_AUDIO_FRAME_SAMPLES)
        return PCM_OUT_SAMPLES;

    return -1;
}

#ifdef AUDIO_DECODER_FAAD2

struct aac_dec
{
    NeAACDecHandle handle;
    int is_stereo;
};

static int faad2_configure(aac_dec_t *dec, int is_stereo)
{
    // MPEG-4 AudioSpecificConfig: AAC-LC (2), 22050 Hz (7), 1 or 2 ch
    uint8_t asc[2] = { 0x13u, is_stereo ? 0x90u : 0x88u };
    unsigned long sr = 0;
    unsigned char ch = 0;

    if (dec->handle)
    {
        NeAACDecClose(dec->handle);
        dec->handle = NULL;
    }

    NeAACDecHandle h = NeAACDecOpen();
    if (!h)
        return -1;

    if (NeAACDecInit2(h, asc, sizeof(asc), &sr, &ch) < 0)
    {
        NeAACDecClose(h);
        return -1;
    }

    dec->handle = h;
    dec->is_stereo = is_stereo;
    return 0;
}

aac_dec_t *aac_dec_open(void)
{
    return calloc(1, sizeof(aac_dec_t));
}

void aac_dec_close(aac_dec_t *dec)
{
    if (!dec)
        return;
    if (dec->handle)
        NeAACDecClose(dec->handle);
    free(dec);
}

int aac_dec_decode(aac_dec_t *dec, int is_stereo, const uint8_t *aac, size_t aac_len,
                   int16_t *pcm_out, const char **err_msg)
{
    if (err_msg)
        *err_msg = NULL;

    if (!dec->handle || dec->is_stereo != is_stereo)
    {
        if (faad2_configure(dec, is_stereo) < 0)
        {
            if (err_msg)
                *err_msg = "AAC decoder init failed";
            return -1;
        }
    }

    NeAACDecFrameInfo info;
    void *buf = NeAACDecDecode(dec->handle, &info, (unsigned char *)aac, (unsigned long)aac_len);
    if (info.error > 0)
    {
        if (err_msg)
            *err_msg = NeAACDecGetErrorMessage(info.error);
        return -1;
    }
    if (!buf || info.samples == 0)
        return 0;
    if (info.channels == 0 || info.samples > PCM_OUT_SAMPLES)
    {
        if (err_msg)
            *err_msg = "Unexpected decoded PCM size";
        return -1;
    }

    memcpy(pcm_out, buf, info.samples * sizeof(int16_t));
    int out = normalize_pcm_stereo(pcm_out, info.samples / info.channels, info.channels);
    if (out < 0)
    {
        if (err_msg)
            *err_msg = "Unexpected decoded PCM format";
        return -1;
    }

    return out;
}

#elif defined(AUDIO_DECODER_FDK_AAC)

struct aac_dec
{
    HANDLE_AACDECODER handle;
    int is_stereo;
    char err_buf[32];
};

static int fdk_configure(aac_dec_t *dec, int is_stereo)
{
    // MPEG-4 AudioSpecificConfig: AAC-LC (2), 22050 Hz (7), 1 or 2 ch
    UCHAR asc[2] = { 0x13u, is_stereo ? 0x90u : 0x88u };
    UCHAR *conf[1] = { asc };
    UINT conf_len[1] = { sizeof(asc) };

    if (dec->handle)
    {
        aacDecoder_Close(dec->handle);
        dec->handle = NULL;
    }

    HANDLE_AACDECODER h = aacDecoder_Open(TT_MP4_RAW, 1);
    if (!h)
        return -1;

    if (aacDecoder_ConfigRaw(h, conf, conf_len) != AAC_DEC_OK)
    {
        aacDecoder_Close(h);
        return -1;
    }

    aacDecoder_SetParam(h, AAC_PCM_MIN_OUTPUT_CHANNELS, 2);
    aacDecoder_SetParam(h, AAC_PCM_MAX_OUTPUT_CHANNELS, 2);
    aacDecoder_SetParam(h, AAC_PCM_LIMITER_ENABLE, 0);

    dec->handle = h;
    dec->is_stereo = is_stereo;
    return 0;
}

aac_dec_t *aac_dec_open(void)
{
    return calloc(1, sizeof(aac_dec_t));
}

void aac_dec_close(aac_dec_t *dec)
{
    if (!dec)
        return;
    if (dec->handle)
        aacDecoder_Close(dec->handle);
    free(dec);
}

int aac_dec_decode(aac_dec_t *dec, int is_stereo, const uint8_t *aac, size_t aac_len,
                   int16_t *pcm_out, const char **err_msg)
{
    if (err_msg)
        *err_msg = NULL;

    if (!dec->handle || dec->is_stereo != is_stereo)
    {
        if (fdk_configure(dec, is_stereo) < 0)
        {
            if (err_msg)
                *err_msg = "AAC decoder init failed";
            return -1;
        }
    }

    UCHAR *in_buf[1] = { (UCHAR *)aac };
    UINT in_size[1]  = { (UINT)aac_len };
    UINT valid[1]    = { (UINT)aac_len };

    AAC_DECODER_ERROR err = aacDecoder_Fill(dec->handle, in_buf, in_size, valid);
    if (err != AAC_DEC_OK)
    {
        snprintf(dec->err_buf, sizeof(dec->err_buf), "FDK-AAC fill error 0x%x", (unsigned int)err);
        if (err_msg)
            *err_msg = dec->err_buf;
        return -1;
    }

    err = aacDecoder_DecodeFrame(dec->handle, (INT_PCM *)pcm_out, PCM_OUT_SAMPLES, 0);
    if (err == AAC_DEC_NOT_ENOUGH_BITS)
        return 0;
    if (err != AAC_DEC_OK)
    {
        snprintf(dec->err_buf, sizeof(dec->err_buf), "FDK-AAC decode error 0x%x", (unsigned int)err);
        if (err_msg)
            *err_msg = dec->err_buf;
        return -1;
    }

    CStreamInfo *si = aacDecoder_GetStreamInfo(dec->handle);
    if (!si || si->frameSize <= 0 || si->numChannels <= 0)
        return 0;

    int out = normalize_pcm_stereo(pcm_out, (size_t)si->frameSize, (unsigned int)si->numChannels);
    if (out < 0)
    {
        if (err_msg)
            *err_msg = "Unexpected decoded PCM format";
        return -1;
    }

    return out;
}

#endif
