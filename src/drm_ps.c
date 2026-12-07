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

#include <complex.h>
#include <fftw3.h>
#include <math.h>
#include <nrsc5.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include "drm_ps.h"

// QMF slot offset aligning decoded mono SBR audio to each frame's DRM PS parameters:
// 9 slots for the QMF synthesis+analysis roundtrip, plus 32 slots (1 frame) for FDK-AAC SBR delay.
#ifdef AUDIO_DECODER_FDK_AAC
#define DRM_PS_QMF_DELAY 41
#else
#define DRM_PS_QMF_DELAY 9
#endif

#define QMF_SLOTS_PER_FRAME 32
#define QMF_FIFO_SLOTS      96
#define PS_QUEUE_LEN        4
#define DRM_SA_QMF_BANDS    23

static pthread_mutex_t fftw_mutex = PTHREAD_MUTEX_INITIALIZER;

// ISO/IEC 14496-3 Table 4.A.87 640-tap QMF prototype half-table (c[0..320]).
// Expanded via c[640 - n] = (n & 127) ? c[n] : -c[n] for n = 1..319.
static const float qmf_c_half[321] = {
     0.0000000000f, -0.0005525287f, -0.0005617693f, -0.0004947518f, -0.0004875228f, -0.0004893791f,
    -0.0005040714f, -0.0005226564f, -0.0005466566f, -0.0005677803f, -0.0005870930f, -0.0006132747f,
    -0.0006312494f, -0.0006540333f, -0.0006777691f, -0.0006941615f, -0.0007157736f, -0.0007255043f,
    -0.0007440942f, -0.0007490598f, -0.0007681372f, -0.0007724849f, -0.0007834332f, -0.0007779869f,
    -0.0007803665f, -0.0007801450f, -0.0007757977f, -0.0007630794f, -0.0007530001f, -0.0007319357f,
    -0.0007215392f, -0.0006917938f, -0.0006650415f, -0.0006341595f, -0.0005946119f, -0.0005564576f,
    -0.0005145572f, -0.0004606325f, -0.0004095121f, -0.0003501176f, -0.0002896981f, -0.0002098337f,
    -0.0001446381f, -0.0000617334f,  0.0000134950f,  0.0001094383f,  0.0002043017f,  0.0002949531f,
     0.0004026540f,  0.0005107388f,  0.0006239376f,  0.0007458026f,  0.0008608443f,  0.0009885988f,
     0.0011250155f,  0.0012577885f,  0.0013902495f,  0.0015443220f,  0.0016868083f,  0.0018348265f,
     0.0019841141f,  0.0021461584f,  0.0023017255f,  0.0024625617f,  0.0026201759f,  0.0027870464f,
     0.0029469448f,  0.0031125421f,  0.0032739613f,  0.0034418874f,  0.0036008268f,  0.0037603923f,
     0.0039207432f,  0.0040819753f,  0.0042264269f,  0.0043730720f,  0.0045209853f,  0.0046606461f,
     0.0047932561f,  0.0049137604f,  0.0050393023f,  0.0051407354f,  0.0052461166f,  0.0053471681f,
     0.0054196776f,  0.0054876040f,  0.0055475715f,  0.0055938023f,  0.0056220643f,  0.0056455197f,
     0.0056389200f,  0.0056266114f,  0.0055917129f,  0.0055404364f,  0.0054753783f,  0.0053838976f,
     0.0052715759f,  0.0051382275f,  0.0049839688f,  0.0048109469f,  0.0046039530f,  0.0043801862f,
     0.0041251642f,  0.0038456408f,  0.0035401247f,  0.0032091886f,  0.0028446758f,  0.0024508540f,
     0.0020274176f,  0.0015784683f,  0.0010902329f,  0.0005832264f,  0.0000276045f, -0.0005464281f,
    -0.0011568136f, -0.0018039473f, -0.0024826724f, -0.0031933778f, -0.0039401124f, -0.0047222596f,
    -0.0055337211f, -0.0063792293f, -0.0072615817f, -0.0081798233f, -0.0091325330f, -0.0101150215f,
    -0.0111315548f, -0.0121849996f,  0.0132718220f,  0.0143904666f,  0.0155405553f,  0.0167324713f,
     0.0179433381f,  0.0191872431f,  0.0204531793f,  0.0217467550f,  0.0230680169f,  0.0244160992f,
     0.0257875848f,  0.0271859430f,  0.0286072174f,  0.0300502657f,  0.0315017609f,  0.0329754081f,
     0.0344620949f,  0.0359697561f,  0.0374812850f,  0.0390053679f,  0.0405349171f,  0.0420649095f,
     0.0436097542f,  0.0451488406f,  0.0466843027f,  0.0482165720f,  0.0497385756f,  0.0512556156f,
     0.0527630747f,  0.0542452768f,  0.0557173648f,  0.0571616450f,  0.0585915684f,  0.0599837480f,
     0.0613455172f,  0.0626857808f,  0.0639715898f,  0.0652247106f,  0.0664367512f,  0.0676075985f,
     0.0687043828f,  0.0697630245f,  0.0707628711f,  0.0717002673f,  0.0725682583f,  0.0733620255f,
     0.0741003642f,  0.0747452558f,  0.0753137336f,  0.0758008359f,  0.0761992479f,  0.0764992170f,
     0.0767093490f,  0.0768173976f,  0.0768230011f,  0.0767204924f,  0.0765050718f,  0.0761748322f,
     0.0757305757f,  0.0751576255f,  0.0744664395f,  0.0736406006f,  0.0726774643f,  0.0715826365f,
     0.0703533074f,  0.0689664013f,  0.0674525022f,  0.0657690669f,  0.0639444806f,  0.0619602779f,
     0.0598166571f,  0.0575152692f,  0.0550460034f,  0.0524093822f,  0.0495978676f,  0.0466303305f,
     0.0434768782f,  0.0401458278f,  0.0366418117f,  0.0329583931f,  0.0290824006f,  0.0250307562f,
     0.0207997073f,  0.0163701258f,  0.0117623833f,  0.0069636862f,  0.0019765601f, -0.0032086897f,
    -0.0085711749f, -0.0141288827f, -0.0198834129f, -0.0258227289f, -0.0319531275f, -0.0382776572f,
    -0.0447806822f, -0.0514804177f, -0.0583705327f, -0.0654409853f, -0.0726943301f, -0.0801372934f,
    -0.0877547537f, -0.0955533353f, -0.1035329531f, -0.1116826932f, -0.1200077985f, -0.1285002850f,
    -0.1371551761f, -0.1459766491f, -0.1549607071f, -0.1640958856f, -0.1733808172f, -0.1828172549f,
    -0.1923966746f, -0.2021250177f, -0.2119735854f, -0.2219652696f, -0.2320690871f, -0.2423016885f,
    -0.2526480310f, -0.2631053299f, -0.2736634041f, -0.2843214189f, -0.2950716717f, -0.3059098575f,
    -0.3168278914f, -0.3278113727f, -0.3388722694f, -0.3499914123f,  0.3611589903f,  0.3723795546f,
     0.3836350014f,  0.3949211762f,  0.4062317677f,  0.4175696897f,  0.4289119921f,  0.4402553754f,
     0.4515996536f,  0.4629308085f,  0.4742453215f,  0.4855253091f,  0.4967708255f,  0.5079817500f,
     0.5191234970f,  0.5302240896f,  0.5412553449f,  0.5522051259f,  0.5630789140f,  0.5738524132f,
     0.5845403235f,  0.5951123086f,  0.6055783539f,  0.6159109932f,  0.6261242696f,  0.6361980108f,
     0.6461269696f,  0.6559016302f,  0.6655139880f,  0.6749663190f,  0.6842353293f,  0.6933282377f,
     0.7022388719f,  0.7109410426f,  0.7194462635f,  0.7277448900f,  0.7358211758f,  0.7436827864f,
     0.7513137456f,  0.7587080761f,  0.7658674865f,  0.7727780881f,  0.7794287519f,  0.7858353120f,
     0.7919735842f,  0.7978466414f,  0.8034485752f,  0.8087695004f,  0.8138191271f,  0.8185776005f,
     0.8230419891f,  0.8272275347f,  0.8311038457f,  0.8346937362f,  0.8379717338f,  0.8409541392f,
     0.8436238281f,  0.8459818470f,  0.8480315777f,  0.8497805198f,  0.8511971525f,  0.8523047035f,
     0.8531020950f,  0.8535720574f,  0.8537385601f,
};

// ETSI ES 201 980 DRM PS quantization and band-mapping tables
static const float drm_sa_quant[8][2] = {
    { 0.0000f, 0.0000f },
    { 0.0501f, 0.1778f },
    { 0.0706f, 0.2818f },
    { 0.0995f, 0.4467f },
    { 0.1399f, 0.5623f },
    { 0.1957f, 0.7079f },
    { 0.2713f, 0.8913f },
    { 0.3699f, 1.0000f },
};

static const float drm_pan_quant[8][5] = {
    { 0.0000f, 0.0000f, 0.0000f, 0.0000f, 0.0000f },
    { 0.1661f, 0.1661f, 0.3322f, 0.3322f, 0.3322f },
    { 0.3322f, 0.3322f, 0.6644f, 0.8305f, 0.8305f },
    { 0.4983f, 0.6644f, 0.9966f, 1.4949f, 1.6610f },
    { 0.6644f, 0.9966f, 1.4949f, 2.1593f, 2.4914f },
    { 0.8305f, 1.3288f, 2.1593f, 2.9897f, 3.4880f },
    { 0.9966f, 1.8271f, 2.8236f, 3.8202f, 4.6507f },
    { 1.3288f, 2.3253f, 3.4880f, 4.6507f, 5.8134f },
};

static const uint8_t drm_pan_qclass[20] = {
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 2, 3, 3, 3, 4, 4, 4
};

static const uint8_t drm_pan_qmf_to_band[64] = {
     0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15,
    15, 15, 16, 16, 16, 16, 17, 17, 17, 17, 18, 18, 18, 18, 18, 18,
    19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19,
    19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19
};

static const uint8_t drm_sa_qmf_to_band[DRM_SA_QMF_BANDS] = {
    0, 1, 2, 3, 3, 4, 4, 5, 5, 5, 6, 6, 6,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7
};

struct drm_ps
{
    float qmf_c[640];
    float x_buf[640];
    float v_buf[2][1280];

    float complex *fftin;
    float complex *fftout;
    fftwf_plan fft_plan;
    float complex mod_pre[128];
    float complex ana_post[64];
    float complex syn_pre[64];

    // QMF slot & parameter alignment FIFOs
    float complex x_fifo[QMF_FIFO_SLOTS][64];
    int fifo_cnt;
    hdc_ps_t ps_queue[PS_QUEUE_LEN];
    int ps_queue_cnt;

    // ETSI ES 201 980 DRM PS decorrelator and parameter history
    float peakdecay_fast[DRM_SA_QMF_BANDS];
    float prev_peakdiff[DRM_SA_QMF_BANDS];
    float prev_nrg[DRM_SA_QMF_BANDS];
    float complex d_buff[2][DRM_SA_QMF_BANDS];
    float complex d2_buff[3][5][DRM_SA_QMF_BANDS];
    int delay_idx[3];
    float complex phi_fract[DRM_SA_QMF_BANDS];
    float complex q_fract[DRM_SA_QMF_BANDS][3];
    float decay_slope[DRM_SA_QMF_BANDS];
    int8_t prev_sa[8];
    int8_t prev_pan[20];
};

drm_ps_t *drm_ps_open(void)
{
    drm_ps_t *st = calloc(1, sizeof(*st));
    if (!st)
        return NULL;

    st->fftin = fftwf_alloc_complex(128);
    st->fftout = fftwf_alloc_complex(128);
    if (!st->fftin || !st->fftout)
    {
        fftwf_free(st->fftin);
        fftwf_free(st->fftout);
        free(st);
        return NULL;
    }

    pthread_mutex_lock(&fftw_mutex);
    st->fft_plan = fftwf_plan_dft_1d(128, st->fftin, st->fftout, FFTW_FORWARD, FFTW_ESTIMATE);
    pthread_mutex_unlock(&fftw_mutex);
    if (!st->fft_plan)
    {
        fftwf_free(st->fftin);
        fftwf_free(st->fftout);
        free(st);
        return NULL;
    }

    st->qmf_c[0] = qmf_c_half[0];
    st->qmf_c[320] = qmf_c_half[320];
    for (int n = 1; n < 320; n++)
    {
        st->qmf_c[n] = qmf_c_half[n];
        st->qmf_c[640 - n] = (n & 127) ? qmf_c_half[n] : -qmf_c_half[n];
    }

    for (int n = 0; n < 128; n++)
    {
        double ang = -M_PI * (double)n / 128.0;
        st->mod_pre[n] = CMPLXF((float)cos(ang), (float)sin(ang));
    }
    for (int k = 0; k < 64; k++)
    {
        double a_post = M_PI * ((double)k + 0.5) / 128.0;
        double s_pre = M_PI * ((double)k + 0.5) * 127.5 / 64.0;
        st->ana_post[k] = CMPLXF((float)cos(a_post), (float)sin(a_post));
        st->syn_pre[k] = CMPLXF((float)cos(s_pre), (float)sin(s_pre));
    }

    static const double delay_frac[3] = { 0.43, 0.75, 0.347 };
    for (int b = 0; b < DRM_SA_QMF_BANDS; b++)
    {
        st->decay_slope[b] = (b < 3) ? 1.0f : ((b < 22) ? (1.0f - 0.05f * (float)(b - 2)) : 0.0f);
        double p = M_PI * ((double)b + 0.5) * 0.39;
        st->phi_fract[b] = CMPLXF((float)cos(p), (float)sin(p));
        for (int k = 0; k < 3; k++)
        {
            double q = M_PI * ((double)b + 0.5) * delay_frac[k];
            st->q_fract[b][k] = CMPLXF((float)cos(q), (float)sin(q));
        }
    }

    return st;
}

void drm_ps_close(drm_ps_t *st)
{
    if (!st)
        return;
    pthread_mutex_lock(&fftw_mutex);
    fftwf_destroy_plan(st->fft_plan);
    pthread_mutex_unlock(&fftw_mutex);
    fftwf_free(st->fftin);
    fftwf_free(st->fftout);
    free(st);
}

static void qmf_analyze_slot(drm_ps_t *st, const float in64[64], float complex x_out[64])
{
    memmove(st->x_buf + 64, st->x_buf, (640 - 64) * sizeof(float));
    for (int n = 0; n < 64; n++)
        st->x_buf[63 - n] = in64[n];

    for (int n = 0; n < 128; n++)
    {
        float u = st->x_buf[n]       * st->qmf_c[n] +
                  st->x_buf[n + 128] * st->qmf_c[n + 128] +
                  st->x_buf[n + 256] * st->qmf_c[n + 256] +
                  st->x_buf[n + 384] * st->qmf_c[n + 384] +
                  st->x_buf[n + 512] * st->qmf_c[n + 512];
        st->fftin[n] = u * st->mod_pre[n];
    }

    fftwf_execute(st->fft_plan);

    for (int k = 0; k < 64; k++)
        x_out[k] = st->fftout[k] * st->ana_post[k];
}

static void qmf_synth_slot(drm_ps_t *st, int ch, const float complex x_in[64], float out64[64])
{
    float *vb = st->v_buf[ch];
    memmove(vb + 128, vb, (1280 - 128) * sizeof(float));

    for (int k = 0; k < 64; k++)
        st->fftin[k] = x_in[k] * st->syn_pre[k];
    memset(st->fftin + 64, 0, 64 * sizeof(float complex));

    fftwf_execute(st->fft_plan);

    for (int n = 0; n < 128; n++)
        vb[n] = crealf(st->fftout[n] * st->mod_pre[n]) * (1.0f / 64.0f);

    for (int k = 0; k < 64; k++)
    {
        out64[k] = vb[k + 0]    * st->qmf_c[k + 0] +
                   vb[k + 192]  * st->qmf_c[k + 64] +
                   vb[k + 256]  * st->qmf_c[k + 128] +
                   vb[k + 448]  * st->qmf_c[k + 192] +
                   vb[k + 512]  * st->qmf_c[k + 256] +
                   vb[k + 704]  * st->qmf_c[k + 320] +
                   vb[k + 768]  * st->qmf_c[k + 384] +
                   vb[k + 960]  * st->qmf_c[k + 448] +
                   vb[k + 1024] * st->qmf_c[k + 512] +
                   vb[k + 1216] * st->qmf_c[k + 576];
    }
}

static void drm_ps_synthesize(drm_ps_t *st, const hdc_ps_t *ps,
                              float complex xl[QMF_SLOTS_PER_FRAME][64],
                              float complex xr[QMF_SLOTS_PER_FRAME][64])
{
    static const float filter_coeff[3] = { 0.6514390575f, 0.5647181220f, 0.4895416596f };
    static const int delay_len[3] = { 3, 4, 5 };

    if (!ps->present)
    {
        memcpy(xr, xl, sizeof(float complex) * QMF_SLOTS_PER_FRAME * 64);
        memset(st->prev_sa, 0, sizeof(st->prev_sa));
        memset(st->prev_pan, 0, sizeof(st->prev_pan));
        return;
    }

    // 3-link allpass decorrelator with transient damping (ETSI ES 201 980)
    float complex sa[QMF_SLOTS_PER_FRAME][DRM_SA_QMF_BANDS];
    for (int b = 0; b < DRM_SA_QMF_BANDS; b++)
    {
        int tidx[3] = { st->delay_idx[0], st->delay_idx[1], st->delay_idx[2] };
        float slope[3] = {
            st->decay_slope[b] * filter_coeff[0],
            st->decay_slope[b] * filter_coeff[1],
            st->decay_slope[b] * filter_coeff[2],
        };

        for (int s = 0; s < QMF_SLOTS_PER_FRAME; s++)
        {
            float complex in = xl[s][b];
            float re = crealf(in);
            float im = cimagf(in);
            float power = re * re + im * im;

            st->peakdecay_fast[b] *= 0.7659283384f;
            if (st->peakdecay_fast[b] < power)
                st->peakdecay_fast[b] = power;

            float peakdiff = st->prev_peakdiff[b] +
                             (st->peakdecay_fast[b] - power - st->prev_peakdiff[b]) * 0.25f;
            st->prev_peakdiff[b] = peakdiff;

            float nrg = st->prev_nrg[b] + (power - st->prev_nrg[b]) * 0.25f;
            st->prev_nrg[b] = nrg;

            float trans = (peakdiff * 1.5f <= nrg) ? 1.5625f : (nrg / (peakdiff * 1.5f)) * 1.5625f;

            float complex tmp = st->d_buff[0][b];
            st->d_buff[0][b] = st->d_buff[1][b];
            st->d_buff[1][b] = in;
            float complex r0 = tmp * st->phi_fract[b];

            for (int k = 0; k < 3; k++)
            {
                float complex d = st->d2_buff[k][tidx[k]][b] * st->q_fract[b][k];
                float complex out = d - slope[k] * r0;
                st->d2_buff[k][tidx[k]][b] = r0 + slope[k] * out;
                r0 = out;
                if (++tidx[k] >= delay_len[k])
                    tidx[k] = 0;
            }

            sa[s][b] = r0 * trans;
        }
    }
    for (int k = 0; k < 3; k++)
        st->delay_idx[k] = (st->delay_idx[k] + QMF_SLOTS_PER_FRAME) % delay_len[k];

    // Stereo ambiance mixing
    if (ps->has_sa)
    {
        float sa_m[DRM_SA_QMF_BANDS], k_sa[DRM_SA_QMF_BANDS];
        float dir_m[DRM_SA_QMF_BANDS], k_dir[DRM_SA_QMF_BANDS];

        for (int b = 0; b < DRM_SA_QMF_BANDS; b++)
        {
            int f = drm_sa_qmf_to_band[b];
            int qc = (b != 0);
            float g0 = drm_sa_quant[st->prev_sa[f]][qc];
            float g1 = drm_sa_quant[ps->sa[f]][qc];
            float d0 = sqrtf(1.0f - g0 * g0);
            float d1 = sqrtf(1.0f - g1 * g1);
            sa_m[b] = g0;
            k_sa[b] = (g1 - g0) * (1.0f / (float)QMF_SLOTS_PER_FRAME);
            dir_m[b] = d0;
            k_dir[b] = (d1 - d0) * (1.0f / (float)QMF_SLOTS_PER_FRAME);
        }

        for (int s = 0; s < QMF_SLOTS_PER_FRAME; s++)
        {
            for (int b = 0; b < DRM_SA_QMF_BANDS; b++)
            {
                float complex l = xl[s][b];
                xr[s][b] = l * dir_m[b] - sa[s][b] * sa_m[b];
                xl[s][b] = l * dir_m[b] + sa[s][b] * sa_m[b];
                sa_m[b] += k_sa[b];
                dir_m[b] += k_dir[b];
            }
            for (int b = DRM_SA_QMF_BANDS; b < 64; b++)
                xr[s][b] = xl[s][b];
        }
        memcpy(st->prev_sa, ps->sa, sizeof(st->prev_sa));
    }
    else
    {
        memcpy(xr, xl, sizeof(float complex) * QMF_SLOTS_PER_FRAME * 64);
    }

    // Subband panning
    if (ps->has_pan)
    {
        float p_base[64], p_delta[64];
        for (int b = 0; b < 64; b++)
        {
            int f = drm_pan_qmf_to_band[b];
            int qc = drm_pan_qclass[f];
            int i0 = st->prev_pan[f];
            int i1 = ps->pan[f];
            float q0 = (i0 >= 0) ? drm_pan_quant[i0][qc] : -drm_pan_quant[-i0][qc];
            float q1 = (i1 >= 0) ? drm_pan_quant[i1][qc] : -drm_pan_quant[-i1][qc];
            p_base[b] = powf(2.0f, q0);
            p_delta[b] = powf(2.0f, (q1 - q0) * (1.0f / (float)QMF_SLOTS_PER_FRAME));
        }

        for (int s = 0; s < QMF_SLOTS_PER_FRAME; s++)
        {
            for (int b = 0; b < 64; b++)
            {
                float tmp = p_base[b];
                float c2 = 2.0f / (1.0f + tmp);
                float c1 = c2 * tmp;
                xl[s][b] *= c1;
                xr[s][b] *= c2;
                p_base[b] *= p_delta[b];
            }
        }
        memcpy(st->prev_pan, ps->pan, sizeof(st->prev_pan));
    }
}

static int16_t clamp_s16(float v)
{
    long x = lrintf(v);
    if (x > 32767)
        return 32767;
    if (x < -32768)
        return -32768;
    return (int16_t)x;
}

int drm_ps_apply(drm_ps_t *st, const hdc_ps_t *ps, int16_t *pcm)
{
    float mono[NRSC5_AUDIO_FRAME_SAMPLES];
    for (int i = 0; i < NRSC5_AUDIO_FRAME_SAMPLES; i++)
        mono[i] = (float)pcm[2 * i];

    if (st->fifo_cnt + QMF_SLOTS_PER_FRAME > QMF_FIFO_SLOTS)
    {
        memmove(st->x_fifo, st->x_fifo + QMF_SLOTS_PER_FRAME,
                (size_t)(st->fifo_cnt - QMF_SLOTS_PER_FRAME) * sizeof(st->x_fifo[0]));
        st->fifo_cnt -= QMF_SLOTS_PER_FRAME;
    }
    for (int s = 0; s < QMF_SLOTS_PER_FRAME; s++)
        qmf_analyze_slot(st, mono + s * 64, st->x_fifo[st->fifo_cnt++]);

    if (st->ps_queue_cnt >= PS_QUEUE_LEN)
    {
        memmove(st->ps_queue, st->ps_queue + 1, (size_t)(st->ps_queue_cnt - 1) * sizeof(st->ps_queue[0]));
        st->ps_queue_cnt--;
    }
    st->ps_queue[st->ps_queue_cnt++] = *ps;

    if (st->fifo_cnt < QMF_SLOTS_PER_FRAME + DRM_PS_QMF_DELAY)
        return 0;

    float complex xl[QMF_SLOTS_PER_FRAME][64];
    float complex xr[QMF_SLOTS_PER_FRAME][64];
    memcpy(xl, st->x_fifo + DRM_PS_QMF_DELAY, sizeof(xl));
    drm_ps_synthesize(st, &st->ps_queue[0], xl, xr);

    for (int s = 0; s < QMF_SLOTS_PER_FRAME; s++)
    {
        float out_l[64], out_r[64];
        qmf_synth_slot(st, 0, xl[s], out_l);
        qmf_synth_slot(st, 1, xr[s], out_r);
        for (int i = 0; i < 64; i++)
        {
            pcm[2 * (s * 64 + i)]     = clamp_s16(out_l[i]);
            pcm[2 * (s * 64 + i) + 1] = clamp_s16(out_r[i]);
        }
    }

    st->fifo_cnt -= QMF_SLOTS_PER_FRAME;
    memmove(st->x_fifo, st->x_fifo + QMF_SLOTS_PER_FRAME,
            (size_t)st->fifo_cnt * sizeof(st->x_fifo[0]));
    st->ps_queue_cnt--;
    memmove(st->ps_queue, st->ps_queue + 1,
            (size_t)st->ps_queue_cnt * sizeof(st->ps_queue[0]));

    return NRSC5_AUDIO_FRAME_SAMPLES * 2;
}
