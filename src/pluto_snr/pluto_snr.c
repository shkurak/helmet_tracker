/*
 * pluto_snr.c - Local libiio FPV Band SNR & Mavic O3 CP daemon/benchmark for PlutoSky R2 (Zynq-7020).
 *
 * Matches src/df_live.py (band_pn, measure_cp) and src/head_app.py (peak).
 * Uses dlopen() for libiio (no link-time libiio dependency; compatible with Pluto's glibc 2.25).
 * Hardware safety: enables RX1 only (voltage0, voltage1 on cf-ad9361-lpc), kbufs = 1; never touches TX.
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- Constants matching src/df_live.py ---- */
#define FS_HZ           20000000.0
#define BAND_LO_MHZ     0.3
#define BAND_HI_MHZ     5.0
#define NOISE_LO_MHZ    7.5
#define NOISE_HI_MHZ    9.5
/* Offset-LO FPV mode (LO = fc + 4.0 MHz -> carrier sits at -4.0 MHz, dodging Pluto DC!) */
#define OFF_BAND_LO_MHZ  -8.5
#define OFF_BAND_HI_MHZ   0.5
#define OFF_DC_NOTCH_MHZ  0.12
#define OFF_NOISE_LO_MHZ  3.5
#define OFF_NOISE_HI_MHZ  9.0
#define REF_NFFT        4096
#define MAX_NFFT        4096
#define MIN_NFFT        64

#define CP_N            1333
#define CP_W            94
#define CP_SLOT         10000
#define CP_SYM          7
#define CP_SEP          1000
#define CP_FAR_HALF     300

#define MAX_SAMPLES     400000  /* 20 ms at 20 MS/s */

/* ---- UDP Binary Protocol (little-endian) ---- */
#define PSNR_MAGIC       0x50534E52u /* 'PSNR' */
#define CMD_FPV          1
#define CMD_MAVIC        2
#define CMD_PING         3
#define CMD_SET_ONLY     4
#define CMD_DMA_DONE     5   /* reply-only: Core 0 finished DMA refill (safe to flip RF switch) */
#define CMD_SPEC         6   /* FPV band + 72-bin 250 kHz spectrum (-9..+9 MHz) + steady_frac */
#define CMD_FPV_OFF      7   /* Offset-LO FPV (LO = fc + 4 MHz -> band -8.5..+0.5 MHz, noise +3.5..+9.0 MHz) */
#define CMD_FPV_OFF_NEG  8   /* Mirror Offset-LO FPV (LO = fc - 4 MHz -> band -0.5..+8.5 MHz, noise -9.0..-3.5 MHz) */
#define CMD_FLAG_DMA_ACK 0x80 /* OR into req.cmd to request immediate CMD_DMA_DONE reply after DMA */

#define SPEC_BINS        72
#define SPEC_HALF_MHZ    9.0
#define SPEC_BW_MHZ      0.25
#define STEADY_BLOCKS    12

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint8_t  cmd;
    uint8_t  ant_id;
    uint16_t nfft;       /* 0 = server default (512), else power-of-2 64..4096 */
    uint64_t freq_hz;    /* 0 = keep current */
    int32_t  gain_db;    /* <0 = keep current */
    uint32_t n_samples;  /* 0 = default (40000 FPV, 240000 Mavic) */
} psnr_req_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint8_t  cmd;
    uint8_t  ant_id;
    int16_t  status;     /* 0 = OK, <0 = error */
    float    band_db;
    float    noise_db;
    float    snr_db;
    float    peak;
    uint32_t cap_us;
    uint32_t dsp_us;
    float    contrast;   /* CMD_MAVIC: CP contrast; CMD_SPEC: steady fraction (0..1) */
    float    cfo_hz;
    float    cp_p1;
} psnr_rep_t;

typedef struct __attribute__((packed)) {
    psnr_rep_t hdr;
    float      spec[SPEC_BINS]; /* 250 kHz linear mean PSD bins covering [-9, +9] MHz */
} psnr_spec_rep_t;

/* ---- Timing Helpers ---- */
static inline uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000ULL);
}

static void pin_thread_cpu(int cpu_id) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_id, &set);
    (void)sched_setaffinity(0, sizeof(set), &set);
}

static inline double to_db(double p) {
    return 10.0 * log10(p > 1e-15 ? p : 1e-15);
}

/* ---- Exact 99.99th-percentile peak matching head_app.peak(x) ---- */
static inline void minheap_sift_down(int32_t *h, int k, int idx) {
    int32_t val = h[idx];
    for (;;) {
        int left = idx * 2 + 1;
        if (left >= k) break;
        int right = left + 1;
        int sm = (right < k && h[right] < h[left]) ? right : left;
        if (val <= h[sm]) break;
        h[idx] = h[sm];
        idx = sm;
    }
    h[idx] = val;
}

static inline void minheap_push_replace(int32_t *h, int k, int32_t v) {
    if (v <= h[0]) return;
    h[0] = v;
    minheap_sift_down(h, k, 0);
}

static float compute_peak_i16(const int16_t *iq, size_t n_samples, float inv_scale) {
    if (n_samples == 0) return 0.0f;
    int k = (int)(n_samples / 10000);
    if (k < 1) k = 1;
    if (k > 64) k = 64;

    int32_t heap[64];
    memset(heap, 0, sizeof(int32_t) * (size_t)k);
    size_t i = 0;

#ifdef __ARM_NEON
    int16x8_t vthresh = vdupq_n_s16(0);
    for (; i + 8 <= n_samples; i += 8) {
        int16x8x2_t d = vld2q_s16(iq + i * 2);
        int16x8_t m = vmaxq_s16(vqabsq_s16(d.val[0]), vqabsq_s16(d.val[1]));
        uint16x8_t cmp = vcgtq_s16(m, vthresh);
        uint64x2_t cmp64 = vreinterpretq_u64_u16(cmp);
        if ((vgetq_lane_u64(cmp64, 0) | vgetq_lane_u64(cmp64, 1)) != 0) {
            int16_t tmp[8];
            vst1q_s16(tmp, m);
            for (int j = 0; j < 8; j++) {
                if ((int32_t)tmp[j] > heap[0]) {
                    minheap_push_replace(heap, k, (int32_t)tmp[j]);
                }
            }
            vthresh = vdupq_n_s16((int16_t)(heap[0] > 32767 ? 32767 : heap[0]));
        }
    }
#endif

    for (; i < n_samples; i++) {
        int32_t a = iq[i * 2];
        int32_t b = iq[i * 2 + 1];
        if (a < 0) a = -a;
        if (b < 0) b = -b;
        int32_t m = a > b ? a : b;
        if (m > heap[0]) {
            minheap_push_replace(heap, k, m);
        }
    }
    return (float)heap[0] * inv_scale;
}

/* ---- 4-Way Batched Radix-2 Float32 FFT Plan (FPV Band SNR) ---- */
typedef struct {
    int nfft;
    int log2n;
    int bitrev[MAX_NFFT];
    float hann[MAX_NFFT];
    float tw_re[MAX_NFFT];
    float tw_im[MAX_NFFT];
    int band_bins[MAX_NFFT];
    int n_band;
    int noise_bins[MAX_NFFT];
    int n_noise;
    int off_band_bins[MAX_NFFT];
    int n_off_band;
    int off_noise_bins[MAX_NFFT];
    int n_off_noise;
    int off_neg_band_bins[MAX_NFFT];
    int n_off_neg_band;
    int off_neg_noise_bins[MAX_NFFT];
    int n_off_neg_noise;
    int16_t spec_bin_of[MAX_NFFT]; /* 0..SPEC_BINS-1 or -1 if outside [-9, +9] MHz */
    int spec_cnt[SPEC_BINS];
    double norm_to_ref; /* scales PSD to match df_live 4096-pt unnormalized PSD */
    /* Aligned working buffers for 4-way batched FFT (SoA: [nfft][4]) */
    float re[MAX_NFFT * 4] __attribute__((aligned(16)));
    float im[MAX_NFFT * 4] __attribute__((aligned(16)));
    double psd[MAX_NFFT];
    double block_psd[MAX_NFFT];
    float noise_vals[MAX_NFFT];
} fft_plan_t;

static int is_valid_nfft(int n) {
    return n >= MIN_NFFT && n <= MAX_NFFT && (n & (n - 1)) == 0;
}

static void fft_plan_init(fft_plan_t *p, int nfft, double fs_hz) {
    memset(p, 0, sizeof(*p));
    p->nfft = nfft;
    int l2 = 0;
    while ((1 << l2) < nfft) l2++;
    p->log2n = l2;

    for (int i = 0; i < nfft; i++) {
        int r = 0, x = i;
        for (int b = 0; b < l2; b++) {
            r = (r << 1) | (x & 1);
            x >>= 1;
        }
        p->bitrev[i] = r;
    }

    /* Symmetric Hann window matching np.hanning(nfft) */
    double w2_sum = 0.0;
    for (int i = 0; i < nfft; i++) {
        double w = 0.5 - 0.5 * cos(2.0 * M_PI * (double)i / (double)(nfft - 1));
        p->hann[i] = (float)w;
        w2_sum += w * w;
    }
    /* Reference np.hanning(4096) sum(w^2) = 0.375 * (4096 - 1) */
    double ref_w2_sum = 0.375 * (double)(REF_NFFT - 1);
    p->norm_to_ref = ref_w2_sum / w2_sum;

    /* Twiddle factors: indexed by [half + j] for stage len = 2*half */
    for (int len = 2; len <= nfft; len <<= 1) {
        int half = len >> 1;
        for (int j = 0; j < half; j++) {
            double ang = -2.0 * M_PI * (double)j / (double)len;
            p->tw_re[half + j] = (float)cos(ang);
            p->tw_im[half + j] = (float)sin(ang);
        }
    }

    /* Frequency bin selection matching np.abs(np.fft.fftfreq(nfft, 1/fs)) / 1e6 */
    p->n_band = 0;
    p->n_noise = 0;
    p->n_off_band = 0;
    p->n_off_noise = 0;
    p->n_off_neg_band = 0;
    p->n_off_neg_noise = 0;
    memset(p->spec_cnt, 0, sizeof(p->spec_cnt));
    for (int i = 0; i < nfft; i++) {
        int k = (i <= nfft / 2) ? i : (nfft - i);
        double f_mhz = (double)k * (fs_hz / (double)nfft) / 1e6;
        if (f_mhz >= BAND_LO_MHZ && f_mhz <= BAND_HI_MHZ) {
            p->band_bins[p->n_band++] = i;
        }
        if (f_mhz >= NOISE_LO_MHZ && f_mhz <= NOISE_HI_MHZ) {
            p->noise_bins[p->n_noise++] = i;
        }
        int ks = (i < nfft / 2) ? i : (i - nfft);
        double fsgn = (double)ks * (fs_hz / (double)nfft) / 1e6;
        if (fsgn >= OFF_BAND_LO_MHZ && fsgn <= OFF_BAND_HI_MHZ && fabs(fsgn) >= OFF_DC_NOTCH_MHZ) {
            p->off_band_bins[p->n_off_band++] = i;
        }
        if (fsgn >= OFF_NOISE_LO_MHZ && fsgn <= OFF_NOISE_HI_MHZ) {
            p->off_noise_bins[p->n_off_noise++] = i;
        }
        if (fsgn >= -OFF_BAND_HI_MHZ && fsgn <= -OFF_BAND_LO_MHZ && fabs(fsgn) >= OFF_DC_NOTCH_MHZ) {
            p->off_neg_band_bins[p->n_off_neg_band++] = i;
        }
        if (fsgn >= -OFF_NOISE_HI_MHZ && fsgn <= -OFF_NOISE_LO_MHZ) {
            p->off_neg_noise_bins[p->n_off_neg_noise++] = i;
        }
        if (fsgn > -SPEC_HALF_MHZ && fsgn < SPEC_HALF_MHZ) {
            int b = (int)floor((fsgn + SPEC_HALF_MHZ) / SPEC_BW_MHZ);
            if (b >= 0 && b < SPEC_BINS) {
                p->spec_bin_of[i] = (int16_t)b;
                p->spec_cnt[b]++;
            } else {
                p->spec_bin_of[i] = -1;
            }
        } else {
            p->spec_bin_of[i] = -1;
        }
    }
}

static int cmp_float(const void *a, const void *b) {
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static void fft4_execute(fft_plan_t *p) {
    const int N = p->nfft;
    float *re = p->re;
    float *im = p->im;

#ifdef __ARM_NEON
    /* Stage 1: len = 2, w = 1 (no multiplications) */
    for (int i = 0; i < N; i += 2) {
        int u = i * 4, v = (i + 1) * 4;
        float32x4_t ure = vld1q_f32(re + u), uim = vld1q_f32(im + u);
        float32x4_t vre = vld1q_f32(re + v), vim = vld1q_f32(im + v);
        vst1q_f32(re + u, vaddq_f32(ure, vre));
        vst1q_f32(im + u, vaddq_f32(uim, vim));
        vst1q_f32(re + v, vsubq_f32(ure, vre));
        vst1q_f32(im + v, vsubq_f32(uim, vim));
    }

    /* Stage 2: len = 4, j=0 (w=1), j=1 (w=-i -> t = vim - i*vre) */
    for (int i = 0; i < N; i += 4) {
        int u0 = i * 4, v0 = (i + 2) * 4;
        float32x4_t ure0 = vld1q_f32(re + u0), uim0 = vld1q_f32(im + u0);
        float32x4_t vre0 = vld1q_f32(re + v0), vim0 = vld1q_f32(im + v0);
        vst1q_f32(re + u0, vaddq_f32(ure0, vre0));
        vst1q_f32(im + u0, vaddq_f32(uim0, vim0));
        vst1q_f32(re + v0, vsubq_f32(ure0, vre0));
        vst1q_f32(im + v0, vsubq_f32(uim0, vim0));

        int u1 = (i + 1) * 4, v1 = (i + 3) * 4;
        float32x4_t ure1 = vld1q_f32(re + u1), uim1 = vld1q_f32(im + u1);
        float32x4_t vre1 = vld1q_f32(re + v1), vim1 = vld1q_f32(im + v1);
        vst1q_f32(re + u1, vaddq_f32(ure1, vim1));
        vst1q_f32(im + u1, vsubq_f32(uim1, vre1));
        vst1q_f32(re + v1, vsubq_f32(ure1, vim1));
        vst1q_f32(im + v1, vaddq_f32(uim1, vre1));
    }

    /* Remaining stages: len = 8 .. N */
    for (int len = 8; len <= N; len <<= 1) {
        int half = len >> 1;
        const float *wr = p->tw_re + half;
        const float *wi = p->tw_im + half;
        for (int i = 0; i < N; i += len) {
            /* j = 0: w = 1 */
            {
                int u = i * 4, v = (i + half) * 4;
                float32x4_t ure = vld1q_f32(re + u), uim = vld1q_f32(im + u);
                float32x4_t vre = vld1q_f32(re + v), vim = vld1q_f32(im + v);
                vst1q_f32(re + u, vaddq_f32(ure, vre));
                vst1q_f32(im + u, vaddq_f32(uim, vim));
                vst1q_f32(re + v, vsubq_f32(ure, vre));
                vst1q_f32(im + v, vsubq_f32(uim, vim));
            }
            for (int j = 1; j < half; j++) {
                int u = (i + j) * 4;
                int v = (i + j + half) * 4;
                float32x4_t wre = vdupq_n_f32(wr[j]);
                float32x4_t wim = vdupq_n_f32(wi[j]);
                float32x4_t vre = vld1q_f32(re + v);
                float32x4_t vim = vld1q_f32(im + v);
                float32x4_t tre = vmlsq_f32(vmulq_f32(wre, vre), wim, vim);
                float32x4_t tim = vmlaq_f32(vmulq_f32(wre, vim), wim, vre);
                float32x4_t ure = vld1q_f32(re + u);
                float32x4_t uim = vld1q_f32(im + u);
                vst1q_f32(re + u, vaddq_f32(ure, tre));
                vst1q_f32(im + u, vaddq_f32(uim, tim));
                vst1q_f32(re + v, vsubq_f32(ure, tre));
                vst1q_f32(im + v, vsubq_f32(uim, tim));
            }
        }
    }
#else
    /* Portable auto-vectorizable 4-way SoA radix-2 FFT (exact same arithmetic) */
    for (int i = 0; i < N; i += 2) {
        int u = i * 4, v = (i + 1) * 4;
        for (int m = 0; m < 4; m++) {
            float ur = re[u + m], ui = im[u + m];
            float vr = re[v + m], vi = im[v + m];
            re[u + m] = ur + vr; im[u + m] = ui + vi;
            re[v + m] = ur - vr; im[v + m] = ui - vi;
        }
    }
    for (int i = 0; i < N; i += 4) {
        int u0 = i * 4, v0 = (i + 2) * 4;
        int u1 = (i + 1) * 4, v1 = (i + 3) * 4;
        for (int m = 0; m < 4; m++) {
            float ur = re[u0 + m], ui = im[u0 + m];
            float vr = re[v0 + m], vi = im[v0 + m];
            re[u0 + m] = ur + vr; im[u0 + m] = ui + vi;
            re[v0 + m] = ur - vr; im[v0 + m] = ui - vi;
        }
        for (int m = 0; m < 4; m++) {
            float ur = re[u1 + m], ui = im[u1 + m];
            float vr = re[v1 + m], vi = im[v1 + m];
            re[u1 + m] = ur + vi; im[u1 + m] = ui - vr;
            re[v1 + m] = ur - vi; im[v1 + m] = ui + vr;
        }
    }
    for (int len = 8; len <= N; len <<= 1) {
        int half = len >> 1;
        const float *wr = p->tw_re + half;
        const float *wi = p->tw_im + half;
        for (int i = 0; i < N; i += len) {
            for (int j = 0; j < half; j++) {
                int u = (i + j) * 4, v = (i + j + half) * 4;
                float c = wr[j], s = wi[j];
                for (int m = 0; m < 4; m++) {
                    float vr = re[v + m], vi = im[v + m];
                    float tr = c * vr - s * vi;
                    float ti = c * vi + s * vr;
                    float ur = re[u + m], ui = im[u + m];
                    re[u + m] = ur + tr; im[u + m] = ui + ti;
                    re[v + m] = ur - tr; im[v + m] = ui - ti;
                }
            }
        }
    }
#endif
}

typedef struct {
    float band_db;
    float noise_db;
    float snr_db;
    float peak;
} fpv_res_t;

static void accumulate_psd_frames(fft_plan_t *p, const int16_t *iq, size_t n_frames,
                                  const float *hann_s, double *psd_out) {
    const int N = p->nfft;
    memset(psd_out, 0, sizeof(double) * (size_t)N);

    for (size_t f = 0; f < n_frames; f += 4) {
        size_t rem = n_frames - f;
        if (rem > 4) rem = 4;

        if (rem == 4) {
            const int16_t *s0 = iq + (f + 0) * (size_t)N * 2;
            const int16_t *s1 = iq + (f + 1) * (size_t)N * 2;
            const int16_t *s2 = iq + (f + 2) * (size_t)N * 2;
            const int16_t *s3 = iq + (f + 3) * (size_t)N * 2;
#ifdef __ARM_NEON
            for (int i = 0; i < N; i += 4) {
                float32x4_t vw = vld1q_f32(hann_s + i);
                int16x4x2_t q0 = vld2_s16(s0 + i * 2);
                int16x4x2_t q1 = vld2_s16(s1 + i * 2);
                int16x4x2_t q2 = vld2_s16(s2 + i * 2);
                int16x4x2_t q3 = vld2_s16(s3 + i * 2);

                float32x4_t r0 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q0.val[0])), vw);
                float32x4_t r1 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q1.val[0])), vw);
                float32x4_t r2 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q2.val[0])), vw);
                float32x4_t r3 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q3.val[0])), vw);

                float32x4x2_t a01 = vtrnq_f32(r0, r1);
                float32x4x2_t a23 = vtrnq_f32(r2, r3);
                float32x4_t tr0 = vcombine_f32(vget_low_f32(a01.val[0]), vget_low_f32(a23.val[0]));
                float32x4_t tr1 = vcombine_f32(vget_low_f32(a01.val[1]), vget_low_f32(a23.val[1]));
                float32x4_t tr2 = vcombine_f32(vget_high_f32(a01.val[0]), vget_high_f32(a23.val[0]));
                float32x4_t tr3 = vcombine_f32(vget_high_f32(a01.val[1]), vget_high_f32(a23.val[1]));

                int br0 = p->bitrev[i + 0] * 4;
                int br1 = p->bitrev[i + 1] * 4;
                int br2 = p->bitrev[i + 2] * 4;
                int br3 = p->bitrev[i + 3] * 4;
                vst1q_f32(p->re + br0, tr0);
                vst1q_f32(p->re + br1, tr1);
                vst1q_f32(p->re + br2, tr2);
                vst1q_f32(p->re + br3, tr3);

                float32x4_t i0 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q0.val[1])), vw);
                float32x4_t i1 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q1.val[1])), vw);
                float32x4_t i2 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q2.val[1])), vw);
                float32x4_t i3 = vmulq_f32(vcvtq_f32_s32(vmovl_s16(q3.val[1])), vw);

                float32x4x2_t b01 = vtrnq_f32(i0, i1);
                float32x4x2_t b23 = vtrnq_f32(i2, i3);
                float32x4_t ti0 = vcombine_f32(vget_low_f32(b01.val[0]), vget_low_f32(b23.val[0]));
                float32x4_t ti1 = vcombine_f32(vget_low_f32(b01.val[1]), vget_low_f32(b23.val[1]));
                float32x4_t ti2 = vcombine_f32(vget_high_f32(b01.val[0]), vget_high_f32(b23.val[0]));
                float32x4_t ti3 = vcombine_f32(vget_high_f32(b01.val[1]), vget_high_f32(b23.val[1]));

                vst1q_f32(p->im + br0, ti0);
                vst1q_f32(p->im + br1, ti1);
                vst1q_f32(p->im + br2, ti2);
                vst1q_f32(p->im + br3, ti3);
            }
#else
            for (int i = 0; i < N; i++) {
                int r = p->bitrev[i] * 4;
                float w = hann_s[i];
                int idx = i * 2;
                p->re[r + 0] = (float)s0[idx]     * w;
                p->im[r + 0] = (float)s0[idx + 1] * w;
                p->re[r + 1] = (float)s1[idx]     * w;
                p->im[r + 1] = (float)s1[idx + 1] * w;
                p->re[r + 2] = (float)s2[idx]     * w;
                p->im[r + 2] = (float)s2[idx + 1] * w;
                p->re[r + 3] = (float)s3[idx]     * w;
                p->im[r + 3] = (float)s3[idx + 1] * w;
            }
#endif
        } else {
            for (int i = 0; i < N; i++) {
                int r = p->bitrev[i] * 4;
                float w = hann_s[i];
                int idx = i * 2;
                for (size_t m = 0; m < 4; m++) {
                    if (m < rem) {
                        const int16_t *sm = iq + (f + m) * (size_t)N * 2;
                        p->re[r + m] = (float)sm[idx]     * w;
                        p->im[r + m] = (float)sm[idx + 1] * w;
                    } else {
                        p->re[r + m] = 0.0f;
                        p->im[r + m] = 0.0f;
                    }
                }
            }
        }

        fft4_execute(p);

#ifdef __ARM_NEON
        for (int k = 0; k < N; k++) {
            float32x4_t vr = vld1q_f32(p->re + k * 4);
            float32x4_t vi = vld1q_f32(p->im + k * 4);
            float32x4_t vp = vmlaq_f32(vmulq_f32(vr, vr), vi, vi);
            float32x2_t sum2 = vadd_f32(vget_low_f32(vp), vget_high_f32(vp));
            float32x2_t sum1 = vpadd_f32(sum2, sum2);
            psd_out[k] += (double)vget_lane_f32(sum1, 0);
        }
#else
        for (int k = 0; k < N; k++) {
            int o = k * 4;
            float s = (p->re[o] * p->re[o] + p->im[o] * p->im[o])
                    + (p->re[o + 1] * p->re[o + 1] + p->im[o + 1] * p->im[o + 1])
                    + (p->re[o + 2] * p->re[o + 2] + p->im[o + 2] * p->im[o + 2])
                    + (p->re[o + 3] * p->re[o + 3] + p->im[o + 3] * p->im[o + 3]);
            psd_out[k] += (double)s;
        }
#endif
    }
}

static void summarize_psd_bins(fft_plan_t *p, const double *psd, double scale,
                               const int *b_bins, int n_b, const int *n_bins, int n_n,
                               double *band_p_out, double *noise_p_out) {
    double band_sum = 0.0;
    for (int i = 0; i < n_b; i++) {
        band_sum += psd[b_bins[i]];
    }
    *band_p_out = (n_b > 0) ? (band_sum / (double)n_b) * scale : 0.0;

    for (int i = 0; i < n_n; i++) {
        p->noise_vals[i] = (float)(psd[n_bins[i]] * scale);
    }
    qsort(p->noise_vals, (size_t)n_n, sizeof(float), cmp_float);
    if (n_n == 0) {
        *noise_p_out = 1e-15;
    } else if (n_n & 1) {
        *noise_p_out = (double)p->noise_vals[n_n / 2];
    } else {
        *noise_p_out = 0.5 * ((double)p->noise_vals[n_n / 2 - 1] + (double)p->noise_vals[n_n / 2]);
    }
}

static void summarize_psd_band(fft_plan_t *p, const double *psd, double scale,
                               double *band_p_out, double *noise_p_out) {
    summarize_psd_bins(p, psd, scale, p->band_bins, p->n_band, p->noise_bins, p->n_noise, band_p_out, noise_p_out);
}

static void compute_fpv_band(fft_plan_t *p, const int16_t *iq, size_t n_samples, float inv_scale,
                             int offset_mode, fpv_res_t *out) {
    const int N = p->nfft;
    const size_t n_frames = n_samples / (size_t)N;
    out->peak = compute_peak_i16(iq, n_samples, inv_scale);
    if (n_frames == 0) {
        out->band_db = -150.0f;
        out->noise_db = -150.0f;
        out->snr_db = 0.0f;
        return;
    }

    float hann_s[MAX_NFFT] __attribute__((aligned(16)));
    for (int i = 0; i < N; i++) hann_s[i] = p->hann[i] * inv_scale;

    accumulate_psd_frames(p, iq, n_frames, hann_s, p->psd);

    double band_p = 0.0, noise_p = 0.0;
    if (offset_mode > 0) {
        summarize_psd_bins(p, p->psd, p->norm_to_ref / (double)n_frames,
                           p->off_band_bins, p->n_off_band, p->off_noise_bins, p->n_off_noise,
                           &band_p, &noise_p);
    } else if (offset_mode < 0) {
        summarize_psd_bins(p, p->psd, p->norm_to_ref / (double)n_frames,
                           p->off_neg_band_bins, p->n_off_neg_band, p->off_neg_noise_bins, p->n_off_neg_noise,
                           &band_p, &noise_p);
    } else {
        summarize_psd_band(p, p->psd, p->norm_to_ref / (double)n_frames, &band_p, &noise_p);
    }
    out->band_db  = (float)to_db(band_p);
    out->noise_db = (float)to_db(noise_p);
    out->snr_db   = (float)to_db(band_p / (noise_p > 1e-15 ? noise_p : 1e-15));
}

static void compute_fpv_spec(fft_plan_t *p, const int16_t *iq, size_t n_samples, float inv_scale,
                             fpv_res_t *out, float *spec_out, float *steady_out) {
    const int N = p->nfft;
    memset(spec_out, 0, sizeof(float) * SPEC_BINS);
    *steady_out = 0.0f;
    out->peak = compute_peak_i16(iq, n_samples, inv_scale);
    if (n_samples < (size_t)N) {
        out->band_db = -150.0f;
        out->noise_db = -150.0f;
        out->snr_db = 0.0f;
        return;
    }

    float hann_s[MAX_NFFT] __attribute__((aligned(16)));
    for (int i = 0; i < N; i++) hann_s[i] = p->hann[i] * inv_scale;

    memset(p->psd, 0, sizeof(double) * (size_t)N);
    double blk_snrs[STEADY_BLOCKS];
    size_t total_frames = 0;
    int n_blocks = (n_samples >= (size_t)STEADY_BLOCKS * (size_t)N) ? STEADY_BLOCKS : 1;

    if (n_blocks == STEADY_BLOCKS) {
        size_t base_len = n_samples / STEADY_BLOCKS;
        size_t rem_len  = n_samples % STEADY_BLOCKS;
        size_t off = 0;
        for (int b = 0; b < STEADY_BLOCKS; b++) {
            size_t blen = base_len + ((size_t)b < rem_len ? 1 : 0);
            size_t bf = blen / (size_t)N;
            accumulate_psd_frames(p, iq + off * 2, bf, hann_s, p->block_psd);
            for (int k = 0; k < N; k++) p->psd[k] += p->block_psd[k];
            total_frames += bf;
            double bp = 0.0, np_v = 0.0;
            summarize_psd_band(p, p->block_psd, p->norm_to_ref / (double)bf, &bp, &np_v);
            blk_snrs[b] = to_db(bp / (np_v > 1e-15 ? np_v : 1e-15));
            off += blen;
        }
    } else {
        total_frames = n_samples / (size_t)N;
        accumulate_psd_frames(p, iq, total_frames, hann_s, p->psd);
    }

    double scale = p->norm_to_ref / (double)total_frames;
    double band_p = 0.0, noise_p = 0.0;
    summarize_psd_band(p, p->psd, scale, &band_p, &noise_p);
    double total_snr = to_db(band_p / (noise_p > 1e-15 ? noise_p : 1e-15));

    out->band_db  = (float)to_db(band_p);
    out->noise_db = (float)to_db(noise_p);
    out->snr_db   = (float)total_snr;

    if (n_blocks == STEADY_BLOCKS) {
        int lit = 0;
        for (int b = 0; b < STEADY_BLOCKS; b++) {
            if (blk_snrs[b] >= total_snr - 3.0) lit++;
        }
        *steady_out = (float)lit / (float)STEADY_BLOCKS;
    } else {
        *steady_out = 1.0f;
    }

    double bin_acc[SPEC_BINS];
    memset(bin_acc, 0, sizeof(bin_acc));
    for (int i = 0; i < N; i++) {
        int b = p->spec_bin_of[i];
        if (b >= 0) bin_acc[b] += p->psd[i] * scale;
    }
    for (int b = 0; b < SPEC_BINS; b++) {
        spec_out[b] = (p->spec_cnt[b] > 0) ? (float)(bin_acc[b] / (double)p->spec_cnt[b]) : 0.0f;
    }
}

/* ---- Mavic O3 Cyclic Prefix (CP) Detector matching df_live.measure_cp(x, x, 20e6) ---- */
typedef struct {
    float *xr;
    float *xi;
    size_t cap;
    float F_re[CP_SLOT] __attribute__((aligned(16)));
    float F_im[CP_SLOT] __attribute__((aligned(16)));
    float E[CP_SLOT]    __attribute__((aligned(16)));
    double G_re[CP_SLOT];
    double G_im[CP_SLOT];
    double H[CP_SLOT];
    double M[CP_SLOT];
    uint8_t far_mask[CP_SLOT];
} cp_state_t;

static void cp_state_init(cp_state_t *st, size_t max_samples) {
    memset(st, 0, sizeof(*st));
    st->cap = max_samples;
    if (posix_memalign((void **)&st->xr, 16, max_samples * sizeof(float)) != 0) st->xr = NULL;
    if (posix_memalign((void **)&st->xi, 16, max_samples * sizeof(float)) != 0) st->xi = NULL;
}

static void cp_state_free(cp_state_t *st) {
    free(st->xr);
    free(st->xi);
    st->xr = st->xi = NULL;
}

typedef struct {
    float contrast;
    float cfo_hz;
    float cp_p1;
    float snr_db;
    float peak;
} cp_res_t;

static void compute_mavic_cp(cp_state_t *st, const int16_t *iq, size_t n_samples, float inv_scale, double fs_hz, cp_res_t *out) {
    memset(out, 0, sizeof(*out));
    out->peak = compute_peak_i16(iq, n_samples, inv_scale);
    if (n_samples <= CP_N + CP_SLOT || n_samples > st->cap) {
        return;
    }

    /* 1. Compute DC mean (NEON int32 accumulate -> int64 exact sum) */
    int64_t sum_i = 0, sum_q = 0;
    size_t di = 0;
#ifdef __ARM_NEON
    int32x4_t vsi = vdupq_n_s32(0), vsq = vdupq_n_s32(0);
    for (; di + 8 <= n_samples; di += 8) {
        int16x8x2_t d = vld2q_s16(iq + di * 2);
        vsi = vpadalq_s16(vsi, d.val[0]);
        vsq = vpadalq_s16(vsq, d.val[1]);
    }
    int32_t ti[4], tq[4];
    vst1q_s32(ti, vsi);
    vst1q_s32(tq, vsq);
    sum_i = (int64_t)ti[0] + ti[1] + ti[2] + ti[3];
    sum_q = (int64_t)tq[0] + tq[1] + tq[2] + tq[3];
#endif
    for (; di < n_samples; di++) {
        sum_i += iq[di * 2];
        sum_q += iq[di * 2 + 1];
    }
    float mean_i = (float)((double)sum_i / (double)n_samples) * inv_scale;
    float mean_q = (float)((double)sum_q / (double)n_samples) * inv_scale;

    /* 2. Convert int16 interleaved -> SoA float32 DC-subtracted */
    float *xr = st->xr;
    float *xi = st->xi;
    size_t i = 0;
#ifdef __ARM_NEON
    float32x4_t vscale = vdupq_n_f32(inv_scale);
    float32x4_t vmi = vdupq_n_f32(mean_i);
    float32x4_t vmq = vdupq_n_f32(mean_q);
    for (; i + 4 <= n_samples; i += 4) {
        int16x4x2_t d = vld2_s16(iq + i * 2);
        float32x4_t fi = vcvtq_f32_s32(vmovl_s16(d.val[0]));
        float32x4_t fq = vcvtq_f32_s32(vmovl_s16(d.val[1]));
        vst1q_f32(xr + i, vsubq_f32(vmulq_f32(fi, vscale), vmi));
        vst1q_f32(xi + i, vsubq_f32(vmulq_f32(fq, vscale), vmq));
    }
#endif
    for (; i < n_samples; i++) {
        xr[i] = (float)iq[i * 2]     * inv_scale - mean_i;
        xi[i] = (float)iq[i * 2 + 1] * inv_scale - mean_q;
    }

    /* 3. Fold x[k] * conj(x[k + CP_N]) and energy over CP_SLOT (contiguous, no modulo) */
    memset(st->F_re, 0, sizeof(st->F_re));
    memset(st->F_im, 0, sizeof(st->F_im));
    memset(st->E,    0, sizeof(st->E));

    const size_t n_corr = n_samples - CP_N;
    for (size_t base = 0; base < n_corr; base += CP_SLOT) {
        size_t chunk = n_corr - base;
        if (chunk > CP_SLOT) chunk = CP_SLOT;
        const float *ar = xr + base;
        const float *ai = xi + base;
        const float *br = xr + base + CP_N;
        const float *bi = xi + base + CP_N;
        float *Fr = st->F_re;
        float *Fi = st->F_im;
        float *Ee = st->E;

        size_t j = 0;
#ifdef __ARM_NEON
        float32x4_t vhalf = vdupq_n_f32(0.5f);
        for (; j + 4 <= chunk; j += 4) {
            float32x4_t var = vld1q_f32(ar + j);
            float32x4_t vai = vld1q_f32(ai + j);
            float32x4_t vbr = vld1q_f32(br + j);
            float32x4_t vbi = vld1q_f32(bi + j);
            /* c = a * conj(b) = (ar*br + ai*bi) + i*(ai*br - ar*bi) */
            float32x4_t cr = vmlaq_f32(vmulq_f32(var, vbr), vai, vbi);
            float32x4_t ci = vmlsq_f32(vmulq_f32(vai, vbr), var, vbi);
            float32x4_t ea = vmlaq_f32(vmulq_f32(var, var), vai, vai);
            float32x4_t eb = vmlaq_f32(vmulq_f32(vbr, vbr), vbi, vbi);
            float32x4_t ev = vmulq_f32(vhalf, vaddq_f32(ea, eb));
            vst1q_f32(Fr + j, vaddq_f32(vld1q_f32(Fr + j), cr));
            vst1q_f32(Fi + j, vaddq_f32(vld1q_f32(Fi + j), ci));
            vst1q_f32(Ee + j, vaddq_f32(vld1q_f32(Ee + j), ev));
        }
#endif
        for (; j < chunk; j++) {
            float a_r = ar[j], a_i = ai[j], b_r = br[j], b_i = bi[j];
            Fr[j] += a_r * b_r + a_i * b_i;
            Fi[j] += a_i * b_r - a_r * b_i;
            Ee[j] += 0.5f * (a_r * a_r + a_i * a_i + b_r * b_r + b_i * b_i);
        }
    }

    /* 4. Circular sliding sum of width CP_W (94) */
    double sr = 0.0, si = 0.0, se = 0.0;
    for (int j = 0; j < CP_W; j++) {
        sr += (double)st->F_re[j];
        si += (double)st->F_im[j];
        se += (double)st->E[j];
    }
    double g_mean_re = 0.0, g_mean_im = 0.0;
    for (int j = 0; j < CP_SLOT; j++) {
        st->G_re[j] = sr;
        st->G_im[j] = si;
        st->H[j]    = se;
        g_mean_re += sr;
        g_mean_im += si;
        int add_idx = j + CP_W;
        if (add_idx >= CP_SLOT) add_idx -= CP_SLOT;
        sr += (double)st->F_re[add_idx] - (double)st->F_re[j];
        si += (double)st->F_im[add_idx] - (double)st->F_im[j];
        se += (double)st->E[add_idx]    - (double)st->E[j];
    }
    g_mean_re /= (double)CP_SLOT;
    g_mean_im /= (double)CP_SLOT;

    /* 5. Pick CP_SYM (7) peaks separated by CP_SEP (1000) */
    for (int j = 0; j < CP_SLOT; j++) {
        double dr = st->G_re[j] - g_mean_re;
        double di = st->G_im[j] - g_mean_im;
        st->M[j] = dr * dr + di * di; /* monotonic with abs */
        st->far_mask[j] = 1;
    }

    int picks[CP_SYM];
    for (int s = 0; s < CP_SYM; s++) {
        int best_p = 0;
        double best_v = -1.0;
        for (int j = 0; j < CP_SLOT; j++) {
            if (st->M[j] > best_v) {
                best_v = st->M[j];
                best_p = j;
            }
        }
        picks[s] = best_p;
        for (int d = -CP_SEP; d <= CP_SEP; d++) {
            int idx = best_p + d;
            if (idx < 0) idx += CP_SLOT;
            else if (idx >= CP_SLOT) idx -= CP_SLOT;
            st->M[idx] = 0.0;
        }
        for (int d = -CP_FAR_HALF; d <= CP_FAR_HALF; d++) {
            int idx = best_p + d;
            if (idx < 0) idx += CP_SLOT;
            else if (idx >= CP_SLOT) idx -= CP_SLOT;
            st->far_mask[idx] = 0;
        }
    }

    /* 6. Background mean B, signal sum S, energy E_sum, contrast, CFO, p1, snr */
    double b_re = 0.0, b_im = 0.0;
    int n_far = 0;
    for (int j = 0; j < CP_SLOT; j++) {
        if (st->far_mask[j]) {
            b_re += st->G_re[j];
            b_im += st->G_im[j];
            n_far++;
        }
    }
    if (n_far > 0) {
        b_re /= (double)n_far;
        b_im /= (double)n_far;
    }

    double s_re = 0.0, s_im = 0.0, e_sum = 0.0;
    for (int s = 0; s < CP_SYM; s++) {
        int pk = picks[s];
        s_re  += st->G_re[pk] - b_re;
        s_im  += st->G_im[pk] - b_im;
        e_sum += st->H[pk];
    }

    double bg_ms = 0.0;
    for (int j = 0; j < CP_SLOT; j++) {
        if (st->far_mask[j]) {
            double dr = st->G_re[j] - b_re;
            double di = st->G_im[j] - b_im;
            bg_ms += dr * dr + di * di;
        }
    }
    if (n_far > 0) bg_ms /= (double)n_far;

    double s_abs = hypot(s_re, s_im);
    double denom = sqrt((double)CP_SYM) * sqrt(bg_ms > 1e-30 ? bg_ms : 1e-30);
    double contrast = s_abs / denom;
    double cfo_hz = -atan2(s_im, s_re) / (2.0 * M_PI * (double)CP_N) * fs_hz;
    double r1 = (e_sum > 1e-30) ? (s_abs / e_sum) : 0.0;
    if (r1 > 0.999) r1 = 0.999;

    out->contrast = (float)contrast;
    out->cfo_hz   = (float)cfo_hz;
    out->cp_p1    = (float)to_db(s_abs);
    out->snr_db   = (float)to_db(r1 / (1.0 - r1));
}

/* ---- Dynamic libiio Wrapper (dlopen, RX1-only, kbufs=1) ---- */
struct iio_context;
struct iio_device;
struct iio_channel;
struct iio_buffer;

typedef struct {
    void *dl;
    struct iio_context *(*create_local_context)(void);
    struct iio_context *(*create_context_from_uri)(const char *);
    void (*context_destroy)(struct iio_context *);
    struct iio_device *(*context_find_device)(const struct iio_context *, const char *);
    unsigned int (*device_get_channels_count)(const struct iio_device *);
    struct iio_channel *(*device_get_channel)(const struct iio_device *, unsigned int);
    struct iio_channel *(*device_find_channel)(const struct iio_device *, const char *, bool);
    bool (*channel_is_output)(const struct iio_channel *);
    const char *(*channel_get_id)(const struct iio_channel *);
    void (*channel_enable)(struct iio_channel *);
    void (*channel_disable)(struct iio_channel *);
    int (*channel_attr_write)(const struct iio_channel *, const char *, const char *);
    int (*channel_attr_write_longlong)(const struct iio_channel *, const char *, long long);
    int (*device_set_kernel_buffers_count)(const struct iio_device *, unsigned int);
    struct iio_buffer *(*device_create_buffer)(const struct iio_device *, size_t, bool);
    void (*buffer_destroy)(struct iio_buffer *);
    ssize_t (*buffer_refill)(struct iio_buffer *);
    void *(*buffer_start)(const struct iio_buffer *);
    ptrdiff_t (*buffer_step)(const struct iio_buffer *);
} iio_api_t;

static int iio_api_load(iio_api_t *api) {
    memset(api, 0, sizeof(*api));
    const char *candidates[] = {
        "/usr/lib/libiio.so.0.25",
        "libiio.so.0",
        "libiio.so",
        NULL
    };
    for (int i = 0; candidates[i]; i++) {
        api->dl = dlopen(candidates[i], RTLD_NOW);
        if (api->dl) break;
    }
    if (!api->dl) {
        fprintf(stderr, "ERROR: dlopen(libiio) failed: %s\n", dlerror());
        return -1;
    }
#define LOAD_SYM(field, name) do { \
    *(void **)(&api->field) = dlsym(api->dl, name); \
    if (!api->field) { fprintf(stderr, "ERROR: dlsym(%s): %s\n", name, dlerror()); return -1; } \
} while (0)
    LOAD_SYM(create_local_context,          "iio_create_local_context");
    LOAD_SYM(create_context_from_uri,       "iio_create_context_from_uri");
    LOAD_SYM(context_destroy,               "iio_context_destroy");
    LOAD_SYM(context_find_device,           "iio_context_find_device");
    LOAD_SYM(device_get_channels_count,     "iio_device_get_channels_count");
    LOAD_SYM(device_get_channel,            "iio_device_get_channel");
    LOAD_SYM(device_find_channel,           "iio_device_find_channel");
    LOAD_SYM(channel_is_output,             "iio_channel_is_output");
    LOAD_SYM(channel_get_id,                "iio_channel_get_id");
    LOAD_SYM(channel_enable,                "iio_channel_enable");
    LOAD_SYM(channel_disable,               "iio_channel_disable");
    LOAD_SYM(channel_attr_write,            "iio_channel_attr_write");
    LOAD_SYM(channel_attr_write_longlong,   "iio_channel_attr_write_longlong");
    LOAD_SYM(device_set_kernel_buffers_count, "iio_device_set_kernel_buffers_count");
    LOAD_SYM(device_create_buffer,          "iio_device_create_buffer");
    LOAD_SYM(buffer_destroy,                "iio_buffer_destroy");
    LOAD_SYM(buffer_refill,                 "iio_buffer_refill");
    LOAD_SYM(buffer_start,                  "iio_buffer_start");
    LOAD_SYM(buffer_step,                   "iio_buffer_step");
#undef LOAD_SYM
    return 0;
}

typedef struct {
    iio_api_t api;
    struct iio_context *ctx;
    struct iio_device  *phy;
    struct iio_device  *rxdev;
    struct iio_channel *rx_lo;
    struct iio_channel *rx1_phy;
    struct iio_buffer  *buf;
    size_t   buf_samples;
    uint64_t cur_freq_hz;
    int32_t  cur_gain_db;
} pluto_rx_t;

static int pluto_rx_open(pluto_rx_t *rx, const char *uri, uint64_t init_freq_hz, int32_t init_gain_db) {
    memset(rx, 0, sizeof(*rx));
    rx->cur_gain_db = -999;
    if (iio_api_load(&rx->api) != 0) return -1;

    if (uri && uri[0]) {
        rx->ctx = rx->api.create_context_from_uri(uri);
    } else {
        rx->ctx = rx->api.create_local_context();
    }
    if (!rx->ctx) {
        fprintf(stderr, "ERROR: failed to create IIO context (%s)\n", uri ? uri : "local:");
        return -1;
    }

    rx->phy   = rx->api.context_find_device(rx->ctx, "ad9361-phy");
    rx->rxdev = rx->api.context_find_device(rx->ctx, "cf-ad9361-lpc");
    if (!rx->phy || !rx->rxdev) {
        fprintf(stderr, "ERROR: ad9361-phy or cf-ad9361-lpc not found\n");
        return -1;
    }

    rx->rx_lo = rx->api.device_find_channel(rx->phy, "altvoltage0", true);
    if (!rx->rx_lo) rx->rx_lo = rx->api.device_find_channel(rx->phy, "altvoltage0", false);
    rx->rx1_phy = rx->api.device_find_channel(rx->phy, "voltage0", false);
    if (!rx->rx_lo || !rx->rx1_phy) {
        fprintf(stderr, "ERROR: RX LO or RX1 PHY channel not found\n");
        return -1;
    }

    /* Configure RX1 PHY: 20 MS/s, 20 MHz RF BW, manual gain. Never touch TX! */
    (void)rx->api.channel_attr_write_longlong(rx->rx1_phy, "sampling_frequency", (long long)FS_HZ);
    (void)rx->api.channel_attr_write_longlong(rx->rx1_phy, "rf_bandwidth", (long long)FS_HZ);
    (void)rx->api.channel_attr_write(rx->rx1_phy, "gain_control_mode", "manual");

    if (init_freq_hz > 0) {
        if (rx->api.channel_attr_write_longlong(rx->rx_lo, "frequency", (long long)init_freq_hz) == 0)
            rx->cur_freq_hz = init_freq_hz;
    }
    if (init_gain_db >= 0) {
        if (rx->api.channel_attr_write_longlong(rx->rx1_phy, "hardwaregain", (long long)init_gain_db) == 0)
            rx->cur_gain_db = init_gain_db;
    }

    /* Enable RX1 ONLY (voltage0 = I, voltage1 = Q); disable RX2 (voltage2, voltage3) */
    unsigned int nch = rx->api.device_get_channels_count(rx->rxdev);
    int enabled = 0;
    for (unsigned int i = 0; i < nch; i++) {
        struct iio_channel *ch = rx->api.device_get_channel(rx->rxdev, i);
        if (rx->api.channel_is_output(ch)) continue;
        const char *id = rx->api.channel_get_id(ch);
        if (id && (strcmp(id, "voltage0") == 0 || strcmp(id, "voltage1") == 0)) {
            rx->api.channel_enable(ch);
            enabled++;
        } else {
            rx->api.channel_disable(ch);
        }
    }
    if (enabled != 2) {
        fprintf(stderr, "ERROR: expected 2 RX1 channels enabled, got %d\n", enabled);
        return -1;
    }

    if (rx->api.device_set_kernel_buffers_count(rx->rxdev, 1) != 0) {
        fprintf(stderr, "WARN: set_kernel_buffers_count(1) failed\n");
    }
    return 0;
}

static int pluto_rx_config(pluto_rx_t *rx, uint64_t freq_hz, int32_t gain_db, size_t n_samples) {
    if (freq_hz > 0 && freq_hz != rx->cur_freq_hz) {
        int rc = rx->api.channel_attr_write_longlong(rx->rx_lo, "frequency", (long long)freq_hz);
        if (rc < 0) return rc;
        rx->cur_freq_hz = freq_hz;
    }
    if (gain_db >= 0 && gain_db != rx->cur_gain_db) {
        int rc = rx->api.channel_attr_write_longlong(rx->rx1_phy, "hardwaregain", (long long)gain_db);
        if (rc < 0) return rc;
        rx->cur_gain_db = gain_db;
    }
    if (n_samples > 0 && n_samples != rx->buf_samples) {
        if (rx->buf) {
            rx->api.buffer_destroy(rx->buf);
            rx->buf = NULL;
            rx->buf_samples = 0;
        }
        rx->buf = rx->api.device_create_buffer(rx->rxdev, n_samples, false);
        if (!rx->buf) return -ENOMEM;
        rx->buf_samples = n_samples;
    }
    return 0;
}

static ssize_t pluto_rx_refill(pluto_rx_t *rx, uint32_t *cap_us_out) {
    uint64_t t0 = now_us();
    ssize_t nb = rx->api.buffer_refill(rx->buf);
    uint64_t t1 = now_us();
    if (cap_us_out) *cap_us_out = (uint32_t)(t1 - t0);
    return nb;
}

static void pluto_rx_close(pluto_rx_t *rx) {
    if (rx->buf) rx->api.buffer_destroy(rx->buf);
    if (rx->ctx) rx->api.context_destroy(rx->ctx);
    if (rx->api.dl) dlclose(rx->api.dl);
    memset(rx, 0, sizeof(*rx));
}

/* ---- DSP Context (holds cached FFT plans + Mavic CP workspace) ---- */
typedef struct {
    fft_plan_t fft;
    cp_state_t cp;
} dsp_ctx_t;

static void dsp_ctx_init(dsp_ctx_t *ctx, int default_nfft) {
    fft_plan_init(&ctx->fft, default_nfft, FS_HZ);
    cp_state_init(&ctx->cp, MAX_SAMPLES);
}

static void dsp_ctx_free(dsp_ctx_t *ctx) {
    cp_state_free(&ctx->cp);
}

static void dsp_run_job(dsp_ctx_t *ctx, uint8_t cmd, int nfft, const int16_t *iq, size_t n_samples,
                        float inv_scale, psnr_rep_t *rep, float *spec_out) {
    uint64_t t0 = now_us();
    uint8_t base_cmd = cmd & 0x7F;
    if (base_cmd == CMD_MAVIC) {
        cp_res_t r;
        compute_mavic_cp(&ctx->cp, iq, n_samples, inv_scale, FS_HZ, &r);
        rep->band_db  = 0.0f;
        rep->noise_db = 0.0f;
        rep->snr_db   = r.snr_db;
        rep->peak     = r.peak;
        rep->contrast = r.contrast;
        rep->cfo_hz   = r.cfo_hz;
        rep->cp_p1    = r.cp_p1;
    } else if (base_cmd == CMD_SPEC) {
        if (nfft > 0 && nfft != ctx->fft.nfft && is_valid_nfft(nfft)) {
            fft_plan_init(&ctx->fft, nfft, FS_HZ);
        }
        fpv_res_t r;
        float steady_frac = 0.0f;
        float local_spec[SPEC_BINS];
        compute_fpv_spec(&ctx->fft, iq, n_samples, inv_scale, &r, spec_out ? spec_out : local_spec, &steady_frac);
        rep->band_db  = r.band_db;
        rep->noise_db = r.noise_db;
        rep->snr_db   = r.snr_db;
        rep->peak     = r.peak;
        rep->contrast = steady_frac;
        rep->cfo_hz   = 0.0f;
        rep->cp_p1    = 0.0f;
    } else {
        if (nfft > 0 && nfft != ctx->fft.nfft && is_valid_nfft(nfft)) {
            fft_plan_init(&ctx->fft, nfft, FS_HZ);
        }
        fpv_res_t r;
        int off_mode = (base_cmd == CMD_FPV_OFF) ? 1 : (base_cmd == CMD_FPV_OFF_NEG) ? -1 : 0;
        compute_fpv_band(&ctx->fft, iq, n_samples, inv_scale, off_mode, &r);
        rep->band_db  = r.band_db;
        rep->noise_db = r.noise_db;
        rep->snr_db   = r.snr_db;
        rep->peak     = r.peak;
        rep->contrast = 0.0f;
        rep->cfo_hz   = 0.0f;
        rep->cp_p1    = 0.0f;
    }
    rep->dsp_us = (uint32_t)(now_us() - t0);
}

/* ---- 2-Slot Ping-Pong Pipeline (Core 0 DMA -> Core 1 NEON DSP) ---- */
typedef struct {
    int16_t *iq;
    size_t   n_samples;
    psnr_req_t req;
    uint32_t cap_us;
    int16_t  status;
    struct sockaddr_in peer;
    socklen_t peer_len;
    bool     send_udp;
    bool     ready;
} pipe_slot_t;

typedef struct {
    pipe_slot_t slots[2];
    pthread_mutex_t mu;
    pthread_cond_t  cv_work;
    pthread_cond_t  cv_free;
    int head; /* consumer */
    int tail; /* producer */
    int count;
    bool stop;
    int udp_fd;
    int default_nfft;
    dsp_ctx_t dsp;
    /* Stats for bench mode */
    uint32_t *dsp_us_log;
    int dsp_log_idx;
    int dsp_log_cap;
    pthread_t th;
} pipeline_t;

static void *pipeline_worker(void *arg) {
    pipeline_t *pl = (pipeline_t *)arg;
    pin_thread_cpu(1);
    for (;;) {
        pthread_mutex_lock(&pl->mu);
        while (pl->count == 0 && !pl->stop) {
            pthread_cond_wait(&pl->cv_work, &pl->mu);
        }
        if (pl->count == 0 && pl->stop) {
            pthread_mutex_unlock(&pl->mu);
            break;
        }
        int idx = pl->head;
        pipe_slot_t *s = &pl->slots[idx];
        pthread_mutex_unlock(&pl->mu);

        psnr_spec_rep_t srep;
        memset(&srep, 0, sizeof(srep));
        uint8_t base_cmd = s->req.cmd & 0x7F;
        srep.hdr.magic  = PSNR_MAGIC;
        srep.hdr.seq    = s->req.seq;
        srep.hdr.cmd    = base_cmd;
        srep.hdr.ant_id = s->req.ant_id;
        srep.hdr.status = s->status;
        srep.hdr.cap_us = s->cap_us;

        if (s->status == 0) {
            int nfft = s->req.nfft ? (int)s->req.nfft : pl->default_nfft;
            float spec_buf[SPEC_BINS];
            psnr_rep_t hdr = srep.hdr;
            dsp_run_job(&pl->dsp, base_cmd, nfft, s->iq, s->n_samples, 1.0f / 2048.0f, &hdr,
                        base_cmd == CMD_SPEC ? spec_buf : NULL);
            srep.hdr = hdr;
            if (base_cmd == CMD_SPEC) memcpy(srep.spec, spec_buf, sizeof(spec_buf));
        }

        if (s->send_udp && pl->udp_fd >= 0) {
            size_t pkt_len = (base_cmd == CMD_SPEC) ? sizeof(srep) : sizeof(srep.hdr);
            (void)sendto(pl->udp_fd, &srep, pkt_len, 0, (struct sockaddr *)&s->peer, s->peer_len);
        }

        pthread_mutex_lock(&pl->mu);
        if (pl->dsp_us_log && pl->dsp_log_idx < pl->dsp_log_cap) {
            pl->dsp_us_log[pl->dsp_log_idx++] = srep.hdr.dsp_us;
        }
        pl->head = (pl->head + 1) & 1;
        pl->count--;
        pthread_cond_signal(&pl->cv_free);
        pthread_mutex_unlock(&pl->mu);
    }
    return NULL;
}

static int pipeline_start(pipeline_t *pl, int udp_fd, int default_nfft) {
    memset(pl, 0, sizeof(*pl));
    pl->udp_fd = udp_fd;
    pl->default_nfft = default_nfft;
    for (int i = 0; i < 2; i++) {
        if (posix_memalign((void **)&pl->slots[i].iq, 16, MAX_SAMPLES * 2 * sizeof(int16_t)) != 0)
            return -1;
    }
    dsp_ctx_init(&pl->dsp, default_nfft);
    pthread_mutex_init(&pl->mu, NULL);
    pthread_cond_init(&pl->cv_work, NULL);
    pthread_cond_init(&pl->cv_free, NULL);
    if (pthread_create(&pl->th, NULL, pipeline_worker, pl) != 0) return -1;
    return 0;
}

static void pipeline_submit(pipeline_t *pl, const psnr_req_t *req, const int16_t *src_iq,
                            size_t n_samples, uint32_t cap_us, int16_t status,
                            const struct sockaddr_in *peer, socklen_t peer_len, bool send_udp) {
    pthread_mutex_lock(&pl->mu);
    while (pl->count == 2) {
        pthread_cond_wait(&pl->cv_free, &pl->mu);
    }
    int idx = pl->tail;
    pipe_slot_t *s = &pl->slots[idx];
    pthread_mutex_unlock(&pl->mu);

    if (status == 0 && src_iq && n_samples > 0) {
        memcpy(s->iq, src_iq, n_samples * 2 * sizeof(int16_t));
    }
    s->n_samples = n_samples;
    s->req       = *req;
    s->cap_us    = cap_us;
    s->status    = status;
    if (peer) {
        s->peer     = *peer;
        s->peer_len = peer_len;
    }
    s->send_udp  = send_udp;

    pthread_mutex_lock(&pl->mu);
    pl->tail = (pl->tail + 1) & 1;
    pl->count++;
    pthread_cond_signal(&pl->cv_work);
    pthread_mutex_unlock(&pl->mu);
}

static void pipeline_drain(pipeline_t *pl) {
    pthread_mutex_lock(&pl->mu);
    while (pl->count > 0) {
        pthread_cond_wait(&pl->cv_free, &pl->mu);
    }
    pthread_mutex_unlock(&pl->mu);
}

static void pipeline_stop(pipeline_t *pl) {
    pthread_mutex_lock(&pl->mu);
    pl->stop = true;
    pthread_cond_broadcast(&pl->cv_work);
    pthread_mutex_unlock(&pl->mu);
    pthread_join(pl->th, NULL);
    pthread_mutex_destroy(&pl->mu);
    pthread_cond_destroy(&pl->cv_work);
    pthread_cond_destroy(&pl->cv_free);
    dsp_ctx_free(&pl->dsp);
    for (int i = 0; i < 2; i++) free(pl->slots[i].iq);
}

/* ---- Stats Helpers for Benchmarks ---- */
static int cmp_u32(const void *a, const void *b) {
    uint32_t ua = *(const uint32_t *)a;
    uint32_t ub = *(const uint32_t *)b;
    return (ua > ub) - (ua < ub);
}

static void summarize_u32(const uint32_t *vals, int n, double *med, double *p90, double *mx) {
    uint32_t *tmp = (uint32_t *)malloc((size_t)n * sizeof(uint32_t));
    memcpy(tmp, vals, (size_t)n * sizeof(uint32_t));
    qsort(tmp, (size_t)n, sizeof(uint32_t), cmp_u32);
    *med = (n & 1) ? (double)tmp[n / 2] : 0.5 * ((double)tmp[n / 2 - 1] + (double)tmp[n / 2]);
    int idx90 = (int)(0.90 * (double)(n - 1) + 0.5);
    *p90 = (double)tmp[idx90];
    *mx  = (double)tmp[n - 1];
    free(tmp);
}

/* ---- Offline Raw File Verification (--test-raw) ---- */
static int run_test_raw(const char *path, const char *mode, int nfft, size_t max_samp, size_t offset_samp, bool is_cs8) {
    FILE *fp = (strcmp(path, "-") == 0) ? stdin : fopen(path, "rb");
    if (!fp) {
        fprintf(stderr, "ERROR: cannot open %s: %s\n", path, strerror(errno));
        return 1;
    }

    size_t elem_bytes = is_cs8 ? 2 : 4;
    if (offset_samp > 0 && fp != stdin) {
        if (fseeko(fp, (off_t)(offset_samp * elem_bytes), SEEK_SET) != 0) {
            fprintf(stderr, "ERROR: fseeko failed\n");
            fclose(fp);
            return 1;
        }
    }

    size_t want = max_samp > 0 ? max_samp : MAX_SAMPLES;
    if (want > MAX_SAMPLES) want = MAX_SAMPLES;
    int16_t *iq = NULL;
    if (posix_memalign((void **)&iq, 16, want * 2 * sizeof(int16_t)) != 0) {
        fprintf(stderr, "ERROR: OOM\n");
        if (fp != stdin) fclose(fp);
        return 1;
    }

    size_t got = 0;
    if (is_cs8) {
        int8_t *raw8 = (int8_t *)malloc(want * 2);
        got = fread(raw8, 2, want, fp);
        for (size_t i = 0; i < got * 2; i++) iq[i] = (int16_t)raw8[i];
        free(raw8);
    } else {
        got = fread(iq, 4, want, fp);
    }
    if (fp != stdin) fclose(fp);

    float inv_scale = is_cs8 ? (1.0f / 128.0f) : (1.0f / 2048.0f);
    dsp_ctx_t dsp;
    dsp_ctx_init(&dsp, nfft);

    psnr_rep_t rep;
    memset(&rep, 0, sizeof(rep));
    float spec_buf[SPEC_BINS];
    memset(spec_buf, 0, sizeof(spec_buf));
    uint8_t cmd = (strcmp(mode, "mavic") == 0)       ? CMD_MAVIC
                : (strcmp(mode, "spec") == 0)        ? CMD_SPEC
                : (strcmp(mode, "fpv_off") == 0)     ? CMD_FPV_OFF
                : (strcmp(mode, "fpv_off_neg") == 0) ? CMD_FPV_OFF_NEG
                : CMD_FPV;
    dsp_run_job(&dsp, cmd, nfft, iq, got, inv_scale, &rep, cmd == CMD_SPEC ? spec_buf : NULL);

    printf("{\"mode\":\"%s\",\"n_samples\":%zu,\"nfft\":%d,\"band_db\":%.4f,\"noise_db\":%.4f,"
           "\"snr_db\":%.4f,\"peak\":%.5f,\"contrast\":%.4f,\"cfo_hz\":%.2f,\"cp_p1\":%.4f,\"dsp_us\":%u",
           mode, got, nfft, rep.band_db, rep.noise_db, rep.snr_db, rep.peak,
           rep.contrast, rep.cfo_hz, rep.cp_p1, rep.dsp_us);
    if (cmd == CMD_SPEC) {
        printf(",\"spec\":[");
        for (int b = 0; b < SPEC_BINS; b++) {
            printf("%s%.6e", b ? "," : "", spec_buf[b]);
        }
        printf("]");
    }
    printf("}\n");

    dsp_ctx_free(&dsp);
    free(iq);
    return 0;
}

/* ---- Pure DSP Benchmark (--bench-dsp, no hardware needed) ---- */
static int run_bench_dsp(int iters) {
    int16_t *iq = NULL;
    if (posix_memalign((void **)&iq, 16, MAX_SAMPLES * 2 * sizeof(int16_t)) != 0) return 1;
    /* Deterministic pseudo-noise + tone */
    uint32_t s = 0x12345678u;
    for (size_t i = 0; i < MAX_SAMPLES * 2; i++) {
        s = s * 1664525u + 1013904223u;
        iq[i] = (int16_t)((int32_t)(s >> 21) - 1024);
    }

    dsp_ctx_t dsp;
    dsp_ctx_init(&dsp, 512);
    uint32_t *ts = (uint32_t *)malloc((size_t)iters * sizeof(uint32_t));
    psnr_rep_t rep;

    printf("%-14s %7s %6s %8s %8s %8s\n", "mode", "ms", "nfft", "med_ms", "p90_ms", "max_ms");
    int fpv_ms[] = {1, 2, 3, 6};
    int nffts[]  = {512, 256};
    for (int nf_i = 0; nf_i < 2; nf_i++) {
        for (int m_i = 0; m_i < 4; m_i++) {
            size_t ns = (size_t)fpv_ms[m_i] * 20000;
            /* warmup */
            dsp_run_job(&dsp, CMD_FPV, nffts[nf_i], iq, ns, 1.0f / 2048.0f, &rep, NULL);
            for (int k = 0; k < iters; k++) {
                dsp_run_job(&dsp, CMD_FPV, nffts[nf_i], iq, ns, 1.0f / 2048.0f, &rep, NULL);
                ts[k] = rep.dsp_us;
            }
            double med, p90, mx;
            summarize_u32(ts, iters, &med, &p90, &mx);
            printf("%-14s %7d %6d %8.3f %8.3f %8.3f\n", "fpv_dsp", fpv_ms[m_i], nffts[nf_i], med / 1e3, p90 / 1e3, mx / 1e3);
        }
    }
    /* Spec 12 ms (512-pt) */
    float tmp_spec[SPEC_BINS];
    dsp_run_job(&dsp, CMD_SPEC, 512, iq, 240000, 1.0f / 2048.0f, &rep, tmp_spec);
    for (int k = 0; k < iters; k++) {
        dsp_run_job(&dsp, CMD_SPEC, 512, iq, 240000, 1.0f / 2048.0f, &rep, tmp_spec);
        ts[k] = rep.dsp_us;
    }
    double med, p90, mx;
    summarize_u32(ts, iters, &med, &p90, &mx);
    printf("%-14s %7d %6d %8.3f %8.3f %8.3f\n", "spec_dsp", 12, 512, med / 1e3, p90 / 1e3, mx / 1e3);

    /* Mavic 12 ms */
    dsp_run_job(&dsp, CMD_MAVIC, 512, iq, 240000, 1.0f / 2048.0f, &rep, NULL);
    for (int k = 0; k < iters; k++) {
        dsp_run_job(&dsp, CMD_MAVIC, 512, iq, 240000, 1.0f / 2048.0f, &rep, NULL);
        ts[k] = rep.dsp_us;
    }
    summarize_u32(ts, iters, &med, &p90, &mx);
    printf("%-14s %7d %6d %8.3f %8.3f %8.3f\n", "mavic_cp_dsp", 12, 0, med / 1e3, p90 / 1e3, mx / 1e3);

    free(ts);
    dsp_ctx_free(&dsp);
    free(iq);
    return 0;
}

/* ---- Local Pluto DMA + DSP Benchmark (--bench) ---- */
static int run_bench_pluto(const char *uri, uint64_t freq_hz, int32_t gain_db, int iters) {
    pluto_rx_t rx;
    if (pluto_rx_open(&rx, uri, freq_hz, gain_db) != 0) return 1;

    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    printf("# Pluto local bench: ncpu=%ld, kbufs=1, RX1-only, fs=20 MS/s, iters=%d, fc=%.1f MHz, gain=%d dB\n",
           ncpu, iters, (double)freq_hz / 1e6, gain_db);

    pin_thread_cpu(0);

    dsp_ctx_t dsp;
    dsp_ctx_init(&dsp, 512);
    uint32_t *cap_ts = (uint32_t *)malloc((size_t)iters * sizeof(uint32_t));
    uint32_t *dsp_ts = (uint32_t *)malloc((size_t)iters * sizeof(uint32_t));
    uint32_t *tot_ts = (uint32_t *)malloc((size_t)iters * sizeof(uint32_t));

    /* Part 1: DMA refill latency for 1, 2, 3, 6, 12 ms */
    printf("\n=== DMA iio_buffer_refill (kbufs=1, RX1 only, 20 MS/s) ===\n");
    printf("%-6s %8s %9s %9s %9s %8s\n", "dur_ms", "samples", "med_ms", "p90_ms", "max_ms", "rate_Hz");
    int durs[] = {1, 2, 3, 6, 12};
    for (int d_i = 0; d_i < 5; d_i++) {
        size_t ns = (size_t)durs[d_i] * 20000;
        if (pluto_rx_config(&rx, 0, -1, ns) != 0) {
            fprintf(stderr, "ERROR: buffer create failed for %zu samples\n", ns);
            continue;
        }
        /* warmup 3 refills */
        for (int w = 0; w < 3; w++) pluto_rx_refill(&rx, NULL);
        for (int k = 0; k < iters; k++) {
            pluto_rx_refill(&rx, &cap_ts[k]);
        }
        double med, p90, mx;
        summarize_u32(cap_ts, iters, &med, &p90, &mx);
        printf("%-6d %8zu %9.3f %9.3f %9.3f %8.1f\n",
               durs[d_i], ns, med / 1e3, p90 / 1e3, mx / 1e3, 1e6 / med);
        fflush(stdout);
    }

    /* Part 2: Sequential DMA + DSP (FPV 512 & 256 for 1,2,3,6 ms; Mavic 12 ms) */
    printf("\n=== Sequential DMA + DSP (single thread on CPU 0) ===\n");
    printf("%-10s %5s %5s %8s %8s %8s %8s %8s %8s\n",
           "mode", "ms", "nfft", "cap_med", "dsp_med", "tot_med", "tot_p90", "tot_max", "rate_Hz");

    struct { uint8_t cmd; const char *name; int ms; int nfft; } cases[] = {
        {CMD_FPV,   "fpv",   1, 256},
        {CMD_FPV,   "fpv",   2, 256},
        {CMD_FPV,   "fpv",   3, 256},
        {CMD_FPV,   "fpv",   6, 256},
        {CMD_FPV,   "fpv",   1, 512},
        {CMD_FPV,   "fpv",   2, 512},
        {CMD_FPV,   "fpv",   3, 512},
        {CMD_FPV,   "fpv",   6, 512},
        {CMD_FPV,   "fpv",   1, 1024},
        {CMD_FPV,   "fpv",   2, 1024},
        {CMD_FPV,   "fpv",   3, 1024},
        {CMD_FPV,   "fpv",   6, 1024},
        {CMD_MAVIC, "mavic", 12, 0},
    };
    int n_cases = (int)(sizeof(cases) / sizeof(cases[0]));
    psnr_rep_t rep;
    for (int c = 0; c < n_cases; c++) {
        size_t ns = (size_t)cases[c].ms * 20000;
        if (pluto_rx_config(&rx, 0, -1, ns) != 0) continue;
        for (int w = 0; w < 3; w++) pluto_rx_refill(&rx, NULL);
        for (int k = 0; k < iters; k++) {
            uint64_t t0 = now_us();
            pluto_rx_refill(&rx, &cap_ts[k]);
            const int16_t *iq = (const int16_t *)rx.api.buffer_start(rx.buf);
            dsp_run_job(&dsp, cases[c].cmd, cases[c].nfft, iq, ns, 1.0f / 2048.0f, &rep, NULL);
            dsp_ts[k] = rep.dsp_us;
            tot_ts[k] = (uint32_t)(now_us() - t0);
        }
        double cmed, cp90, cmx, dmed, dp90, dmx, tmed, tp90, tmx;
        summarize_u32(cap_ts, iters, &cmed, &cp90, &cmx);
        summarize_u32(dsp_ts, iters, &dmed, &dp90, &dmx);
        summarize_u32(tot_ts, iters, &tmed, &tp90, &tmx);
        printf("%-10s %5d %5d %8.3f %8.3f %8.3f %8.3f %8.3f %8.1f\n",
               cases[c].name, cases[c].ms, cases[c].nfft,
               cmed / 1e3, dmed / 1e3, tmed / 1e3, tp90 / 1e3, tmx / 1e3, 1e6 / tmed);
        fflush(stdout);
    }

    /* Part 3: 2-Thread Pipelined DMA (CPU 0) + DSP (CPU 1) */
    if (ncpu >= 2) {
        printf("\n=== 2-Thread Pipelined DMA (CPU 0) + NEON DSP (CPU 1) ===\n");
        printf("%-10s %5s %5s %10s %10s %10s %8s\n",
               "mode", "ms", "nfft", "wall_ms/c", "cap_med", "dsp_med", "rate_Hz");

        pipeline_t pl;
        if (pipeline_start(&pl, -1, 512) == 0) {
            for (int c = 0; c < n_cases; c++) {
                size_t ns = (size_t)cases[c].ms * 20000;
                if (pluto_rx_config(&rx, 0, -1, ns) != 0) continue;
                for (int w = 0; w < 3; w++) pluto_rx_refill(&rx, NULL);

                pl.dsp_us_log  = dsp_ts;
                pl.dsp_log_idx = 0;
                pl.dsp_log_cap = iters;

                psnr_req_t req;
                memset(&req, 0, sizeof(req));
                req.cmd  = cases[c].cmd;
                req.nfft = (uint16_t)cases[c].nfft;

                uint64_t t_start = now_us();
                for (int k = 0; k < iters; k++) {
                    pluto_rx_refill(&rx, &cap_ts[k]);
                    const int16_t *iq = (const int16_t *)rx.api.buffer_start(rx.buf);
                    pipeline_submit(&pl, &req, iq, ns, cap_ts[k], 0, NULL, 0, false);
                }
                pipeline_drain(&pl);
                uint64_t t_end = now_us();

                double wall_ms = (double)(t_end - t_start) / 1e3 / (double)iters;
                double cmed, cp90, cmx, dmed, dp90, dmx;
                summarize_u32(cap_ts, iters, &cmed, &cp90, &cmx);
                summarize_u32(dsp_ts, pl.dsp_log_idx, &dmed, &dp90, &dmx);
                printf("%-10s %5d %5d %10.3f %10.3f %10.3f %8.1f\n",
                       cases[c].name, cases[c].ms, cases[c].nfft,
                       wall_ms, cmed / 1e3, dmed / 1e3, 1000.0 / wall_ms);
                fflush(stdout);
            }
            pipeline_stop(&pl);
        }
    } else {
        printf("\n# Skipping 2-thread pipelined bench (only %ld CPU online)\n", ncpu);
    }

    free(cap_ts);
    free(dsp_ts);
    free(tot_ts);
    dsp_ctx_free(&dsp);
    pluto_rx_close(&rx);
    return 0;
}

/* ---- UDP Server Mode ---- */
static volatile sig_atomic_t g_stop = 0;
static void on_sig(int sig) { (void)sig; g_stop = 1; }

static int run_udp_server(const char *uri, int port, int default_nfft, uint64_t init_freq_hz,
                          int32_t init_gain_db, bool use_pipe) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    pluto_rx_t rx;
    if (pluto_rx_open(&rx, uri, init_freq_hz, init_gain_db) != 0) return 1;

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        pluto_rx_close(&rx);
        return 1;
    }
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct timeval tv = { .tv_sec = 0, .tv_usec = 250000 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind");
        close(fd);
        pluto_rx_close(&rx);
        return 1;
    }

    pin_thread_cpu(0);
    dsp_ctx_t seq_dsp;
    pipeline_t pl;
    if (use_pipe) {
        if (pipeline_start(&pl, fd, default_nfft) != 0) {
            fprintf(stderr, "ERROR: pipeline_start failed\n");
            close(fd);
            pluto_rx_close(&rx);
            return 1;
        }
    } else {
        dsp_ctx_init(&seq_dsp, default_nfft);
    }

    fprintf(stderr, "pluto_snr UDP server listening on :%d (%s, default_nfft=%d, ncpu=%ld)\n",
            port, use_pipe ? "pipelined" : "sequential", default_nfft, sysconf(_SC_NPROCESSORS_ONLN));

    while (!g_stop) {
        psnr_req_t req;
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);
        ssize_t n = recvfrom(fd, &req, sizeof(req), 0, (struct sockaddr *)&peer, &peer_len);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            perror("recvfrom");
            break;
        }
        if ((size_t)n < sizeof(req) || req.magic != PSNR_MAGIC) continue;

        uint8_t base_cmd = req.cmd & 0x7F;
        bool want_dma_ack = (req.cmd & CMD_FLAG_DMA_ACK) != 0;

        if (base_cmd == CMD_PING || base_cmd == CMD_SET_ONLY) {
            int16_t st = 0;
            if (base_cmd == CMD_SET_ONLY) {
                int rc = pluto_rx_config(&rx, req.freq_hz, req.gain_db, req.n_samples);
                if (rc < 0) st = (int16_t)rc;
            }
            psnr_rep_t rep;
            memset(&rep, 0, sizeof(rep));
            rep.magic  = PSNR_MAGIC;
            rep.seq    = req.seq;
            rep.cmd    = base_cmd;
            rep.ant_id = req.ant_id;
            rep.status = st;
            (void)sendto(fd, &rep, sizeof(rep), 0, (struct sockaddr *)&peer, peer_len);
            continue;
        }

        size_t ns = req.n_samples;
        if (ns == 0) ns = (base_cmd == CMD_MAVIC || base_cmd == CMD_SPEC) ? 240000 : 40000;
        if (ns > MAX_SAMPLES) ns = MAX_SAMPLES;

        uint32_t cap_us = 0;
        int16_t status = 0;
        int rc = pluto_rx_config(&rx, req.freq_hz, req.gain_db, ns);
        if (rc < 0) {
            status = (int16_t)rc;
        } else {
            ssize_t nb = pluto_rx_refill(&rx, &cap_us);
            if (nb < 0) status = (int16_t)nb;
        }

        /* Immediately notify client that DMA is complete so it can flip the RF switch safely */
        if (want_dma_ack) {
            psnr_rep_t ack;
            memset(&ack, 0, sizeof(ack));
            ack.magic  = PSNR_MAGIC;
            ack.seq    = req.seq;
            ack.cmd    = CMD_DMA_DONE;
            ack.ant_id = req.ant_id;
            ack.status = status;
            ack.cap_us = cap_us;
            (void)sendto(fd, &ack, sizeof(ack), 0, (struct sockaddr *)&peer, peer_len);
        }

        const int16_t *iq = (status == 0) ? (const int16_t *)rx.api.buffer_start(rx.buf) : NULL;

        if (use_pipe) {
            pipeline_submit(&pl, &req, iq, ns, cap_us, status, &peer, peer_len, true);
        } else {
            psnr_spec_rep_t srep;
            memset(&srep, 0, sizeof(srep));
            srep.hdr.magic  = PSNR_MAGIC;
            srep.hdr.seq    = req.seq;
            srep.hdr.cmd    = base_cmd;
            srep.hdr.ant_id = req.ant_id;
            srep.hdr.status = status;
            srep.hdr.cap_us = cap_us;
            if (status == 0) {
                int nfft = req.nfft ? (int)req.nfft : default_nfft;
                float spec_buf[SPEC_BINS];
                psnr_rep_t hdr = srep.hdr;
                dsp_run_job(&seq_dsp, base_cmd, nfft, iq, ns, 1.0f / 2048.0f, &hdr,
                            base_cmd == CMD_SPEC ? spec_buf : NULL);
                srep.hdr = hdr;
                if (base_cmd == CMD_SPEC) memcpy(srep.spec, spec_buf, sizeof(spec_buf));
            }
            size_t pkt_len = (base_cmd == CMD_SPEC) ? sizeof(srep) : sizeof(srep.hdr);
            (void)sendto(fd, &srep, pkt_len, 0, (struct sockaddr *)&peer, peer_len);
        }
    }

    if (use_pipe) {
        pipeline_drain(&pl);
        pipeline_stop(&pl);
    } else {
        dsp_ctx_free(&seq_dsp);
    }
    close(fd);
    pluto_rx_close(&rx);
    return 0;
}

static void usage(const char *prog) {
    fprintf(stderr,
        "Usage: %s [options]\n"
        "  UDP server mode (default):\n"
        "    --port PORT          UDP port (default 5800)\n"
        "    --uri URI            libiio URI (default local:)\n"
        "    --fc MHZ             Initial RX LO MHz (default 5806.0)\n"
        "    --gain DB            Initial RX1 manual gain dB (default 50)\n"
        "    --nfft N             Default FFT size 64..4096 (default 512)\n"
        "    --seq                Sequential single-thread server\n"
        "    --pipe               2-thread pipelined server (Core 0 DMA, Core 1 DSP)\n"
        "  Benchmark modes:\n"
        "    --bench              Run live Pluto DMA + DSP + pipelined benchmarks\n"
        "    --bench-dsp          Run pure CPU DSP benchmark (no Pluto needed)\n"
        "    --iters N            Iterations per bench case (default 50)\n"
        "  Offline verification mode:\n"
        "    --test-raw PATH|-    Read raw int16 I/Q (or --cs8 for int8) and print JSON\n"
        "    --mode fpv|fpv_off|fpv_off_neg|spec|mavic  DSP mode for --test-raw (default fpv)\n"
        "    --nsamp N            Sample count for --test-raw (default up to 400000)\n"
        "    --offset N           Sample offset for --test-raw (default 0)\n"
        "    --cs8                Input is interleaved int8 I/Q (HackRF .cs8)\n",
        prog);
}

#ifdef PSNR_SHARED_LIB
/* Direct C ABI bridge for offline simulator / tests (calls exact dsp_run_job). */
static dsp_ctx_t g_lib_dsp;
static bool g_lib_inited = false;

int psnr_lib_run(uint8_t cmd, int nfft, const int16_t *iq, int n_samples,
                 float inv_scale, float *out_8, float *spec_72) {
    if (!iq || n_samples <= 0 || n_samples > MAX_SAMPLES || !out_8) return -1;
    if (!g_lib_inited) {
        dsp_ctx_init(&g_lib_dsp, is_valid_nfft(nfft) ? nfft : 512);
        g_lib_inited = true;
    }
    psnr_rep_t rep;
    memset(&rep, 0, sizeof(rep));
    uint8_t base = cmd & 0x7F;
    dsp_run_job(&g_lib_dsp, base, nfft, iq, (size_t)n_samples, inv_scale, &rep,
                base == CMD_SPEC ? spec_72 : NULL);
    out_8[0] = rep.band_db;
    out_8[1] = rep.noise_db;
    out_8[2] = rep.snr_db;
    out_8[3] = rep.peak;
    out_8[4] = rep.contrast;
    out_8[5] = rep.cfo_hz;
    out_8[6] = rep.cp_p1;
    out_8[7] = (float)rep.dsp_us;
    return 0;
}
#else
int main(int argc, char **argv) {
    int port = 5800;
    const char *uri = NULL;
    double fc_mhz = 5806.0;
    int32_t gain_db = 50;
    int nfft = 512;
    bool use_pipe = (sysconf(_SC_NPROCESSORS_ONLN) >= 2);
    bool do_bench = false;
    bool do_bench_dsp = false;
    int iters = 50;
    const char *test_raw = NULL;
    const char *mode = "fpv";
    size_t nsamp = 0;
    size_t offset = 0;
    bool is_cs8 = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--uri") == 0 && i + 1 < argc) uri = argv[++i];
        else if (strcmp(argv[i], "--fc") == 0 && i + 1 < argc) fc_mhz = atof(argv[++i]);
        else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) gain_db = atoi(argv[++i]);
        else if (strcmp(argv[i], "--nfft") == 0 && i + 1 < argc) nfft = atoi(argv[++i]);
        else if (strcmp(argv[i], "--seq") == 0) use_pipe = false;
        else if (strcmp(argv[i], "--pipe") == 0) use_pipe = true;
        else if (strcmp(argv[i], "--bench") == 0) do_bench = true;
        else if (strcmp(argv[i], "--bench-dsp") == 0) do_bench_dsp = true;
        else if (strcmp(argv[i], "--iters") == 0 && i + 1 < argc) iters = atoi(argv[++i]);
        else if (strcmp(argv[i], "--test-raw") == 0 && i + 1 < argc) test_raw = argv[++i];
        else if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) mode = argv[++i];
        else if (strcmp(argv[i], "--nsamp") == 0 && i + 1 < argc) nsamp = (size_t)strtoull(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--offset") == 0 && i + 1 < argc) offset = (size_t)strtoull(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "--cs8") == 0) is_cs8 = true;
        else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) { usage(argv[0]); return 0; }
        else { fprintf(stderr, "Unknown arg: %s\n", argv[i]); usage(argv[0]); return 1; }
    }

    if (!is_valid_nfft(nfft)) {
        fprintf(stderr, "ERROR: invalid --nfft %d (must be power of 2 in 64..4096)\n", nfft);
        return 1;
    }

    if (test_raw) {
        return run_test_raw(test_raw, mode, nfft, nsamp, offset, is_cs8);
    }
    if (do_bench_dsp) {
        return run_bench_dsp(iters);
    }
    if (do_bench) {
        return run_bench_pluto(uri, (uint64_t)llround(fc_mhz * 1e6), gain_db, iters);
    }
    return run_udp_server(uri, port, nfft, (uint64_t)llround(fc_mhz * 1e6), gain_db, use_pipe);
}
#endif
