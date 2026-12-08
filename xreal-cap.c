/*
 * xreal-cap - Capture DP screenshot, XREAL Eye camera photo (RGB PPM), or play audio beep
 * on XREAL One Pro (aarch64, glibc 2.25).
 *
 * Usage:
 *   xreal-cap screen <out.ppm>   capture active app frame or live DP video frame (960x540 RGB)
 *   xreal-cap photo  <out.ppm>   capture XREAL Eye IMX681 camera frame (672x504 RGB)
 *   xreal-cap beep   <start|send|err>
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline uint8_t clamp8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v); }

static inline void yuv_to_rgb(int y, int u, int v, uint8_t *r, uint8_t *g, uint8_t *b) {
    int c = y - 16;
    int d = u - 128;
    int e = v - 128;
    *r = clamp8((298 * c + 409 * e + 128) >> 8);
    *g = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
    *b = clamp8((298 * c + 516 * d + 128) >> 8);
}

/* Camera (IMX681 ISP) output is full-range BT.601 (JFIF), unlike the DP screen path */
static inline void yuv_to_rgb_full(int y, int u, int v, uint8_t *r, uint8_t *g, uint8_t *b) {
    int d = u - 128, e = v - 128;
    *r = clamp8((256 * y + 359 * e + 128) >> 8);
    *g = clamp8((256 * y - 88 * d - 183 * e + 128) >> 8);
    *b = clamp8((256 * y + 454 * d + 128) >> 8);
}

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

static int save_rgb_jpeg(const char *path, const uint8_t *rgb, int w, int h, int quality) {
    return stbi_write_jpg(path, w, h, 3, rgb, quality) ? 0 : -1;
}

static double mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1e6;
}

/* ---- Fast path: firmware libjpeg-turbo 3.0.3 (NEON) straight from the I420 planes ----
 * There is no hardware JPEG encoder on this firmware (no venc block in the kernel, see
 * frameprobe/xreal_live_video_report.md), so this is the fastest encoder available: no RGB
 * conversion, SIMD DCT/Huffman. 'limited' = 16..235 video range (DP screen): expanded to the
 * full JFIF range through LUTs first; camera frames are already full range. */
typedef void *tjhandle_t;
#define TJINIT_COMPRESS_ 0
#define TJPARAM_QUALITY_ 3
#define TJPARAM_SUBSAMP_ 4
#define TJSAMP_420_      2
static struct {
    int tried;
    tjhandle_t (*init)(int);
    int (*set)(tjhandle_t, int, int);
    int (*planes)(tjhandle_t, const unsigned char *const *, int, const int *, int, unsigned char **, size_t *);
    void (*tfree)(void *);
    void (*destroy)(tjhandle_t);
    char *(*err)(tjhandle_t);
} g_tj;

static int tj_load(void) {
    if (g_tj.tried) return g_tj.planes ? 0 : -1;
    g_tj.tried = 1;
    void *lib = dlopen("libturbojpeg.so.0", RTLD_NOW);
    if (!lib) lib = dlopen("/lib/libturbojpeg.so", RTLD_NOW);
    if (!lib) lib = dlopen("/usr/lib/libturbojpeg.so", RTLD_NOW);
    if (!lib) return -1;
    g_tj.init    = (tjhandle_t (*)(int))dlsym(lib, "tj3Init");
    g_tj.set     = (int (*)(tjhandle_t, int, int))dlsym(lib, "tj3Set");
    g_tj.tfree   = (void (*)(void *))dlsym(lib, "tj3Free");
    g_tj.destroy = (void (*)(tjhandle_t))dlsym(lib, "tj3Destroy");
    g_tj.err     = (char *(*)(tjhandle_t))dlsym(lib, "tj3GetErrorStr");
    g_tj.planes  = (int (*)(tjhandle_t, const unsigned char *const *, int, const int *, int, unsigned char **, size_t *))
                   dlsym(lib, "tj3CompressFromYUVPlanes8");
    if (!g_tj.init || !g_tj.set || !g_tj.tfree || !g_tj.destroy || !g_tj.planes) { g_tj.planes = NULL; return -1; }
    return 0;
}

static int tj_save_i420(const char *path, const uint8_t *y, const uint8_t *u, const uint8_t *v,
                        int w, int h, int sy, int sc, int limited, int quality) {
    if (tj_load() != 0) return -1;
    double t0 = mono_ms();
    int cw = (w + 1) / 2, ch = (h + 1) / 2;
    uint8_t *ex = NULL;
    const unsigned char *pl[3] = { y, u, v };
    int st[3] = { sy, sc, sc };
    if (limited) {
        uint8_t ly[256], lc[256];
        for (int i = 0; i < 256; i++) {
            int a = ((i - 16) * 255 + 109) / 219;
            int b = ((i - 128) * 255 + (i >= 128 ? 112 : -112)) / 224 + 128;
            ly[i] = clamp8(a);
            lc[i] = clamp8(b);
        }
        ex = (uint8_t *)malloc((size_t)w * h + 2 * (size_t)cw * ch);
        if (!ex) return -1;
        uint8_t *dy = ex, *du = ex + (size_t)w * h, *dv = du + (size_t)cw * ch;
        for (int j = 0; j < h; j++) {
            const uint8_t *s = y + (size_t)j * sy; uint8_t *d = dy + (size_t)j * w;
            for (int i = 0; i < w; i++) d[i] = ly[s[i]];
        }
        for (int j = 0; j < ch; j++) {
            const uint8_t *su = u + (size_t)j * sc, *sv = v + (size_t)j * sc;
            uint8_t *eu = du + (size_t)j * cw, *ev = dv + (size_t)j * cw;
            for (int i = 0; i < cw; i++) { eu[i] = lc[su[i]]; ev[i] = lc[sv[i]]; }
        }
        pl[0] = dy; pl[1] = du; pl[2] = dv;
        st[0] = w; st[1] = cw; st[2] = cw;
    }
    double t1 = mono_ms();
    tjhandle_t hd = g_tj.init(TJINIT_COMPRESS_);
    int rc = -1;
    if (hd && g_tj.set(hd, TJPARAM_QUALITY_, quality) == 0 && g_tj.set(hd, TJPARAM_SUBSAMP_, TJSAMP_420_) == 0) {
        unsigned char *jpg = NULL;
        size_t jsz = 0;
        if (g_tj.planes(hd, pl, w, st, h, &jpg, &jsz) == 0 && jpg && jsz > 0) {
            FILE *f = fopen(path, "wb");
            if (f) {
                rc = (fwrite(jpg, 1, jsz, f) == jsz) ? 0 : -1;
                if (fclose(f) != 0) rc = -1;
            }
            fprintf(stderr, "[xreal-cap] turbojpeg %dx%d Q%d %zu B: range %.0f ms, encode+write %.0f ms\n",
                    w, h, quality, jsz, t1 - t0, mono_ms() - t1);
        } else {
            fprintf(stderr, "[xreal-cap] turbojpeg failed: %s\n", g_tj.err ? g_tj.err(hd) : "?");
        }
        if (jpg) g_tj.tfree(jpg);
    }
    if (hd) g_tj.destroy(hd);
    free(ex);
    return rc;
}

static int save_yuv420_jpeg(const char *path, const uint8_t *y, const uint8_t *u, const uint8_t *v,
                            int w, int h, int sy, int sc, int quality) {
    /* DP screen frames: limited range */
    if (tj_save_i420(path, y, u, v, w, h, sy, sc, 1, quality) == 0) return 0;
    double t0 = mono_ms();
    uint8_t *rgb = (uint8_t *)malloc((size_t)w * (size_t)h * 3);
    if (!rgb) return -1;
    for (int j = 0; j < h; j++) {
        const uint8_t *ry = y + (size_t)j * (size_t)sy;
        const uint8_t *ru = u + (size_t)(j >> 1) * (size_t)sc;
        const uint8_t *rv = v + (size_t)(j >> 1) * (size_t)sc;
        uint8_t *dst = rgb + (size_t)j * (size_t)w * 3;
        for (int i = 0; i < w; i++) {
            int cx = i >> 1;
            yuv_to_rgb(ry[i], ru[cx], rv[cx], &dst[i * 3 + 0], &dst[i * 3 + 1], &dst[i * 3 + 2]);
        }
    }
    int rc = save_rgb_jpeg(path, rgb, w, h, quality);
    free(rgb);
    fprintf(stderr, "[xreal-cap] stb fallback %dx%d: %.0f ms\n", w, h, mono_ms() - t0);
    return rc;
}

static int ends_with_jpg(const char *p) {
    size_t l = strlen(p);
    return (l >= 4 && strcmp(p + l - 4, ".jpg") == 0);
}

static int write_ppm(const char *path, const uint8_t *rgb, int w, int h) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    fprintf(f, "P6\n%d %d\n255\n", w, h);
    fwrite(rgb, 1, (size_t)w * h * 3, f);
    fclose(f);
    return 0;
}

/* ==================== 1. Audio Beep via libaudio.so ==================== */
static int do_beep(const char *kind) {
    int sr = 48000;
    int nsamples = (strcmp(kind, "send") == 0) ? (sr * 22 / 100) : (sr * 13 / 100);
    /* Prefer xreal_audiod mixer (/tmp/xreal-audiod-mix.sock, stereo s32le 48 kHz) */
    int mfd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (mfd >= 0) {
        struct sockaddr_un addr;
        memset(&addr, 0, sizeof(addr));
        addr.sun_family = AF_UNIX;
        strncpy(addr.sun_path, "/tmp/xreal-audiod-mix.sock", sizeof(addr.sun_path) - 1);
        if (connect(mfd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
            int32_t *st = (int32_t *)calloc((size_t)nsamples * 2, sizeof(int32_t));
            for (int i = 0; i < nsamples; i++) {
                double t = (double)i / sr;
                double freq = 880.0, amp = 0.25;
                if (strcmp(kind, "err") == 0) freq = 320.0;
                else if (strcmp(kind, "send") == 0) {
                    if (t < 0.08) freq = 660.0;
                    else if (t < 0.12) amp = 0.0;
                    else freq = 990.0;
                }
                double env = 1.0;
                if (i < 384) env = (double)i / 384.0;
                if (nsamples - 1 - i < 384) env = (double)(nsamples - 1 - i) / 384.0;
                int32_t s = (int32_t)(sin(2.0 * M_PI * freq * t) * amp * env * 2147483000.0);
                st[i * 2 + 0] = s;
                st[i * 2 + 1] = s;
            }
            const uint8_t *p = (const uint8_t *)st;
            size_t left = (size_t)nsamples * 8u;
            while (left > 0) {
                ssize_t w = write(mfd, p, left);
                if (w <= 0) break;
                p += w; left -= (size_t)w;
            }
            free(st);
            close(mfd);
            return 0;
        }
        close(mfd);
    }

    const char *tmp = "/tmp/xreal_assist_beep.wav";
    FILE *f = fopen(tmp, "wb");
    if (!f) return 1;
    uint32_t data_bytes = (uint32_t)nsamples * 2u;
    uint32_t riff_size = 36u + data_bytes;
    uint16_t fmt = 1, ch = 1, bits = 16, align = 2;
    uint32_t br = (uint32_t)sr * align, fmt_sz = 16;
    fwrite("RIFF", 1, 4, f); fwrite(&riff_size, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt_sz, 4, 1, f);
    fwrite(&fmt, 2, 1, f); fwrite(&ch, 2, 1, f);
    fwrite(&sr, 4, 1, f); fwrite(&br, 4, 1, f);
    fwrite(&align, 2, 1, f); fwrite(&bits, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&data_bytes, 4, 1, f);

    int16_t *pcm = (int16_t *)calloc((size_t)nsamples, sizeof(int16_t));
    for (int i = 0; i < nsamples; i++) {
        double t = (double)i / sr;
        double freq = 880.0, amp = 0.25;
        if (strcmp(kind, "err") == 0) {
            freq = 320.0;
        } else if (strcmp(kind, "send") == 0) {
            if (t < 0.08) freq = 660.0;
            else if (t < 0.12) amp = 0.0;
            else freq = 990.0;
        }
        /* Smooth fade-in/out 8ms to avoid clicks */
        double env = 1.0;
        if (i < 384) env = (double)i / 384.0;
        if (nsamples - 1 - i < 384) env = (double)(nsamples - 1 - i) / 384.0;
        pcm[i] = (int16_t)(sin(2.0 * M_PI * freq * t) * amp * env * 32767.0);
    }
    fwrite(pcm, 2, (size_t)nsamples, f);
    free(pcm);
    fclose(f);

    void *lib = dlopen("libaudio.so", RTLD_LAZY);
    if (!lib) lib = dlopen("/usr/lib/libaudio.so", RTLD_LAZY);
    if (!lib) { unlink(tmp); return 1; }
    int (*play_wav)(const char *) = (int (*)(const char *))dlsym(lib, "NRAudioPlayWavFile");
    if (play_wav) {
        play_wav(tmp);
        struct timespec ts = { 0, (long)((nsamples * 1000L / sr + 80) * 1000000L) };
        nanosleep(&ts, NULL);
    }
    unlink(tmp);
    dlclose(lib);
    return 0;
}

/* ==================== 2. Screen Capture (Compositor / DP) ==================== */
struct xreal_frame_shm {
    uint32_t magic;
    volatile uint32_t seq;
    volatile int32_t pid;
    volatile uint32_t active;
    volatile uint32_t w, h, stride_y, stride_c;
    volatile uint32_t pa_y, pa_u, pa_v, frame;
    volatile uint32_t fmt;
};

static int try_capture_shm(const char *shm_path, const char *label, const char *out_path) {
    int fd = open(shm_path, O_RDONLY);
    if (fd < 0) return -1;
    struct xreal_frame_shm *sh = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (sh == MAP_FAILED) return -1;

    uint32_t w = 0, h = 0, sy = 0, sc = 0, pay = 0, pau = 0, pav = 0, active = 0;
    int32_t pid = 0;
    int ok = 0;
    for (int tries = 0; tries < 8; tries++) {
        uint32_t s1 = sh->seq;
        __sync_synchronize();
        if (s1 & 1u) { usleep(500); continue; }
        uint32_t magic = sh->magic;
        pid = sh->pid;
        active = sh->active;
        w = sh->w; h = sh->h; sy = sh->stride_y; sc = sh->stride_c;
        pay = sh->pa_y; pau = sh->pa_u; pav = sh->pa_v;
        __sync_synchronize();
        if (sh->seq == s1 && magic == 0x31465258u && active && pid > 0 && kill(pid, 0) == 0) {
            ok = 1;
            break;
        }
        if (magic != 0x31465258u || !active || pid <= 0 || kill(pid, 0) != 0) break;
    }
    munmap(sh, 4096);
    if (!ok || w < 64 || h < 64 || w > 3840 || h > 2160 || !pay) return -1;
    if (sy < w) sy = w;
    if (sc < w / 2) sc = sy / 2;

    void *msys = dlopen("/usr/lib/libmpi_sys.so", RTLD_NOW | RTLD_GLOBAL);
    if (!msys) return -1;
    void *(*mmap_fn)(uint64_t, uint32_t) = dlsym(msys, "AR_MPI_SYS_Mmap");
    int (*munmap_fn)(void *, uint32_t) = dlsym(msys, "AR_MPI_SYS_Munmap");
    if (!mmap_fn || !munmap_fn) return -1;

    uint32_t ysz = sy * h, csz = sc * (h / 2);
    const uint8_t *vy = mmap_fn(pay, ysz);
    const uint8_t *vu = pau ? mmap_fn(pau, csz) : NULL;
    const uint8_t *vv = pav ? mmap_fn(pav, csz) : NULL;
    if (!vy) return -1;

    int rc = -1;
    if (vu && vv && ends_with_jpg(out_path)) {
        rc = save_yuv420_jpeg(out_path, vy, vu, vv, (int)w, (int)h, (int)sy, (int)sc, 90);
        if (rc == 0) {
            fprintf(stderr, "[xreal-cap] %s JPEG Q90 %ux%u -> %s\n", label, w, h, out_path);
        }
    }
    if (rc != 0) {
        int ow = (int)w / 2, oh = (int)h / 2;
        uint8_t *rgb = (uint8_t *)malloc((size_t)ow * oh * 3);
        for (int j = 0; j < oh; j++) {
            for (int i = 0; i < ow; i++) {
                int yv = vy[(size_t)(j * 2) * sy + (i * 2)];
                int uv = vu ? vu[(size_t)j * sc + i] : 128;
                int vv_ = vv ? vv[(size_t)j * sc + i] : 128;
                uint8_t *dst = rgb + ((size_t)j * ow + i) * 3;
                yuv_to_rgb(yv, uv, vv_, &dst[0], &dst[1], &dst[2]);
            }
        }
        rc = write_ppm(out_path, rgb, ow, oh);
        free(rgb);
        fprintf(stderr, "[xreal-cap] %s PPM %ux%u -> %dx%d %s\n", label, w, h, ow, oh, out_path);
    }
    munmap_fn((void *)vy, ysz);
    if (vu) munmap_fn((void *)vu, csz);
    if (vv) munmap_fn((void *)vv, csz);
    return rc;
}

static uint32_t r32(const uint8_t *b, int o) { uint32_t v; memcpy(&v, b + o, 4); return v; }
static uint64_t r64(const uint8_t *b, int o) { uint64_t v; memcpy(&v, b + o, 8); return v; }

static int capture_dp(const char *out_path) {
    alarm(3); /* never hang if no DP signal or dpgdc holds exclusive stream */
    if (try_capture_shm("/dev/shm/xreal_frame", "compositor", out_path) == 0) return 0;
    if (try_capture_shm("/dev/shm/xreal_dp_frame", "dpgdc-dp", out_path) == 0) return 0;

    void *lib = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) { fprintf(stderr, "[xreal-cap] dlopen libdisplayservice failed\n"); return 1; }
    int (*get_f)(void *, int) = dlsym(lib, "NRDpGetFrame");
    int (*rel_f)(void *)      = dlsym(lib, "NRDpReleaseFrame");
    if (!get_f || !rel_f) return 1;

    uint8_t *base = (uint8_t *)get_f - 0x7928;
    if (r32(base + 0x7928, 0) != 0xa9be7bfd || r32(base + 0x5d08, 0) != 0xd10803ff) {
        fprintf(stderr, "[xreal-cap] unexpected libdisplayservice build\n");
        return 2;
    }
    uint8_t *ctx = **(uint8_t ***)(base + 0x30fd8);
    if (!ctx || !*(void **)(ctx + 0xcb8)) return 3;
    *(uint32_t *)(ctx + 0x1180) = 1;
    *(void **)(ctx + 0x1590) = base + 0x5d08;

    static uint8_t f[1024] __attribute__((aligned(16)));
    memset(f, 0, sizeof(f));
    if (get_f(f, 250) != 0) {
        fprintf(stderr, "[xreal-cap] NRDpGetFrame timeout (no active DP signal?)\n");
        _exit(4);
    }

    const uint8_t *vy = (const uint8_t *)r64(f, 0x10);
    const uint8_t *vu = (const uint8_t *)r64(f, 0x18);
    const uint8_t *vv = (const uint8_t *)r64(f, 0x20);
    uint32_t fmt = r32(f, 0x00);
    uint32_t w = r32(f, 0x04), h = r32(f, 0x08);
    uint32_t sy = r32(f, 0x70), su = r32(f, 0x74), sv = r32(f, 0x78);
    fprintf(stderr, "[xreal-cap] NRDpGetFrame fmt=%u w=%u h=%u sy=%u su=%u sv=%u paY=%llx paU=%llx paV=%llx\n",
            fmt, w, h, sy, su, sv, (unsigned long long)r64(f, 0x28), (unsigned long long)r64(f, 0x30), (unsigned long long)r64(f, 0x38));
    if (w < 320 || w > 3840 || h < 200 || h > 2160) { w = 1920; h = 1080; }
    if (sy < w || sy > 8192) sy = w;
    uint32_t sc = (su >= w / 2 && su <= 8192) ? su : (sy / 2);

    int rc = 1;
    if (vy && vy != (const uint8_t *)-1) {
        int has_uv = (vu && vu != (const uint8_t *)-1 && vv && vv != (const uint8_t *)-1);
        if (has_uv && ends_with_jpg(out_path)) {
            rc = save_yuv420_jpeg(out_path, vy, vu, vv, (int)w, (int)h, (int)sy, (int)sc, 90);
            if (rc == 0) {
                fprintf(stderr, "[xreal-cap] DP JPEG Q90 %ux%u -> %s\n", w, h, out_path);
            }
        }
        if (rc != 0) {
            int ow = (int)w / 2, oh = (int)h / 2;
            uint8_t *rgb = (uint8_t *)malloc((size_t)ow * oh * 3);
            for (int j = 0; j < oh; j++) {
                for (int i = 0; i < ow; i++) {
                    int yv = vy[(size_t)(j * 2) * sy + (i * 2)];
                    int uv = has_uv ? vu[(size_t)j * sc + i] : 128;
                    int vv_ = has_uv ? vv[(size_t)j * sc + i] : 128;
                    uint8_t *dst = rgb + ((size_t)j * ow + i) * 3;
                    yuv_to_rgb(yv, uv, vv_, &dst[0], &dst[1], &dst[2]);
                }
            }
            rc = write_ppm(out_path, rgb, ow, oh);
            free(rgb);
            fprintf(stderr, "[xreal-cap] DP frame %ux%u -> %dx%d %s\n", w, h, ow, oh, out_path);
        }
    }
    rel_f(f);
    _exit(rc == 0 ? 0 : 1);
}

/* ==================== 3. Camera Photo (IMX681 res 9, 2016x1512) ==================== */
typedef struct {
    void     *vir_addr;
    uint32_t  data_size;
    uint32_t  width;
    uint32_t  height;
    uint32_t  stride;
    uint64_t  timestamp;
    uint32_t  exp_ns;
    uint32_t  reserved;
    uint32_t  gain;
    uint32_t  frame_id;
} als_rgb_frame_t;

static int (*g_rel_cam)(void *) = NULL;
static volatile int g_cam_done = 0;
static int g_cam_frames = 0;
static const char *g_cam_out = NULL;
static int g_cam_rc = 1;

static void on_cam_frame(const als_rgb_frame_t *info, uint32_t a1, uint64_t phy,
                         int flag, const void *ext_p, void *handle) {
    (void)a1; (void)phy; (void)flag;
    const uint32_t *ext = (const uint32_t *)ext_p;
    if (!g_cam_done && info && info->vir_addr) {
        if (++g_cam_frames >= 6 && (!ext || ext[6] == 0)) {
            uint32_t w = info->width, h = info->height;
            uint32_t st = (ext && ext[15] >= w && ext[15] <= 8192) ? ext[15] : w;
            const uint8_t *y = (const uint8_t *)info->vir_addr;
            /* res 9 is planar 4:2:0 with non-contiguous planes (measured on raw dumps):
             * U at Y_end + 8448, V at Y_end + 779008, chroma stride 1008. See xreal-als. */
            uint32_t cs = (ext && ext[16] >= w / 2 && ext[16] <= 4096) ? ext[16] : (st / 2);
            size_t y_end = (size_t)st * h;
            size_t u_off = y_end, v_off = y_end + (size_t)cs * (h / 2);
            if (w == 2016 && h == 1512 && st == 2016 && cs == 1008) { u_off = y_end + 8448; v_off = y_end + 779008; }
            int has_uv = (info->data_size >= v_off + (size_t)cs * (h / 2));
            const uint8_t *u = has_uv ? (y + u_off) : NULL;
            const uint8_t *v = has_uv ? (y + v_off) : NULL;
            int step = (w >= 1600) ? 3 : 2;
            int ow = (int)(w / step), oh = (int)(h / step);
            uint8_t *rgb = (uint8_t *)malloc((size_t)ow * oh * 3);
            for (int j = 0; j < oh; j++) {
                uint32_t sy = (uint32_t)(j * step);
                for (int i = 0; i < ow; i++) {
                    uint32_t sx = (uint32_t)(i * step);
                    int yv = y[(size_t)sy * st + sx];
                    int uv = has_uv ? u[(size_t)(sy / 2) * cs + (sx / 2)] : 128;
                    int vv = has_uv ? v[(size_t)(sy / 2) * cs + (sx / 2)] : 128;
                    uint8_t *dst = rgb + ((size_t)j * ow + i) * 3;
                    yuv_to_rgb_full(yv, uv, vv, &dst[0], &dst[1], &dst[2]);
                }
            }
            g_cam_rc = write_ppm(g_cam_out, rgb, ow, oh);
            free(rgb);
            fprintf(stderr, "[xreal-cap] camera frame %ux%u (sz=%u st=%u uv=%d) -> %dx%d %s\n",
                    w, h, info->data_size, st, has_uv, ow, oh, g_cam_out);
            __sync_synchronize();
            g_cam_done = 1;
        }
    }
    if (g_rel_cam) g_rel_cam(handle);
}

static int try_photo_via_alsd(const char *out_path) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, "/tmp/xreal_als.sock", sizeof(addr.sun_path) - 1);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return -1;
    }
    char req[256];
    int n = snprintf(req, sizeof(req), "PHOTO %s\n", out_path);
    if (write(fd, req, (size_t)n) != n) { close(fd); return -1; }
    char resp[128];
    ssize_t rn = read(fd, resp, sizeof(resp) - 1);
    close(fd);
    if (rn > 0) {
        resp[rn] = 0;
        if (strncmp(resp, "OK ", 3) == 0) {
            fprintf(stderr, "[xreal-cap] camera via xreal_als daemon: %s", resp);
            return 0;
        }
        fprintf(stderr, "[xreal-cap] xreal_als daemon refused photo: %s", resp);
        return -2;
    }
    return -1;
}

static int capture_photo(const char *out_path) {
    /* Prefer xreal_als --daemon (/tmp/xreal_als.sock) so we never contend for IMX681 */
    int drc = try_photo_via_alsd(out_path);
    if (drc == 0) return 0;
    if (drc == -2) return 2;

    void *lib = dlopen("/lib/librgb_camera.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) { fprintf(stderr, "[xreal-cap] dlopen librgb_camera.so failed\n"); return 1; }
    int (*pCreate)(void)  = dlsym(lib, "NRRgbCameraCreate");
    int (*pRelease)(void) = dlsym(lib, "NRRgbCameraRelease");
    int (*pSetCb)(void *) = dlsym(lib, "NRRgbCameraInitSetCallback");
    int (*pSetRes)(int)   = dlsym(lib, "NRRgbCameraInitSetImageResolution");
    int (*pSetComp)(int)  = dlsym(lib, "NRRgbCameraInitSetCompression");
    int (*pStart)(void)   = dlsym(lib, "NRRgbCameraStart");
    int (*pStop)(void)    = dlsym(lib, "NRRgbCameraStop");
    g_rel_cam             = dlsym(lib, "NRRgbCameraReleaseFrame");
    if (!pCreate || !pRelease || !pSetCb || !pSetRes || !pSetComp || !pStart || !pStop || !g_rel_cam) {
        fprintf(stderr, "[xreal-cap] missing camera symbols\n");
        return 1;
    }
    g_cam_out = out_path;
    g_cam_done = 0; g_cam_frames = 0; g_cam_rc = 1;
    if (pCreate() != 0) { fprintf(stderr, "[xreal-cap] NRRgbCameraCreate failed\n"); return 2; }
    pSetCb((void *)on_cam_frame);
    pSetRes(9); /* 2016x1512 uncompressed planar YUV 4:2:2 */
    pSetComp(0);
    if (pStart() != 0) { pRelease(); fprintf(stderr, "[xreal-cap] NRRgbCameraStart failed\n"); return 3; }
    for (int i = 0; i < 150 && !g_cam_done; i++) {
        struct timespec ts = { 0, 20000000L }; /* 20ms, up to 3.0s */
        nanosleep(&ts, NULL);
    }
    pStop();
    pRelease();
    return g_cam_done ? g_cam_rc : 4;
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage:\n  xreal-cap screen <out.ppm>\n  xreal-cap photo <out.ppm>\n  xreal-cap beep <start|send|err>\n");
        return 1;
    }
    if (strcmp(argv[1], "screen") == 0) return capture_dp(argv[2]);
    if (strcmp(argv[1], "photo") == 0)  return capture_photo(argv[2]);
    if (strcmp(argv[1], "beep") == 0)   return do_beep(argv[2]);
    fprintf(stderr, "unknown mode: %s\n", argv[1]);
    return 1;
}
