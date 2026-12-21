/* Sony ILME-FX3 (Ver. 7.02) v3.0 — Production exFAT+FAT32 Multi-Clip 23.976p 4.2K 16-Bit Linear CinemaDNG
 *
 * Verified 100/100 ZERO-DROP 23.976 fps @ 635-681 MB/s on Sony CEA-G160!
 * New in v3.0:
 *   1. Native Bare-Metal exFAT + FAT32 extent parser (exfat_pool.h): ZERO 4GB limit (supports 140GB+ single pool),
 *      ZERO kernel exfat.ko needed, < 1ms lookup (instant record start!), strict opt-in refusal if RAW_POOL.FX3 absent.
 *   2. Multi-Clip FX3POOL3 Container (64KB index @ offset 0, frames @ 64KB+): shoot up to 128 sequential clips
 *      without overwriting! One-time BLKDISCARD on fresh pool -> subsequent clips start in < 0.1s!
 *   3. Auto-tags Adobe DNG DefaultScale (Tag 50718): 1:1 when Stock 16:9 (lrc=2408->2408),
 *      and {1.0, 2848/2408} when opengated 3:2 Open Gate (lrc=2848->2408) is active!
 *   4. RT SCHED_FIFO 3-core copy + strictly-sequential Kernel AIO + physical red tally LEDs + zero-shootdown OSD.
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/aio_abi.h>
#include <linux/fs.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/syscall.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>
#include "exfat_pool.h"

#define PID_PATH          "/tmp_wbshd/fx3_raw_recd.pid"
#define LOG_PATH          "/tmp_wbshd/fx3_raw_rec.log"
#define MNT_PATH          "/tmp_wbshd/cfe"
#define CFE_DEV           "/dev/nvme0n1"

#define RAW_REC_W         4288u
#define RAW_MAX_H         2408u
#define RAW_HDR_BYTES     4096u
#define RAW_DATA_BYTES    (RAW_REC_W * RAW_MAX_H * 2u)                 /* 20,651,008 B */
#define RAW_FILE_BYTES    (((RAW_HDR_BYTES + RAW_DATA_BYTES) + 4095u) & ~4095u) /* 20,656,128 B */
#define POOL_DATA_START   65536ULL /* 64KB reserved at offset 0 for FX3POOL3 multi-clip index */
#define POOL_MAX_CLIPS    128u
#define DMA_CHUNK_BYTES   (4u * 1024u * 1024u)
#define N_COPY_WORKERS    3
#define AIO_CHUNK_BYTES   (4u * 1024u * 1024u)
#define MAX_AIO_REQS      32
#define MAX_POOL_EXTENTS  4096

/* Verified Sony FX3 Ver. 7.02 addresses */
#define FX3_APPFW_SYSMODE_OFF     0x08226d90ULL
#define FX3_MPR_RECSEQ_OFF        0x003761c8ULL  /* libmpr.so: _ZN3mpr17s_recSequenceInfoE */
#define FX3_MPR_RECMNG_BASE       0x0008ULL      /* mng[4] array starts at +0x08, stride 0x1ac0 */
#define FX3_MPR_RECMNG_STRIDE     0x1ac0ULL      /* +0x000: u8 in_use (1=REC, 0=IDLE), +0x280: u32 slot_id (0=S1, 1=S2) */
#define FX3_LIBOBJ_INFRA_PTR_OFF  0x002cde48ULL
#define FX3_LIBOBJ_GRM_PTR_OFF    0x002ce528ULL
#define FX3_SYSMODE_MOVIE         3u
#define FX3_KEY_DELETE            0x000001f8u
#define FX3_OSD_W                 640u
#define FX3_OSD_H                 480u
#define FX3_OSD_BYTES             (FX3_OSD_W * FX3_OSD_H * 2u)
#define RGBA4444_RED              0xF00Fu
#define RGBA4444_CYAN             0x0FFFu  /* Bright cyan bar = Slot-2 RAW synced to Sony Red REC! */
#define RGBA4444_CLEAR            0x0000u

#define TRIG_TRASH                0
#define TRIG_SONY_REC             1

#define CP_HDMI_DBG_BASE          0x0147e7a8u
#define CP_SSRW_DESC              0x0117bdf8u
#define CP_SYNCRAW_META           0x013d7724u
#define CP_OUTSZ_4K               0x013c31c0u
#define CP_REC_08C0_L             0x00bb31d8u

/* On-disk Multi-Clip Pool Index (exact 64KB at offset 0 of /FX3_RAW/RAW_POOL.FX3) */
struct fx3_pool_clip {
    uint32_t clip_id;
    uint32_t width;
    uint32_t height;
    uint32_t active_w;
    uint32_t frame_bytes;
    uint32_t frames;
    uint32_t dropped;
    uint32_t scale_v_num; /* 2408 for 16:9 (1:1), 2848 for 3:2 Open Gate */
    uint32_t scale_v_den; /* 2408 */
    uint32_t w_err;
    uint64_t start_off;
    float    avg_fps;
    float    avg_mbs;
    char     info[72];
};

struct fx3_pool_index {
    char     magic[8];        /* "FX3POOL3" */
    uint32_t version;         /* 3 */
    uint32_t num_clips;
    uint64_t pool_size;
    uint64_t next_write_off;  /* >= POOL_DATA_START, 4096B aligned */
    uint32_t trimmed;         /* 1 once BLKDISCARD ran on this pool */
    uint32_t reserved[7];
    struct fx3_pool_clip clips[POOL_MAX_CLIPS];
};

typedef int (*osal_valloc_fn)(uint32_t qid, void **msg, uint32_t size, uint32_t flag);
typedef int (*osal_snd_msg_fn)(uint32_t qid, void *msg);
typedef int (*osal_snd_sync_fn)(uint32_t qid, void *msg);
typedef int (*osal_rcv_tmo_fn)(uint32_t qid, void **msg, uint32_t tmo);
typedef int (*osal_free_msg_fn)(uint32_t qid, void *msg);
typedef int (*osal_set_src_fn)(void *msg, uint32_t src_qid);
typedef int (*osal_dyn_id_fn)(uint32_t cmd, uint32_t arg1, uintptr_t arg2);

struct sony_uipc {
    void *h;
    osal_valloc_fn valloc; osal_snd_msg_fn snd; osal_snd_sync_fn snd_sync;
    osal_rcv_tmo_fn rcv_tmo; osal_free_msg_fn free_msg; osal_set_src_fn set_src; osal_dyn_id_fn dyn_id;
};

struct im_info {
    pid_t pid; int fd_mem;
    uint64_t appfw_base, libobj_base;
    pid_t mpr_pid; int fd_mpr;
    uint64_t mpr_base;
    uint32_t mpr_s1_id, mpr_s2_id;
    uint64_t del_addrs[8]; int del_count;
};

struct osd_ctx {
    int mfd;
    void *map[2]; size_t mlen[2]; uint16_t *fb[2];
};

static volatile sig_atomic_t g_quit = 0;
static void on_sig(int s) { (void)s; g_quit = 1; }

static uint64_t mono_us(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000L);
}
static inline uint16_t rd16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }
static inline void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void dcache_clean_range(const void *ptr, size_t len) {
    uintptr_t p = (uintptr_t)ptr & ~(uintptr_t)63u, end = (uintptr_t)ptr + len;
    while (p < end) { __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory"); p += 64u; }
    __asm__ volatile("dsb sy" ::: "memory");
}
static void dcache_inval_range(const void *ptr, size_t len) {
    uintptr_t p = (uintptr_t)ptr & ~(uintptr_t)63u, end = (uintptr_t)ptr + len;
    while (p < end) { __asm__ volatile("dc civac, %0" :: "r"(p) : "memory"); p += 64u; }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void unlock_all_cpus(void) {
    cpu_set_t set; CPU_ZERO(&set);
    for (int i = 0; i < 4; i++) CPU_SET(i, &set);
    (void)sched_setaffinity(0, sizeof(set), &set);
}

static void set_rt_prio(int prio) {
    struct sched_param sp; sp.sched_priority = prio;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

static void log_line(const char *msg) {
    FILE *f = fopen(LOG_PATH, "a");
    if (!f) return;
    fprintf(f, "[%llu ms] %s\n", (unsigned long long)(mono_us() / 1000ULL), msg);
    fclose(f);
}

/* Build 4096B Adobe DNG 1.4 16-bit Linear header with auto DefaultScale (1:1 for 16:9, 2848/2408 for 3:2 Open Gate!) */
static void build_linear16_dng_header(uint8_t hdr[RAW_HDR_BYTES], uint32_t w, uint32_t h,
                                      uint32_t sv_num, uint32_t sv_den, const char *datetime) {
    memset(hdr, 0, RAW_HDR_BYTES);
    /* Authoritative Sony ILME-FX3 camera->XYZ matrix (D65), x10000. Same sensor as
     * ILCE-7SM3 / ZV-E1; from darktable rawspeed cameras.xml and LibRaw colordata.cpp. */
    static const int32_t cm1[18] = {
        6912,10000, -2127,10000, -469,10000,
        -4470,10000, 12175,10000, 2587,10000,
        -398,10000, 1478,10000, 6492,10000
    };
    static const uint32_t wb[6] = { 7600,10000, 10000,10000, 11500,10000 };
    static const int32_t fr[2]  = { 24000, 1001 };
    uint32_t def_scale[4]       = { 1u, 1u, sv_num ? sv_num : 1u, sv_den ? sv_den : 1u };
    uint32_t active[4]          = { 0u, 0u, h, 4264u };
    const char *make = "SONY", *model = "ILME-FX3", *uniq = "Sony ILME-FX3 Internal RAW";

    struct ent { uint16_t tag, typ; uint32_t cnt, val; const void *ptr; uint32_t bytes; };
    struct ent es[32]; int ne = 0;
    #define AI(T,TY,C,V) es[ne++] = (struct ent){T,TY,C,V,NULL,0}
    #define AP(T,TY,C,P,B) es[ne++] = (struct ent){T,TY,C,0,P,B}
    AI(254, 4, 1, 0);
    AI(256, 4, 1, w);
    AI(257, 4, 1, h);
    AI(258, 3, 1, 16);
    AI(259, 3, 1, 1);
    AI(262, 3, 1, 32803);
    AP(271, 2, 5, make, 5);
    AP(272, 2, 9, model, 9);
    AI(273, 4, 1, RAW_HDR_BYTES);
    AI(274, 3, 1, 1);
    AI(277, 3, 1, 1);
    AI(278, 4, 1, h);
    AI(279, 4, 1, w * h * 2u);
    AI(284, 3, 1, 1);
    AP(306, 2, 20, datetime, 20);   /* DateTime "YYYY:MM:DD HH:MM:SS" so DaVinci shows shoot time */
    AI(33421, 3, 2, 0x00020002u);
    AI(33422, 1, 4, 0x02010100u);
    AI(50706, 1, 4, 0x00000401u);
    AI(50707, 1, 4, 0x00000401u);
    AP(50708, 2, 27, uniq, 27);
    AI(50714, 4, 1, 512);
    AI(50717, 4, 1, 65535);
    AP(50718, 5, 2, def_scale, sizeof(def_scale)); /* DefaultScale (RATIONAL[2]: horiz, vert) — tag 50718, NOT 50720 (DefaultCropSize), which Resolve reads as a 1x1 crop and crashes */
    AP(50721, 10, 9, cm1, sizeof(cm1));
    AP(50728, 5, 3, wb, sizeof(wb));
    AI(50778, 3, 1, 21);
    AP(50829, 4, 4, active, sizeof(active));
    AP(51044, 10, 1, fr, sizeof(fr));
    #undef AI
    #undef AP

    hdr[0] = 'I'; hdr[1] = 'I'; put16(hdr + 2, 42); put32(hdr + 4, 8);
    put16(hdr + 8, (uint16_t)ne);
    uint32_t extra = 8u + 2u + (uint32_t)ne * 12u + 4u;
    for (int i = 0; i < ne; i++) {
        uint8_t *rec = hdr + 10u + (uint32_t)i * 12u;
        put16(rec, es[i].tag); put16(rec + 2, es[i].typ); put32(rec + 4, es[i].cnt);
        if (es[i].ptr && es[i].bytes > 4u) {
            put32(rec + 8, extra);
            memcpy(hdr + extra, es[i].ptr, es[i].bytes);
            extra = (extra + es[i].bytes + 1u) & ~1u;
        } else if (es[i].ptr) memcpy(rec + 8, es[i].ptr, es[i].bytes);
        else put32(rec + 8, es[i].val);
    }
}

/* ---- Sony UIPC + Tally LEDs + CP-B DMA ---- */
static int uipc_load(struct sony_uipc *u) {
    memset(u, 0, sizeof(*u));
    u->h = dlopen("/usr/lib/libosal_uipc.so", RTLD_NOW | RTLD_GLOBAL);
    if (!u->h) return -1;
    u->valloc   = (osal_valloc_fn)dlsym(u->h, "osal_valloc_msg_wait");
    u->set_src  = (osal_set_src_fn)dlsym(u->h, "osal_set_msg_src");
    u->snd      = (osal_snd_msg_fn)dlsym(u->h, "osal_snd_msg");
    u->snd_sync = (osal_snd_sync_fn)dlsym(u->h, "osal_snd_sync_msg");
    u->rcv_tmo  = (osal_rcv_tmo_fn)dlsym(u->h, "osal_rcv_msg_tmo");
    u->free_msg = (osal_free_msg_fn)dlsym(u->h, "osal_free_msg");
    u->dyn_id   = (osal_dyn_id_fn)dlsym(u->h, "osal_dynamic_id");
    return (u->valloc && u->set_src && u->snd && u->snd_sync && u->rcv_tmo && u->free_msg && u->dyn_id) ? 0 : -2;
}

static void one_led_set(struct sony_uipc *u, uint32_t id, int on) {
    void *msg = NULL;
    if (u->valloc(0x807e002fU, &msg, 36u, 1u) != 0 || !msg) return;
    u->set_src(msg, 0x807e0030U);
    uint32_t *m = (uint32_t *)msg; memset(m, 0, 36u);
    m[0] = 1u; m[1] = id; m[2] = 0u; m[3] = on ? 1u : 0u;
    m[4] = 0xffffffffu; m[5] = 0xffffffffu;
    if (u->snd(0x807e002fU, msg) != 0) u->free_msg(0x807e002fU, msg);
}

static void tally_leds_set(struct sony_uipc *u, int on) {
    /* Front AF-assist / self-timer lamp (id 0x6a) intentionally omitted so it no
     * longer lights during standalone RAW recording. Front/rear record tally
     * (0x83, 0x67, 0xd2) is kept. */
    static const uint32_t leds[3] = { 0x83, 0x67, 0xd2 };
    for (int i = 0; i < 3; i++) one_led_set(u, leds[i], on);
}

static void tally_leds_blink(struct sony_uipc *u, int count, uint32_t on_ms, uint32_t off_ms) {
    for (int k = 0; k < count; k++) {
        tally_leds_set(u, 1); usleep(on_ms * 1000u);
        tally_leds_set(u, 0); if (k + 1 < count) usleep(off_ms * 1000u);
    }
}

static uint64_t uipc_dmm_alloc(struct sony_uipc *u, uint32_t *out_id, uint32_t *out_sz) {
    uint32_t qid = 0;
    if (u->dyn_id(42u, 0x3du, (uintptr_t)&qid) != 0) return 0;
    void *msg = NULL;
    if (u->valloc(0x0061003cu, &msg, 40u, 1u) != 0 || !msg) { u->dyn_id(74u, 0u, (uintptr_t)qid); return 0; }
    u->set_src(msg, qid);
    uint8_t *m = (uint8_t *)msg; memset(m, 0, 40u);
    *(uint16_t *)(m + 0x00) = 0x20u; *(uint32_t *)(m + 0x04) = 0x192u;
    *(uint32_t *)(m + 0x0c) = 2000u; *(uint16_t *)(m + 0x14) = 0x1000u; *(uint16_t *)(m + 0x16) = 1u;
    if (u->snd(0x0061003cu, msg) != 0) { u->free_msg(0x0061003cu, msg); u->dyn_id(74u, 0u, (uintptr_t)qid); return 0; }
    void *rep = NULL; uint64_t phys = 0;
    if (u->rcv_tmo(qid, &rep, 2500u) == 0 && rep) {
        uint8_t *r = (uint8_t *)rep;
        if (*(int16_t *)(r + 0x02) == 0) {
            if (out_id) *out_id = *(uint32_t *)(r + 0x0c);
            if (out_sz) *out_sz = *(uint32_t *)(r + 0x20);
            phys = *(uint64_t *)(r + 0x18);
        }
        u->free_msg(qid, rep);
    }
    u->dyn_id(74u, 0u, (uintptr_t)qid);
    return phys;
}

static void uipc_dmm_free(struct sony_uipc *u, uint32_t id) {
    if (!id) return;
    uint32_t qid = 0;
    if (u->dyn_id(42u, 0x3du, (uintptr_t)&qid) != 0) return;
    void *msg = NULL;
    if (u->valloc(0x0061003cu, &msg, 40u, 1u) != 0 || !msg) { u->dyn_id(74u, 0u, (uintptr_t)qid); return; }
    u->set_src(msg, qid);
    uint8_t *m = (uint8_t *)msg; memset(m, 0, 40u);
    *(uint16_t *)(m + 0x00) = 0x23u; *(uint32_t *)(m + 0x08) = id; *(uint16_t *)(m + 0x16) = 2u;
    if (u->snd(0x0061003cu, msg) == 0) {
        void *rep = NULL;
        if (u->rcv_tmo(qid, &rep, 2000u) == 0 && rep) u->free_msg(qid, rep);
    } else u->free_msg(0x0061003cu, msg);
    u->dyn_id(74u, 0u, (uintptr_t)qid);
}

static int cp_cache_ctrl(struct sony_uipc *u, uint32_t dir, uint64_t cp_addr, uint32_t size) {
    void *msg = NULL;
    if (u->valloc(0x928a0770u, &msg, 0x150u, 1u) != 0 || !msg) return -1;
    uint8_t *m = (uint8_t *)msg; memset(m, 0, 0x150u);
    *(uint64_t *)(m + 0x18) = cp_addr;
    *(uint32_t *)(m + 0x20) = size;
    *(uint16_t *)(m + 0x26) = (dir != 0u) ? 1u : 0u;
    int rc = u->snd_sync(0x928a0770u, msg);
    int ok = (rc == 0 && m[1] == 1u);
    u->free_msg(0x928a0770u, msg);
    return ok ? 0 : -1;
}

static inline int pcidma_xfer(int fd_dma, uint8_t dir, uint64_t src, uint64_t dst, uint32_t size) {
    struct { uint8_t b0, b1, dir, b3; uint32_t size; uint64_t src, dst; } req;
    req.b0 = 0; req.b1 = 5; req.dir = dir; req.b3 = 0;
    req.size = size; req.src = src; req.dst = dst;
    return ioctl(fd_dma, 0x40185001UL, &req);
}

static int cp_read_bytes(struct sony_uipc *u, int fd_dma, uint64_t dmm_phys, uint8_t *dmm_va,
                         uint32_t cp_addr, uint8_t *out, uint32_t len) {
    uint32_t done = 0;
    while (done < len) {
        uint32_t cur = cp_addr + done, line = cur & ~63u, off = cur - line;
        uint32_t take = 64u - off; if (take > len - done) take = len - done;
        if (cp_cache_ctrl(u, 0u, (uint64_t)line, 64u) != 0) return -1;
        dcache_inval_range(dmm_va, 64u);
        if (pcidma_xfer(fd_dma, 0u, (uint64_t)line, dmm_phys, 64u) != 0) return -2;
        __asm__ volatile("dsb sy" ::: "memory");
        memcpy(out + done, dmm_va + off, take);
        done += take;
    }
    return 0;
}

static int cp_arm_headless_raw(struct sony_uipc *u, int pulse_hpd) {
    uint32_t id = 0, gsz = 0;
    uint64_t phys = uipc_dmm_alloc(u, &id, &gsz);
    if (!phys || !id) return -1;
    int fd_mem = open("/dev/mem", O_RDWR | O_SYNC), fd_dma = open("/dev/pcidma", O_RDWR), rc = -2;
    if (fd_mem >= 0 && fd_dma >= 0) {
        uint64_t pg = phys & ~0xfffULL, po = phys - pg;
        void *m = mmap(NULL, 8192u, PROT_READ | PROT_WRITE, MAP_SHARED, fd_mem, (off_t)pg);
        if (m != MAP_FAILED) {
            uint8_t *p = (uint8_t *)m + po;
            uint32_t line = CP_HDMI_DBG_BASE & ~63u, loff = CP_HDMI_DBG_BASE - line;
            if (cp_cache_ctrl(u, 0u, (uint64_t)line, 64u) == 0 && pcidma_xfer(fd_dma, 0u, (uint64_t)line, phys, 64u) == 0) {
                __asm__ volatile("dsb sy" ::: "memory");
                uint8_t *d = p + loff;
                int already = (d[3]==1 && d[9]==1 && d[11]==0 && d[12]==1 && d[13]==1 && d[14]==1);
                if (already && pulse_hpd) {
                    /* Pulse dummyHPD 0 -> 1 so Sony's HDMI state machine re-arms EXT RAW cleanly! */
                    d[12]=0; d[13]=0; d[14]=0;
                    __asm__ volatile("dsb sy" ::: "memory");
                    (void)cp_cache_ctrl(u, 1u, (uint64_t)line, 64u);
                    (void)pcidma_xfer(fd_dma, 1u, phys, (uint64_t)line, 64u);
                    usleep(120000u);
                    already = 0;
                }
                if (!already) {
                    d[3]=1; d[5]=1; d[6]=1; d[7]=1; d[8]=1; d[9]=1; d[10]=1; d[11]=0; d[12]=1; d[13]=1; d[14]=1;
                    __asm__ volatile("dsb sy" ::: "memory");
                    if (cp_cache_ctrl(u, 1u, (uint64_t)line, 64u) == 0 && pcidma_xfer(fd_dma, 1u, phys, (uint64_t)line, 64u) == 0) rc = 1;
                } else rc = 0;
            }
            munmap(m, 8192u);
        }
    }
    if (fd_dma >= 0) close(fd_dma);
    if (fd_mem >= 0) close(fd_mem);
    uipc_dmm_free(u, id);
    return rc;
}

/* ---- im.elf + Button + Zero-Shootdown Persistent OSD Map ---- */
static pid_t find_im_pid(void) {
    DIR *d = opendir("/proc"); if (!d) return -1;
    struct dirent *de; pid_t found = -1;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
        char p[64], cmd[64]; snprintf(p, sizeof(p), "/proc/%s/comm", de->d_name);
        int fd = open(p, O_RDONLY); if (fd < 0) continue;
        ssize_t n = read(fd, cmd, sizeof(cmd) - 1); close(fd);
        if (n > 0) { cmd[n] = 0; if (strncmp(cmd, "im.elf", 6) == 0) { found = (pid_t)atoi(de->d_name); break; } }
    }
    closedir(d); return found;
}
static int im_r32(int fd, uint64_t a, uint32_t *v) { return pread(fd, v, 4, (off_t)a) == 4 ? 0 : -1; }
static int im_r64(int fd, uint64_t a, uint64_t *v) { return pread(fd, v, 8, (off_t)a) == 8 ? 0 : -1; }
static int im_find_mpr(struct im_info *im) {
    char p[96], ln[512];
    if (im->mpr_base) {
        im->mpr_pid = im->pid; im->fd_mpr = im->fd_mem;
        return 0;
    }
    DIR *d = opendir("/proc");
    if (!d) return -1;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
        pid_t pid = (pid_t)atoi(de->d_name);
        if (pid <= 1 || pid == getpid() || pid == im->pid) continue;
        snprintf(p, sizeof(p), "/proc/%d/maps", (int)pid);
        FILE *f = fopen(p, "r"); if (!f) continue;
        unsigned long long base = 0;
        while (fgets(ln, sizeof(ln), f)) {
            unsigned long long s = 0, e = 0; char perms[8] = {0};
            if (strstr(ln, "libmpr.so") && sscanf(ln, "%llx-%llx %7s", &s, &e, perms) == 3 && perms[0] == 'r') {
                base = s; break;
            }
        }
        fclose(f);
        if (base) {
            snprintf(p, sizeof(p), "/proc/%d/mem", (int)pid);
            int fd = open(p, O_RDONLY);
            if (fd >= 0) {
                im->mpr_pid = pid; im->fd_mpr = fd; im->mpr_base = base;
                closedir(d); return 0;
            }
        }
    }
    closedir(d);
    return -1;
}

static int im_attach(struct im_info *im) {
    if (im->fd_mpr >= 0 && im->fd_mpr != im->fd_mem) close(im->fd_mpr);
    if (im->fd_mem >= 0) close(im->fd_mem);
    memset(im, 0, sizeof(*im)); im->fd_mem = -1; im->fd_mpr = -1; im->pid = find_im_pid();
    if (im->pid <= 0) return -1;
    char path[64], ln[512]; snprintf(path, sizeof(path), "/proc/%d/maps", (int)im->pid);
    FILE *f = fopen(path, "r"); if (!f) return -2;
    while (fgets(ln, sizeof(ln), f)) {
        unsigned long long s = 0, e = 0; char perms[8] = {0};
        if (sscanf(ln, "%llx-%llx %7s", &s, &e, perms) == 3 && perms[0] == 'r') {
            if (!im->appfw_base && strstr(ln, "appFw.so")) im->appfw_base = s;
            if (!im->libobj_base && strstr(ln, "libObj.so")) im->libobj_base = s;
            if (!im->mpr_base && strstr(ln, "libmpr.so")) im->mpr_base = s;
        }
    }
    fclose(f);
    if (!im->appfw_base || !im->libobj_base) return -3;
    snprintf(path, sizeof(path), "/proc/%d/mem", (int)im->pid);
    im->fd_mem = open(path, O_RDONLY);
    if (im->fd_mem < 0) return -4;
    if (im_find_mpr(im) == 0) {
        uint8_t u0 = 0, u1 = 0, u2 = 0, u3 = 0;
        uint64_t b = im->mpr_base + FX3_MPR_RECSEQ_OFF + FX3_MPR_RECMNG_BASE;
        (void)pread(im->fd_mpr, &u0, 1, (off_t)(b + 0ULL * FX3_MPR_RECMNG_STRIDE));
        (void)pread(im->fd_mpr, &u1, 1, (off_t)(b + 1ULL * FX3_MPR_RECMNG_STRIDE));
        (void)pread(im->fd_mpr, &u2, 1, (off_t)(b + 2ULL * FX3_MPR_RECMNG_STRIDE));
        (void)pread(im->fd_mpr, &u3, 1, (off_t)(b + 3ULL * FX3_MPR_RECMNG_STRIDE));
        char lbuf[128];
        snprintf(lbuf, sizeof(lbuf), "attached libmpr.so pid=%d base=0x%llx rec_in_use=[%u,%u,%u,%u]",
                 (int)im->mpr_pid, (unsigned long long)im->mpr_base, u0, u1, u2, u3);
        log_line(lbuf);
    } else {
        log_line("WARN: libmpr.so not found yet (Trash button still active)");
    }
    return 0;
}
static uint32_t im_get_sysmode(struct im_info *im) {
    uint32_t sm = 0;
    return (im->fd_mem >= 0 && im_r32(im->fd_mem, im->appfw_base + FX3_APPFW_SYSMODE_OFF, &sm) == 0) ? sm : 0;
}
static void im_poll_mpr_rec(struct im_info *im, int *slot1_rec, int *slot2_rec) {
    *slot1_rec = 0; *slot2_rec = 0;
    if (im->fd_mpr < 0 || !im->mpr_base) return;
    uint64_t base = im->mpr_base + FX3_MPR_RECSEQ_OFF + FX3_MPR_RECMNG_BASE;
    for (int i = 0; i < 4; i++) {
        uint64_t mng = base + (uint64_t)i * FX3_MPR_RECMNG_STRIDE;
        uint8_t in_use = 0;
        if (pread(im->fd_mpr, &in_use, 1, (off_t)mng) != 1 || !in_use) continue;
        uint32_t slot_id = 0xffffffffu;
        if (im_r32(im->fd_mpr, mng + 0x280ULL, &slot_id) != 0) continue;
        if (slot_id == 0u) *slot1_rec = 1;
        else *slot2_rec = 1; /* hard collision guard for any non-Slot-1 active writer */
    }
}
static void im_find_del_addrs(struct im_info *im) {
    im->del_count = 0; uint64_t infra = 0, node = 0;
    if (im_r64(im->fd_mem, im->libobj_base + FX3_LIBOBJ_INFRA_PTR_OFF, &infra) != 0 || infra < 0x10000ULL) return;
    if (im_r64(im->fd_mem, infra + 0xf0ULL, &node) != 0) return;
    for (int hop = 0; hop < 64 && node >= 0x10000ULL; hop++) {
        uint32_t cnt = 0; uint64_t arr = 0, next = 0;
        if (im_r64(im->fd_mem, node, &next) != 0 || im_r32(im->fd_mem, node + 0x40ULL, &cnt) != 0 ||
            im_r64(im->fd_mem, node + 0x48ULL, &arr) != 0) break;
        if (cnt > 0 && cnt <= 4096 && arr >= 0x10000ULL) {
            uint8_t chunk[32 * 0x50];
            for (uint32_t i = 0; i < cnt; ) {
                uint32_t take = (cnt - i > 32u) ? 32u : (cnt - i);
                if (pread(im->fd_mem, chunk, take * 0x50u, (off_t)(arr + (uint64_t)i * 0x50ULL)) != (ssize_t)(take * 0x50u)) break;
                for (uint32_t j = 0; j < take; j++) {
                    if (rd32(chunk + j * 0x50u + 0x04u) == FX3_KEY_DELETE && im->del_count < 8)
                        im->del_addrs[im->del_count++] = arr + (uint64_t)(i + j) * 0x50ULL + 0x14ULL;
                }
                i += take;
            }
        }
        node = next;
    }
}
static int im_del_pressed(struct im_info *im) {
    if (im->del_count == 0) im_find_del_addrs(im);
    for (int i = 0; i < im->del_count; i++) {
        uint32_t v = 0; if (im_r32(im->fd_mem, im->del_addrs[i], &v) == 0 && (v == 1u || v == 2u)) return 1;
    }
    return 0;
}

static void osd_open(struct osd_ctx *o, struct im_info *im) {
    memset(o, 0, sizeof(*o)); o->mfd = -1;
    uint64_t grm = 0, scr = 0, sl0 = 0, sl1 = 0, p0 = 0, p1 = 0;
    if (im_r64(im->fd_mem, im->libobj_base + FX3_LIBOBJ_GRM_PTR_OFF, &grm) != 0 || grm < 0x10000ULL) return;
    if (im_r64(im->fd_mem, grm + 0x08ULL, &scr) != 0 || scr < 0x10000ULL) return;
    if (im_r64(im->fd_mem, scr + 0x60ULL, &sl0) == 0 && sl0 >= 0x10000ULL) (void)im_r64(im->fd_mem, sl0 + 0x18ULL, &p0);
    if (im_r64(im->fd_mem, scr + 0x68ULL, &sl1) == 0 && sl1 >= 0x10000ULL) (void)im_r64(im->fd_mem, sl1 + 0x18ULL, &p1);
    o->mfd = open("/dev/mem", O_RDWR); if (o->mfd < 0) return;
    uint64_t ps[2] = { p0, (p1 != p0) ? p1 : 0 };
    for (int k = 0; k < 2; k++) {
        if (ps[k] < 0x400000000ULL || ps[k] >= 0x500000000ULL) continue;
        uint64_t pb = ps[k] & ~0xfffULL, po = ps[k] - pb;
        size_t ml = (size_t)((po + FX3_OSD_BYTES + 0xfffULL) & ~0xfffULL);
        void *m = mmap(NULL, ml, PROT_READ | PROT_WRITE, MAP_SHARED, o->mfd, (off_t)pb);
        if (m == MAP_FAILED) continue;
        o->map[k] = m; o->mlen[k] = ml;
        o->fb[k] = (uint16_t *)((uintptr_t)m + (uintptr_t)po);
    }
}
static void osd_paint(struct osd_ctx *o, uint16_t rgba4444) {
    for (int k = 0; k < 2; k++) {
        if (!o->fb[k]) continue;
        for (uint32_t y = 14u; y < 30u; y++) {
            uint16_t *row = o->fb[k] + y * FX3_OSD_W + 14u;
            for (uint32_t x = 0; x < 32u; x++) row[x] = rgba4444;
            dcache_clean_range(row, 64u);
        }
    }
}
static void osd_close(struct osd_ctx *o) {
    for (int k = 0; k < 2; k++) { if (o->map[k]) { munmap(o->map[k], o->mlen[k]); o->map[k] = NULL; o->fb[k] = NULL; } }
    if (o->mfd >= 0) { close(o->mfd); o->mfd = -1; }
}

/* ---- Unified exFAT (<1ms, zero-mount!) + FAT32 (FIBMAP fallback) Pool Extent Resolver ---- */
static char g_pool_dev[64] = "none";
static char g_pool_fs[16]  = "none";

static int resolve_vfat_pool_extents(const char *base, struct pool_ext *exts, int max_exts, uint64_t *out_size) {
    struct stat st;
    if (stat(base, &st) != 0) return -1;
    int cfd = open(base, O_RDWR); if (cfd < 0) return -1;
    (void)ioctl(cfd, BLKRRPART, 0); close(cfd); usleep(50000u);
    unlink("/tmp_wbshd/nvme_p1");
    (void)mknod("/tmp_wbshd/nvme_p1", S_IFBLK | 0600, makedev(major(st.st_rdev), minor(st.st_rdev) + 1u));
    mkdir(MNT_PATH, 0755); (void)umount2(MNT_PATH, 0);

    char vp1[80], vp2[80];
    snprintf(vp1, sizeof(vp1), "%sp1", base);
    snprintf(vp2, sizeof(vp2), "%sp2", base);
    const char *const parts[4] = { vp1, "/tmp_wbshd/nvme_p1", vp2, base };
    int mounted = 0;
    for (int i = 0; i < 4; i++) {
        if (access(parts[i], R_OK) != 0) continue;
        if (mount(parts[i], MNT_PATH, "vfat", MS_NOATIME | MS_NODIRATIME, "shortname=mixed") == 0) {
            struct statvfs sv;
            if (statvfs(MNT_PATH, &sv) == 0 && ((uint64_t)sv.f_blocks * sv.f_frsize) / 1048576ULL >= 1024ULL) {
                snprintf(g_pool_dev, sizeof(g_pool_dev), "%s", parts[i]);
                mounted = 1; break;
            }
            (void)umount2(MNT_PATH, 0);
        }
    }
    if (!mounted) return -2;

    char pp[160]; snprintf(pp, sizeof(pp), "%s/FX3_RAW/RAW_POOL.FX3", MNT_PATH);
    int fd = open(pp, O_RDONLY);
    int rc = -3;
    if (fd >= 0) {
        struct stat pst; struct statvfs sv; int blk_sz = 0;
        if (fstat(fd, &pst) == 0 && fstatvfs(fd, &sv) == 0 && ioctl(fd, FIGETBSZ, &blk_sz) == 0 && blk_sz >= 512) {
            uint64_t fsz = (uint64_t)pst.st_size;
            uint64_t clu_sz = (sv.f_bsize >= (unsigned long)blk_sz) ? (uint64_t)sv.f_bsize : (uint64_t)blk_sz;
            uint64_t bpc = clu_sz / (uint64_t)blk_sz, nclu = fsz / clu_sz;
            if (nclu > 0 && bpc > 0 && (clu_sz % (uint64_t)blk_sz) == 0 && (clu_sz % 4096ULL) == 0) {
                int next = 0, ok = 1;
                for (uint64_t c = 0; c < nclu; c++) {
                    uint64_t lb0 = c * bpc, lb1 = lb0 + bpc - 1ULL;
                    if (lb1 > 0x7fffffffULL) { ok = 0; break; }
                    int b0 = (int)lb0, b1 = (int)lb1;
                    if (ioctl(fd, FIBMAP, &b0) != 0 || b0 <= 0) { ok = 0; break; }
                    if (bpc > 1ULL && (ioctl(fd, FIBMAP, &b1) != 0 || (uint64_t)b1 != (uint64_t)b0 + bpc - 1ULL)) { ok = 0; break; }
                    uint64_t foff = c * clu_sz, doff = (uint64_t)(uint32_t)b0 * (uint64_t)blk_sz;
                    if (next > 0 && exts[next-1].file_off + exts[next-1].len == foff && exts[next-1].dev_off + exts[next-1].len == doff)
                        exts[next-1].len += clu_sz;
                    else {
                        if (next >= max_exts) { ok = 0; break; }
                        exts[next].file_off = foff; exts[next].dev_off = doff; exts[next].len = clu_sz; next++;
                    }
                }
                if (ok && next > 0) { *out_size = nclu * clu_sz; rc = next; }
            }
        }
        close(fd);
    }
    sync(); (void)umount2(MNT_PATH, 0);
    if (rc > 0) snprintf(g_pool_fs, sizeof(g_pool_fs), "vfat");
    return rc;
}

/* Try fast zero-mount exFAT first (<1ms!), fall back to FAT32 FIBMAP, for ONE device. */
static int resolve_pool_on_dev(const char *base, struct pool_ext *exts, int max_exts, uint64_t *out_size) {
    /* 1. Try exFAT directly on <base>p1 (part_off=0) or <base> (MBR/GPT part1 offset) */
    char p1[80]; snprintf(p1, sizeof(p1), "%sp1", base);
    int fd = open(p1, O_RDONLY);
    if (fd >= 0) {
        int n = exfat_resolve_pool(fd, 0, exts, max_exts, out_size);
        close(fd);
        if (n > 0) {
            snprintf(g_pool_dev, sizeof(g_pool_dev), "%s", p1);
            snprintf(g_pool_fs,  sizeof(g_pool_fs),  "exfat");
            return n;
        }
    }
    fd = open(base, O_RDONLY);
    if (fd >= 0) {
        /* Try superfloppy (off=0) then MBR partition entries 0..3 */
        int n = exfat_resolve_pool(fd, 0, exts, max_exts, out_size);
        if (n <= 0) {
            uint8_t mbr[512];
            if (pread(fd, mbr, 512, 0) == 512 && mbr[510] == 0x55 && mbr[511] == 0xaa) {
                for (int pi = 0; pi < 4; pi++) {
                    uint32_t lba = rd32(mbr + 0x1be + pi * 16 + 8);
                    uint32_t nsec = rd32(mbr + 0x1be + pi * 16 + 12);
                    if (lba > 0 && nsec > 0 && ((uint64_t)lba * 512ULL) % 4096ULL == 0) {
                        n = exfat_resolve_pool(fd, (uint64_t)lba * 512ULL, exts, max_exts, out_size);
                        if (n > 0) break;
                    }
                }
            }
        }
        close(fd);
        if (n > 0) {
            snprintf(g_pool_dev, sizeof(g_pool_dev), "%s", base);
            snprintf(g_pool_fs,  sizeof(g_pool_fs),  "exfat");
            return n;
        }
    }
    /* 2. Fall back to FAT32 FIBMAP for this device */
    return resolve_vfat_pool_extents(base, exts, max_exts, out_size);
}

/* Scan BOTH CFexpress slots (either NVMe enumeration order) so the pool is found
 * whichever card/slot it lives on — makes two-card setups (e.g. Slot-1 MP4 for
 * synced audio + pool on the other card) work regardless of insertion order. */
static int resolve_any_pool(struct pool_ext *exts, int max_exts, uint64_t *out_size) {
    static const char *const bases[] = { "/dev/nvme0n1", "/dev/nvme1n1", "/dev/nvme0n2", "/dev/nvme2n1" };
    for (int i = 0; i < (int)(sizeof(bases) / sizeof(bases[0])); i++) {
        if (access(bases[i], F_OK) != 0) continue;
        int n = resolve_pool_on_dev(bases[i], exts, max_exts, out_size);
        if (n > 0) return n;
    }
    return -1;
}

static int pread_via_extents(int raw_fd, const struct pool_ext *exts, int nexts,
                             uint8_t *buf, uint64_t foff, size_t len) {
    size_t done = 0;
    while (done < len) {
        uint64_t cur = foff + (uint64_t)done;
        int found = -1;
        for (int i = 0; i < nexts; i++) {
            if (cur >= exts[i].file_off && cur < exts[i].file_off + exts[i].len) { found = i; break; }
        }
        if (found < 0) return EFAULT;
        uint64_t in_ext = cur - exts[found].file_off, avail = exts[found].len - in_ext;
        size_t take = (len - done < avail) ? (len - done) : (size_t)avail;
        uint64_t doff = exts[found].dev_off + in_ext;
        size_t sub = 0;
        while (sub < take) {
            ssize_t r = pread(raw_fd, buf + done + sub, take - sub, (off_t)(doff + sub));
            if (r <= 0) return errno ? errno : EIO;
            sub += (size_t)r;
        }
        done += take;
    }
    return 0;
}

static int write_frame_aio_seq(int raw_fd, aio_context_t aio_ctx, int use_aio,
                               const struct pool_ext *exts, int nexts,
                               const uint8_t *buf, uint64_t foff, size_t len) {
    struct iocb cbs[MAX_AIO_REQS];
    struct iocb *ptrs[MAX_AIO_REQS];
    int nreq = 0; size_t done = 0;
    while (done < len) {
        uint64_t cur = foff + (uint64_t)done;
        int found = -1;
        for (int i = 0; i < nexts; i++) {
            if (cur >= exts[i].file_off && cur < exts[i].file_off + exts[i].len) { found = i; break; }
        }
        if (found < 0) return EFAULT;
        uint64_t in_ext = cur - exts[found].file_off, avail = exts[found].len - in_ext;
        size_t take = (len - done < avail) ? (len - done) : (size_t)avail;
        if (use_aio && take > AIO_CHUNK_BYTES) take = AIO_CHUNK_BYTES;
        uint64_t doff = exts[found].dev_off + in_ext;

        if (use_aio) {
            memset(&cbs[nreq], 0, sizeof(cbs[nreq]));
            cbs[nreq].aio_fildes     = (uint32_t)raw_fd;
            cbs[nreq].aio_lio_opcode = IOCB_CMD_PWRITE;
            cbs[nreq].aio_buf        = (uint64_t)(uintptr_t)(buf + done);
            cbs[nreq].aio_nbytes     = (uint64_t)take;
            cbs[nreq].aio_offset     = (int64_t)doff;
            ptrs[nreq] = &cbs[nreq];
            nreq++;
            if (nreq == MAX_AIO_REQS || done + take == len) {
                long sub = syscall(SYS_io_submit, aio_ctx, (long)nreq, ptrs);
                if (sub != (long)nreq) return errno ? errno : EIO;
                struct io_event evs[MAX_AIO_REQS];
                int got = 0;
                while (got < nreq) {
                    long g = syscall(SYS_io_getevents, aio_ctx, (long)(nreq - got), (long)(nreq - got), evs + got, NULL);
                    if (g < 0) { if (errno == EINTR) continue; return errno; }
                    got += (int)g;
                }
                for (int k = 0; k < nreq; k++) {
                    if (evs[k].res <= 0) return (evs[k].res < 0) ? (int)(-evs[k].res) : EIO;
                }
                nreq = 0;
            }
        } else {
            size_t sub = 0;
            while (sub < take) {
                ssize_t w = pwrite(raw_fd, buf + done + sub, take - sub, (off_t)(doff + sub));
                if (w <= 0) return errno ? errno : EIO;
                sub += (size_t)w;
            }
        }
        done += take;
    }
    return 0;
}

/* ---- RT 3-Core Memcpy + RT Kernel AIO Writer + Zero-Shootdown Stop Watcher ---- */
struct rec_engine {
    pthread_t       copy_tids[N_COPY_WORKERS];
    pthread_mutex_t c_mtx;
    pthread_cond_t  c_start, c_done;
    const uint8_t  *c_src;
    uint8_t        *c_dst;
    uint32_t        c_gen;
    int             c_remaining, c_stop;

    pthread_t       writer_tid;
    pthread_mutex_t w_mtx;
    pthread_cond_t  w_cond;
    uint8_t        *dng_buf[2];
    int             w_slot_ready[2];
    uint32_t        w_slot_fnum[2];
    int             w_stop, w_err, w_raw_fd, w_use_aio;
    aio_context_t   w_aio_ctx;
    struct pool_ext *exts;
    int             nexts;
    uint64_t        w_clip_start_off;
    uint32_t        w_clip_max_frames;
    uint64_t        w_tot_us, w_last_us;
    uint32_t        w_frames_written;

    pthread_t       watch_tid;
    struct im_info *im;
    struct osd_ctx  osd;
    int             trig_mode;
    volatile int    stop_req, watch_stop;
};

struct copy_arg { struct rec_engine *e; int idx; };

static void *stop_watcher_fn(void *arg) {
    struct rec_engine *e = (struct rec_engine *)arg;
    uint16_t bar_col = (e->trig_mode == TRIG_SONY_REC) ? RGBA4444_CYAN : RGBA4444_RED;
    uint64_t t0 = mono_us();
    if (e->trig_mode == TRIG_TRASH) {
        while (!e->watch_stop && (mono_us() - t0) < 350000ULL) usleep(15000u);
    }
    int btn_prev = 0; uint64_t down_us = 0, last_osd = 0;
    while (!e->watch_stop && !g_quit) {
        if (im_get_sysmode(e->im) != FX3_SYSMODE_MOVIE) { e->stop_req = 1; break; }
        int r1 = 0, r2 = 0;
        im_poll_mpr_rec(e->im, &r1, &r2);
        /* Hard collision guard: abort immediately if Sony ever starts writing to Slot 2! */
        if (r2 != 0) { e->stop_req = 1; break; }
        if (e->trig_mode == TRIG_SONY_REC) {
            if (r1 == 0) { e->stop_req = 1; break; }
        } else {
            int btn = im_del_pressed(e->im);
            uint64_t now_b = mono_us();
            if (btn && !btn_prev) down_us = now_b;
            if (!btn && btn_prev && (now_b - down_us) >= 20000ULL && (now_b - down_us) < 1200000ULL) {
                e->stop_req = 1; break;
            }
            btn_prev = btn;
        }
        uint64_t now = mono_us();
        if (now - last_osd >= 150000ULL) { osd_paint(&e->osd, bar_col); last_osd = now; }
        usleep(15000u);
    }
    return NULL;
}

static void *copy_worker_fn(void *arg) {
    struct copy_arg *ca = (struct copy_arg *)arg;
    struct rec_engine *e = ca->e; int idx = ca->idx;
    cpu_set_t set; CPU_ZERO(&set); CPU_SET(idx % 3, &set);
    (void)sched_setaffinity(0, sizeof(set), &set);
    set_rt_prio(25);

    uint32_t slice = (RAW_DATA_BYTES / N_COPY_WORKERS) & ~4095u;
    uint32_t off   = (uint32_t)idx * slice;
    uint32_t len   = (idx == N_COPY_WORKERS - 1) ? (RAW_DATA_BYTES - off) : slice;
    uint32_t my_gen = 0;
    for (;;) {
        pthread_mutex_lock(&e->c_mtx);
        while (e->c_gen == my_gen && !e->c_stop) pthread_cond_wait(&e->c_start, &e->c_mtx);
        if (e->c_stop) { pthread_mutex_unlock(&e->c_mtx); break; }
        my_gen = e->c_gen;
        const uint8_t *src = e->c_src + off;
        uint8_t *dst       = e->c_dst + off;
        pthread_mutex_unlock(&e->c_mtx);

        dcache_inval_range(src, len);
        memcpy(dst, src, len);

        pthread_mutex_lock(&e->c_mtx);
        if (--e->c_remaining == 0) pthread_cond_signal(&e->c_done);
        pthread_mutex_unlock(&e->c_mtx);
    }
    return NULL;
}

static void *writer_thread_fn(void *arg) {
    struct rec_engine *e = (struct rec_engine *)arg;
    unlock_all_cpus();
    set_rt_prio(30);
    int next_slot = 0;
    for (;;) {
        pthread_mutex_lock(&e->w_mtx);
        while (!e->w_slot_ready[next_slot] && !e->w_stop) pthread_cond_wait(&e->w_cond, &e->w_mtx);
        if (!e->w_slot_ready[next_slot] && e->w_stop) { pthread_mutex_unlock(&e->w_mtx); break; }
        uint32_t fnum = e->w_slot_fnum[next_slot];
        uint8_t *buf  = e->dng_buf[next_slot];
        pthread_mutex_unlock(&e->w_mtx);

        uint64_t t0 = mono_us();
        int err = 0;
        if (fnum > e->w_clip_max_frames) err = ENOSPC;
        else {
            uint64_t foff = e->w_clip_start_off + (uint64_t)(fnum - 1u) * (uint64_t)RAW_FILE_BYTES;
            err = write_frame_aio_seq(e->w_raw_fd, e->w_aio_ctx, e->w_use_aio,
                                      e->exts, e->nexts, buf, foff, RAW_FILE_BYTES);
        }
        uint64_t dt = mono_us() - t0;

        pthread_mutex_lock(&e->w_mtx);
        e->w_tot_us += dt; e->w_last_us = dt;
        if (err) e->w_err = err;
        else e->w_frames_written++;
        e->w_slot_ready[next_slot] = 0;
        pthread_cond_broadcast(&e->w_cond);
        pthread_mutex_unlock(&e->w_mtx);
        next_slot ^= 1;
    }
    return NULL;
}

/* ---- Zero-DMM /proc/self/pagemap Physical-Run Resolver (fallback when Sony MP4 owns DMM 0x192) ---- */
struct phys_run { uint64_t phys; uint32_t off; uint32_t len; };
#define MAX_PHYS_RUNS 8192

static uint64_t va_to_phys_one(int pm_fd, const void *va) {
    uint64_t ent = 0;
    off_t idx = (off_t)(((uintptr_t)va >> 12) * 8ULL);
    if (pread(pm_fd, &ent, 8, idx) != 8 || !(ent & (1ULL << 63))) return 0;
    return ((ent & ((1ULL << 55) - 1ULL)) << 12) | ((uintptr_t)va & 0xfffULL);
}

static int build_phys_runs(const void *buf, uint32_t len, struct phys_run *runs, int max_runs) {
    if (mlock(buf, len) != 0) return -1;
    int pm = open("/proc/self/pagemap", O_RDONLY);
    if (pm < 0) return -2;
    int n = 0;
    for (uint32_t off = 0; off < len; off += 4096u) {
        uint64_t pa = va_to_phys_one(pm, (const uint8_t *)buf + off);
        if (!pa || pa < 0x100000ULL) { close(pm); return -3; }
        uint32_t take = (len - off > 4096u) ? 4096u : (len - off);
        if (n > 0 && runs[n - 1].phys + runs[n - 1].len == pa && runs[n - 1].len + take <= DMA_CHUNK_BYTES) {
            runs[n - 1].len += take;
        } else {
            if (n >= max_runs) { close(pm); return -4; }
            runs[n].phys = pa; runs[n].off = off; runs[n].len = take; n++;
        }
    }
    close(pm);
    return n;
}

static void record_one_clip(struct sony_uipc *u, struct im_info *im, int trig_mode) {
    struct rec_engine e;
    memset(&e, 0, sizeof(e));
    e.w_raw_fd = -1; e.im = im; e.osd.mfd = -1; e.trig_mode = trig_mode;

    e.exts = (struct pool_ext *)malloc(MAX_POOL_EXTENTS * sizeof(struct pool_ext));
    uint64_t pool_bytes = 0, t_res0 = mono_us();
    int n_ext = e.exts ? resolve_any_pool(e.exts, MAX_POOL_EXTENTS, &pool_bytes) : -99;
    uint64_t res_ms = (mono_us() - t_res0) / 1000ULL;
    {
        char lb[128];
        snprintf(lb, sizeof(lb), "rec_enter trig=%d n_ext=%d pool_mb=%llu res=%llums dev=%s fs=%s",
                 trig_mode, n_ext, (unsigned long long)(pool_bytes / 1048576ULL), (unsigned long long)res_ms, g_pool_dev, g_pool_fs);
        log_line(lb);
    }

    if (n_ext <= 0 || pool_bytes < POOL_DATA_START + (uint64_t)RAW_FILE_BYTES * 5ULL) {
        free(e.exts);
        if (trig_mode == TRIG_TRASH) tally_leds_blink(u, 3, 120u, 120u);
        return;
    }
    e.nexts = n_ext;

    e.w_raw_fd = open(g_pool_dev, O_RDWR | O_DIRECT);
    if (e.w_raw_fd < 0) { log_line("rec_err: open raw_fd failed"); free(e.exts); if (trig_mode == TRIG_TRASH) tally_leds_blink(u, 4, 100u, 100u); return; }

    /* Read / initialize 64KB FX3POOL3 multi-clip index at offset 0 of RAW_POOL.FX3 */
    uint8_t *idx_buf = NULL;
    if (posix_memalign((void **)&idx_buf, 4096u, POOL_DATA_START) != 0) {
        close(e.w_raw_fd); free(e.exts); tally_leds_blink(u, 4, 100u, 100u); return;
    }
    memset(idx_buf, 0, POOL_DATA_START);
    if (pread_via_extents(e.w_raw_fd, e.exts, e.nexts, idx_buf, 0, POOL_DATA_START) != 0) {
        free(idx_buf); close(e.w_raw_fd); free(e.exts); tally_leds_blink(u, 4, 100u, 100u); return;
    }
    struct fx3_pool_index *pidx = (struct fx3_pool_index *)idx_buf;
    if (memcmp(pidx->magic, "FX3POOL3", 8) != 0 || pidx->version != 3u ||
        pidx->next_write_off < POOL_DATA_START || pidx->next_write_off > pool_bytes) {
        memset(pidx, 0, POOL_DATA_START);
        memcpy(pidx->magic, "FX3POOL3", 8);
        pidx->version = 3u;
        pidx->pool_size = pool_bytes;
        pidx->next_write_off = POOL_DATA_START;
        pidx->trimmed = 0u;
    }
    if (pidx->num_clips >= POOL_MAX_CLIPS ||
        pidx->next_write_off + (uint64_t)RAW_FILE_BYTES * 2ULL > pool_bytes) {
        /* Pool full — rapid blink 5x! */
        free(idx_buf); close(e.w_raw_fd); free(e.exts); tally_leds_blink(u, 5, 90u, 90u); return;
    }

    /* One-time NVMe TRIM (BLKDISCARD) on fresh pool -> subsequent clips start INSTANTLY (<0.1s)! */
    if (!pidx->trimmed) {
        for (int i = 0; i < e.nexts; i++) {
            uint64_t off = e.exts[i].dev_off, len = e.exts[i].len;
            if (e.exts[i].file_off == 0) {
                if (len <= POOL_DATA_START) continue;
                off += POOL_DATA_START; len -= POOL_DATA_START;
            }
            uint64_t rng[2] = { off, len };
            (void)ioctl(e.w_raw_fd, BLKDISCARD, rng);
        }
        pidx->trimmed = 1u;
    }

    e.w_clip_start_off  = pidx->next_write_off;
    e.w_clip_max_frames = (uint32_t)((pool_bytes - e.w_clip_start_off) / (uint64_t)RAW_FILE_BYTES);
    uint32_t clip_id    = pidx->num_clips + 1u;

    if (syscall(SYS_io_setup, (unsigned)MAX_AIO_REQS, &e.w_aio_ctx) == 0) e.w_use_aio = 1;

    uint32_t dmm_id = 0, dmm_sz = 0;
    uint64_t dmm_phys = uipc_dmm_alloc(u, &dmm_id, &dmm_sz);
    int fd_mem = -1, fd_dma = -1, use_pagemap = 0;
    void *dmm_map = MAP_FAILED; size_t dmm_mlen = 0;
    uint8_t *dmm_va = NULL, *pm_scratch = NULL;
    uint64_t pm_scratch_phys = 0;
    struct phys_run *pm_runs[2] = { NULL, NULL };
    int pm_nruns[2] = { 0, 0 };

    fd_dma = open("/dev/pcidma", O_RDWR);
    if (fd_dma < 0) { log_line("rec_err: open pcidma failed"); goto cleanup; }

    if (posix_memalign((void **)&e.dng_buf[0], 4096u, RAW_FILE_BYTES) != 0 ||
        posix_memalign((void **)&e.dng_buf[1], 4096u, RAW_FILE_BYTES) != 0) {
        if (trig_mode == TRIG_TRASH) tally_leds_blink(u, 6, 80u, 80u);
        goto cleanup;
    }
    memset(e.dng_buf[0], 0, RAW_FILE_BYTES);
    memset(e.dng_buf[1], 0, RAW_FILE_BYTES);

    if (dmm_phys && dmm_id && dmm_sz >= RAW_DATA_BYTES) {
        fd_mem = open("/dev/mem", O_RDWR);
        if (fd_mem < 0) goto cleanup;
        uint64_t pg = dmm_phys & ~0xfffULL, po = dmm_phys - pg;
        dmm_mlen = (size_t)((po + (uint64_t)dmm_sz + 0xfffULL) & ~0xfffULL);
        dmm_map = mmap(NULL, dmm_mlen, PROT_READ | PROT_WRITE, MAP_SHARED, fd_mem, (off_t)pg);
        if (dmm_map == MAP_FAILED) goto cleanup;
        dmm_va = (uint8_t *)dmm_map + po;
    } else {
        /* Zero-DMM pagemap scatter-DMA fallback! Works simultaneously with Sony Slot-1 MP4 encoder! */
        if (dmm_id) { uipc_dmm_free(u, dmm_id); dmm_id = 0; }
        if (posix_memalign((void **)&pm_scratch, 4096u, 4096u) != 0 || mlock(pm_scratch, 4096u) != 0) goto cleanup;
        memset(pm_scratch, 0, 4096u);
        int pm = open("/proc/self/pagemap", O_RDONLY);
        if (pm >= 0) { pm_scratch_phys = va_to_phys_one(pm, pm_scratch); close(pm); }
        pm_runs[0] = (struct phys_run *)malloc(MAX_PHYS_RUNS * sizeof(struct phys_run));
        pm_runs[1] = (struct phys_run *)malloc(MAX_PHYS_RUNS * sizeof(struct phys_run));
        if (!pm_scratch_phys || !pm_runs[0] || !pm_runs[1]) goto cleanup;
        pm_nruns[0] = build_phys_runs(e.dng_buf[0] + RAW_HDR_BYTES, RAW_DATA_BYTES, pm_runs[0], MAX_PHYS_RUNS);
        pm_nruns[1] = build_phys_runs(e.dng_buf[1] + RAW_HDR_BYTES, RAW_DATA_BYTES, pm_runs[1], MAX_PHYS_RUNS);
        if (pm_nruns[0] <= 0 || pm_nruns[1] <= 0) { log_line("rec_err: pagemap runs failed"); goto cleanup; }
        dmm_phys = pm_scratch_phys;
        dmm_va   = pm_scratch;
        use_pagemap = 1;
        {
            char lb[128];
            snprintf(lb, sizeof(lb), "rec_mode: zero-DMM pagemap scatter-DMA runs=[%d,%d]", pm_nruns[0], pm_nruns[1]);
            log_line(lb);
        }
    }

    /* Auto-detect 16:9 vs 3:2 Open Gate from live CP-B CamLrc register (<1ms!) */
    uint16_t og_lrc_in = 2408u, og_lrc_out = 2408u;
    {
        uint8_t tmp[8];
        if (cp_read_bytes(u, fd_dma, dmm_phys, dmm_va, CP_REC_08C0_L + 0x77cu, tmp, 8u) == 0) {
            uint16_t li = rd16(tmp), lo = rd16(tmp + 4);
            if ((li == 2408u || li == 2848u) && lo == 2408u) { og_lrc_in = li; og_lrc_out = lo; }
        }
    }
    uint32_t sv_num = (og_lrc_in == 2848u && og_lrc_out == 2408u) ? 2848u : 1u;
    uint32_t sv_den = (og_lrc_in == 2848u && og_lrc_out == 2408u) ? 2408u : 1u;
    /* Camera RTC at record start: epoch (for export folder naming via info) and a
     * DNG DateTime string (tag 306) so DaVinci shows the shoot date/time. */
    long wall_start = (long)time(NULL);
    char dng_dt[24] = "0000:00:00 00:00:00";
    { time_t wt = (time_t)wall_start; struct tm tmv;
      if (localtime_r(&wt, &tmv))
          snprintf(dng_dt, sizeof(dng_dt), "%04d:%02d:%02d %02d:%02d:%02d",
                   tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec); }
    build_linear16_dng_header(e.dng_buf[0], RAW_REC_W, RAW_MAX_H, sv_num, sv_den, dng_dt);
    build_linear16_dng_header(e.dng_buf[1], RAW_REC_W, RAW_MAX_H, sv_num, sv_den, dng_dt);

    osd_open(&e.osd, im);
    pthread_mutex_init(&e.c_mtx, NULL); pthread_cond_init(&e.c_start, NULL); pthread_cond_init(&e.c_done, NULL);
    pthread_mutex_init(&e.w_mtx, NULL); pthread_cond_init(&e.w_cond, NULL);

    struct copy_arg cargs[N_COPY_WORKERS];
    for (int i = 0; i < N_COPY_WORKERS; i++) { cargs[i].e = &e; cargs[i].idx = i; pthread_create(&e.copy_tids[i], NULL, copy_worker_fn, &cargs[i]); }
    pthread_create(&e.writer_tid, NULL, writer_thread_fn, &e);
    pthread_create(&e.watch_tid, NULL, stop_watcher_fn, &e);

    set_rt_prio(25);
    if (trig_mode == TRIG_TRASH) tally_leds_set(u, 1);
    osd_paint(&e.osd, (trig_mode == TRIG_SONY_REC) ? RGBA4444_CYAN : RGBA4444_RED);

    uint32_t last_cnt = 0, fnum = 0, dropped_frames = 0;
    uint64_t tot_dma_us = 0, tot_cpy_us = 0, t_clip0 = mono_us();
    int cur_slot = 0;

    while (!g_quit && !e.stop_req && !e.w_err) {
        uint8_t meta4[4], ssrw64[64];
        if (cp_read_bytes(u, fd_dma, dmm_phys, dmm_va, CP_SYNCRAW_META, meta4, 4u) != 0) { usleep(1000u); continue; }
        uint32_t cur_cnt = rd32(meta4);
        if (cur_cnt == 0u || cur_cnt == last_cnt) { usleep(700u); continue; }
        if (cp_read_bytes(u, fd_dma, dmm_phys, dmm_va, CP_SSRW_DESC, ssrw64, 64u) != 0) { usleep(1000u); continue; }
        uint64_t raw_phys = rd64(ssrw64 + 0x08);
        uint16_t sw = rd16(ssrw64 + 0x20), sh = rd16(ssrw64 + 0x22);
        if (raw_phys < 0x500000000ULL || raw_phys >= 0x900000000ULL || sw != RAW_REC_W || sh < RAW_MAX_H) { usleep(1000u); continue; }
        if (last_cnt != 0u && cur_cnt > last_cnt + 2u) dropped_frames += (cur_cnt - last_cnt) / 2u - 1u;
        last_cnt = cur_cnt;

        uint64_t src_base = (raw_phys >= 0x800000000ULL) ? (raw_phys - 0x800000000ULL) : raw_phys;
        int drc = 0;
        uint64_t dma_dt = 0, cpy_dt = 0, prev_wr_us = 0;

        if (use_pagemap) {
            /* Wait for target DNG slot first, then scatter-DMA directly into it (0.0ms CPU copy!) */
            pthread_mutex_lock(&e.w_mtx);
            while (e.w_slot_ready[cur_slot] && !e.w_err) pthread_cond_wait(&e.w_cond, &e.w_mtx);
            prev_wr_us = e.w_last_us;
            pthread_mutex_unlock(&e.w_mtx);
            if (e.w_err) break;

            uint64_t td0 = mono_us();
            dcache_inval_range(e.dng_buf[cur_slot] + RAW_HDR_BYTES, RAW_DATA_BYTES);
            const struct phys_run *rs = pm_runs[cur_slot];
            int nr = pm_nruns[cur_slot];
            for (int r = 0; r < nr; r++) {
                if ((drc = pcidma_xfer(fd_dma, 0u, src_base + rs[r].off, rs[r].phys, rs[r].len)) != 0) break;
            }
            dcache_inval_range(e.dng_buf[cur_slot] + RAW_HDR_BYTES, RAW_DATA_BYTES);
            dma_dt = mono_us() - td0;
            tot_dma_us += dma_dt;
            if (drc != 0) { dropped_frames++; continue; }
        } else {
            uint64_t td0 = mono_us();
            for (uint32_t off = 0; off < RAW_DATA_BYTES; off += DMA_CHUNK_BYTES) {
                uint32_t take = (RAW_DATA_BYTES - off > DMA_CHUNK_BYTES) ? DMA_CHUNK_BYTES : (RAW_DATA_BYTES - off);
                if ((drc = pcidma_xfer(fd_dma, 0u, src_base + off, dmm_phys + off, take)) != 0) break;
            }
            dma_dt = mono_us() - td0;
            tot_dma_us += dma_dt;
            if (drc != 0) { dropped_frames++; continue; }

            pthread_mutex_lock(&e.w_mtx);
            while (e.w_slot_ready[cur_slot] && !e.w_err) pthread_cond_wait(&e.w_cond, &e.w_mtx);
            prev_wr_us = e.w_last_us;
            pthread_mutex_unlock(&e.w_mtx);
            if (e.w_err) break;

            uint64_t tc0 = mono_us();
            pthread_mutex_lock(&e.c_mtx);
            e.c_src = dmm_va;
            e.c_dst = e.dng_buf[cur_slot] + RAW_HDR_BYTES;
            e.c_remaining = N_COPY_WORKERS;
            e.c_gen++;
            pthread_cond_broadcast(&e.c_start);
            while (e.c_remaining > 0) pthread_cond_wait(&e.c_done, &e.c_mtx);
            pthread_mutex_unlock(&e.c_mtx);
            cpy_dt = mono_us() - tc0;
            tot_cpy_us += cpy_dt;
        }

        fnum++;
        memset(e.dng_buf[cur_slot] + 1024, 0, 512);
        snprintf((char *)(e.dng_buf[cur_slot] + 1024), 512,
                 "FX3RAW_V30 clip=%u f=%u cnt=%u wall_ms=%llu dma_us=%llu cpy3c_us=%llu prev_wr_us=%llu fs=%s exts=%d res_ms=%llu lrc=%u->%u fbytes=%u\n",
                 clip_id, fnum, cur_cnt, (unsigned long long)((mono_us() - t_clip0) / 1000ULL),
                 (unsigned long long)dma_dt, (unsigned long long)cpy_dt, (unsigned long long)prev_wr_us,
                 g_pool_fs, e.nexts, (unsigned long long)res_ms, (unsigned)og_lrc_in, (unsigned)og_lrc_out, RAW_FILE_BYTES);

        pthread_mutex_lock(&e.w_mtx);
        e.w_slot_fnum[cur_slot] = fnum;
        e.w_slot_ready[cur_slot] = 1;
        pthread_cond_broadcast(&e.w_cond);
        pthread_mutex_unlock(&e.w_mtx);
        cur_slot ^= 1;
    }

    e.watch_stop = 1; pthread_join(e.watch_tid, NULL);
    pthread_mutex_lock(&e.c_mtx); e.c_stop = 1; pthread_cond_broadcast(&e.c_start); pthread_mutex_unlock(&e.c_mtx);
    for (int i = 0; i < N_COPY_WORKERS; i++) pthread_join(e.copy_tids[i], NULL);
    pthread_mutex_lock(&e.w_mtx); e.w_stop = 1; pthread_cond_broadcast(&e.w_cond); pthread_mutex_unlock(&e.w_mtx);
    pthread_join(e.writer_tid, NULL);

    pthread_mutex_destroy(&e.c_mtx); pthread_cond_destroy(&e.c_start); pthread_cond_destroy(&e.c_done);
    pthread_mutex_destroy(&e.w_mtx); pthread_cond_destroy(&e.w_cond);

    /* Commit finished clip entry into 64KB FX3POOL3 index at offset 0 */
    if (e.w_frames_written > 0) {
        uint64_t clip_us = mono_us() - t_clip0;
        double secs = (double)clip_us / 1000000.0;
        double fps = (secs > 0.01) ? ((double)e.w_frames_written / secs) : 0.0;
        double avg_dma = fnum ? ((double)tot_dma_us / 1000.0 / fnum) : 0.0;
        double avg_cpy = fnum ? ((double)tot_cpy_us / 1000.0 / fnum) : 0.0;
        double avg_wr = (double)e.w_tot_us / 1000.0 / e.w_frames_written;
        double mbs = (avg_wr > 0.1) ? ((double)RAW_FILE_BYTES / 1048576.0 / (avg_wr / 1000.0)) : 0.0;

        struct fx3_pool_clip *cl = &pidx->clips[pidx->num_clips++];
        memset(cl, 0, sizeof(*cl));
        cl->clip_id     = clip_id;
        cl->width       = RAW_REC_W;
        cl->height      = RAW_MAX_H;
        cl->active_w    = 4264u;
        cl->frame_bytes = RAW_FILE_BYTES;
        cl->frames      = e.w_frames_written;
        cl->dropped     = dropped_frames;
        cl->scale_v_num = sv_num;
        cl->scale_v_den = sv_den;
        cl->w_err       = (uint32_t)e.w_err;
        cl->start_off   = e.w_clip_start_off;
        cl->avg_fps     = (float)fps;
        cl->avg_mbs     = (float)mbs;
        snprintf(cl->info, sizeof(cl->info), "t=%ld %s %s %s dma=%.1f cpy=%.1f wr=%.1fms res=%llums",
                 wall_start, g_pool_fs, (trig_mode == TRIG_SONY_REC) ? "REC" : "TRASH",
                 (sv_num == 2848u) ? "3:2_OG" : "16:9",
                 avg_dma, avg_cpy, avg_wr, (unsigned long long)res_ms);
        pidx->next_write_off = e.w_clip_start_off + (uint64_t)e.w_frames_written * (uint64_t)RAW_FILE_BYTES;
        (void)write_frame_aio_seq(e.w_raw_fd, e.w_aio_ctx, 0, e.exts, e.nexts, idx_buf, 0, POOL_DATA_START);
    }

cleanup:
    if (e.w_use_aio) (void)syscall(SYS_io_destroy, e.w_aio_ctx);
    if (e.w_raw_fd >= 0) { fdatasync(e.w_raw_fd); close(e.w_raw_fd); }
    osd_paint(&e.osd, RGBA4444_CLEAR);
    osd_close(&e.osd);
    if (trig_mode == TRIG_TRASH) tally_leds_set(u, 0);
    free(idx_buf);
    free(e.exts);
    if (pm_runs[0]) free(pm_runs[0]);
    if (pm_runs[1]) free(pm_runs[1]);
    if (pm_scratch) { munlock(pm_scratch, 4096u); free(pm_scratch); }
    if (e.dng_buf[0]) { if (use_pagemap) munlock(e.dng_buf[0] + RAW_HDR_BYTES, RAW_DATA_BYTES); free(e.dng_buf[0]); }
    if (e.dng_buf[1]) { if (use_pagemap) munlock(e.dng_buf[1] + RAW_HDR_BYTES, RAW_DATA_BYTES); free(e.dng_buf[1]); }
    if (dmm_map != MAP_FAILED) munmap(dmm_map, dmm_mlen);
    if (fd_dma >= 0) close(fd_dma);
    if (fd_mem >= 0) close(fd_mem);
    if (dmm_id) uipc_dmm_free(u, dmm_id);
}

int main(void) {
    unlock_all_cpus();
    signal(SIGTERM, on_sig); signal(SIGINT, on_sig); signal(SIGPIPE, SIG_IGN);
    FILE *pf = fopen(PID_PATH, "r");
    if (pf) { int oldp = 0; if (fscanf(pf, "%d", &oldp) == 1 && oldp > 1 && oldp != (int)getpid()) kill((pid_t)oldp, SIGTERM); fclose(pf); usleep(100000u); }
    pf = fopen(PID_PATH, "w"); if (pf) { fprintf(pf, "%d\n", (int)getpid()); fclose(pf); }

    log_line("fx3_raw_recd v3.4 started (Red-REC Auto-Sync + Zero-DMM pagemap fallback + 3s settle + Trash)");
    struct sony_uipc u;
    if (uipc_load(&u) != 0) { log_line("FATAL: uipc_load failed"); return 1; }

    struct im_info im; memset(&im, 0, sizeof(im)); im.fd_mem = -1; im.fd_mpr = -1;
    int btn_prev = 0, armed_once = 0, last_r1 = 0, last_r2 = 0; uint64_t btn_down_us = 0, movie_enter_us = 0; uint32_t last_sm = 0;

    while (!g_quit) {
        if (im.fd_mem < 0) {
            if (im_attach(&im) != 0) { usleep(500000u); continue; }
            im_find_del_addrs(&im);
        }
        uint32_t sm = im_get_sysmode(&im);
        if (sm != last_sm) {
            char lb[96];
            snprintf(lb, sizeof(lb), "sysmode: %u -> %u", last_sm, sm);
            log_line(lb);
        }
        if (sm != 4u && (!armed_once || (sm == FX3_SYSMODE_MOVIE && last_sm != FX3_SYSMODE_MOVIE))) {
            (void)cp_arm_headless_raw(&u, !armed_once); armed_once = 1; im_find_del_addrs(&im);
        }
        if (sm == FX3_SYSMODE_MOVIE && last_sm != FX3_SYSMODE_MOVIE) {
            movie_enter_us = mono_us();
            last_r1 = 1; /* require a clean 0 -> 1 transition AFTER entering Movie mode! */
        }
        last_sm = sm;
        if (sm == FX3_SYSMODE_MOVIE) {
            uint64_t now = mono_us();
            int r1 = 0, r2 = 0;
            im_poll_mpr_rec(&im, &r1, &r2);
            if (r1 != last_r1 || r2 != last_r2) {
                char lb[96];
                snprintf(lb, sizeof(lb), "mpr_rec: r1=%d r2=%d dt_ms=%llu", r1, r2, (unsigned long long)((now - movie_enter_us) / 1000ULL));
                log_line(lb);
                last_r2 = r2;
            }
            /* Option 1: Auto-trigger Slot-2 RAW ONLY after 3s settle + clean 0->1 Slot-1 REC (Slot-2 idle!) */
            if ((now - movie_enter_us) >= 3000000ULL && r1 && !last_r1 && !r2) {
                log_line("AUTO-START: s_recSequenceInfo Slot-1 REC=1 (Slot-2=0) -> rolling Slot-2 4.2K RAW");
                record_one_clip(&u, &im, TRIG_SONY_REC);
                im_poll_mpr_rec(&im, &r1, &r2);
                last_r1 = r1;
                btn_prev = 0; usleep(250000u); continue;
            }
            last_r1 = r1;

            /* Standalone Trash short-tap still works anytime after 3s settle when Sony isn't writing to Slot 2 */
            int btn = im_del_pressed(&im);
            if (btn && !btn_prev) btn_down_us = now;
            if (!btn && btn_prev && (now - movie_enter_us) >= 3000000ULL &&
                (now - btn_down_us) >= 20000ULL && (now - btn_down_us) < 1000000ULL && !r2) {
                record_one_clip(&u, &im, TRIG_TRASH);
                btn_prev = 0; usleep(350000u); continue;
            }
            btn_prev = btn; usleep(20000u);
        } else { btn_prev = 0; last_r1 = 1; usleep(200000u); }
    }
    if (im.fd_mem >= 0) close(im.fd_mem);
    return 0;
}
