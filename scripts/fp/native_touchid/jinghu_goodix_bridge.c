// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * jinghu_goodix_bridge.c — Native Touch ID hardware bridge for Xiaomi 15S Pro
 *                          (dijun / XRING O1 / Goodix Pacific MP Ultrasonic
 *                           76x80 chip 0x0101020A via MiTEE FF-A v1.1).
 *
 * Implements the sheng_fpc_bridge.h interface consumed by biometrickitd
 * (/usr/libexec/biometrickitd -> com.apple.biometrickitd) on top of
 * DijunFingerprint's root-only sysctls:
 *   - kern.jinghu_fp_ta_data    (a734ee00 ultrasonic GF_TA staging)
 *   - kern.jinghu_fp_fs_blob    (REE_FS persistence <-> /var/db/jinghu-fp/reefs.bin)
 *   - kern.jinghu_fp_invoke     (MiTEE GF_TA async command bridge, p2 localtime_ms)
 *   - kern.jinghu_fp_irq        (GPIO_005 live IRQ level)
 *   - kern.jinghu_fp_ctrl       (sensor HLDO5 power / reset / TA session open)
 *   - kern.jinghu_fp_bio_unlock (synchronous AKS BioUnlocked arm)
 *   - kern.jinghu_fp_acm_match  (MinimalAppleACM Touch ID credential attach)
 */

#include "sheng_fpc_bridge.h"

#include <CommonCrypto/CommonHMAC.h>
#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#define DIJUN_FP_DB_DIR     "/var/db/jinghu-fp"
#define DIJUN_FP_REEFS_PATH "/var/db/jinghu-fp/reefs.bin"
#define DIJUN_FP_LOCK_PATH  "/var/db/jinghu-fp/.lock"
#define DIJUN_FP_INIT_STAMP "/var/db/jinghu-fp/init_boot_uuid"
#define DIJUN_FP_GROUP      0u

/* Verified Goodix Ultrasonic Pacific MP error codes (libgf_hal_dijun.so err_table @ 0x5c008) */
#define GF_SUCCESS                         0u
#define GF_ERROR_NOT_MATCH                 1008u
#define GF_ERROR_PREPROCESS_FAILED         1011u
#define GF_ERROR_ACQUIRED_PARTIAL          1013u
#define GF_ERROR_ACQUIRED_IMAGER_DIRTY     1014u
#define GF_ERROR_DUPLICATE_FINGER          1015u
#define GF_ERROR_DUPLICATE_AREA            1047u
#define GF_ERROR_INVALID_FINGER_PRESS      1054u
#define GF_ERROR_MATCH_FAIL_AND_RETRY      1066u
#define GF_ERROR_FINGER_NOT_LEAVE          1067u
#define GF_ERROR_ALGO_DIRTY_FINGER         1103u
#define GF_ERROR_PREPROCESS_FAIL_AND_RETRY 1104u

enum {
    DIJUN_MODE_IDLE = 0,
    DIJUN_MODE_ENROLL = 1,
    DIJUN_MODE_IDENTIFY = 2,
};

struct __attribute__((packed)) FpInvokeReqHdr {
    uint32_t cmd_id;
    uint32_t param_types;
    uint32_t val_a;
    uint32_t val_b;
    uint32_t buf_len;
    uint32_t reserved;
};

struct __attribute__((packed)) FpInvokeRspHdr {
    uint32_t done;
    int32_t  rc;
    uint32_t tee_ret;
    uint32_t origin;
    uint32_t val_a;
    uint32_t val_b;
    uint32_t buf_len;
    uint32_t seq;
};

typedef struct {
    int mode;
    int need_rearm;
    int has_pending;
    uint32_t last_err;
    uint32_t last_grp;
    uint32_t last_fid;
    uint16_t last_rem;
    uint16_t enroll_total;
    uint32_t enroll_reported_rem;
    uint32_t last_auth_20;
    uint64_t last_auth_2c;
    uint64_t last_touch_ms;
    _Atomic int cancel_req;
} DijunUsState;

static DijunUsState gState;

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t rd_le64(const uint8_t *p)
{
    return (uint64_t)rd_le32(p) | ((uint64_t)rd_le32(p + 4) << 32);
}

static inline void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline void wr_le64(uint8_t *p, uint64_t v)
{
    wr_le32(p, (uint32_t)(v & 0xFFFFFFFFULL));
    wr_le32(p + 4, (uint32_t)(v >> 32));
}

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void format_timestamp(char *out, size_t cap)
{
    time_t t = time(NULL);
    struct tm tm_v;
    localtime_r(&t, &tm_v);
    strftime(out, cap, "%Y-%m-%d_%H-%M-%S", &tm_v);
}

static uint8_t *read_file_all(const char *path, size_t *out_len)
{
    int fd = open(path, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size <= 0 || st.st_size > 32 * 1024 * 1024) {
        close(fd);
        return NULL;
    }
    uint8_t *buf = (uint8_t *)malloc((size_t)st.st_size);
    if (!buf) {
        close(fd);
        return NULL;
    }
    size_t got = 0;
    while (got < (size_t)st.st_size) {
        ssize_t n = read(fd, buf + got, (size_t)st.st_size - got);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) {
            free(buf);
            close(fd);
            return NULL;
        }
        got += (size_t)n;
    }
    close(fd);
    *out_len = got;
    return buf;
}

static const char *resolve_asset(const char *name, char *buf, size_t cap)
{
    snprintf(buf, cap, "%s/%s", DIJUN_FP_DB_DIR, name);
    if (access(buf, R_OK) == 0) return buf;
    snprintf(buf, cap, "/Users/unixnu/%s", name);
    if (access(buf, R_OK) == 0) return buf;
    return NULL;
}

static int sysctl_set_int(const char *name, int val)
{
    return sysctlbyname(name, NULL, NULL, &val, sizeof(val));
}

static int sysctl_get_int(const char *name, int *out)
{
    size_t sz = sizeof(*out);
    return sysctlbyname(name, out, &sz, NULL, 0);
}

static void fod_set_mode(int mode)
{
    (void)sysctl_set_int("kern.jinghu_fp_fod", mode);
}

static int fod_read_state(int *out_down, uint32_t *out_seq)
{
    int v = 0;
    if (sysctl_get_int("kern.jinghu_fp_fod", &v) != 0) return -1;
    if (out_down) *out_down = (v >> 4) & 1;
    if (out_seq) *out_seq = (uint32_t)((v >> 8) & 0xFFFF);
    return 0;
}

static int get_ta_info(uint32_t info[4])
{
    size_t sz = 16;
    memset(info, 0, 16);
    return sysctlbyname("kern.jinghu_fp_ta_data", info, &sz, NULL, 0);
}

static int get_boot_uuid(char *out, size_t cap)
{
    size_t sz = cap - 1;
    memset(out, 0, cap);
    if (sysctlbyname("kern.bootsessionuuid", out, &sz, NULL, 0) != 0) return -1;
    out[sz] = '\0';
    return 0;
}

static int is_boot_initialized(void)
{
    uint32_t info[4] = {0};
    if (get_ta_info(info) != 0 || info[3] == 0u) return 0;
    char cur[128] = {0}, saved[128] = {0};
    if (get_boot_uuid(cur, sizeof(cur)) != 0) return 0;
    FILE *f = fopen(DIJUN_FP_INIT_STAMP, "r");
    if (!f) return 0;
    size_t n = fread(saved, 1, sizeof(saved) - 1, f);
    fclose(f);
    saved[n] = '\0';
    while (n > 0 && (saved[n - 1] == '\n' || saved[n - 1] == '\r')) saved[--n] = '\0';
    return strcmp(cur, saved) == 0;
}

static void mark_boot_initialized(void)
{
    char cur[128] = {0};
    if (get_boot_uuid(cur, sizeof(cur)) != 0) return;
    mkdir(DIJUN_FP_DB_DIR, 0700);
    int fd = open(DIJUN_FP_INIT_STAMP, O_CREAT | O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd >= 0) {
        (void)write(fd, cur, strlen(cur));
        close(fd);
    }
}

static int fs_load_blob(const char *path)
{
    const char *p = (path && path[0]) ? path : DIJUN_FP_REEFS_PATH;
    size_t len = 0;
    uint8_t *blob = read_file_all(p, &len);
    if (!blob) return 0;
    int rc = sysctlbyname("kern.jinghu_fp_fs_blob", NULL, NULL, blob, len);
    free(blob);
    return rc;
}

static int fs_save_blob(const char *path)
{
    const char *p = (path && path[0]) ? path : DIJUN_FP_REEFS_PATH;
    size_t need = 0;
    if (sysctlbyname("kern.jinghu_fp_fs_blob", NULL, &need, NULL, 0) != 0 || need < 16) {
        return -1;
    }
    size_t cap = need + 4096;
    uint8_t *buf = (uint8_t *)malloc(cap);
    if (!buf) return -1;
    size_t got = cap;
    if (sysctlbyname("kern.jinghu_fp_fs_blob", buf, &got, NULL, 0) != 0 || got < 16) {
        free(buf);
        return -1;
    }
    mkdir(DIJUN_FP_DB_DIR, 0700);
    char tmp[320];
    snprintf(tmp, sizeof(tmp), "%s.tmp.%d", p, (int)getpid());
    int fd = open(tmp, O_CREAT | O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) {
        free(buf);
        return -1;
    }
    size_t written = 0;
    while (written < got) {
        ssize_t w = write(fd, buf + written, got - written);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) {
            close(fd);
            unlink(tmp);
            free(buf);
            return -1;
        }
        written += (size_t)w;
    }
    fsync(fd);
    close(fd);
    free(buf);
    if (rename(tmp, p) != 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

static int upload_ta(void)
{
    char path[256];
    if (!resolve_asset("gf_ta.ta", path, sizeof(path))) return -1;
    size_t total = 0;
    uint8_t *data = read_file_all(path, &total);
    if (!data) return -1;
    uint8_t *pkt = (uint8_t *)malloc(65536 + 8);
    if (!pkt) {
        free(data);
        return -1;
    }
    for (size_t off = 0; off < total; off += 65536) {
        size_t take = (total - off < 65536) ? (total - off) : 65536;
        wr_le32(pkt + 0, (uint32_t)off);
        wr_le32(pkt + 4, (uint32_t)total);
        memcpy(pkt + 8, data + off, take);
        if (sysctlbyname("kern.jinghu_fp_ta_data", NULL, NULL, pkt, take + 8) != 0) {
            free(pkt);
            free(data);
            return -1;
        }
    }
    free(pkt);
    free(data);
    return 0;
}

static int us_invoke(uint32_t target, uint32_t cmd, uint8_t *buf, uint32_t len, uint32_t *out_err)
{
    if (!buf || len < 16u) return -1;
    buf[0] = 0u;
    wr_le32(buf + 4, target);
    wr_le32(buf + 8, cmd);
    wr_le32(buf + 12, 0u);

    size_t req_sz = sizeof(struct FpInvokeReqHdr) + len;
    uint8_t *req = (uint8_t *)malloc(req_sz);
    size_t rsp_cap = sizeof(struct FpInvokeRspHdr) + len + 256u;
    if (rsp_cap < 4096u) rsp_cap = 4096u;
    uint8_t *rsp = (uint8_t *)malloc(rsp_cap);
    if (!req || !rsp) {
        free(req);
        free(rsp);
        return -1;
    }
    struct FpInvokeReqHdr hdr = {
        .cmd_id = 1u,
        .param_types = 2u, /* Static TMEM + p2 8-byte localtime_ms (0x0537) */
        .val_a = 0u,
        .val_b = 0u,
        .buf_len = len,
        .reserved = 0u,
    };
    memcpy(req, &hdr, sizeof(hdr));
    memcpy(req + sizeof(hdr), buf, len);

    if (sysctlbyname("kern.jinghu_fp_invoke", NULL, NULL, req, req_sz) != 0) {
        free(req);
        free(rsp);
        return -1;
    }

    int rc = -1;
    uint64_t deadline = mono_ms() + 15000ULL;
    while (mono_ms() < deadline) {
        usleep(1500);
        size_t got = rsp_cap;
        if (sysctlbyname("kern.jinghu_fp_invoke", rsp, &got, NULL, 0) != 0 ||
            got < sizeof(struct FpInvokeRspHdr)) {
            continue;
        }
        struct FpInvokeRspHdr rh;
        memcpy(&rh, rsp, sizeof(rh));
        if (rh.done) {
            uint32_t copy_n = (rh.buf_len < len) ? rh.buf_len : len;
            if (copy_n > 0 && got >= sizeof(rh) + copy_n) {
                memcpy(buf, rsp + sizeof(rh), copy_n);
            }
            uint32_t err = (rh.val_b != 0u) ? rh.val_b : rd_le32(buf + 12);
            if (out_err) *out_err = err;
            rc = (rh.rc == 0 && rh.tee_ret == 0) ? 0 : -1;
            break;
        }
    }
    free(req);
    free(rsp);
    return rc;
}

static int us_wakeup_sensor(uint8_t screen_idx, uint32_t *out_err)
{
    uint8_t wake[36] = {0};
    wake[0x21] = screen_idx;
    uint32_t err = 0;
    if (us_invoke(1002u, 9u, wake, sizeof(wake), &err) != 0 || err != 0u) {
        if (out_err) *out_err = err;
        return -1;
    }
    if (out_err) *out_err = 0u;
    return 0;
}

static int us_sleep_sensor(void)
{
    uint8_t slp[32] = {0};
    uint32_t err = 0;
    return (us_invoke(1002u, 8u, slp, sizeof(slp), &err) == 0 && err == 0u) ? 0 : -1;
}

static int us_capture_image(uint32_t mode, uint32_t *out_err)
{
    uint8_t buf[48] = {0};
    wr_le32(buf + 0x20, 0u);
    wr_le32(buf + 0x24, mode);
    buf[0x2D] = 0u;
    buf[0x2E] = 1u;
    for (int step = 0; step < 11; ++step) {
        uint32_t err = 0;
        if (us_invoke(1002u, 3u, buf, sizeof(buf), &err) != 0 || err != 0u) {
            if (out_err) *out_err = err;
            return -1;
        }
        buf[0x2D] = (uint8_t)(buf[0x2D] + 1u);
        if (buf[0x2E] == 0u) {
            if (out_err) *out_err = 0u;
            return 0;
        }
    }
    if (out_err) *out_err = 1024u;
    return -1;
}

static int us_capture_base_image(uint8_t base_type, uint32_t *out_err)
{
    uint8_t buf[48] = {0};
    wr_le32(buf + 0x20, 0u);
    wr_le32(buf + 0x24, 8u);
    buf[0x2C] = base_type;
    buf[0x2D] = 0u;
    buf[0x2E] = 1u;
    for (int step = 0; step < 11; ++step) {
        int fod_down = 0;
        if (fod_read_state(&fod_down, NULL) == 0 && fod_down != 0) {
            if (out_err) *out_err = 1177u; /* EventCenter::hasDownEvt abort */
            return -2;
        }
        uint32_t err = 0;
        if (us_invoke(1002u, 3u, buf, sizeof(buf), &err) != 0 || err != 0u) {
            if (out_err) *out_err = err;
            return -1;
        }
        buf[0x2D] = (uint8_t)(buf[0x2D] + 1u);
        if (buf[0x2E] == 0u) {
            if (out_err) *out_err = 0u;
            return 0;
        }
    }
    if (out_err) *out_err = 1024u;
    return -1;
}

/* UsFingerprintCore::updateBase (1001, 22, 0x1A8=424 B): commits empty-glass
 * ultrasonic baseline image into UsAlgo so enroll/auth preprocess succeeds! */
static int us_update_base(uint8_t base_status, uint8_t base_type, uint32_t *out_err)
{
    uint8_t buf[0x1A8] = {0};
    wr_le32(buf + 0x20, (uint32_t)base_status);
    wr_le32(buf + 0x24, (uint32_t)base_type);
    format_timestamp((char *)(buf + 0x28), 128);
    uint32_t err = 0;
    if (us_invoke(1001u, 22u, buf, sizeof(buf), &err) != 0 || err != 0u) {
        if (out_err) *out_err = err;
        return -1;
    }
    if (out_err) *out_err = 0u;
    return 0;
}

/* Stock Android UsFingerprintCore::tryCaptureBaseImageAndUpdateBase(base_type):
 * wakeupSensor(0) -> captureBaseImage(base_type) x4 -> updateBase(0, base_type) -> sleepSensor().
 * Critical for screen protectors & thermal drift: Android runs base_type=1 on enroll start,
 * base_type=3 on every enroll finger-lift, and base_type=4 on auth finger-lift! */
static int us_refresh_base(uint8_t base_type)
{
    int fod_down = 0;
    if (fod_read_state(&fod_down, NULL) == 0 && fod_down != 0) {
        return -2;
    }
    uint32_t err = 0;
    if (us_wakeup_sensor(0u, &err) != 0) {
        return -1;
    }
    int rc = us_capture_base_image(base_type, &err);
    if (rc == 0) {
        rc = us_update_base(0u, base_type, &err);
    }
    (void)us_sleep_sensor();
    return rc;
}

/* UsProductTest::factoryAfterMarketCalibrateTest (1003, 16, 0xD0=208 B):
 * Runs empty-glass ultrasonic sensor calibration and persists cali_0.so/cali_1.so
 * into MiTEE REE_FS (/var/db/jinghu-fp/reefs.bin) when CALI_STATE == 0. */
static int us_run_aftermarket_calibrate(uint32_t *out_err)
{
    uint8_t buf[0xD0] = {0};
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t now_us = (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000L);
    wr_le64(buf + 0x48, now_us);
    format_timestamp((char *)(buf + 0x50), 128);
    uint32_t err = 0;
    if (us_invoke(1003u, 16u, buf, sizeof(buf), &err) != 0 || err != 0u) {
        if (out_err) *out_err = err;
        return -1;
    }
    if (out_err) *out_err = 0u;
    return 0;
}

static int dijun_us_init(sheng_fpc_client *c, int force)
{
    if (!force && is_boot_initialized()) {
        if (c) c->ready = 1;
        return 0;
    }

    (void)fs_load_blob(c ? c->db_path : DIJUN_FP_REEFS_PATH);
    uint32_t info[4] = {0};
    if (get_ta_info(info) != 0 || info[2] == 0u) {
        if (upload_ta() != 0) return -1;
    }
    sysctl_set_int("kern.jinghu_fp_ctrl", 2);
    usleep(220000);
    if (get_ta_info(info) != 0 || info[3] == 0u) {
        sysctl_set_int("kern.jinghu_fp_ctrl", 20);
        for (int i = 0; i < 100; ++i) {
            usleep(50000);
            if (get_ta_info(info) == 0 && info[3] != 0u) break;
        }
    }
    if (get_ta_info(info) != 0 || info[3] == 0u) return -1;

    uint32_t err = 0;
    /* 1. Sensor::doWakeup(0xFF) */
    uint8_t wake[36] = {0};
    wake[0x21] = 0xFFu;
    if (us_invoke(1002u, 9u, wake, sizeof(wake), &err) != 0 || err != 0u) {
        sysctl_set_int("kern.jinghu_fp_ctrl", 4);
        usleep(120000);
        memset(wake, 0, sizeof(wake));
        wake[0x21] = 0xFFu;
        if (us_invoke(1002u, 9u, wake, sizeof(wake), &err) != 0 || err != 0u) return -1;
    }

    /* 2. SensorDetector::init */
    uint8_t sd_init[40] = {0};
    wr_le64(sd_init + 0x20, (uint64_t)time(NULL));
    if (us_invoke(1002u, 0u, sd_init, sizeof(sd_init), &err) != 0 || err != 0u) return -1;

    /* 3. SensorDetector::detectSensor */
    uint8_t det[48] = {0};
    if (us_invoke(1002u, 1u, det, sizeof(det), &err) != 0 || err != 0u) return -1;

    /* 4. UsSensor::init ("dijun" @ +0xEC, unlocked flag @ +0x12C = 1!) */
    uint8_t sinit[320] = {0};
    memcpy(sinit + 0xEC, "dijun", 5);
    sinit[0x12C] = 1u;
    if (us_invoke(1002u, 2u, sinit, sizeof(sinit), &err) != 0 || err != 0u) return -1;

    /* 5. UsAlgo::init (returns cali_state in ainit[0x34]; 0 = uncalibrated) */
    uint8_t ainit[312] = {0};
    wr_le32(ainit + 0x28, 1u);
    format_timestamp((char *)(ainit + 0x35), 64);
    if (us_invoke(1001u, 0u, ainit, sizeof(ainit), &err) != 0 || err != 0u) return -1;

    /* 5b. Auto-calibrate ultrasonic sensor on empty glass if REE_FS has no cali_0.so */
    int fod_down = 0;
    if (ainit[0x34] == 0u && (fod_read_state(&fod_down, NULL) != 0 || fod_down == 0)) {
        uint32_t cal_err = 0;
        if (us_run_aftermarket_calibrate(&cal_err) == 0) {
            memset(ainit, 0, sizeof(ainit));
            wr_le32(ainit + 0x28, 1u);
            format_timestamp((char *)(ainit + 0x35), 64);
            (void)us_invoke(1001u, 0u, ainit, sizeof(ainit), &err);
        }
    }

    /* 6. FingerprintCore::setActiveGroup(0) — force 99 -> 0 transition so ultrasonic TA
     *    always reloads the group slot table instead of short-circuiting 0 == 0! */
    uint8_t grp[0x124] = {0};
    const char *gp = "/data/vendor_de/0/fpdata";
    memcpy(grp + 0x24, gp, strlen(gp));
    wr_le32(grp + 0x20, 99u);
    (void)us_invoke(1000u, 0u, grp, sizeof(grp), &err);
    wr_le32(grp + 0x20, DIJUN_FP_GROUP);
    if (us_invoke(1000u, 0u, grp, sizeof(grp), &err) != 0 || err != 0u) return -1;

    /* 7. Baseline calibration capture + UsAlgo::updateBase(1001, 22), initFinish & sleepSensor */
    (void)us_refresh_base(1u);
    uint8_t fin[32] = {0};
    (void)us_invoke(1000u, 13u, fin, sizeof(fin), &err);
    (void)us_sleep_sensor();

    (void)fs_save_blob(c ? c->db_path : DIJUN_FP_REEFS_PATH);
    mark_boot_initialized();
    if (c) c->ready = 1;
    return 0;
}

static int is_no_finger_err(uint32_t err)
{
    return (err == GF_ERROR_PREPROCESS_FAILED ||
            err == GF_ERROR_PREPROCESS_FAIL_AND_RETRY ||
            err == GF_ERROR_INVALID_FINGER_PRESS);
}

static int rearm_authenticate(sheng_fpc_client *c)
{
    uint8_t cancel_buf[32] = {0};
    uint32_t err = 0;
    (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);
    usleep(8000);

    uint8_t auth_buf[56] = {0};
    wr_le32(auth_buf + 0x20, DIJUN_FP_GROUP);
    wr_le64(auth_buf + 0x28, 0ULL);
    if (us_invoke(1000u, 1u, auth_buf, sizeof(auth_buf), &err) == 0 && err == 0u) {
        gState.need_rearm = 0;
        gState.has_pending = 0;
        return 0;
    }

    sysctl_set_int("kern.jinghu_fp_ctrl", 4);
    usleep(80000);
    if (dijun_us_init(c, 1) != 0) return -1;
    memset(auth_buf, 0, sizeof(auth_buf));
    wr_le32(auth_buf + 0x20, DIJUN_FP_GROUP);
    wr_le64(auth_buf + 0x28, 0ULL);
    if (us_invoke(1000u, 1u, auth_buf, sizeof(auth_buf), &err) == 0 && err == 0u) {
        gState.need_rearm = 0;
        gState.has_pending = 0;
        return 0;
    }
    return -1;
}

/* ==================== sheng_fpc_bridge.h API ==================== */

int sheng_fpc_open(sheng_fpc_client *c, const char *db_path)
{
    if (!c) return -1;
    memset(c, 0, sizeof(*c));
    c->fd = -1;
    c->lock_fd = -1;
    const char *p = (db_path && db_path[0]) ? db_path : DIJUN_FP_REEFS_PATH;
    snprintf(c->db_path, sizeof(c->db_path), "%s", p);

    int irq = 0;
    if (sysctl_get_int("kern.jinghu_fp_irq", &irq) != 0) {
        return -1;
    }
    c->fd = 1;
    atomic_store(&gState.cancel_req, 0);
    gState.mode = DIJUN_MODE_IDLE;
    fod_set_mode(0);
    return 0;
}

void sheng_fpc_close(sheng_fpc_client *c)
{
    if (!c) return;
    fod_set_mode(0);
    sheng_fpc_unlock(c);
    c->fd = -1;
    c->ready = 0;
}

int sheng_fpc_lock(sheng_fpc_client *c)
{
    if (!c || c->fd < 0) return -1;
    if (c->lock_fd >= 0) return 0;
    mkdir(DIJUN_FP_DB_DIR, 0700);
    int fd = open(DIJUN_FP_LOCK_PATH, O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        close(fd);
        return -1;
    }
    c->lock_fd = fd;
    return 0;
}

void sheng_fpc_unlock(sheng_fpc_client *c)
{
    if (!c || c->lock_fd < 0) return;
    (void)flock(c->lock_fd, LOCK_UN);
    close(c->lock_fd);
    c->lock_fd = -1;
}

int sheng_fpc_prepare_sensor(sheng_fpc_client *c)
{
    return dijun_us_init(c, 0);
}

int sheng_fpc_ensure_ready(sheng_fpc_client *c)
{
    return dijun_us_init(c, 0);
}

int sheng_fpc_cancel(sheng_fpc_client *c)
{
    (void)c;
    atomic_store(&gState.cancel_req, 1);
    fod_set_mode(0);
    if (gState.mode != DIJUN_MODE_IDLE) {
        uint8_t cancel_buf[32] = {0};
        uint32_t err = 0;
        (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);
        gState.mode = DIJUN_MODE_IDLE;
        gState.need_rearm = 0;
        gState.has_pending = 0;
    }
    return 0;
}

int sheng_fpc_prepare_enroll(sheng_fpc_client *c, int32_t *ta_status)
{
    if (ta_status) *ta_status = -1;
    if (dijun_us_init(c, 0) != 0) return -1;

    atomic_store(&gState.cancel_req, 0);
    gState.has_pending = 0;

    uint8_t cancel_buf[32] = {0};
    uint32_t err = 0;
    (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);

    uint8_t pre_buf[40] = {0};
    if (us_invoke(1000u, 2u, pre_buf, sizeof(pre_buf), &err) != 0 || err != 0u) {
        if (ta_status) *ta_status = (int32_t)err;
        return -1;
    }
    uint64_t chal = rd_le64(pre_buf + 0x20);

    uint8_t enr_buf[112] = {0};
    wr_le32(enr_buf + 0x20, DIJUN_FP_GROUP);
    uint8_t tok[69] = {0};
    tok[0] = 0;
    wr_le64(tok + 1, chal);
    wr_le64(tok + 9, DIJUN_FP_GROUP);
    uint8_t zero_key[32] = {0};
    CCHmac(kCCHmacAlgSHA256, zero_key, sizeof(zero_key), tok, 37, tok + 37);
    memcpy(enr_buf + 0x25, tok, sizeof(tok));

    if (us_invoke(1000u, 3u, enr_buf, sizeof(enr_buf), &err) != 0 || err != 0u) {
        /* If session lost unlocked config, force re-init once and retry */
        if (dijun_us_init(c, 1) == 0 &&
            us_invoke(1000u, 2u, pre_buf, sizeof(pre_buf), &err) == 0 && err == 0u) {
            chal = rd_le64(pre_buf + 0x20);
            memset(enr_buf, 0, sizeof(enr_buf));
            wr_le32(enr_buf + 0x20, DIJUN_FP_GROUP);
            memset(tok, 0, sizeof(tok));
            wr_le64(tok + 1, chal);
            wr_le64(tok + 9, DIJUN_FP_GROUP);
            CCHmac(kCCHmacAlgSHA256, zero_key, sizeof(zero_key), tok, 37, tok + 37);
            memcpy(enr_buf + 0x25, tok, sizeof(tok));
            if (us_invoke(1000u, 3u, enr_buf, sizeof(enr_buf), &err) != 0 || err != 0u) {
                if (ta_status) *ta_status = (int32_t)err;
                return -1;
            }
        } else {
            if (ta_status) *ta_status = (int32_t)err;
            return -1;
        }
    }

    gState.mode = DIJUN_MODE_ENROLL;
    gState.enroll_total = 0u;
    gState.enroll_reported_rem = SHENG_FPC_ENROLL_STEPS;
    /* Match stock Android UsFingerprintCore::onEnrollRequested (tokens 17..24):
     * capture a fresh empty-glass baseline before the first enroll press! */
    (void)us_refresh_base(1u);
    fod_set_mode(1);
    if (ta_status) *ta_status = 0;
    return 0;
}

/* Display-asleep pre-wake wait: do not burn ultrasound power while OLED is off. */
int sheng_fpc_wait_finger_ex(sheng_fpc_client *c, unsigned timeout_ms, unsigned poll_ms,
                             sheng_fpc_cancel_cb cancelled, void *cancel_ctx,
                             int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    if (ta_status) *ta_status = 0;
    atomic_store(&gState.cancel_req, 0);

    unsigned step_ms = (poll_ms >= 20u && poll_ms <= 500u) ? poll_ms : 100u;
    uint64_t deadline = mono_ms() + (uint64_t)timeout_ms;
    while (mono_ms() < deadline) {
        if (atomic_load(&gState.cancel_req)) return 1;
        if (cancelled && cancelled(cancel_ctx)) return 1;
        usleep(step_ms * 1000u);
    }
    return 1;
}

/* Single ultrasonic frame capture + algo evaluation (used by wait_touch_ex). */
int sheng_fpc_capture_image(sheng_fpc_client *c, int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    if (ta_status) *ta_status = 0;

    if (gState.mode == DIJUN_MODE_ENROLL) {
        uint32_t cap_err = 0;
        (void)us_wakeup_sensor(0u, &cap_err);
        if (us_capture_image(1u, &cap_err) != 0) {
            (void)us_sleep_sensor();
            if (ta_status) *ta_status = (int32_t)cap_err;
            return 1;
        }
        uint8_t alg[448] = {0};
        alg[0x1B5] = 1u;
        format_timestamp((char *)(alg + 0x34), 64);
        uint32_t aerr = 0;
        int inv_rc = us_invoke(1001u, 1u, alg, sizeof(alg), &aerr);
        (void)us_sleep_sensor();
        if (inv_rc != 0) {
            if (ta_status) *ta_status = -1;
            return -1;
        }
        if (is_no_finger_err(aerr)) {
            return 1; /* No finger on ultrasonic zone */
        }
        gState.last_err = aerr;
        gState.last_grp = rd_le32(alg + 0x20);
        gState.last_fid = rd_le32(alg + 0x24);
        gState.last_rem = rd_le16(alg + 0x2C);
        gState.has_pending = 1;
        gState.last_touch_ms = mono_ms();
        if (ta_status) *ta_status = (int32_t)aerr;
        return 0;
    }

    if (gState.mode == DIJUN_MODE_IDENTIFY) {
        if (gState.need_rearm) {
            if (rearm_authenticate(c) != 0) {
                if (ta_status) *ta_status = -1;
                return -1;
            }
        }
        uint32_t cap_err = 0;
        (void)us_wakeup_sensor(0u, &cap_err);
        if (us_capture_image(2u, &cap_err) != 0) {
            (void)us_sleep_sensor();
            if (ta_status) *ta_status = (int32_t)cap_err;
            return 1;
        }
        uint8_t alg[532] = {0};
        alg[0x92] = 1u;
        format_timestamp((char *)(alg + 0x94), 64);
        uint32_t aerr = 0;
        int inv_rc = us_invoke(1001u, 2u, alg, sizeof(alg), &aerr);
        (void)us_sleep_sensor();
        if (inv_rc != 0) {
            if (ta_status) *ta_status = -1;
            return -1;
        }
        if (is_no_finger_err(aerr)) {
            return 1; /* No finger on ultrasonic zone */
        }
        if (aerr == GF_ERROR_ACQUIRED_PARTIAL ||
            aerr == GF_ERROR_ACQUIRED_IMAGER_DIRTY ||
            aerr == GF_ERROR_ALGO_DIRTY_FINGER) {
            gState.last_touch_ms = mono_ms();
            if (ta_status) *ta_status = -16;
            return 2; /* Partial/dirty touch: do not count toward lockout */
        }
        gState.last_err = aerr;
        gState.last_auth_20 = rd_le32(alg + 0x20);
        gState.last_auth_2c = rd_le64(alg + 0x2C);
        gState.last_grp = rd_le32(alg + 0x30);
        gState.last_fid = rd_le32(alg + 0x34);
        gState.has_pending = 1;
        gState.last_touch_ms = mono_ms();
        if (aerr == GF_SUCCESS && gState.last_fid != 0u) {
            gState.need_rearm = 1;
        }
        if (ta_status) *ta_status = (int32_t)aerr;
        return 0;
    }

    /* Presence detect fallback (IDLE): capture mode 2 and check if sensor detects a finger */
    uint32_t cap_err = 0;
    if (us_capture_image(8u, &cap_err) == 0) {
        return 1;
    }
    return 1;
}

int sheng_fpc_wait_touch_ex(sheng_fpc_client *c, unsigned timeout_ms, unsigned poll_ms,
                            sheng_fpc_cancel_cb cancelled, void *cancel_ctx,
                            int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    if (ta_status) *ta_status = 0;
    atomic_store(&gState.cancel_req, 0);

    /* Prefer hardware Synaptics S3910P FOD finger-down gate (kern.jinghu_fp_fod):
     * suppresses macOS UI clicks inside the under-display ultrasonic sensor zone
     * and avoids idle ultrasound/SPI polling until a finger actually touches down. */
    int fod_down = 0;
    uint32_t fod_seq = 0;
    int has_fod = (fod_read_state(&fod_down, &fod_seq) == 0);

    uint64_t deadline = mono_ms() + (uint64_t)timeout_ms;
    if (has_fod) {
        int armed_mode = (gState.mode == DIJUN_MODE_ENROLL) ? 1 :
                         (gState.mode == DIJUN_MODE_IDENTIFY) ? 2 : 0;
        if (armed_mode != 0) fod_set_mode(armed_mode);

        while (mono_ms() < deadline) {
            if (atomic_load(&gState.cancel_req)) return 1;
            if (cancelled && cancelled(cancel_ctx)) return 1;

            if (fod_read_state(&fod_down, &fod_seq) != 0) break;
            if (!fod_down) {
                usleep(15000);
                continue;
            }
            /* Finger just landed on FOD zone: match Android persist.vendor.sys.fp.fod.delay.fingerdown.ms (20ms) */
            usleep(25000);
            if (atomic_load(&gState.cancel_req) || (cancelled && cancelled(cancel_ctx))) return 1;

            while (mono_ms() < deadline) {
                if (atomic_load(&gState.cancel_req) || (cancelled && cancelled(cancel_ctx))) return 1;
                if (fod_read_state(&fod_down, &fod_seq) == 0 && !fod_down) break;
                int rc = sheng_fpc_capture_image(c, ta_status);
                if (rc == 0 || rc == 2 || rc < 0) {
                    return rc;
                }
                usleep(35000);
            }
        }
        return 1;
    }

    unsigned step_ms = (poll_ms >= 20u && poll_ms <= 250u) ? poll_ms : 50u;
    while (mono_ms() < deadline) {
        if (atomic_load(&gState.cancel_req)) return 1;
        if (cancelled && cancelled(cancel_ctx)) return 1;

        int rc = sheng_fpc_capture_image(c, ta_status);
        if (rc == 0 || rc == 2 || rc < 0) {
            return rc;
        }
        if (mono_ms() >= deadline) break;
        usleep(step_ms * 1000u);
    }
    return 1;
}

int sheng_fpc_wait_touch(sheng_fpc_client *c, unsigned timeout_ms, int32_t *ta_status)
{
    return sheng_fpc_wait_touch_ex(c, timeout_ms, 50u, NULL, NULL, ta_status);
}

int sheng_fpc_check_lost(sheng_fpc_client *c, int *lost, int32_t *ta_status)
{
    if (ta_status) *ta_status = 0;
    if (!c || c->fd < 0) {
        if (lost) *lost = 1;
        return -1;
    }
    int fod_down = 0;
    if (fod_read_state(&fod_down, NULL) == 0) {
        if (lost) *lost = (fod_down == 0) ? 1 : 0;
        return 0;
    }
    uint64_t elapsed = mono_ms() - gState.last_touch_ms;
    if (lost) *lost = (elapsed >= 420ULL) ? 1 : 0;
    return 0;
}

int sheng_fpc_wait_release(sheng_fpc_client *c, unsigned max_ms)
{
    if (!c || c->fd < 0) return 0;
    int fod_down = 0;
    if (fod_read_state(&fod_down, NULL) == 0) {
        uint64_t cap = mono_ms() + (uint64_t)max_ms;
        while (mono_ms() < cap) {
            if (atomic_load(&gState.cancel_req)) return 0;
            if (fod_read_state(&fod_down, NULL) != 0 || fod_down == 0) {
                usleep(30000); /* brief lift debounce */
                /* Stock Android UsFingerprintCore::onEnrollUpEvt (base_type=3) / onAuthUpEvt (base_type=4):
                 * refresh empty-glass baseline on every finger lift so thermal drift & screen protectors converge! */
                if (!atomic_load(&gState.cancel_req)) {
                    if (gState.mode == DIJUN_MODE_ENROLL) {
                        (void)us_refresh_base(3u);
                    } else if (gState.mode == DIJUN_MODE_IDENTIFY) {
                        (void)us_refresh_base(4u);
                    }
                }
                return 0;
            }
            usleep(20000);
        }
        return 1; /* finger still down on FOD zone */
    }
    uint64_t target = gState.last_touch_ms + 420ULL;
    uint64_t cap = mono_ms() + (uint64_t)max_ms;
    if (target > cap) target = cap;
    while (mono_ms() < target) {
        if (atomic_load(&gState.cancel_req)) return 0;
        usleep(25000);
    }
    return 0;
}

int sheng_fpc_enroll_step(sheng_fpc_client *c, uint32_t *remaining, int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    if (!gState.has_pending) {
        if (remaining) *remaining = SHENG_FPC_ENROLL_STEPS;
        if (ta_status) *ta_status = -16;
        return 0;
    }
    gState.has_pending = 0;
    uint32_t raw_rem = gState.last_rem;

    if (gState.last_err == GF_SUCCESS) {
        if (raw_rem == 0u) {
            gState.enroll_reported_rem = 0u;
            if (remaining) *remaining = 0u;
            if (ta_status) *ta_status = 0;
        } else {
            if (gState.enroll_total == 0u || raw_rem >= gState.enroll_total) {
                gState.enroll_total = (uint16_t)(raw_rem + 1u);
            }
            uint32_t scaled = (raw_rem * SHENG_FPC_ENROLL_STEPS + gState.enroll_total - 1u) / gState.enroll_total;
            if (scaled < 1u) scaled = 1u;
            if (scaled >= gState.enroll_reported_rem && gState.enroll_reported_rem > 1u) {
                scaled = gState.enroll_reported_rem - 1u;
            }
            int advanced = (scaled < gState.enroll_reported_rem);
            gState.enroll_reported_rem = scaled;
            if (remaining) *remaining = scaled;
            /* Return 6 when TA accepted a sample (>10 steps) so biometricd still emits progress */
            if (ta_status) *ta_status = advanced ? 0 : 6;
        }
    } else if (gState.last_err == GF_ERROR_DUPLICATE_AREA ||
               gState.last_err == GF_ERROR_ACQUIRED_PARTIAL ||
               gState.last_err == GF_ERROR_ACQUIRED_IMAGER_DIRTY ||
               gState.last_err == GF_ERROR_ALGO_DIRTY_FINGER ||
               gState.last_err == GF_ERROR_DUPLICATE_FINGER) {
        /* Prompt user to lift & press again (lift triggers onEnrollUpEvt updateBase(3)) */
        if (remaining) *remaining = gState.enroll_reported_rem;
        if (ta_status) *ta_status = -16;
    } else {
        if (remaining) *remaining = gState.enroll_reported_rem;
        if (ta_status) *ta_status = -2;
    }
    return 0;
}

int sheng_fpc_end_enroll(sheng_fpc_client *c, uint32_t *fid, int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    uint32_t grp = DIJUN_FP_GROUP;
    uint32_t enrolled_fid = gState.last_fid;
    uint8_t sv[40] = {0};
    wr_le32(sv + 0x20, grp);
    wr_le32(sv + 0x24, enrolled_fid);
    uint32_t err = 0;
    if (us_invoke(1000u, 9u, sv, sizeof(sv), &err) != 0 || err != 0u) {
        if (ta_status) *ta_status = (int32_t)(err ? err : 1u);
        gState.mode = DIJUN_MODE_IDLE;
        fod_set_mode(0);
        return -2;
    }
    uint8_t post[32] = {0};
    (void)us_invoke(1000u, 4u, post, sizeof(post), &err);
    gState.mode = DIJUN_MODE_IDLE;
    fod_set_mode(0);
    if (fid) *fid = enrolled_fid;
    if (ta_status) *ta_status = 0;
    return fs_save_blob(c->db_path);
}

int sheng_fpc_begin_identify(sheng_fpc_client *c, uint32_t *enrolled_count, int32_t *ta_status)
{
    if (ta_status) *ta_status = -1;
    if (dijun_us_init(c, 0) != 0) return -1;

    sheng_fpc_fid fids[SHENG_FPC_MAX_IDENTITIES];
    uint32_t cnt = 0;
    int32_t l_st = -1;
    if (sheng_fpc_list(c, fids, SHENG_FPC_MAX_IDENTITIES, &cnt, &l_st) != 0) {
        if (ta_status) *ta_status = l_st;
        return -1;
    }
    if (enrolled_count) *enrolled_count = cnt;
    if (cnt == 0u) {
        if (ta_status) *ta_status = 0;
        return -2;
    }
    atomic_store(&gState.cancel_req, 0);
    if (rearm_authenticate(c) != 0) {
        if (ta_status) *ta_status = -1;
        return -1;
    }
    gState.mode = DIJUN_MODE_IDENTIFY;
    fod_set_mode(2);
    if (ta_status) *ta_status = 0;
    return 0;
}

int sheng_fpc_identify(sheng_fpc_client *c, uint32_t *matched_fid, uint32_t *matched,
                       int32_t *ta_status)
{
    if (!c || c->fd < 0) return -1;
    if (matched_fid) *matched_fid = 0;
    if (matched) *matched = 0;
    if (ta_status) *ta_status = 0;

    if (!gState.has_pending) {
        return 0;
    }
    gState.has_pending = 0;
    if (gState.last_err == GF_SUCCESS && gState.last_fid != 0u) {
        if (matched_fid) *matched_fid = gState.last_fid;
        if (matched) *matched = 1u;
    } else {
        if (matched_fid) *matched_fid = 0u;
        if (matched) *matched = 0u;
    }
    return 0;
}

int sheng_fpc_identify_update(sheng_fpc_client *c, int *updated)
{
    if (updated) *updated = 0;
    if (!c || c->fd < 0) return -1;
    if (gState.last_err == GF_SUCCESS && gState.last_fid != 0u) {
        /* UsFingerprintCore::onAfterAuthSuccess (1000, 12, 52B) */
        uint8_t done_buf[52] = {0};
        wr_le32(done_buf + 0x20, gState.last_auth_20);
        wr_le64(done_buf + 0x24, gState.last_auth_2c);
        wr_le32(done_buf + 0x2C, gState.last_fid);
        uint32_t err = 0;
        if (us_invoke(1000u, 12u, done_buf, sizeof(done_buf), &err) == 0 && err == 0u) {
            if (done_buf[0x30] != 0u) {
                if (fs_save_blob(c->db_path) == 0 && updated) {
                    *updated = 1;
                }
            }
        }
        gState.last_fid = 0u;
    }
    return 0;
}

int sheng_fpc_list(sheng_fpc_client *c, sheng_fpc_fid *out, uint32_t max, uint32_t *count,
                   int32_t *ta_status)
{
    if (count) *count = 0;
    if (ta_status) *ta_status = -1;
    if (dijun_us_init(c, 0) != 0) return -1;

    uint8_t buf[116] = {0};
    uint32_t err = 0;
    if (us_invoke(1000u, 7u, buf, sizeof(buf), &err) != 0 || err != 0u) {
        if (ta_status) *ta_status = (int32_t)(err ? err : 1u);
        return -2;
    }
    uint32_t cnt = 0;
    for (uint32_t i = 0; i < 10u; ++i) {
        uint32_t fid = rd_le32(buf + 0x4C + i * 4u);
        if (fid != 0u) {
            if (cnt < max) {
                out[cnt].fid = fid;
                out[cnt].ta_status = 0u;
            }
            cnt++;
        }
    }
    if (cnt > SHENG_FPC_MAX_IDENTITIES) cnt = SHENG_FPC_MAX_IDENTITIES;
    if (count) *count = cnt;
    if (ta_status) *ta_status = 0;
    return 0;
}

int sheng_fpc_delete(sheng_fpc_client *c, uint32_t fid, int32_t *ta_status)
{
    if (ta_status) *ta_status = -1;
    if (dijun_us_init(c, 0) != 0) return -1;

    uint8_t buf[124] = {0};
    wr_le32(buf + 0x20, DIJUN_FP_GROUP);
    wr_le32(buf + 0x24, fid);
    uint32_t err = 0;
    if (us_invoke(1000u, 6u, buf, sizeof(buf), &err) != 0 || err != 0u) {
        if (ta_status) *ta_status = (int32_t)(err ? err : 1u);
        return -2;
    }
    if (ta_status) *ta_status = 0;
    return fs_save_blob(c ? c->db_path : DIJUN_FP_REEFS_PATH);
}

int sheng_fpc_save_db(sheng_fpc_client *c)
{
    return fs_save_blob(c ? c->db_path : DIJUN_FP_REEFS_PATH);
}

int sheng_fpc_arm_bio_unlock(sheng_fpc_client *c)
{
    (void)c;
    int val = 1;
    return sysctlbyname("kern.jinghu_fp_bio_unlock", NULL, NULL, &val, sizeof(val)) == 0 ? 0 : -1;
}

int sheng_fpc_add_acm_match(sheng_fpc_client *c, const sheng_fpc_acm_match *match)
{
    (void)c;
    if (!match || match->acm_context_len < 16u || match->acm_context_len > sizeof(match->acm_context)) {
        errno = EINVAL;
        return -1;
    }
    return sysctlbyname("kern.jinghu_fp_acm_match", NULL, NULL,
                        (void *)match->acm_context, match->acm_context_len) == 0 ? 0 : -1;
}
