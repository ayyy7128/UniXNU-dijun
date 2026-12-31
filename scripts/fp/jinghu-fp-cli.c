// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * jinghu-fp-cli.c — Native macOS 27.3 CLI for Xiaomi 15S Pro (dijun / XRING O1)
 *                   Goodix Ultrasonic (Pacific MP, 76x80, chip 0x0101020A) sensor
 *                   via MiTEE FF-A kernel bridge (TA UUID a734ee00-d6a1-4244-aa50-7c99719e7b7f).
 *
 * Verified 1:1 against stock dijun /odm/lib64/libgf_hal.so & live silicon:
 *   - TEEC_InvokeCommand(cmd_id=1, paramTypes=0x0537, p2=&localtime_ms)
 *   - Target 1002 (UsSensor):  9=doWakeup, 0=preDetect, 1=detectSensor, 2=init("dijun"), 3=captureImage/Base, 5=getIrq, 8=sleep
 *   - Target 1001 (UsAlgo):    0=init, 1=enrollImage, 2=authImage
 *   - Target 1000 (FpCore):    0=setActiveGroup, 1=authenticate, 2=preEnroll, 3=enroll, 4=postEnroll,
 *                              6=remove, 7=enumerate, 8=cancel, 9=saveTemplates, 12=onAfterAuthSuccess, 13=initFinish
 */

#include <CommonCrypto/CommonHMAC.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#define FP_DB_DIR         "/var/db/jinghu-fp"
#define FP_REEFS_PATH     "/var/db/jinghu-fp/reefs.bin"
#define FP_LOCK_PATH      "/var/db/jinghu-fp/.lock"
#define FP_INIT_STAMP     "/var/db/jinghu-fp/init_boot_uuid"
#define FP_DEFAULT_GROUP  0u

static volatile sig_atomic_t g_stop = 0;

static void handle_stop_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static void install_signal_handlers(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_stop_signal;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
}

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

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void format_timestamp(char *out, size_t cap)
{
    time_t t = time(NULL);
    struct tm tm_now;
    localtime_r(&t, &tm_now);
    snprintf(out, cap, "%04d%02d%02d_%02d%02d%02d",
             tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
             tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec);
}

static int open_op_lock(void)
{
    mkdir(FP_DB_DIR, 0700);
    int fd = open(FP_LOCK_PATH, O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX) != 0) {
        close(fd);
        return -1;
    }
    return fd;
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
    snprintf(buf, cap, "%s/%s", FP_DB_DIR, name);
    if (access(buf, R_OK) == 0) return buf;
    snprintf(buf, cap, "/Users/unixnu/%s", name);
    if (access(buf, R_OK) == 0) return buf;
    return NULL;
}

static int sysctl_set_int(const char *name, int v)
{
    return sysctlbyname(name, NULL, NULL, &v, sizeof(v));
}

static int get_ta_info(uint32_t info[4])
{
    size_t sz = 16;
    return sysctlbyname("kern.jinghu_fp_ta_data", info, &sz, NULL, 0);
}

static int get_boot_uuid(char *buf, size_t cap)
{
    size_t sz = cap - 1;
    if (sysctlbyname("kern.bootsessionuuid", buf, &sz, NULL, 0) != 0) return -1;
    buf[sz] = '\0';
    return 0;
}

static int is_boot_initialized(void)
{
    uint32_t info[4] = {};
    if (get_ta_info(info) != 0 || info[3] == 0u) return 0;
    char cur[128] = {};
    if (get_boot_uuid(cur, sizeof(cur)) != 0) return 0;
    int fd = open(FP_INIT_STAMP, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return 0;
    char saved[128] = {};
    ssize_t n = read(fd, saved, sizeof(saved) - 1);
    close(fd);
    if (n <= 0) return 0;
    saved[n] = '\0';
    while (n > 0 && (saved[n - 1] == '\n' || saved[n - 1] == '\r')) saved[--n] = '\0';
    return strcmp(cur, saved) == 0;
}

static void mark_boot_initialized(void)
{
    char cur[128] = {};
    if (get_boot_uuid(cur, sizeof(cur)) != 0) return;
    int fd = open(FP_INIT_STAMP, O_CREAT | O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (fd >= 0) {
        (void)write(fd, cur, strlen(cur));
        close(fd);
    }
}

static int fs_load_blob(void)
{
    size_t len = 0;
    uint8_t *blob = read_file_all(FP_REEFS_PATH, &len);
    if (!blob) return 0;
    int rc = sysctlbyname("kern.jinghu_fp_fs_blob", NULL, NULL, blob, len);
    free(blob);
    return rc;
}

static int fs_save_blob(void)
{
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
    mkdir(FP_DB_DIR, 0700);
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp.%d", FP_REEFS_PATH, (int)getpid());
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
    if (rename(tmp, FP_REEFS_PATH) != 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

static int upload_ta(void)
{
    char path[256];
    if (!resolve_asset("gf_ta.ta", path, sizeof(path))) {
        fprintf(stderr, "Missing gf_ta.ta\n");
        return -1;
    }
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
    size_t rsp_cap = sizeof(struct FpInvokeRspHdr) + len + 64u;
    if (rsp_cap < 4096u) rsp_cap = 4096u;
    uint8_t *rsp = (uint8_t *)malloc(rsp_cap);
    if (!req || !rsp) {
        free(req);
        free(rsp);
        return -1;
    }
    struct FpInvokeReqHdr hdr = {
        .cmd_id = 1u,
        .param_types = 2u, /* Static TMEM + p2 8-byte localtime_ms */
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
    uint64_t deadline = now_ms() + 15000ULL;
    while (now_ms() < deadline) {
        usleep(1500);
        size_t got = rsp_cap;
        if (sysctlbyname("kern.jinghu_fp_invoke", rsp, &got, NULL, 0) != 0 || got < sizeof(struct FpInvokeRspHdr)) {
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

static int us_capture_image(uint32_t mode, uint32_t *out_err)
{
    uint8_t buf[48] = {};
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
    uint8_t buf[48] = {};
    wr_le32(buf + 0x20, 0u);
    wr_le32(buf + 0x24, 8u);
    buf[0x2C] = base_type;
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

static int us_update_base(uint8_t base_status, uint8_t base_type, uint32_t *out_err)
{
    uint8_t buf[0x1A8] = {};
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

static int us_run_aftermarket_calibrate(uint32_t *out_err)
{
    uint8_t buf[0xD0] = {};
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

static int do_init(int force)
{
    if (!force && is_boot_initialized()) return 0;

    (void)fs_load_blob();
    uint32_t info[4] = {};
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
    if (get_ta_info(info) != 0 || info[3] == 0u) {
        fprintf(stderr, "Failed to open dijun ultrasonic GF_TA session\n");
        return -1;
    }

    uint32_t err = 0;
    /* 1. Sensor::doWakeup(0xFF) */
    uint8_t wake[36] = {};
    wake[0x21] = 0xFFu;
    if (us_invoke(1002u, 9u, wake, sizeof(wake), &err) != 0 || err != 0u) {
        sysctl_set_int("kern.jinghu_fp_ctrl", 4);
        usleep(120000);
        memset(wake, 0, sizeof(wake));
        wake[0x21] = 0xFFu;
        if (us_invoke(1002u, 9u, wake, sizeof(wake), &err) != 0 || err != 0u) {
            fprintf(stderr, "UsSensor::doWakeup failed (err=%u)\n", err);
            return -1;
        }
    }

    /* 2. SensorDetector::init */
    uint8_t sd_init[40] = {};
    wr_le64(sd_init + 0x20, (uint64_t)time(NULL));
    if (us_invoke(1002u, 0u, sd_init, sizeof(sd_init), &err) != 0 || err != 0u) {
        fprintf(stderr, "SensorDetector::init failed (err=%u)\n", err);
        return -1;
    }

    /* 3. SensorDetector::detectSensor */
    uint8_t det[48] = {};
    if (us_invoke(1002u, 1u, det, sizeof(det), &err) != 0 || err != 0u) {
        fprintf(stderr, "SensorDetector::detectSensor failed (err=%u)\n", err);
        return -1;
    }

    /* 4. UsSensor::init ("dijun" @ +0xEC, unlocked flag @ +0x12C = 1!) */
    uint8_t sinit[320] = {};
    memcpy(sinit + 0xEC, "dijun", 5);
    sinit[0x12C] = 1u;
    if (us_invoke(1002u, 2u, sinit, sizeof(sinit), &err) != 0 || err != 0u) {
        fprintf(stderr, "UsSensor::init failed (err=%u)\n", err);
        return -1;
    }

    /* 5. UsAlgo::init (ainit[0x34] reports cali_state; 0 = uncalibrated) */
    uint8_t ainit[312] = {};
    wr_le32(ainit + 0x28, 1u);
    format_timestamp((char *)(ainit + 0x35), 64);
    if (us_invoke(1001u, 0u, ainit, sizeof(ainit), &err) != 0 || err != 0u) {
        fprintf(stderr, "UsAlgo::init failed (err=%u)\n", err);
        return -1;
    }
    if (ainit[0x34] == 0u) {
        uint32_t cal_err = 0;
        if (us_run_aftermarket_calibrate(&cal_err) == 0) {
            memset(ainit, 0, sizeof(ainit));
            wr_le32(ainit + 0x28, 1u);
            format_timestamp((char *)(ainit + 0x35), 64);
            (void)us_invoke(1001u, 0u, ainit, sizeof(ainit), &err);
        } else {
            fprintf(stderr, "UsProductTest::aftermarketCali warning (err=%u)\n", cal_err);
        }
    }

    /* 6. FingerprintCore::setActiveGroup(0) — force 99 -> 0 transition so ultrasonic TA
     *    always reloads the group slot table instead of short-circuiting 0 == 0! */
    uint8_t grp[0x124] = {};
    const char *gp = "/data/vendor_de/0/fpdata";
    memcpy(grp + 0x24, gp, strlen(gp));
    wr_le32(grp + 0x20, 99u);
    (void)us_invoke(1000u, 0u, grp, sizeof(grp), &err);
    wr_le32(grp + 0x20, FP_DEFAULT_GROUP);
    if (us_invoke(1000u, 0u, grp, sizeof(grp), &err) != 0 || err != 0u) {
        fprintf(stderr, "FingerprintCore::setActiveGroup failed (err=%u)\n", err);
        return -1;
    }

    /* 7. Baseline calibration capture + UsAlgo::updateBase(1001, 22) & initFinish */
    uint32_t base_err = 0;
    if (us_capture_base_image(1u, &base_err) == 0) {
        if (us_update_base(0u, 1u, &base_err) != 0) {
            fprintf(stderr, "UsAlgo::updateBase warning (err=%u)\n", base_err);
        }
    }
    uint8_t fin[32] = {};
    (void)us_invoke(1000u, 13u, fin, sizeof(fin), &err);

    (void)fs_save_blob();
    mark_boot_initialized();
    return 0;
}

static int do_enumerate(uint32_t *fids_out, uint32_t max_fids, uint32_t *count_out)
{
    uint8_t buf[116] = {};
    uint32_t err = 0;
    if (us_invoke(1000u, 7u, buf, sizeof(buf), &err) != 0 || err != 0u) return -1;
    /* Verified in libgf_hal_dijun.so (0x35ba4): +0x24=group_ids[10], +0x4C=finger_ids[10] */
    uint32_t cnt = 0;
    for (uint32_t i = 0; i < 10u; ++i) {
        uint32_t fid = rd_le32(buf + 0x4C + i * 4u);
        if (fid != 0u) {
            if (cnt < max_fids) fids_out[cnt] = fid;
            cnt++;
        }
    }
    if (count_out) *count_out = cnt;
    return 0;
}

static void play_sound_async(const char *path)
{
    if (!path || access(path, R_OK) != 0) return;
    char *args[] = { (char *)"/usr/bin/afplay", (char *)"-v", (char *)"0.4", (char *)path, NULL };
    char *env[]  = { (char *)"PATH=/usr/bin:/bin", NULL };
    posix_spawn_file_actions_t act;
    posix_spawn_file_actions_init(&act);
    posix_spawn_file_actions_addopen(&act, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&act, 1, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&act, 2, "/dev/null", O_WRONLY, 0);
    pid_t pid = -1;
    (void)posix_spawn(&pid, "/usr/bin/afplay", &act, NULL, args, env);
    posix_spawn_file_actions_destroy(&act);
}

static int do_enroll(uint32_t idle_sec)
{
    if (do_init(0) != 0) return 1;
    uint8_t cancel_buf[32] = {};
    uint32_t err = 0;
    (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);

    uint8_t pre_buf[40] = {};
    if (us_invoke(1000u, 2u, pre_buf, sizeof(pre_buf), &err) != 0 || err != 0u) {
        fprintf(stderr, "preEnroll failed (err=%u)\n", err);
        return 1;
    }
    uint64_t chal = rd_le64(pre_buf + 0x20);

    uint8_t enr_buf[112] = {};
    wr_le32(enr_buf + 0x20, FP_DEFAULT_GROUP);
    uint8_t tok[69] = {};
    tok[0] = 0;
    wr_le64(tok + 1, chal);
    wr_le64(tok + 9, FP_DEFAULT_GROUP);
    uint8_t zero_key[32] = {};
    CCHmac(kCCHmacAlgSHA256, zero_key, sizeof(zero_key), tok, 37, tok + 37);
    memcpy(enr_buf + 0x25, tok, sizeof(tok));

    if (us_invoke(1000u, 3u, enr_buf, sizeof(enr_buf), &err) != 0 || err != 0u) {
        fprintf(stderr, "FingerprintCore::enroll failed (err=%u)\n", err);
        return 1;
    }

    printf("Ultrasonic enrollment started (idle timeout %us). Press ultrasonic zone & lift...\n", idle_sec);
    fflush(stdout);
    play_sound_async("/System/Library/Sounds/Pop.aiff");

    uint64_t idle_deadline = now_ms() + (uint64_t)idle_sec * 1000ULL;
    uint64_t hard_deadline = now_ms() + 240000ULL;
    int rc = 1;
    while (!g_stop && now_ms() < idle_deadline && now_ms() < hard_deadline) {
        uint32_t cap_err = 0;
        if (us_capture_image(1u, &cap_err) == 0) {
            uint8_t alg[448] = {};
            alg[0x1B5] = 1u;
            format_timestamp((char *)(alg + 0x34), 64);
            uint32_t aerr = 0;
            if (us_invoke(1001u, 1u, alg, sizeof(alg), &aerr) == 0) {
                uint32_t grp = rd_le32(alg + 0x20);
                (void)grp;
                uint32_t fid = rd_le32(alg + 0x24);
                uint16_t rem = rd_le16(alg + 0x2C);
                if (aerr == 0u) {
                    idle_deadline = now_ms() + (uint64_t)idle_sec * 1000ULL;
                    printf("Captured! fid=%u remaining=%u\n", fid, rem);
                    fflush(stdout);
                    if (rem == 0u) {
                        uint8_t sv[40] = {};
                        wr_le32(sv + 0x20, FP_DEFAULT_GROUP);
                        wr_le32(sv + 0x24, fid);
                        if (us_invoke(1000u, 9u, sv, sizeof(sv), &err) == 0 && err == 0u) {
                            uint8_t post[32] = {};
                            (void)us_invoke(1000u, 4u, post, sizeof(post), &err);
                            if (fs_save_blob() == 0) {
                                printf("Enrolled and saved fid=%u successfully!\n", fid);
                                fflush(stdout);
                                play_sound_async("/System/Library/Sounds/Glass.aiff");
                                rc = 0;
                            }
                        }
                        break;
                    } else {
                        play_sound_async("/System/Library/Sounds/Tink.aiff");
                    }
                    usleep(450000);
                } else if (aerr == 1047u || aerr == 1013u || aerr == 1014u || aerr == 1103u) {
                    printf("Adjust finger slightly (err=%u, remaining=%u)...\n", aerr, rem);
                    fflush(stdout);
                    usleep(350000);
                }
            }
        }
        usleep(60000);
    }
    if (rc != 0) {
        (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);
    }
    return rc;
}

static int do_identify(uint32_t timeout_ms)
{
    if (do_init(0) != 0) return 2;
    uint32_t fids[16] = {};
    uint32_t cnt = 0;
    if (do_enumerate(fids, 16u, &cnt) == 0 && cnt == 0u) {
        return 2; /* No enrolled fingers */
    }

    uint8_t cancel_buf[32] = {};
    uint32_t err = 0;
    (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);

    uint8_t auth_buf[56] = {};
    wr_le32(auth_buf + 0x20, FP_DEFAULT_GROUP);
    wr_le64(auth_buf + 0x28, 0ULL);
    if (us_invoke(1000u, 1u, auth_buf, sizeof(auth_buf), &err) != 0 || err != 0u) {
        return 1;
    }

    uint64_t deadline = now_ms() + (uint64_t)timeout_ms;
    int matched = 0;
    while (!g_stop && now_ms() < deadline) {
        uint32_t cap_err = 0;
        if (us_capture_image(2u, &cap_err) == 0) {
            uint8_t alg[532] = {};
            alg[0x92] = 1u;
            format_timestamp((char *)(alg + 0x94), 64);
            uint32_t aerr = 0;
            if (us_invoke(1001u, 2u, alg, sizeof(alg), &aerr) == 0) {
                uint32_t grp = rd_le32(alg + 0x30);
                uint32_t fid = rd_le32(alg + 0x34);
                if (aerr == 0u && fid != 0u) {
                    matched = 1;
                    printf("MATCH fid=%u grp=%u\n", fid, grp);
                    fflush(stdout);
                    uint8_t done_buf[52] = {};
                    wr_le32(done_buf + 0x20, rd_le32(alg + 0x20));
                    wr_le64(done_buf + 0x24, rd_le64(alg + 0x2C));
                    wr_le32(done_buf + 0x2C, fid);
                    (void)us_invoke(1000u, 12u, done_buf, sizeof(done_buf), &err);
                    (void)fs_save_blob();
                    break;
                }
            }
        }
        usleep(50000);
    }
    (void)us_invoke(1000u, 8u, cancel_buf, sizeof(cancel_buf), &err);
    return matched ? 0 : 1;
}

static int do_remove(uint32_t fid)
{
    if (do_init(0) != 0) return 1;
    uint8_t buf[124] = {};
    wr_le32(buf + 0x20, FP_DEFAULT_GROUP);
    wr_le32(buf + 0x24, fid);
    uint32_t err = 0;
    if (us_invoke(1000u, 6u, buf, sizeof(buf), &err) != 0 || err != 0u) {
        fprintf(stderr, "FingerprintCore::remove(%u) failed (err=%u)\n", fid, err);
        return 1;
    }
    (void)fs_save_blob();
    printf("Removed fid=%u\n", fid);
    fflush(stdout);
    return 0;
}

int main(int argc, char **argv)
{
    install_signal_handlers();
    if (argc < 2) {
        fprintf(stderr, "Usage: %s init|list|enroll [sec]|identify [ms]|remove|delete <fid>|save\n", argv[0]);
        return 2;
    }
    int lockfd = open_op_lock();
    if (lockfd < 0) {
        fprintf(stderr, "Failed to acquire %s\n", FP_LOCK_PATH);
        return 1;
    }

    int rc = 0;
    const char *cmd = argv[1];
    if (strcmp(cmd, "init") == 0) {
        rc = (do_init(argc > 2 && strcmp(argv[2], "--force") == 0) == 0) ? 0 : 1;
        if (rc == 0) printf("OK\n");
    } else if (strcmp(cmd, "list") == 0) {
        if (do_init(0) != 0) {
            rc = 1;
        } else {
            uint32_t fids[16] = {};
            uint32_t cnt = 0;
            if (do_enumerate(fids, 16u, &cnt) != 0) {
                rc = 1;
            } else {
                printf("count=%u", cnt);
                for (uint32_t i = 0; i < cnt; ++i) printf(" %u", fids[i]);
                printf("\n");
                for (uint32_t i = 0; i < cnt; ++i) printf("fid=%u\n", fids[i]);
            }
        }
    } else if (strcmp(cmd, "enroll") == 0) {
        uint32_t sec = (argc > 2) ? (uint32_t)strtoul(argv[2], NULL, 10) : 40u;
        if (sec < 5u || sec > 120u) sec = 40u;
        rc = do_enroll(sec);
    } else if (strcmp(cmd, "identify") == 0) {
        uint32_t ms = (argc > 2) ? (uint32_t)strtoul(argv[2], NULL, 10) : 10000u;
        if (ms < 1000u || ms > 120000u) ms = 60000u;
        rc = do_identify(ms);
    } else if ((strcmp(cmd, "remove") == 0 || strcmp(cmd, "delete") == 0) && argc > 2) {
        rc = do_remove((uint32_t)strtoul(argv[2], NULL, 10));
    } else if (strcmp(cmd, "save") == 0) {
        rc = (fs_save_blob() == 0) ? 0 : 1;
    } else {
        fprintf(stderr, "Unknown command: %s\n", cmd);
        rc = 2;
    }

    close(lockfd);
    return rc;
}
