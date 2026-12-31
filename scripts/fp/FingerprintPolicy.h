/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef JINGHU_FP_POLICY_H
#define JINGHU_FP_POLICY_H

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#define JINGHU_FP_DB_DIR              "/var/db/jinghu-fp"
#define JINGHU_FP_OWNER_FILE          "/var/db/jinghu-fp/owner_uid"
#define JINGHU_FP_REEFS_FILE          "/var/db/jinghu-fp/reefs.bin"
#define JINGHU_FP_SUDO_DISABLED       "/var/db/jinghu-fp/sudo_disabled"
#define JINGHU_FP_SCREENSAVER_ENABLED "/var/db/jinghu-fp/screensaver_enabled"
#define JINGHU_FP_LOCKSCREEN_DISABLED "/var/db/jinghu-fp/lockscreen_disabled"
#define JINGHU_FP_UNLOCK_TICKET       "/var/run/jinghu-fp-unlock-ticket"
#define JINGHU_FP_CLI_PATH            "/Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint/jinghu-fp-cli"
/* Empty REE_FS blob is ~2 KiB; one enrolled Goodix 3956 template is ~2.7 MiB. */
#define JINGHU_FP_MIN_ENROLLED_BYTES  450000

static inline int jinghu_fp_owner_parse(const char *buf, uid_t *uid)
{
    if (!buf || !uid || buf[0] < '0' || buf[0] > '9') return -1;
    errno = 0;
    char *end = NULL;
    unsigned long v = strtoul(buf, &end, 10);
    if (*end == '\n') ++end;
    if (errno || *end || v == 0 || v > 0xfffffffeUL) return -1;
    *uid = (uid_t)v;
    return 0;
}

static inline int jinghu_fp_owner_metadata(const struct stat *st)
{
    return st && S_ISREG(st->st_mode) && st->st_uid == 0 && !(st->st_mode & 077) && st->st_nlink == 1;
}

static inline int jinghu_fp_owner_uid(uid_t *uid)
{
    int fd = open(JINGHU_FP_OWNER_FILE, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return -1;
    struct stat st;
    char buf[32];
    if (fstat(fd, &st) != 0 || !jinghu_fp_owner_metadata(&st)) {
        close(fd);
        return -1;
    }
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    return jinghu_fp_owner_parse(buf, uid);
}

static inline int jinghu_fp_db_enrolled(const struct stat *st)
{
    return st && S_ISREG(st->st_mode) && st->st_uid == 0 && !(st->st_mode & 077) &&
           st->st_nlink == 1 && st->st_size >= JINGHU_FP_MIN_ENROLLED_BYTES;
}

static inline int jinghu_fp_unlock_allowed(uid_t service, uid_t owner, uid_t console, int is_locked, int enabled, int disabled)
{
    return service == 0 && owner >= 500 && owner < 65534 && owner == console && is_locked && enabled && !disabled;
}

#endif
