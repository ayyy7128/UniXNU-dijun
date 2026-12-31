// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * pam_jinghu_fp.c — macOS PAM module for Xiaomi Pad 7 Ultra (jinghu) side fingerprint sudo.
 * Install in /etc/pam.d/sudo_local:
 *   auth sufficient /Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint/pam_jinghu_fp.so
 */

#include <fcntl.h>
#include <pwd.h>
#include <security/pam_appl.h>
#include <security/pam_modules.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "FingerprintPolicy.h"

PAM_EXTERN int pam_sm_authenticate(pam_handle_t *pamh, int flags, int argc, const char **argv)
{
    (void)flags;
    (void)argc;
    (void)argv;

    if (geteuid() != 0) return PAM_IGNORE;
    if (!isatty(STDIN_FILENO)) return PAM_IGNORE; /* Never stall non-interactive scripts/SSH */
    if (access(JINGHU_FP_SUDO_DISABLED, F_OK) == 0) return PAM_IGNORE;

    /* If owner_uid is bound, ensure invoking user matches owner */
    uid_t owner = 0;
    if (jinghu_fp_owner_uid(&owner) == 0) {
        const char *ruser = NULL;
        if (pam_get_item(pamh, PAM_RUSER, (const void **)&ruser) == PAM_SUCCESS && ruser && ruser[0]) {
            struct passwd *pw = getpwnam(ruser);
            if (!pw || pw->pw_uid != owner) return PAM_IGNORE;
        } else if (getuid() != 0 && getuid() != owner) {
            return PAM_IGNORE;
        }
    }

    struct stat db_st;
    if (lstat(JINGHU_FP_REEFS_FILE, &db_st) != 0 || !jinghu_fp_db_enrolled(&db_st)) {
        return PAM_IGNORE; /* No enrolled fingerprint template yet */
    }
    struct stat cli_st;
    if (lstat(JINGHU_FP_CLI_PATH, &cli_st) != 0 || !S_ISREG(cli_st.st_mode) ||
        cli_st.st_uid != 0 || (cli_st.st_mode & 022) != 0 || cli_st.st_nlink != 1) {
        return PAM_IGNORE;
    }

    const struct pam_conv *conv = NULL;
    if (pam_get_item(pamh, PAM_CONV, (const void **)&conv) == PAM_SUCCESS && conv && conv->conv) {
        struct pam_message msg = {
            .msg_style = PAM_TEXT_INFO,
            .msg = "请轻触侧边指纹键进行认证（或等待超时输入密码）...",
        };
        const struct pam_message *pmsg = &msg;
        struct pam_response *resp = NULL;
        (void)conv->conv(1, &pmsg, &resp, conv->appdata_ptr);
        if (resp) {
            if (resp->resp) free(resp->resp);
            free(resp);
        }
    }

    char *args[] = { (char *)JINGHU_FP_CLI_PATH, (char *)"identify", (char *)"10000", NULL };
    char *env[]  = { (char *)"PATH=/usr/bin:/bin:/usr/sbin:/sbin", NULL };
    posix_spawn_file_actions_t act;
    posix_spawn_file_actions_init(&act);
    posix_spawn_file_actions_addopen(&act, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&act, 1, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&act, 2, "/dev/null", O_WRONLY, 0);

    pid_t pid = -1;
    int rc = posix_spawn(&pid, JINGHU_FP_CLI_PATH, &act, NULL, args, env);
    posix_spawn_file_actions_destroy(&act);
    if (rc != 0 || pid <= 0) return PAM_IGNORE;

    struct timespec t0, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int sent_term = 0;
    for (;;) {
        int status = 0;
        pid_t w = waitpid(pid, &status, WNOHANG);
        if (w == pid) {
            return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? PAM_SUCCESS : PAM_IGNORE;
        }
        if (w < 0) return PAM_IGNORE;
        clock_gettime(CLOCK_MONOTONIC, &now);
        long elapsed = now.tv_sec - t0.tv_sec;
        if (elapsed >= 11 && !sent_term) {
            kill(pid, SIGTERM);
            sent_term = 1;
        } else if (elapsed >= 13) {
            kill(pid, SIGKILL);
            (void)waitpid(pid, NULL, 0);
            return PAM_IGNORE;
        }
        usleep(25000);
    }
}

PAM_EXTERN int pam_sm_setcred(pam_handle_t *pamh, int flags, int argc, const char **argv)
{
    (void)pamh; (void)flags; (void)argc; (void)argv;
    return PAM_SUCCESS;
}

PAM_EXTERN int pam_sm_acct_mgmt(pam_handle_t *pamh, int flags, int argc, const char **argv)
{
    (void)pamh; (void)flags; (void)argc; (void)argv;
    return PAM_SUCCESS;
}
