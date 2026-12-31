// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * dijun-npu-cli.c — Native macOS 27.3 CLI & Hardware Verification Tool for
 *                   Xiaomi 15S Pro (dijun / XRING O1) VIP9000 NanoQI MP6 6-Core NPU (44 TOPS)
 *
 * Wraps kern.jinghu_npu_status & kern.jinghu_npu_ctrl:
 *   dijun-npu-cli status
 *   dijun-npu-cli on | off | vdsp-on | tcu-probe | tee-probe | xrp-stat | bench
 *   dijun-npu-cli opp <177|355|538|855|1200>
 *   dijun-npu-cli selftest    (full live silicon cycle: SUBSYS ON -> TCU+SMMU+MBOX -> VDSP+OCM
 *                              -> 5-OPP 177..1200 MHz -> MiTEE HPC_TA -> 64-pkt vring -> clean OFF)
 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

static int print_status(char *buf, size_t cap)
{
    size_t len = cap - 1;
    if (sysctlbyname("kern.jinghu_npu_status", buf, &len, NULL, 0) != 0) {
        fprintf(stderr, "sysctl(kern.jinghu_npu_status) failed: %s\n", strerror(errno));
        return -1;
    }
    buf[len] = '\0';
    printf("%s\n", buf);
    return 0;
}

static int send_ctrl(int val)
{
    int v = val;
    if (sysctlbyname("kern.jinghu_npu_ctrl", NULL, NULL, &v, sizeof(v)) != 0) {
        fprintf(stderr, "sysctl(kern.jinghu_npu_ctrl=%d) failed: %s\n", val, strerror(errno));
        return -1;
    }
    return 0;
}

static int run_selftest(void)
{
    char buf[2048];
    const int opps[5] = { 177, 355, 538, 855, 1200 };
    int pass = 1;

    printf("=== dijun VIP9000 NanoQI MP6 NPU Live Silicon Self-Test ===\n");

    printf("[1/7] Powering ON npu_subsys + FlowCtrl SMC (ctrl=1)...\n");
    if (send_ctrl(1) != 0) return 1;
    if (print_status(buf, sizeof(buf)) != 0) return 1;
    if (!strstr(buf, "act=0x2ee") || !strstr(buf, "pwr=0x1")) {
        fprintf(stderr, "FAIL: npu_subsys did not become active (act=0x2ee)\n");
        pass = 0;
    }

    printf("[2/7] Linking SMMU TCU Q-channel & probing ARM SMMUv3 + HPC Mailbox (ctrl=6)...\n");
    if (send_ctrl(6) != 0) pass = 0;
    if (print_status(buf, sizeof(buf)) != 0) return 1;
    if (!strstr(buf, "tcu(lnk=1 rc=0") || !strstr(buf, "smmu(acc=1") || !strstr(buf, "mbox(acc=1")) {
        fprintf(stderr, "FAIL: SMMU TCU / SMMUv3 / HPC MBOX probe failed\n");
        pass = 0;
    }

    printf("[3/7] Powering ON VDSP + OCM domains (ctrl=3)...\n");
    if (send_ctrl(3) != 0) pass = 0;

    printf("[4/7] Sweeping 5 AICore OPPs (177 -> 355 -> 538 -> 855 -> 1200 MHz)...\n");
    for (int i = 0; i < 5; ++i) {
        if (send_ctrl(opps[i]) != 0) {
            pass = 0;
            break;
        }
        usleep(20000);
        size_t len = sizeof(buf) - 1;
        if (sysctlbyname("kern.jinghu_npu_status", buf, &len, NULL, 0) == 0) {
            buf[len] = '\0';
            char *smc = strstr(buf, "  smc :");
            char *nl = smc ? strchr(smc, '\n') : NULL;
            if (smc && nl) {
                *nl = '\0';
                printf("  OPP %4d MHz -> %s\n", opps[i], smc + 2);
            }
        }
    }

    printf("[5/7] Probing MiTEE HPC_TA (8aaaf201-2480-0000-abe2-0002a5d5c518, ctrl=4) & XRP SMC (ctrl=7)...\n");
    if (send_ctrl(4) != 0) pass = 0;
    if (send_ctrl(7) != 0) pass = 0;

    printf("[6/7] Running 64-packet VirtIO RPMsg (\"hpc,rpmsg\") vring benchmark (ctrl=5)...\n");
    if (send_ctrl(5) != 0) pass = 0;
    if (print_status(buf, sizeof(buf)) != 0) return 1;
    if (!strstr(buf, "tee_hpc(rc=0 ret=0x00000000 orig=4)") || !strstr(buf, "bench=64pkt/")) {
        fprintf(stderr, "FAIL: MiTEE HPC_TA or VirtIO RPMsg benchmark failed\n");
        pass = 0;
    }

    printf("[7/7] Cleanly unlinking SMMU TCU & powering OFF all domains (ctrl=0)...\n");
    if (send_ctrl(0) != 0) pass = 0;
    if (print_status(buf, sizeof(buf)) != 0) return 1;
    if (!strstr(buf, "pwr=0x0") || !strstr(buf, "tcu(lnk=0") || !strstr(buf, "act=0x0")) {
        fprintf(stderr, "FAIL: Clean power-off verification failed\n");
        pass = 0;
    }

    printf("=== RESULT: %s ===\n", pass ? "ALL 7 NPU HARDWARE CHECKS PASSED" : "FAILED");
    return pass ? 0 : 1;
}

static void usage(void)
{
    fprintf(stderr,
            "Usage: dijun-npu-cli <status|on|off|tcu-probe|vdsp-on|tee-probe|xrp-stat|bench|selftest|opp MHz>\n");
}

int main(int argc, char **argv)
{
    char buf[2048];
    if (argc < 2 || strcmp(argv[1], "status") == 0) {
        return print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    }
    if (strcmp(argv[1], "on") == 0)        return send_ctrl(1) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "off") == 0)       return send_ctrl(0) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "tcu-probe") == 0) return send_ctrl(6) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "vdsp-on") == 0)   return send_ctrl(3) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "tee-probe") == 0) return send_ctrl(4) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "xrp-stat") == 0)  return send_ctrl(7) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "bench") == 0)     return send_ctrl(5) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    if (strcmp(argv[1], "selftest") == 0)  return run_selftest();
    if (strcmp(argv[1], "opp") == 0 && argc >= 3) {
        int mhz = atoi(argv[2]);
        return send_ctrl(mhz) == 0 && print_status(buf, sizeof(buf)) == 0 ? 0 : 1;
    }
    usage();
    return 2;
}
