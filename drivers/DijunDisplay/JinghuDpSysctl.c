// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuDpSysctl.c — BSD sysctl control & telemetry bridge for JinghuDp.cpp:
 *   - sysctl -n kern.jinghu_dp_status   : multi-line live DP Alt-Mode hardware/PD/EDID/link report
 *   - sudo sysctl -w kern.jinghu_dp_ctrl=N : 0=stop, 1=auto(1080p60), 2=force_cc1, 3=force_cc2,
 *                                            4=auto(4K60), 5=probe_hw, 10..13=pattern(Bar/R/G/B)
 */

#include <sys/errno.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <stddef.h>
#include <stdint.h>

extern size_t jinghu_dp_format_report(char *out, size_t cap);
extern int jinghu_dp_control(int set, int value);

SYSCTL_DECL(_kern);

static int jinghu_dp_status_handler SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    char buf[768];
    size_t n = jinghu_dp_format_report(buf, sizeof(buf));
    if (n == 0) {
        return ENOENT;
    }
    return SYSCTL_OUT(req, buf, n + 1);
}

static int jinghu_dp_ctrl_handler SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int val = jinghu_dp_control(0, 0);
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err != 0 || req->newptr == USER_ADDR_NULL) {
        return err;
    }
    (void)jinghu_dp_control(1, val);
    return 0;
}

static const char d_dp_status[] __attribute__((section("__DATA_CONST,__const"))) =
    "Xiaomi 15S Pro (dijun) USB-C DisplayPort Alt-Mode hardware & EDID status";
static const char d_dp_ctrl[] __attribute__((section("__DATA_CONST,__const"))) =
    "Xiaomi 15S Pro (dijun) USB-C DisplayPort Alt-Mode control (0=stop,1=auto,2/3=force,5=probe,10-13=pat)";

SYSCTL_PROC(_kern, OID_AUTO, jinghu_dp_status,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, jinghu_dp_status_handler, "A", d_dp_status);

SYSCTL_PROC(_kern, OID_AUTO, jinghu_dp_ctrl,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
            NULL, 0, jinghu_dp_ctrl_handler, "I", d_dp_ctrl);

void jinghu_dp_sysctl_link_anchor(void) {}
