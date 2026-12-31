/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * JinghuBtTty.c — macOS 27.3 /dev/cu.BLTH BSD serial TTY front-end for
 * MediaTek MT6639 Bluetooth on Xiaomi Pad 7 Ultra (jinghu / XRING O1).
 *
 * Adapted from UniXNU/QcaBluetooth src/qbt_tty.c and wired directly to
 * JinghuBtUart.cpp's H4 HCI bridge (xring_bt_bridge_tx_from_skywalk /
 * xring_bt_bridge_rx_to_skywalk) + BlueTool sysctls (kern.qbt_power_on,
 * kern.qbt_boot, kern.qbt_firmware).
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <miscfs/devfs/devfs.h>
#include <libkern/libkern.h>
#include <stdbool.h>
#include <stdint.h>

extern kern_return_t thread_terminate(thread_t);

/* Bridge callbacks implemented in JinghuBtUart.cpp */
extern void     xring_bt_bridge_tx_from_skywalk(const uint8_t *data, uint32_t len);
extern uint32_t xring_bt_bridge_rx_to_skywalk(uint8_t *out, uint32_t max_len);
extern void     xring_bt_kprintf(const char *fmt, ...);

/* Exports called by JinghuBtUart.cpp (replaces iPadOS XringBtSkywalk.c on macOS 27.3) */
int      xring_bt_skywalk_start(uint32_t initial_baud);
void     xring_bt_skywalk_set_active(int active);
int      xring_bt_skywalk_is_started(void);
void     xring_bt_skywalk_kick_rx(void);
void     xring_bt_skywalk_get_stats(uint32_t *started_out,
                                    uint32_t *channel_up_out,
                                    uint32_t *kctl_open_out,
                                    uint32_t *uuid_served_out,
                                    uint32_t *tx_slots_out,
                                    uint32_t *rx_slots_out,
                                    uint32_t *rx_alloc_fail_out,
                                    uint32_t *bufsz_out);
bool     xring_bt_skywalk_get_uuid(uint8_t out_uuid[16]);

#define BT_TTY_FIFO   16384u
#define BT_TTY_NAME   "cu.BLTH"

/* 64-bit Darwin serial ioctls */
#define BT_TIOCGETA    0x40487413u
#define BT_TIOCSETA    0x80487414u
#define BT_TIOCSETAW   0x80487415u
#define BT_TIOCSETAF   0x80487416u
#define BT_TIOCEXCL    0x2000740du
#define BT_TIOCNXCL    0x2000740eu
#define BT_TIOCFLUSH   0x80047410u
#define BT_TIOCDRAIN   0x2000745eu
#define BT_TIOCOUTQ    0x40047473u
#define BT_TIOCMGET    0x4004746au
#define BT_TIOCMSET    0x8004746du
#define BT_TIOCMBIS    0x8004746cu
#define BT_TIOCMBIC    0x8004746bu
#define BT_TIOCSDTR    0x20007479u
#define BT_TIOCCDTR    0x20007478u
#define BT_FIONREAD    0x4004667fu
#define BT_FIONBIO     0x8004667eu
#define BT_FIOASYNC    0x8004667du
#define BT_IOSSIOSPEED 0x80085402u

struct bt_termios64 {
    uint64_t iflag, oflag, cflag, lflag;
    uint8_t  cc[20];
    uint32_t pad;
    uint64_t ispeed, ospeed;
};

static LCK_GRP_DECLARE(bt_tty_grp, "unixnu.bt.tty");
static LCK_MTX_DECLARE(bt_tty_lock, &bt_tty_grp);

static struct {
    int major;
    void *node;
    bool started;
    bool active;
    bool open;
    bool closing;
    bool node_thread;
    bool rsel_used;
    bool wsel_used;
    struct selinfo rsel;
    struct selinfo wsel;
    struct bt_termios64 termios;
    uint32_t speed;
    uint32_t rx_head, rx_len;
    uint8_t  rx[BT_TTY_FIFO];
    uint8_t  rx_pull_buf[2048];
    uint8_t  tx_stage_buf[2048];
    int      boot; /* -1 pending, 0 ready, else errno */
    char     firmware[64];
    uint32_t open_count;
    uint32_t tx_writes;
    uint32_t rx_reads;
    uint32_t rx_dropped;
} bt_tty = {
    .major = -1,
    .boot = -1,
    .speed = 3200000u,
    .firmware = "MT6639_x12_dx3",
};

static void bt_tty_termios_default(void)
{
    memset(&bt_tty.termios, 0, sizeof(bt_tty.termios));
    bt_tty.termios.cflag = 0x300 | 0x800 | 0x8000 | 0x10000 | 0x20000; /* 8N1, CREAD, RTS/CTS */
    bt_tty.termios.ispeed = bt_tty.termios.ospeed = bt_tty.speed;
}

static void bt_tty_fifo_put(const uint8_t *data, uint32_t n)
{
    uint32_t at = (bt_tty.rx_head + bt_tty.rx_len) % BT_TTY_FIFO;
    uint32_t first = MIN(n, BT_TTY_FIFO - at);
    memcpy(bt_tty.rx + at, data, first);
    if (n > first) {
        memcpy(bt_tty.rx, data + first, n - first);
    }
    bt_tty.rx_len += n;
}

static void bt_tty_fifo_get(uint8_t *data, uint32_t n)
{
    uint32_t first = MIN(n, BT_TTY_FIFO - bt_tty.rx_head);
    memcpy(data, bt_tty.rx + bt_tty.rx_head, first);
    if (n > first) {
        memcpy(data + first, bt_tty.rx, n - first);
    }
    bt_tty.rx_head = (bt_tty.rx_head + n) % BT_TTY_FIFO;
    bt_tty.rx_len -= n;
}

static void bt_tty_wake_readers(void)
{
    wakeup(&bt_tty.rx_len);
    if (bt_tty.rsel_used) {
        bt_tty.rsel_used = false;
        selwakeup(&bt_tty.rsel);
    }
}

static void bt_tty_wake_writers(void)
{
    if (bt_tty.wsel_used) {
        bt_tty.wsel_used = false;
        selwakeup(&bt_tty.wsel);
    }
}

static int bt_tty_io_status(void)
{
    if (bt_tty.closing) return ENXIO;
    if (bt_tty.boot < 0) return EAGAIN;
    if (bt_tty.boot > 0) return bt_tty.boot;
    return 0;
}

static int bt_tty_open(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused)
{
    lck_mtx_lock(&bt_tty_lock);
    if (bt_tty.open) {
        lck_mtx_unlock(&bt_tty_lock);
        return EBUSY;
    }
    struct timespec timeout = { 15, 0 };
    int err = 0;
    while (bt_tty.boot < 0 && !err) {
        err = msleep(&bt_tty.boot, &bt_tty_lock, PZERO | PCATCH, "btopen", &timeout);
    }
    if (bt_tty.boot > 0) {
        int berr = bt_tty.boot;
        lck_mtx_unlock(&bt_tty_lock);
        return berr;
    }
    if (bt_tty.boot < 0) {
        lck_mtx_unlock(&bt_tty_lock);
        return EAGAIN;
    }
    bt_tty.open = true;
    bt_tty.closing = false;
    bt_tty.rx_head = 0;
    bt_tty.rx_len = 0;
    bt_tty.open_count++;
    bt_tty_termios_default();
    lck_mtx_unlock(&bt_tty_lock);
    xring_bt_kprintf("[JINGHU_BT_TTY] /dev/" BT_TTY_NAME " opened (#%u speed=%u)\n",
                     bt_tty.open_count, bt_tty.speed);
    return 0;
}

static int bt_tty_close(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused)
{
    lck_mtx_lock(&bt_tty_lock);
    bt_tty.closing = true;
    bt_tty.open = false;
    bt_tty.rx_head = 0;
    bt_tty.rx_len = 0;
    bt_tty_wake_readers();
    bt_tty_wake_writers();
    lck_mtx_unlock(&bt_tty_lock);
    xring_bt_kprintf("[JINGHU_BT_TTY] /dev/" BT_TTY_NAME " closed\n");
    return 0;
}

static int bt_tty_read(dev_t dev __unused, struct uio *uio, int ioflag)
{
    int error = 0;
    user_ssize_t resid = uio_resid(uio);
    if (resid <= 0) return 0;

    lck_mtx_lock(&bt_tty_lock);
    while (bt_tty.rx_len == 0u) {
        int st = bt_tty_io_status();
        if (st != 0) {
            lck_mtx_unlock(&bt_tty_lock);
            return st;
        }
        if (ioflag & IO_NDELAY) {
            lck_mtx_unlock(&bt_tty_lock);
            return EWOULDBLOCK;
        }
        error = msleep(&bt_tty.rx_len, &bt_tty_lock, PZERO | PCATCH, "btread", NULL);
        if (error) {
            lck_mtx_unlock(&bt_tty_lock);
            return error;
        }
    }

    uint32_t want = (uint32_t)MIN((uint64_t)resid, (uint64_t)bt_tty.rx_len);
    if (want > sizeof(bt_tty.rx_pull_buf)) {
        want = (uint32_t)sizeof(bt_tty.rx_pull_buf);
    }
    bt_tty_fifo_get(bt_tty.rx_pull_buf, want);
    bt_tty.rx_reads++;
    lck_mtx_unlock(&bt_tty_lock);

    error = uiomove((caddr_t)bt_tty.rx_pull_buf, (int)want, uio);
    return error;
}

static int bt_tty_write(dev_t dev __unused, struct uio *uio, int ioflag __unused)
{
    int error = 0;
    while (uio_resid(uio) > 0) {
        lck_mtx_lock(&bt_tty_lock);
        int st = bt_tty_io_status();
        lck_mtx_unlock(&bt_tty_lock);
        if (st != 0) return st;

        uint32_t chunk = (uint32_t)MIN((uint64_t)uio_resid(uio), (uint64_t)sizeof(bt_tty.tx_stage_buf));
        uint8_t tmp[512];
        if (chunk > sizeof(tmp)) chunk = (uint32_t)sizeof(tmp);
        error = uiomove((caddr_t)tmp, (int)chunk, uio);
        if (error) return error;

        xring_bt_bridge_tx_from_skywalk(tmp, chunk);
        lck_mtx_lock(&bt_tty_lock);
        bt_tty.tx_writes++;
        lck_mtx_unlock(&bt_tty_lock);
    }
    return 0;
}

static int bt_tty_select(dev_t dev __unused, int which, void *wql, struct proc *p)
{
    int ready = 0;
    lck_mtx_lock(&bt_tty_lock);
    switch (which) {
    case FREAD:
        if (bt_tty.rx_len > 0u || bt_tty_io_status() != 0) {
            ready = 1;
        } else {
            selrecord(p, &bt_tty.rsel, wql);
            bt_tty.rsel_used = true;
        }
        break;
    case FWRITE:
        ready = 1;
        break;
    default:
        break;
    }
    lck_mtx_unlock(&bt_tty_lock);
    return ready;
}

static int bt_tty_ioctl(dev_t dev __unused, u_long cmd, caddr_t data, int fflag __unused, struct proc *p __unused)
{
    int error = 0;
    lck_mtx_lock(&bt_tty_lock);
    switch ((uint32_t)cmd) {
    case BT_TIOCGETA:
        memcpy(data, &bt_tty.termios, sizeof(bt_tty.termios));
        break;
    case BT_TIOCSETA:
    case BT_TIOCSETAW:
    case BT_TIOCSETAF:
        memcpy(&bt_tty.termios, data, sizeof(bt_tty.termios));
        if ((uint32_t)cmd == BT_TIOCSETAF) {
            bt_tty.rx_head = 0;
            bt_tty.rx_len = 0;
        }
        break;
    case BT_IOSSIOSPEED: {
        uint64_t spd = 0;
        memcpy(&spd, data, sizeof(spd));
        if (spd > 0 && spd <= 12000000ULL) {
            bt_tty.termios.ispeed = bt_tty.termios.ospeed = spd;
        }
        break;
    }
    case BT_FIONREAD: {
        int avail = (int)bt_tty.rx_len;
        memcpy(data, &avail, sizeof(avail));
        break;
    }
    case BT_TIOCOUTQ: {
        int outq = 0;
        memcpy(data, &outq, sizeof(outq));
        break;
    }
    case BT_TIOCFLUSH: {
        int what = 0;
        memcpy(&what, data, sizeof(what));
        if (what == 0 || (what & FREAD)) {
            bt_tty.rx_head = 0;
            bt_tty.rx_len = 0;
        }
        break;
    }
    case BT_TIOCMGET: {
        int lines = 0x002 | 0x004 | 0x020 | 0x040 | 0x100; /* DTR|RTS|CTS|CAR|DSR */
        memcpy(data, &lines, sizeof(lines));
        break;
    }
    case BT_TIOCDRAIN:
    case BT_TIOCEXCL:
    case BT_TIOCNXCL:
    case BT_TIOCMSET:
    case BT_TIOCMBIS:
    case BT_TIOCMBIC:
    case BT_TIOCSDTR:
    case BT_TIOCCDTR:
    case BT_FIONBIO:
    case BT_FIOASYNC:
        break;
    default:
        error = ENOTTY;
        break;
    }
    lck_mtx_unlock(&bt_tty_lock);
    return error;
}

static const struct cdevsw bt_tty_cdevsw = {
    .d_open       = bt_tty_open,
    .d_close      = bt_tty_close,
    .d_read       = bt_tty_read,
    .d_write      = bt_tty_write,
    .d_ioctl      = bt_tty_ioctl,
    .d_stop       = eno_stop,
    .d_reset      = eno_reset,
    .d_ttys       = NULL,
    .d_select     = bt_tty_select,
    .d_mmap       = eno_mmap,
    .d_strategy   = eno_strat,
    .d_reserved_1 = eno_getc,
    .d_reserved_2 = eno_putc,
    .d_type       = 0,
};

static bool bt_tty_make_node(void)
{
    lck_mtx_lock(&bt_tty_lock);
    if (bt_tty.major < 0) {
        bt_tty.major = cdevsw_add(-1, &bt_tty_cdevsw);
        if (bt_tty.major >= 0) {
            (void)cdevsw_setkqueueok(bt_tty.major, &bt_tty_cdevsw, 0);
        }
    }
    if (bt_tty.major >= 0 && !bt_tty.node) {
        bt_tty.node = devfs_make_node(makedev(bt_tty.major, 0), DEVFS_CHAR,
                                      UID_ROOT, GID_WHEEL, 0600, BT_TTY_NAME);
    }
    bool made = (bt_tty.node != NULL);
    lck_mtx_unlock(&bt_tty_lock);
    return made;
}

static void bt_tty_node_thread(void *ctx __unused, wait_result_t res __unused)
{
    unsigned tries = 0;
    while (!bt_tty_make_node() && ++tries < 600) {
        struct timespec pause = { 0, 100 * 1000 * 1000 };
        (void)msleep(&bt_tty.node_thread, NULL, PZERO, "btnode", &pause);
    }
    xring_bt_kprintf("[JINGHU_BT_TTY] /dev/" BT_TTY_NAME " %s after %u waits\n",
                     bt_tty.node ? "made" : "FAILED", tries);
    thread_terminate(current_thread());
}

static int bt_tty_boot_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int error = 0, value;
    lck_mtx_lock(&bt_tty_lock);
    struct timespec timeout = { 25, 0 };
    while (bt_tty.boot < 0 && !error) {
        error = msleep(&bt_tty.boot, &bt_tty_lock, PZERO | PCATCH, "btboot", &timeout);
    }
    value = (bt_tty.boot < 0) ? ETIMEDOUT : bt_tty.boot;
    lck_mtx_unlock(&bt_tty_lock);
    return error ? error : SYSCTL_OUT(req, &value, sizeof(value));
}

static int bt_tty_power_on_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int value = 0;
    if (req->newptr) return EPERM;
    if (!req->oldptr) return SYSCTL_OUT(req, &value, sizeof(value));
    lck_mtx_lock(&bt_tty_lock);
    struct timespec timeout = { 25, 0 };
    int error = 0;
    while (bt_tty.boot < 0 && !error) {
        error = msleep(&bt_tty.boot, &bt_tty_lock, PZERO | PCATCH, "btpwr", &timeout);
    }
    value = (bt_tty.boot < 0) ? ETIMEDOUT : bt_tty.boot;
    lck_mtx_unlock(&bt_tty_lock);
    return error ? error : SYSCTL_OUT(req, &value, sizeof(value));
}

SYSCTL_PROC(_kern, OID_AUTO, qbt_boot, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, bt_tty_boot_sysctl, "I", "MT6639 Bluetooth bring-up result");
SYSCTL_PROC(_kern, OID_AUTO, qbt_power_on, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
            NULL, 0, bt_tty_power_on_sysctl, "I", "MT6639 Bluetooth startup request");
SYSCTL_STRING(_kern, OID_AUTO, qbt_firmware, CTLFLAG_RD | CTLFLAG_LOCKED,
              bt_tty.firmware, sizeof(bt_tty.firmware), "MT6639 Bluetooth firmware label");

/* ============================================================================
 * XringBtSkywalk compatibility hooks consumed by JinghuBtUart.cpp
 * ============================================================================ */

int xring_bt_skywalk_start(uint32_t initial_baud)
{
    lck_mtx_lock(&bt_tty_lock);
    if (initial_baud > 0u) {
        bt_tty.speed = initial_baud;
    }
    bt_tty.started = true;
    bt_tty.active = true;
    bt_tty.boot = 0;
    bt_tty_termios_default();
    bool startThread = !bt_tty.node_thread;
    bt_tty.node_thread = true;
    wakeup(&bt_tty.boot);
    bt_tty_wake_readers();
    bt_tty_wake_writers();
    lck_mtx_unlock(&bt_tty_lock);

    if (startThread && !bt_tty_make_node()) {
        thread_t th = THREAD_NULL;
        if (kernel_thread_start(bt_tty_node_thread, NULL, &th) == KERN_SUCCESS && th != THREAD_NULL) {
            thread_deallocate(th);
        }
    }
    xring_bt_kprintf("[JINGHU_BT_TTY] started ready=1 boot=0 node=%s speed=%u\n",
                     bt_tty.node ? "/dev/" BT_TTY_NAME : "pending", bt_tty.speed);
    return 0;
}

void xring_bt_skywalk_set_active(int active)
{
    (void)bt_tty_make_node();
    lck_mtx_lock(&bt_tty_lock);
    bt_tty.active = (active != 0);
    bt_tty.boot = bt_tty.active ? 0 : ENETDOWN;
    if (!bt_tty.active) {
        bt_tty.rx_head = 0;
        bt_tty.rx_len = 0;
    }
    wakeup(&bt_tty.boot);
    bt_tty_wake_readers();
    bt_tty_wake_writers();
    lck_mtx_unlock(&bt_tty_lock);
    xring_bt_kprintf("[JINGHU_BT_TTY] active=%d boot=%d node=%s speed=%u\n",
                     active, bt_tty.boot, bt_tty.node ? "/dev/" BT_TTY_NAME : "pending", bt_tty.speed);
}

int xring_bt_skywalk_is_started(void)
{
    return bt_tty.started ? 1 : 0;
}

void xring_bt_skywalk_kick_rx(void)
{
    uint8_t frame[1088];
    for (unsigned i = 0; i < 32u; ++i) {
        uint32_t n = xring_bt_bridge_rx_to_skywalk(frame, (uint32_t)sizeof(frame));
        if (n == 0u) break;
        lck_mtx_lock(&bt_tty_lock);
        if (!bt_tty.open || bt_tty.closing || bt_tty.boot != 0) {
            bt_tty.rx_dropped++;
        } else if (n <= BT_TTY_FIFO - bt_tty.rx_len) {
            bt_tty_fifo_put(frame, n);
            bt_tty_wake_readers();
        } else {
            bt_tty.rx_dropped++;
        }
        lck_mtx_unlock(&bt_tty_lock);
    }
}

void xring_bt_skywalk_get_stats(uint32_t *started_out,
                                uint32_t *channel_up_out,
                                uint32_t *kctl_open_out,
                                uint32_t *uuid_served_out,
                                uint32_t *tx_slots_out,
                                uint32_t *rx_slots_out,
                                uint32_t *rx_alloc_fail_out,
                                uint32_t *bufsz_out)
{
    if (started_out)      *started_out      = bt_tty.started ? 1u : 0u;
    if (channel_up_out)   *channel_up_out   = bt_tty.open ? 1u : 0u;
    if (kctl_open_out)    *kctl_open_out    = bt_tty.open_count;
    if (uuid_served_out)  *uuid_served_out  = bt_tty.node ? 1u : 0u;
    if (tx_slots_out)     *tx_slots_out     = bt_tty.tx_writes;
    if (rx_slots_out)     *rx_slots_out     = bt_tty.rx_reads;
    if (rx_alloc_fail_out)*rx_alloc_fail_out= bt_tty.rx_dropped;
    if (bufsz_out)        *bufsz_out        = BT_TTY_FIFO;
}

bool xring_bt_skywalk_get_uuid(uint8_t out_uuid[16])
{
    if (out_uuid) memset(out_uuid, 0, 16u);
    return false;
}
