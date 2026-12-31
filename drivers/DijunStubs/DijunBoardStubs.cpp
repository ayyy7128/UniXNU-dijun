// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunBoardStubs.cpp — Clean zero-hardware-touch stubs for Xiaomi 15S Pro (dijun)
 * strictly for tablet-only peripherals (Pogo keyboard, SC9625 stylus dock, Hall lid).
 *
 * Boot 5: Camera (DijunCamera.cpp), Fingerprint (DijunFingerprint.cpp), NPU (JinghuNpu.cpp),
 * and USB-C DP Alt-Mode (DijunDp.cpp) are now real dijun drivers!
 *
 * Safety Guarantee:
 *   - NEVER touches I2C0 @ 0x43 (CS40L26A linear haptic motor).
 *   - NEVER touches I2C10 @ 0x28 (NFC) or tablet-only Pogo/Stylus hardware.
 */

#include <stdint.h>
#include <stddef.h>
#include <libkern/libkern.h>

extern "C" {

/* Excluded tablet-only peripherals (no Pogo, no Stylus, no Hall lid;
 * jinghu_hall_lid_closed & jinghu_dock_present are exported by JinghuButtons.cpp) */
volatile uint32_t jinghu_dock_tx_state      = 0u;
volatile uint32_t jinghu_pogo_stage         = 0u;
volatile uint32_t jinghu_pogo_attached      = 0u;
volatile uint32_t jinghu_pogo_frames        = 0u;
volatile uint32_t jinghu_pogo_boot_id       = 0u;
volatile uint32_t native_stylus_seq         = 0u;
volatile uint32_t native_stylus_hid_reports = 0u;
volatile uint32_t native_stylus_flags       = 0u;
volatile uint32_t native_stylus_x           = 0u;
volatile uint32_t native_stylus_y           = 0u;
volatile uint32_t native_stylus_pressure    = 0u;
volatile int32_t  native_stylus_tilt_x      = 0;
volatile int32_t  native_stylus_tilt_y      = 0;
volatile uint32_t jinghu_stylus_stage       = 0u;
volatile uint32_t jinghu_stylus_frames      = 0u;
volatile uint32_t jinghu_stylus_in_range    = 0u;
char jinghu_stylus_diag_str[192] = "dijun: no stylus";
char jinghu_stylus_raw_str[256]  = "";

void native_stylus_set_sink(void (*cb)(void *), void *ctx) { (void)cb; (void)ctx; }
void jinghu_stylus_ble_set_connected(uint32_t model, uint32_t connected) { (void)model; (void)connected; }
void jinghu_stylus_ble_ingest_pressure(const uint8_t *report, size_t len) { (void)report; (void)len; }
void jinghu_stylus_ble_ingest_keys(const uint8_t *report, size_t len) { (void)report; (void)len; }
void jinghu_stylus_ble_set_battery(uint32_t pct) { (void)pct; }

void jinghu_pogo_probe(void) {}
void jinghu_sc9625_probe(void) {}
void jinghu_dock_init(void) {}
void jinghu_dock_on_hall_change(uint32_t aligned_attached, uint32_t ppe_err, uint32_t raw_mask) {
    (void)aligned_attached; (void)ppe_err; (void)raw_mask;
}
void sheng_keyboard_probe(void) {}

/* Sysctl stub responders for tablet-only peripherals (referenced by JinghuFpSysctl.c) */
size_t jinghu_dock_format_status(char *out, size_t cap) {
    int n = (out && cap > 0u) ? snprintf(out, cap, "dijun: no magnetic stylus dock") : 0;
    return (n > 0) ? static_cast<size_t>(n) : 0u;
}
int jinghu_dock_control(int set, int value) { (void)set; (void)value; return -19; }

size_t jinghu_stylus_format_status(char *out, size_t cap) {
    int n = (out && cap > 0u) ? snprintf(out, cap, "dijun: no stylus") : 0;
    return (n > 0) ? static_cast<size_t>(n) : 0u;
}

size_t jinghu_pogo_format_status(char *out, size_t cap) {
    int n = (out && cap > 0u) ? snprintf(out, cap, "dijun: no pogo keyboard") : 0;
    return (n > 0) ? static_cast<size_t>(n) : 0u;
}
int jinghu_pogo_control(int set, int value) { (void)set; (void)value; return -19; }

} // extern "C"
