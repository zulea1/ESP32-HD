/**
 * vpw_hwtest.cpp - see vpw_hwtest.h for the rationale. Copyright (C) 2026 Henzulea Daniel
 * email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 */
#include "vpw_hwtest.h"
#include "vpw_phy.h"
#include <string.h>

// --- Raw TX loop (background task) ------------------------------------------
static TaskHandle_t  s_txLoopTask   = nullptr;
static volatile bool s_txLoopRun    = false;
static uint8_t        s_txLoopFrame[16];
static uint8_t         s_txLoopLen  = 0;
static uint32_t        s_txLoopPeriodMs = 0;
static volatile uint32_t s_txLoopCount  = 0;

static void vpwTxLoopTask(void* arg) {
    (void)arg;
    while (s_txLoopRun) {
        if (VpwPhy::isReady()) {
            VpwPhy::send(s_txLoopFrame, s_txLoopLen);
            s_txLoopCount++;
        }
        // periodMs==0 ("continuous stream") still yields once per iteration so the scheduler/
        // watchdog is never starved; VpwPhy::send() itself blocks for the frame's wire time.
        vTaskDelay(s_txLoopPeriodMs > 0 ? pdMS_TO_TICKS(s_txLoopPeriodMs) : 1);
    }
    s_txLoopTask = nullptr;
    vTaskDelete(nullptr);
}

bool VpwHwTest::startTxLoop(const uint8_t* frame, uint8_t len, uint32_t periodMs) {
    if (!frame || len == 0 || len > sizeof(s_txLoopFrame)) return false;
    if (s_txLoopRun) return false;   // already running - caller must Stop first
    memcpy(s_txLoopFrame, frame, len);
    s_txLoopLen = len;
    s_txLoopPeriodMs = periodMs;
    s_txLoopCount = 0;
    s_txLoopRun = true;
    BaseType_t ok = xTaskCreatePinnedToCore(vpwTxLoopTask, "vpwTxLoop", 2560, nullptr, 1, &s_txLoopTask, 1);
    if (ok != pdPASS) { s_txLoopRun = false; s_txLoopTask = nullptr; return false; }
    return true;
}
void     VpwHwTest::stopTxLoop()       { s_txLoopRun = false; }
bool     VpwHwTest::isTxLoopRunning()  { return s_txLoopRun; }
uint32_t VpwHwTest::txLoopCount()      { return s_txLoopCount; }

// --- Loopback self-test ------------------------------------------------------
VpwLoopbackResult VpwHwTest::runLoopback(const uint8_t* frame, uint8_t len, uint16_t frames) {
    VpwLoopbackResult r = {0, 0, 0, 0, 0, 0};
    if (!frame || len == 0 || frames == 0 || s_txLoopRun) return r;   // TX loop owns the channel
    if (frames > 1000) frames = 1000;
    if (len > 15) len = 15;   // VpwPhy::send() caps payload+header at VPW_MAX_BYTES-1 (15)

    for (uint16_t i = 0; i < frames; i++) {
        r.sent++;
        if (!VpwPhy::isReady()) { r.failed++; continue; }

        // Arm the receiver BEFORE transmitting (0 ms timeout = non-blocking arm-only call) so it's
        // already listening when the frame goes out, not started only after TX completes.
        uint8_t armBuf[20];
        VpwPhy::recv(armBuf, sizeof(armBuf), 0);

        if (!VpwPhy::send(frame, len)) { r.failed++; continue; }

        uint8_t echo[20];
        int n = VpwPhy::recv(echo, sizeof(echo), 60);
        if (n == -1)      { r.timeouts++;   r.failed++; }
        else if (n == -2) { r.crc_errors++; r.failed++; }
        else if ((uint8_t)n != len || memcmp(echo, frame, len) != 0) { r.mismatches++; r.failed++; }
        else              { r.ok++; }

        if ((i & 0x0F) == 0) delay(0);   // yield periodically over up to 1000 iterations (watchdog)
    }
    return r;
}
