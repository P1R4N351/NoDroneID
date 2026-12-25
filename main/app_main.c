/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoDroneID: standalone ESP-IDF receive-only DJI OcuSync / DroneID scanner.
 * Bare ESP32-S3 Wi-Fi radio via esp_sdr (no external SDR or DJI hardware). */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "droneid_phy.h"
#include "droneid_tables.h"

#define NDID_CMD_MAX   96U
#define NDID_WIN_SAMPS 16380U
#define NDID_CHAN_CNT  8U

/* Standard DJI 2.4 GHz OcuSync / DroneID center frequencies (whole MHz LO for esp_sdr). */
static const uint32_t g_channels_mhz[NDID_CHAN_CNT] = {
    2406U, 2416U, 2426U, 2436U, 2446U, 2456U, 2466U, 2476U
};

static droneid_compact_ws_t *g_ws;
static int16_t *g_iq;
static uint32_t g_captures;
static uint32_t g_hits;

static bool alloc_buffers(void)
{
    g_ws = (droneid_compact_ws_t *)heap_caps_malloc(
        sizeof(*g_ws), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_ws) {
        g_ws = (droneid_compact_ws_t *)heap_caps_malloc(
            sizeof(*g_ws), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    g_iq = (int16_t *)heap_caps_malloc(
        (size_t)NDID_WIN_SAMPS * 2U * sizeof(int16_t),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_iq) {
        g_iq = (int16_t *)heap_caps_malloc(
            (size_t)NDID_WIN_SAMPS * 2U * sizeof(int16_t),
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    return (g_ws != NULL && g_iq != NULL);
}

static size_t unpack_burst(const struct esp_sdr_rx_burst *burst, int16_t *out_iq, size_t max_samps)
{
    if (!burst || !burst->words || burst->count == 0U) {
        return 0U;
    }
    size_t n = (burst->count < max_samps) ? burst->count : max_samps;
    for (size_t i = 0U; i < n; i++) {
        uint32_t w = burst->words[i];
        out_iq[2U * i]      = esp_sdr_rx_i(w);
        out_iq[2U * i + 1U] = esp_sdr_rx_q(w);
    }
    return n;
}

static void print_hit(uint32_t freq_mhz, const droneid_rx_result_t *res)
{
    const droneid_frame_t *f = &res->frame;
    const char *fec = (res->fec_mode == DRONEID_FEC_TURBO_BCJR) ? "turbo" : "chase";
    printf("{\"type\":\"droneid\",\"freq_mhz\":%" PRIu32
           ",\"if_khz\":%.0f,\"ffo_hz\":%.0f,\"snr_db\":%.1f"
           ",\"fec\":\"%s\",\"iters\":%u,\"seq\":%u"
           ",\"device\":%u,\"model\":\"%s\",\"serial\":\"%.16s\""
           ",\"lat\":%.6f,\"lon\":%.6f,\"alt_m\":%.1f,\"height_m\":%.1f"
           ",\"app_lat\":%.6f,\"app_lon\":%.6f,\"home_lat\":%.6f,\"home_lon\":%.6f"
           ",\"vn\":%d,\"ve\":%d,\"vu\":%d,\"yaw_cdeg\":%d}\n",
           freq_mhz, (double)res->coarse_if_hz * 0.001, (double)res->ffo_hz, (double)res->snr_db,
           fec, (unsigned)res->turbo_iters, (unsigned)f->seq,
           (unsigned)f->device_type, droneid_device_name(f->device_type), f->serial,
           f->lat_deg, f->lon_deg, (double)f->alt_m, (double)f->height_m,
           f->app_lat_deg, f->app_lon_deg, f->home_lat_deg, f->home_lon_deg,
           (int)f->v_north, (int)f->v_east, (int)f->v_up, (int)f->yaw_cdeg);
    g_hits++;
}

static int probe_freq(uint32_t freq_mhz, uint8_t turbo_iters, uint32_t bursts)
{
    if (esp_sdr_set_freq(freq_mhz) != 0) {
        printf("[DRONEID] tune %" PRIu32 " MHz failed\n", freq_mhz);
        return 0;
    }
    int hits = 0;
    for (uint32_t b = 0U; b < bursts; b++) {
        struct esp_sdr_rx_burst burst = {0};
        if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, NDID_WIN_SAMPS,
                                  &burst, 0U, 0U, NULL) != 0) {
            continue;
        }
        g_captures++;
        size_t n = unpack_burst(&burst, g_iq, NDID_WIN_SAMPS);
        if (n < 10200U) {
            continue;
        }
        droneid_rx_result_t res;
        if (droneid_rx_scan_16m(g_iq, n, turbo_iters, g_ws, &res)) {
            print_hit(freq_mhz, &res);
            hits++;
        }
        vTaskDelay(1);
    }
    return hits;
}

static void cmd_scan(void)
{
    int64_t t0 = esp_timer_get_time();
    int total = 0;
    printf("[DRONEID] Sweeping %u DJI 2.4 GHz channels (16 MS/s, Turbo BCJR)...\n",
           (unsigned)NDID_CHAN_CNT);
    for (uint32_t i = 0U; i < NDID_CHAN_CNT; i++) {
        total += probe_freq(g_channels_mhz[i], 6U, 4U);
    }
    int64_t ms = (esp_timer_get_time() - t0) / 1000LL;
    printf("[DRONEID] Sweep complete: %d hit(s) in %" PRId64 " ms (caps=%" PRIu32 ")\n",
           total, ms, g_captures);
}

static void cmd_stats(void)
{
    printf("[STATUS] ready=%d freq=%" PRIu32 " MHz ws=%u B iq=%u B caps=%" PRIu32 " hits=%" PRIu32 "\n",
           esp_sdr_ready ? 1 : 0, esp_sdr_get_freq(),
           (unsigned)sizeof(*g_ws), (unsigned)(NDID_WIN_SAMPS * 4U),
           g_captures, g_hits);
}

static void dispatch_cmd(char *line)
{
    while (*line == ' ') {
        line++;
    }
    if (*line == '\0' || strcmp(line, "help") == 0) {
        printf("commands: scan | freq <MHz> [bursts] | stats | help\n");
        return;
    }
    if (strcmp(line, "scan") == 0) {
        cmd_scan();
        return;
    }
    if (strcmp(line, "stats") == 0) {
        cmd_stats();
        return;
    }
    if (strncmp(line, "freq ", 5U) == 0) {
        uint32_t mhz = 0U;
        uint32_t bursts = 10U;
        if (sscanf(line + 5, "%" PRIu32 " %" PRIu32, &mhz, &bursts) >= 1 &&
            mhz >= 2400U && mhz <= 2484U && bursts >= 1U && bursts <= 200U) {
            int h = probe_freq(mhz, 6U, bursts);
            printf("[DRONEID] freq %" PRIu32 " MHz: %d hit(s) / %" PRIu32 " burst(s)\n",
                   mhz, h, bursts);
        } else {
            printf("usage: freq <2400..2484> [1..200]\n");
        }
        return;
    }
    printf("unknown command: %s\n", line);
}

void app_main(void)
{
    printf("\n=== NoDroneID (RX-Only DJI OcuSync/DroneID + LTE Turbo BCJR) ===\n");
    if (!alloc_buffers()) {
        printf("[ERR] buffer allocation failed\n");
        return;
    }
    int rc = esp_sdr_init();
    if (rc != 0) {
        printf("[ERR] esp_sdr_init failed: %d\n", rc);
        return;
    }
    esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
    cmd_stats();
    printf("commands: scan | freq <MHz> [bursts] | stats | help\n> ");
    fflush(stdout);

    char cmd[NDID_CMD_MAX];
    size_t pos = 0U;
    for (;;) {
        int ch = getchar();
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (pos > 0U) {
                cmd[pos] = '\0';
                putchar('\n');
                dispatch_cmd(cmd);
                pos = 0U;
            }
            printf("> ");
            fflush(stdout);
        } else if (pos + 1U < NDID_CMD_MAX) {
            cmd[pos++] = (char)ch;
        }
    }
}
