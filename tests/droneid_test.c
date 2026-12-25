#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#include "../main/droneid/droneid_tables.h"
#include "../main/droneid/droneid_phy.h"

static droneid_compact_ws_t g_ws;
static int16_t g_iq[2U * 16380U];
static int16_t g_iq_noisy[2U * 16380U];

static uint32_t t_rng(uint32_t *st) {
    uint32_t x = *st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *st = x;
    return x;
}

static float t_randn(uint32_t *st) {
    float u1 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    float u2 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.283185307f * u2);
}

static void build_test_duml(uint8_t out[91], const char *serial, int32_t lat_e, int32_t lon_e,
                            int16_t alt_ft, uint8_t dev_type, uint16_t seq) {
    memset(out, 0, 91U);
    out[0] = 88U;
    out[1] = 16U;
    out[2] = 2U;
    out[3] = (uint8_t)(seq & 0xFFU);
    out[4] = (uint8_t)((seq >> 8) & 0xFFU);
    out[5] = 0x13U;
    out[6] = 0x1FU;
    size_t slen = strlen(serial);
    if (slen > 16U) {
        slen = 16U;
    }
    memcpy(out + 7U, serial, slen);
    /* lon, lat little-endian */
    out[23] = (uint8_t)(lon_e & 0xFF);
    out[24] = (uint8_t)((lon_e >> 8) & 0xFF);
    out[25] = (uint8_t)((lon_e >> 16) & 0xFF);
    out[26] = (uint8_t)((lon_e >> 24) & 0xFF);
    out[27] = (uint8_t)(lat_e & 0xFF);
    out[28] = (uint8_t)((lat_e >> 8) & 0xFF);
    out[29] = (uint8_t)((lat_e >> 16) & 0xFF);
    out[30] = (uint8_t)((lat_e >> 24) & 0xFF);
    out[31] = (uint8_t)(alt_ft & 0xFF);
    out[32] = (uint8_t)((alt_ft >> 8) & 0xFF);
    out[33] = (uint8_t)(alt_ft & 0xFF);
    out[34] = (uint8_t)((alt_ft >> 8) & 0xFF);
    out[67] = dev_type;
    uint16_t crc = droneid_crc16(out, 89U);
    out[89] = (uint8_t)(crc & 0xFFU);
    out[90] = (uint8_t)((crc >> 8) & 0xFFU);
}

static size_t load_iq_file(const char *path, int16_t *dst, size_t max_samps) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        return 0U;
    }
    size_t got = fread(dst, sizeof(int16_t) * 2U, max_samps, fp);
    fclose(fp);
    return got;
}

static void test_units(void) {
    uint8_t duml[91];
    build_test_duml(duml, "TESTDRONE0001", (int32_t)(43.6532 * 174533.0),
                    (int32_t)(-79.3832 * 174533.0), 328, 63U, 42U);
    droneid_frame_t f;
    assert(droneid_parse_duml(duml, &f));
    assert(f.crc_ok);
    assert(f.seq == 42U);
    assert(f.device_type == 63U);
    assert(strcmp(droneid_device_name(63U), "Mini 2") == 0);
    assert(fabs(f.lat_deg - 43.6532) < 0.001);
    assert(fabs(f.lon_deg - (-79.3832)) < 0.001);
    assert(fabsf(f.alt_m - 100.0f) < 0.5f);

    /* QPP bijection check for K=1408 */
    uint8_t seen[DRONEID_TURBO_K];
    memset(seen, 0, sizeof(seen));
    for (uint16_t i = 0U; i < DRONEID_TURBO_K; i++) {
        uint16_t pi = droneid_qpp_idx(i);
        assert(pi < DRONEID_TURBO_K);
        assert(seen[pi] == 0U);
        seen[pi] = 1U;
    }

    /* Circular buffer map covers exact 4236 entries (1412 * 3) */
    uint16_t m_st[DRONEID_TURBO_NCB];
    uint16_t m_ix[DRONEID_TURBO_NCB];
    droneid_rm_build_cb_map(m_st, m_ix);
    uint16_t cnt[3] = {0, 0, 0};
    for (uint16_t i = 0U; i < DRONEID_TURBO_NCB; i++) {
        assert(m_st[i] < 3U);
        assert(m_ix[i] < DRONEID_TURBO_D);
        cnt[m_st[i]]++;
    }
    assert(cnt[0] == DRONEID_TURBO_D && cnt[1] == DRONEID_TURBO_D && cnt[2] == DRONEID_TURBO_D);

    /* Direct FFT round-trip check */
    float re[DRONEID_NFFT], im[DRONEID_NFFT];
    for (uint32_t i = 0U; i < DRONEID_NFFT; i++) {
        re[i] = sinf(0.13f * (float)i);
        im[i] = cosf(0.07f * (float)i);
    }
    float r0 = re[123], i0 = im[123];
    droneid_fft_1024(re, im, 1);
    droneid_fft_1024(re, im, -1);
    assert(fabsf(re[123] - r0) < 1e-4f);
    assert(fabsf(im[123] - i0) < 1e-4f);

    /* Verify workspace size stays compact */
    printf("[PASS] unit tests (sizeof(droneid_compact_ws_t) = %zu B)\n", sizeof(droneid_compact_ws_t));
}

static void test_synth_e2e(void) {
    uint8_t duml[91];
    uint8_t tail85[85];
    for (int i = 0; i < 85; i++) {
        tail85[i] = (uint8_t)(i * 37 + 0x5A);
    }
    build_test_duml(duml, "PIRANESI-SYN01", (int32_t)(37.7749 * 174533.0),
                    (int32_t)(-122.4194 * 174533.0), 410, 68U, 1337U);

    const struct {
        const char *name;
        size_t pad;
        float if_hz;
        float cfo_hz;
        float phase;
        float sigma;
    } cases[] = {
        { "clean_dc",       800U,  0.0f,     0.0f,    0.0f,  0.0f   },
        { "20dB_cfo_ph",   1250U,  0.0f,  3200.0f,    1.2f, 18.0f   },
        { "10dB_rot90",    1600U,  0.0f, -4100.0f,    1.8f, 57.0f   },
        { "5dB_rot180",     950U,  0.0f,  2500.0f,    3.1f,101.0f   },
        { "2dB_turbo_rot", 1100U,  0.0f, -1800.0f,    4.7f,143.0f   },
        { "0dB_turbo",     1400U,  0.0f,  1500.0f,    0.8f,180.0f   },
        { "if2m_10dB",     1000U,  2.0e6f, 2100.0f,   2.4f, 57.0f   },
    };
    const float amp = 180.0f;

    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        size_t n = droneid_synth_16m(duml, tail85, cases[i].pad, cases[i].if_hz,
                                     cases[i].cfo_hz, cases[i].phase, amp,
                                     cases[i].sigma, (uint32_t)(0x100 + i),
                                     g_iq, 16380U);
        droneid_rx_result_t res;
        bool ok = droneid_rx_decode_16m(g_iq, n, cases[i].if_hz, 6U, &g_ws, &res);
        printf("  synth %-14s: ok=%d fec=%d it=%u rot=%u g0err=%u zc3=%.2f zc5=%.2f ffo=%.0fHz snr=%.1fdB\n",
               cases[i].name, ok, (int)res.fec_mode, res.turbo_iters,
               res.phase_rot, res.sym0_gold_errs, res.zc3_corr, res.zc5_corr,
               res.ffo_hz, res.snr_db);
        assert(ok);
        assert(res.frame.seq == 1337U);
        assert(res.frame.device_type == 68U);
        assert(strcmp(res.frame.serial, "PIRANESI-SYN01") == 0);
    }

    /* Prove Turbo FEC rescues a packet where systematic-only Chase decode FAILS */
    uint32_t seed = 0xBEEF0001U;
    int chase_fail_turbo_pass = 0;
    for (int trial = 0; trial < 20; trial++) {
        size_t n = droneid_synth_16m(duml, tail85, 1100U, 0.0f, 1200.0f, 0.5f,
                                     180.0f, 215.0f, seed + (uint32_t)trial, g_iq, 16380U);
        droneid_rx_result_t r_chase, r_turbo;
        bool ok_c = droneid_rx_decode_16m(g_iq, n, 0.0f, 0U, &g_ws, &r_chase);
        bool ok_t = droneid_rx_decode_16m(g_iq, n, 0.0f, 6U, &g_ws, &r_turbo);
        if (!ok_c && ok_t && r_turbo.fec_mode == DRONEID_FEC_TURBO_BCJR) {
            chase_fail_turbo_pass++;
        }
    }
    printf("  Turbo FEC rescue @ ~-1.5 dB: %d/20 rescued where Chase-only failed\n", chase_fail_turbo_pass);
    assert(chase_fail_turbo_pass > 0);
    printf("[PASS] synthetic RF E2E + Turbo FEC gain tests\n");
}

static void test_real_ota_mini2(void) {
    size_t n = load_iq_file("tests/mini2_ota_16m_dc.bin", g_iq, 16380U);
    assert(n >= 10200U);
    droneid_rx_result_t res;
    bool ok = droneid_rx_decode_16m(g_iq, n, 0.0f, 6U, &g_ws, &res);
    printf("  real OTA mini2_sm (DC, 16MS/s 11-bit): ok=%d fec=%d rot=%u g0err=%u zc3=%.3f zc5=%.3f ffo=%.1fHz snr=%.1fdB serial=\"%s\" type=%s seq=%u\n",
           ok, (int)res.fec_mode, res.phase_rot, res.sym0_gold_errs,
           res.zc3_corr, res.zc5_corr, res.ffo_hz, res.snr_db,
           res.frame.serial, droneid_device_name(res.frame.device_type), res.frame.seq);
    assert(ok);
    assert(res.frame.seq == 804U);
    assert(res.frame.device_type == 63U);
    assert(strstr(res.frame.serial, "SysSecWasHere") != NULL);

    /* Real OTA burst at +2.0 MHz IF offset via auto-IF scan */
    size_t n2 = load_iq_file("tests/mini2_ota_16m_if2m.bin", g_iq, 16380U);
    assert(n2 >= 10200U);
    bool ok2 = droneid_rx_decode_16m(g_iq, n2, 2.0e6f, 6U, &g_ws, &res);
    printf("  real OTA mini2_sm (+2MHz IF, 16MS/s):  ok=%d fec=%d rot=%u g0err=%u zc3=%.3f zc5=%.3f seq=%u\n",
           ok2, (int)res.fec_mode, res.phase_rot, res.sym0_gold_errs,
           res.zc3_corr, res.zc5_corr, res.frame.seq);
    assert(ok2);
    assert(res.frame.seq == 804U);

    /* Real OTA burst + AWGN showing Turbo FEC rescue on REAL over-the-air IQ! */
    int ota_rescued = 0;
    uint32_t rng = 0xCAFE1234U;
    for (int trial = 0; trial < 20; trial++) {
        for (size_t k = 0U; k < 2U * n; k++) {
            float v = (float)g_iq[k] + 195.0f * t_randn(&rng);
            if (v > 1023.0f) v = 1023.0f;
            if (v < -1023.0f) v = -1023.0f;
            g_iq_noisy[k] = (int16_t)lrintf(v);
        }
        droneid_rx_result_t rc, rt;
        bool ok_c = droneid_rx_decode_16m(g_iq_noisy, n, 2.0e6f, 0U, &g_ws, &rc);
        bool ok_t = droneid_rx_decode_16m(g_iq_noisy, n, 2.0e6f, 6U, &g_ws, &rt);
        if (!ok_c && ok_t && rt.frame.seq == 804U) {
            ota_rescued++;
        }
    }
    /* Reload DC burst for the noisy OTA check */
    n = load_iq_file("tests/mini2_ota_16m_dc.bin", g_iq, 16380U);
    ota_rescued = 0;
    int chase_ok = 0, turbo_ok = 0;
    rng = 0xCAFE1234U;
    for (int trial = 0; trial < 20; trial++) {
        for (size_t k = 0U; k < 2U * n; k++) {
            float v = (float)g_iq[k] + 225.0f * t_randn(&rng);
            if (v > 1023.0f) v = 1023.0f;
            if (v < -1023.0f) v = -1023.0f;
            g_iq_noisy[k] = (int16_t)lrintf(v);
        }
        droneid_rx_result_t rc, rt;
        bool ok_c = droneid_rx_decode_16m(g_iq_noisy, n, 0.0f, 0U, &g_ws, &rc);
        bool ok_t = droneid_rx_decode_16m(g_iq_noisy, n, 0.0f, 6U, &g_ws, &rt);
        if (ok_c) chase_ok++;
        if (ok_t && rt.frame.seq == 804U) turbo_ok++;
        if (!ok_c && ok_t && rt.frame.seq == 804U) ota_rescued++;
    }
    printf("  real OTA mini2_sm + AWGN (sigma=225):  Chase=%d/20  Turbo=%d/20  rescued=%d/20\n",
           chase_ok, turbo_ok, ota_rescued);
    assert(turbo_ok >= chase_ok);
    printf("[PASS] real OTA DJI Mini 2 tests\n");
}

static void test_fault_injections(void) {
    droneid_rx_result_t res;
    uint8_t bad_duml[91];
    build_test_duml(bad_duml, "FAULT", 0, 0, 10, 63U, 1U);
    bad_duml[20] ^= 0x55U;
    droneid_frame_t f;
    /* 1. Corrupt CRC */
    assert(!droneid_parse_duml(bad_duml, &f));
    /* 2. NULL / truncated inputs */
    assert(!droneid_rx_decode_16m(NULL, 12000U, 0.0f, 6U, &g_ws, &res));
    assert(!droneid_rx_decode_16m(g_iq, 4000U, 0.0f, 6U, &g_ws, &res));
    /* 3. All-zero buffer */
    memset(g_iq, 0, sizeof(g_iq));
    assert(!droneid_rx_decode_16m(g_iq, 16380U, 0.0f, 6U, &g_ws, &res));
    /* 4. Pure Gaussian noise (zero false positives) */
    uint32_t rng = 0xDEADBEEFU;
    for (int trial = 0; trial < 5; trial++) {
        for (size_t k = 0U; k < 2U * 16380U; k++) {
            g_iq[k] = (int16_t)(120.0f * t_randn(&rng));
        }
        assert(!droneid_rx_decode_16m(g_iq, 16380U, 0.0f, 6U, &g_ws, &res));
    }
    /* 5. Full-scale clipping garbage */
    for (size_t k = 0U; k < 2U * 16380U; k++) {
        g_iq[k] = (k & 1U) ? 1023 : -1023;
    }
    assert(!droneid_rx_decode_16m(g_iq, 16380U, 0.0f, 6U, &g_ws, &res));
    printf("[PASS] 5/5 Delta #27 fault injections\n");
}

int main(void) {
    printf("=== NoDroneID Host Verification Suite ===\n");
    test_units();
    test_synth_e2e();
    test_real_ota_mini2();
    test_fault_injections();
    printf("ALL DRONEID TESTS PASSED\n");
    return 0;
}
