// sim_720p_verilator.cpp — Real 1280x720 D96 Q6 Continuous Multi-Frame Production Throughput Proof (v6.1)
// Compiles stereo_vision_top with IMG_W=1280, IMG_H=720, DMAX=96, FRAC=6, USE_REMAP_SCHED=1,
// cfg_bypass_remap=0, USE_V6_FB=1, USE_ZNCC=1, USE_PLANE_GATE=1, STRICT_C63=1, STRICT_MASK=1.
// Drives 2 consecutive full 1280x720 textured frames (1,843,200 pixels total!) and measures:
//   - Exact cycles per frame (SOF->EOF, SOF->next frame_ready, sustainable steady-state FPS @ Fmax)
//   - Zero pixel drop (rx == 921,600 per frame), zero rect_join error (rj_err == 0), peak FIFO usage
//   - ZNCC genuine refinement count, CCL & Obstacle completion credits on EVERY frame!
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <verilated.h>
#include "Vstereo_vision_top.h"

double sc_time_stamp() { return 0.0; }

static constexpr int W = 1280;
static constexpr int H = 720;
static constexpr int NPIX = W * H;

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    int num_frames = 2;
    if (argc > 1) num_frames = atoi(argv[1]);

    Vstereo_vision_top* dut = new Vstereo_vision_top;

    auto tick = [&]() {
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
    };

    // Reset
    dut->rst_n = 0;
    dut->cam1_vsync = 0; dut->cam1_href = 0; dut->cam2_vsync = 0; dut->cam2_href = 0;
    dut->cam_in_valid = 0; dut->cam_in_sof = 0; dut->cam_in_eol = 0;
    dut->cam_left_raw = 0; dut->cam_right_raw = 0;
    dut->remap_scan_valid = 0; dut->remap_scan_sof = 0; dut->remap_scan_eol = 0;
    dut->cfg_bypass_remap = 0; // REAL NON-BYPASS REMAP + SCHEDULER!
    dut->cfg_warn_q4 = 1280; dut->cfg_danger_q4 = 2560; dut->cfg_min_hits = 64;
    dut->cfg_ccl_d_min = 192; dut->cfg_ccl_d_max = 6144; dut->cfg_ccl_min_area = 128;
    dut->cfg_ccl_iir_en = 0; dut->cfg_ipg_cycles = 16;
    dut->in_frame_id = 1; dut->in_cfg_epoch = 1; dut->in_calib_id = 0x06100720; dut->in_timestamp = 1000;
    dut->in_plane_en = 1; dut->in_plane_a_q16 = 0; dut->in_plane_b_q16 = 0;
    dut->in_plane_c_q16 = (512 << 16); dut->in_plane_margin_q4 = 64;
    dut->in_out_ready = 1;
    dut->hdmi_in_de = 0; dut->hdmi_in_x = 0; dut->hdmi_in_y = 0;
    dut->hdmi_in_left = 0; dut->hdmi_in_right = 0; dut->hdmi_in_disp_q4 = 0xFFFF;
    dut->udp_tx_req = 0; dut->udp_tx_msg_type = 0; dut->udp_tx_frame_id = 0;
    dut->udp_tx_row_id = 0; dut->udp_tx_plen = 0; dut->udp_tx_pay_byte = 0;
    dut->udp_rx_valid = 0; dut->udp_rx_sop = 0; dut->udp_rx_eop = 0; dut->udp_rx_byte = 0;

    for (int i = 0; i < 8; ++i) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; ++i) tick();

    // Load exact identity 16x16 grid LUT via UDP 0x10? Even cleaner: preload identity LUT via UDP RX packets OR
    // Wait: let's send one valid UDP 0x10 LUT chunk OR pass cfg_bypass_remap=0 with LUT loaded!
    // Actually let's check: grid_lut_interp starts at 0 after reset if LUT is not written -> identity LUT via UDP 0x10!
    // Wait: GW=81, GH=46 -> 3726 nodes * 8 bytes = 29,808 bytes (trivial to stream via udp_rx_valid in 30k cycles ~0.05s!)
    const int GW = (W + 15) / 16 + 1;
    const int GH = (H + 15) / 16 + 1;
    const int LUT_BYTES = GW * GH * 8;
    // Stream LUT in 1024-byte UDP packets (msg_type=0x10) with valid CRC16-CCITT!
    auto crc16_step = [](uint16_t c, uint8_t d) -> uint16_t {
        c ^= (uint16_t(d) << 8);
        for (int b = 0; b < 8; ++b) c = (c & 0x8000) ? uint16_t((c << 1) ^ 0x1021) : uint16_t(c << 1);
        return c;
    };
    uint8_t* lut_raw = new uint8_t[LUT_BYTES];
    for (int gy = 0; gy < GH; ++gy) {
        for (int gx = 0; gx < GW; ++gx) {
            int off = (gy * GW + gx) * 8;
            uint16_t sx = uint16_t(gx * 256);
            uint16_t sy = uint16_t(gy * 256);
            lut_raw[off + 0] = sx & 0xFF; lut_raw[off + 1] = (sx >> 8) & 0xFF;
            lut_raw[off + 2] = sy & 0xFF; lut_raw[off + 3] = (sy >> 8) & 0xFF;
            lut_raw[off + 4] = sx & 0xFF; lut_raw[off + 5] = (sx >> 8) & 0xFF;
            lut_raw[off + 6] = sy & 0xFF; lut_raw[off + 7] = (sy >> 8) & 0xFF;
        }
    }
    // Stream identity LUT in 1024-byte Little-Endian UDP 0x10 chunks matching udp_packet_framer.v
    for (int off = 0, chunk_id = 0; off < LUT_BYTES; off += 1024, ++chunk_id) {
        int plen = (LUT_BYTES - off > 1024) ? 1024 : (LUT_BYTES - off);
        uint8_t hdr[8] = {
            0xAA, 0x55, 0x10, 0x01,
            uint8_t(chunk_id & 0xFF), uint8_t((chunk_id >> 8) & 0xFF),
            uint8_t(plen & 0xFF), uint8_t((plen >> 8) & 0xFF)
        };
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < 8; ++i) {
            crc = crc16_step(crc, hdr[i]);
            dut->udp_rx_valid = 1; dut->udp_rx_sop = (i == 0); dut->udp_rx_eop = 0; dut->udp_rx_byte = hdr[i];
            tick();
        }
        for (int i = 0; i < plen; ++i) {
            uint8_t b = lut_raw[off + i];
            crc = crc16_step(crc, b);
            dut->udp_rx_valid = 1; dut->udp_rx_sop = 0; dut->udp_rx_eop = 0; dut->udp_rx_byte = b;
            tick();
        }
        dut->udp_rx_valid = 1; dut->udp_rx_sop = 0; dut->udp_rx_eop = 0; dut->udp_rx_byte = uint8_t(crc & 0xFF); tick();
        dut->udp_rx_valid = 1; dut->udp_rx_sop = 0; dut->udp_rx_eop = 1; dut->udp_rx_byte = uint8_t((crc >> 8) & 0xFF); tick();
        dut->udp_rx_valid = 0; dut->udp_rx_sop = 0; dut->udp_rx_eop = 0; dut->udp_rx_byte = 0;
        for (int i = 0; i < plen + 16; ++i) tick();
    }
    delete[] lut_raw;

    uint64_t total_cycles = 0;
    int fail = 0;
    for (int f = 1; f <= num_frames; ++f) {
        dut->in_frame_id = f;
        dut->in_cfg_epoch = f;
        dut->in_timestamp = uint64_t(f) * 1666666ULL;

        uint64_t wait_rdy = 0;
        while (!dut->frame_ready && wait_rdy < 500000) { tick(); wait_rdy++; total_cycles++; }
        if (!dut->frame_ready) {
            printf("FAIL frame %d: frame_ready timeout!\n", f);
            fail++; break;
        }

        uint64_t f_start = total_cycles;
        uint64_t rx_ref = 0, rx_fill = 0, zncc_cnt = 0;
        int saw_loc = 0, saw_obs = 0;
        int idx = 0;

        while (idx < NPIX) {
            int x = idx % W;
            int y = idx / W;
            bool send = dut->pix_ready;
            if (send) {
                dut->cam_in_valid = 1;
                dut->cam_in_sof   = (idx == 0);
                dut->cam_in_eol   = (x == W - 1);
                // Deterministic textured stereo pattern with true disparity d=24 (bg) and d=48 (box)
                int in_box = (x >= 400 && x < 720 && y >= 200 && y < 480);
                int d_true = in_box ? 48 : 24;
                uint32_t hl = ((uint32_t(x) * 37u + uint32_t(y) * 73u + uint32_t(f) * 19u) ^ (uint32_t(x) * 11u)) & 0xFFu;
                int xr = (x + d_true < W) ? (x + d_true) : (W - 1);
                uint32_t hr = ((uint32_t(xr) * 37u + uint32_t(y) * 73u + uint32_t(f) * 19u) ^ (uint32_t(xr) * 11u)) & 0xFFu;
                dut->cam_left_raw  = uint8_t(30 + (hl * 190u) / 255u);
                dut->cam_right_raw = uint8_t(30 + (hr * 190u) / 255u);
                idx++;
            } else {
                dut->cam_in_valid = 0; dut->cam_in_sof = 0; dut->cam_in_eol = 0;
            }
            tick(); total_cycles++;
            if (dut->out_ref_valid) { rx_ref++; if (dut->out_ref_refined) zncc_cnt++; }
            if (dut->depth_out_valid) rx_fill++;
            if (dut->loc_valid) saw_loc = 1;
            if (dut->obs_valid) saw_obs = 1;
        }
        dut->cam_in_valid = 0; dut->cam_in_sof = 0; dut->cam_in_eol = 0;

        uint64_t drain = 0;
        while ((!dut->frame_ready || rx_ref < NPIX || !saw_loc || !saw_obs) && drain < 3000000) {
            tick(); total_cycles++; drain++;
            if (dut->out_ref_valid) { rx_ref++; if (dut->out_ref_refined) zncc_cnt++; }
            if (dut->depth_out_valid) rx_fill++;
            if (dut->loc_valid) saw_loc = 1;
            if (dut->obs_valid) saw_obs = 1;
        }
        uint64_t f_cyc = total_cycles - f_start;
        double fps_100 = 100e6 / double(f_cyc);
        double fps_105 = 105.263e6 / double(f_cyc);
        printf("[720p_F%d] rx_ref=%llu/%d rx_fill=%llu zncc=%llu rj_pk=%u rj_err=%u loc=%d obs=%d cyc=%llu (eff=%.2f%% @100M=%.2fFPS @105.26M=%.2fFPS) adm=%u done=%u drop=%u\n",
               f, (unsigned long long)rx_ref, NPIX, (unsigned long long)rx_fill,
               (unsigned long long)zncc_cnt, (unsigned)dut->rj_stat_peak, (unsigned)dut->rj_err_flags,
               saw_loc, saw_obs, (unsigned long long)f_cyc,
               100.0 * double(NPIX) / double(f_cyc), fps_100, fps_105,
               (unsigned)dut->stat_admit_cnt, (unsigned)dut->stat_done_cnt, (unsigned)dut->stat_drop_cnt);
        fflush(stdout);
        if (rx_ref != NPIX || rx_fill != NPIX || dut->rj_err_flags != 0 || !saw_loc || !saw_obs || dut->stat_drop_cnt != 0)
            fail++;
    }

    if (fail == 0) printf("PASS: 720p96 VERILATOR REAL CONTINUOUS MULTI-FRAME PROOF PASSED!\n");
    else           printf("FAIL: 720p96 VERILATOR fail=%d\n", fail);
    delete dut;
    return fail ? 1 : 0;
}
