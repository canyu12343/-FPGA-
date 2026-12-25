// v7 full-frame scoreboard. SOF admission to completion credit, including drains.
#include "Vstereo_vision_top___024root.h"
#include <cstdio>
#include <algorithm>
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

    // Commit identity remap through the UDP LUT receiver.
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

        uint64_t count[12]={}, phase[4]={};
        uint32_t crc = ~0u;
        unsigned bad = 0;
        uint64_t input_end=0;
        while (total_cycles-f_start < 8000000) {
            const bool pending = idx < NPIX;
            const int x=idx%W, y=idx/W;
            dut->cam_in_valid=pending;
            dut->cam_in_sof=pending && idx==0;
            dut->cam_in_eol=pending && x==W-1;
            const int xr=std::min(W-1,x+((x>=400 && x<720 && y>=200 && y<480)?48:24));
            auto tex=[&](int xx){return 30+(((xx*37+y*73+f*19)^(xx*11))&255)*190/255;};
            dut->cam_left_raw=tex(x);
            dut->cam_right_raw=tex(xr);
            dut->clk=0; dut->eval();
            unsigned ev=dut->rootp->stereo_vision_top__DOT__v7_events;
            for (int i=0;i<12;i++) count[i]+=(ev>>i)&1;
            phase[!pending?3:dut->pix_ready?0:(ev&32)?1:2]++;
            if (pending && dut->pix_ready && ++idx==NPIX) input_end=total_cycles+1-f_start;
            dut->clk=1; dut->eval(); total_cycles++;
            if(dut->out_ref_valid){
                bad += dut->out_frame_id!=f || dut->out_ref_sof!=(rx_ref==0) ||
                       dut->out_ref_eol!=(rx_ref%W==W-1) || dut->out_cfg_epoch!=f ||
                       dut->out_calib_id!=0x06100720;
                crc ^= dut->out_ref_disp_q6;
                for(int j=0;j<16;j++) crc=(crc>>1)^((0u-(crc&1u))&0xedb88320u);
                rx_ref++; zncc_cnt+=dut->out_ref_refined;
            }
            rx_fill+=dut->depth_out_valid;
            saw_loc+=dut->loc_valid;
            saw_obs+=dut->obs_valid;
            if(dut->stat_drop_cnt || (dut->stat_done_cnt==f && dut->frame_ready)) break;
        }
        uint64_t cyc=total_cycles-f_start;
        bool ok=idx==NPIX && rx_ref==NPIX && rx_fill==NPIX && !bad && !dut->rj_err_flags &&
            saw_loc==1 && saw_obs==1 && !dut->stat_drop_cnt && dut->stat_done_cnt==f &&
            dut->stat_admit_cnt==f && dut->frame_ready && !count[4] && !dut->out_generation_id;
        for(int i=0;i<4;i++) ok &= count[i]==NPIX;
        printf("frame=%d ok=%d cycles=%llu cam=%llu st=%llu fwd=%llu rev=%llu blocked_rev=%llu "
               "win_stall=%llu other_stall=%llu drain=%llu input_end=%llu query_idle=%llu "
               "ii_gap=%llu rj_full=%llu med=%llu swap=%llu lrc=%llu ref=%llu fill=%llu "
               "zncc=%llu rj_pk=%u rj_err=%u bad=%u loc=%d obs=%d drop=%u reason=%u gen=%u "
               "crc32=%08x fps_at_100M=%.3f\n", f,ok,cyc,count[0],count[1],count[2],count[3],
               count[4],phase[1],phase[2],phase[3],input_end,count[6],count[7],count[8],
               count[9],count[10],count[11],rx_ref,rx_fill,zncc_cnt,dut->rj_stat_peak,
               dut->rj_err_flags,bad,saw_loc,saw_obs,dut->stat_drop_cnt,dut->stat_drop_reason,
               dut->out_generation_id,~crc,1e8/cyc);
        fflush(stdout);
        if(!ok){fail++;break;}
    }
    dut->final(); delete dut;
    return fail || num_frames<1 ? 1 : 0;
}
