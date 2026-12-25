# OmniStereo-PG200 v6 Sprint Evidence Report (`[OS6-91A4-5H]`)

- **Conversation ID**: `91a453fb-dc8d-49cb-b3fa-6eb848c7bd3c`
- **Workspace Root**: `D:\FPGA`
- **Target Device**: Pango Logos-2 `PG2L200H-6 FBB676`, `B = 30 mm`, retaining `D96 / Q6 / 5-path SGM / 3-candidate 11x11 log2-ZNCC`
- **Architecture Review Spec**: [OMNISTEREO_V6_ARCH_REVIEW.md](OMNISTEREO_V6_ARCH_REVIEW.md)
- **Strict Sprint Red-Line Compliance**:
  - `01_code\` & v5 baseline integrity: **615 / 615 SHA-256 MATCH (`0` modified, `0` missing)** (`.sim_out/v6/sha256_check.log`)
  - Protected directories untouched: `01_code\`, `verification\v4_audit\`, `verification\arch_review\`, `verification\v5_audit\`, `docs\PDS_V5_PERFORMANCE_REPORT.md`, `.sim_out\pds_v5\`
  - Prohibited heavy runs executed during sprint: **ZERO** (no PDS synth/PnR, no 1000-frame Icarus sim, no 400-scene unseen benchmark, no FPGA board programming)

---

## 1. Unified Short Verification Suite (`verification/v6_verify/run_short.ps1`)

**Command**:
```powershell
cd D:\FPGA
powershell -NoProfile -ExecutionPolicy Bypass -File verification\v6_verify\run_short.ps1
```

**Real Output** (`.sim_out/v6/run_short_master.log`):
```text
=== [SHORT] V2001 Lint (championship_v6_wrap + dual_uart_v6 + stereo_board_v6) ===
  -> PASS (0.5s) log=.sim_out\v6\short_lint.log
=== [SHORT] P0 Unit Fixes (tb_p0_units_v6) ===
  -> PASS (0.9s) log=.sim_out\v6\p0_units.log
=== [SHORT] P0 Real Production Top (tb_prod_join_v6) ===
  -> PASS (51.7s) log=.sim_out\v6\p0_prod_join.log
=== [SHORT] P1 Timing Cuts & II1/II2 Equiv (tb_p1_ii_equiv_v6) ===
  -> PASS (39.9s) log=.sim_out\v6\p1_ii_equiv.log
=== [SHORT] P2 COM9 & Board Interface RTL (tb_p2_com9_board_v6) ===
  -> PASS (1.5s) log=.sim_out\v6\p2_com9_board.log
=== [SHORT] P2 Host UDP Negative Tests + COM9 Verifier + Analytic Check ===
  -> PASS (5.6s) log=.sim_out\v6\p2_host_short.log

=== V6 SHORT SUITE SUMMARY: PASS=6  FAIL=0 ===
```

---

## 2. P0 Correctness & Dataflow Closure (Before vs. After)

### 2.1 Pre-Fix Counterexample Reproduction (Saved Logs)

| # | Pre-Fix Defect | Repro Log | Real Pre-Fix Failure Evidence |
|---|---|---|---|
| 1 | `plane_gate_v5` row-1 slope skip (`C+2B`) | `.sim_out/v6/p0_repro_before.log` | `REPRO_1_PLANEGATE_SLOPE: row1_x0 res=94` (expected `97`) |
| 2 | Double-gate CCL (`8320 > 6144` swallowed `q=768`) | `.sim_out/v6/p0_repro_before.log` | `REPRO_2_DOUBLE_GATE_CCL: pg_fg_cnt=32 ccl_seen=1 ccl_found=0 ccl_area=0` |
| 3 | `C=63` invalid lane winning SGM WTA | `.sim_out/v6/p0_repro_before.log` | `REPRO_3_INVALID_C63_WTA: sgm_rx=128 invalid_d3_won_cnt=74` |
| 4 | `static_pair_accum_v5` u16 SAD wrap at `65536` | `.sim_out/v6/p0_repro_before.log` | `REPRO_4_STATIC_SAD_WRAP: fused_px=256 abort_px=0` |
| 5 | `stereo_vision_top` 1-row `zr_delay_ram` misalignment | `.sim_out/v6/p0_repro_top_before.log` | `REPRO_5_TOP_ZR_MISALIGN: z_in_cnt=512/512 right_mismatch=509` |

### 2.2 P0 Fixes Implemented

- **`hardware/fpga_sys/rect_join_v6.v`**: 100% sync 1R1W BRAM FIFO (`FIFO_AW=14` -> `16384x18b` = 8 DRM36K, holds 12.8 lines @ 1280w), written once on accepted `st_in_v`, popped on `post_v` with 1-cycle aligned `{disp_q, conf, sof, eol, x, y, fid, epoch}`, near-full backpressure, `flush`, and 4-bit error detection (`luma_mis, eol_mis, uflow, oflow`).
- **`hardware/fpga_core/zncc11_refine_v6.v`**: Retains 363-APM `11x11 log2-ZNCC` math, widens L/R line buffers to `9b/px ({ok, y8})`, aligns center `out_luma` (`win_l[5][5]`) and `out_conf` (`5-row BRAM + 5-col shift`), gates ZNCC when any pixel in left `11x11` or right `11x13` has `ok==0` (`out_rect_invalid=1`), adds synchronous `flush`.
- **`hardware/fpga_core/sgm_5path_wta_fused.v`**: Adds `STRICT_C63=1` (reconstructs `lane_valid[d] = (f_cost6 != 63)` with zero extra `fwd_buf` DRM bits; masks Left WTA, Right diagonal WTA `rq`, non-adjacent `second`, and subpixel neighbor guard; widens `l_rec_buf` to 34b inside the same 36b BRAM word; separates `lrc_match` and `uniq_ok` into `out_conf[5:0]`; exports `out_swap_busy`).
- **`hardware/fpga_core/plane_gate_v5.v` & `hardware/fpga_core/ccl_3d_locator.v`**: Fixed `row_acc` row-1 slope bug in both modules; added synchronized `in_luma/out_luma` in `plane_gate_v5`; added `USE_EXTERNAL_FG=1`, `in_fg`, and explicit `out_ccl_done / out_frame_error / out_result_valid` in `ccl_3d_locator` so `USE_PLANE_GATE=1` uses a single plane gate with zero double-gating.
- **`hardware/fpga_sys/remap_scheduler_v6.v`**: Tracks write-side full-EOL committed row watermark (`wr_rows_committed > need_row || wr_done`), tail drain, and `sched_can_admit_wr` to prevent overwriting tail rows.
- **`hardware/fpga_sys/static_pair_accum_v6.v`**: `u17` block SAD + `u9` block count with partial edge-block threshold normalization (`sad*256 > thresh*cnt`), combinational `abort_next`, real DDR `rd_req/rd_valid/wr_req/wr_ack/timeout` handshake, and whole-frame atomic `commit_valid / commit_use_fused / commit_abort_reason` fired ONLY after EOF + all DDR ACKs.
- **`hardware/fpga_sys/stereo_vision_top.v`**: Integrates `rect_join_v6 -> zncc11_refine_v6 -> plane_gate_v5 -> {ccl_3d_locator(USE_EXTERNAL_FG=1), obstacle_5sector, hole_fill_guided(display-only)}`, `remap_scheduler_v6`, II=2 entry pacing (`pix_ready`), `sgm_swap_busy` admission interlock, `cam_in_sof` descriptor latch, true-progress watchdog + `FRAME_DEADLINE_CYC` + synchronous `wd_flush_pulse` + `out_generation_id`.
- **`verification/sim_python/stereo_v6_golden.py`**: Bit-exact v6 Python/Numba golden model matching `STRICT_C63`, separated `lrc_ok/uniq_ok` confidence bits, and strict source-mask ZNCC gating.

### 2.3 Post-Fix P0 Short Verification Logs

**Unit Suite** (`.sim_out/v6/p0_units.log`):
```text
[U1] PlaneGate slope A=+1,B=-3 rx=128/128 errors=0
[U2] Board-constant CCL seen=1 rval=1 area=32 z_mm=2930 (exp area=32 z=2930)
[U3] STRICT_C63=1 rx=128/128 invalid_d3_won=0 (exp 0)
[U4a] SAD=65536 trap commit=1 use_fused=0 reason=01000 (exp commit=1 use=0 reason[3]=1)
[U4b] 8-frame clean static commit=1 use_fused=1 reason=00000 (exp 1, 1, 00000)
[U4c] Last-pixel partial-block motion commit=1 use_fused=0 reason=01000 (exp 1, 0, x1xxx)
[U5] remap_scheduler_v6 rx=192/192 bad=0 miss=0 coll=0 pois=0
PASS: tb_p0_units_v6 ALL 5 P0 UNIT TESTS PASSED!
```

**Real Production Top Two-Frame + Watchdog Suite** (`.sim_out/v6/p0_prod_join.log`, NO `mem_l/r` bypass, `64x24 D32 Q6`, `FB_MM_Q4=2250240`):
```text
[F0] rx=1536/1536 disp_err=0 luma_err=0 conf_err=0 zncc_ref=472 rj_peak=472 rj_err=0000 loc_seen=1 loc_rval=1 loc_z=2972mm
[F1] rx=1536/1536 disp_err=0 luma_err=0 conf_err=0 zncc_ref=531 rj_peak=472 rj_err=0000 loc_seen=1 loc_rval=1 loc_z=4430mm
[WD] gen_before=0 gen_after=1 frame_ready=1 drop_cnt=1 drop_reason=1100
[F0] rx=1536/1536 disp_err=0 luma_err=0 conf_err=0 zncc_ref=472 rj_peak=472 rj_err=0000 loc_seen=1 loc_rval=1 loc_z=2972mm
PASS: tb_prod_join_v6 ALL PRODUCTION TOP CHECKS PASSED (0 mismatches across 3 frames + WD recovery)!
```

---

## 3. P1 3-Path Timing Cuts, II=1/II=2 Equivalence & Resource Plan

### 3.1 Targeted Timing Cuts (Mapped to Exact v5.2 `.rtr` Critical Paths)

| Target Path (v5.2 `.rtr`) | v5.2 Slack | v6 Structural Cut | Files Modified/Added |
|---|---|---|---|
| Seed 1: `u_lut_r/N239 -> u_remap_r/N1200.X[3:2]` | `-0.112 ns` | Split `grid_lut_interp` Stage 3 into `3A` (top/bot partial sums) + `3B` (final sum+round), and added `remap_bilinear` Stage `Q0` registering clamp/mod/frac indices before BRAM address & coverage muxes | `hardware/fpga_core/grid_lut_interp.v`, `hardware/fpga_core/remap_bilinear.v` |
| Seed 3: `u_swap.out_data -> u_fb_bwd/h0_pairs` | `-0.079 ns` | Added 1-stage `P2` pre-computation + 12-cluster `(* syn_preserve = 1 *)` FF replication (`fp_p2_rep`, `rp_p2_rep`) at forward `p0` & reverse `u_swap` exit feeding new `sgm_feedback_v6.v` (zero BRAM-to-H0 combinational `calc_p2`) | `hardware/fpga_core/sgm_feedback_v6.v`, `hardware/fpga_core/sgm_5path_wta_fused.v` |
| Board s2: `plane_gate.out_disp_q6 -> u_obs.arm_d_r` | `+0.297 ns` | Split `obstacle_5sector` into 3 short registered stages (`S0->S1` hit/sector/EOF -> `S1->S2` 20b saturating counters + EOF snapshot -> `S2->Out` alert/supp_d/ARM decision) | `hardware/fpga_sys/obstacle_5sector.v` |

### 3.2 P1 Short Verification Log (`.sim_out/v6/p1_ii_equiv.log`)

```text
[P1-2] D96 sgm_feedback_v6 II=1 vs II=2 errors=0/32
[P1-3] Full top USE_V6_FB=1 II1(rx=1536 cyc=2376 rj_peak=492 err=0000) vs II2(rx=1536 cyc=4172 rj_peak=473 err=0000): eq_err=0 golden_err=0
[P1-4] Pipelined obstacle_5sector seen=1 global_alert=2 led=100 arm_bytes=18 (exp 1, 2, 100, 18)
PASS: tb_p1_ii_equiv_v6 ALL P1 TIMING-CUT & II1/II2 EQUIVALENCE CHECKS PASSED!
```

### 3.3 Resource Headroom Budget & PDS Build Status

- **v5.2 `board s2` Baseline**: `87,000 LUT`, `304 DRM grid`, `431 APM` (Remaining headroom to hard limits `119,850 / 332 / 518`: **`+32,850 LUT`, `+28 DRM grid`, `+87 APM`**).
- **Estimated v6 Incremental Delta** (to be measured by real PDS PnR post-sprint):
  - `rect_join_v6` (`16384x18b`): `+8 DRM36K` (replaces `1` DRM `zr_delay_ram` -> net `+7 DRM`)
  - `zncc11_refine_v6` (`9b/px` L/R line buffers + `conf_lb` 5x8b): net `+3–4 DRM`, `0` extra APM (retains 363-APM array)
  - `l_rec_buf` (33b -> 34b) & `mlb_pack` (80b -> 84b): `+0–1 DRM`
  - `sgm_feedback_v6` + `P2` precompute + `grid_lut` 3A/3B + `remap` Q0 + `obstacle` 3-stage: `~+1,500–2,500 LUT / FF`, `0` APM
  - **Projected Total**: `~89,500 LUT` (`<= 119,850`), `~316 DRM grid` (`<= 332`), `431 APM` (`<= 518`) — **ESTIMATE ONLY; 3-seed >105 MHz & 720p60 II=1 PnR are `NOT TESTED` (PDS forbidden during sprint)**.
- **Prepared PDS Build Files** (Verilog-2001 lint verified `PASS`, PDS execution deferred):
  - [championship_v6_wrap.v](../hardware/pds_championship/championship_v6_wrap.v)
  - [build_v6.tcl](../hardware/pds_championship/build_v6.tcl)

---

## 4. P2 Metrology Refactor & 16-Scene 6-Column Ablation

### 4.1 Implemented Modules
- **[software/host_pc/metrology_v6.py](../software/host_pc/metrology_v6.py)**:
  - `canonicalize_pair`: Unified `d_eff = q/(2^frac) - d_cx` applied before plane fitting, height estimation, and reprojection + hardware `conf_u8` weighting.
  - `fit_parallel_planes`: Confidence-weighted normalized Gaussian height field (`G*(w*h)/max(G*w, eps)`, invalid pixels vote 0 instead of 0 mm) + disparity-domain Huber-IRLS desk plane + disparity-domain weighted-median parallel-plane top height `H` + 4×4 spatial block `sigma_H`.
  - `edge_hypotheses_v6` + `solve_box_joint_v6` + `quality_gate_v6`: True 2D image unit-normal bilinear step filter, fixed per-image photometric scale, per-coordinate stereo consistency `0.5*(vL+vR) + min(vL,vR)` on shared physical edges, top-3 NMS + 1/8 px parabolic peak, strict quality gate (reject/NaN/exception always scored as FAIL).
- **[software/host_pc/workstation_3d.py](../software/host_pc/workstation_3d.py)**: Added `measure_object_v6` distinguishing `frac` (`Q4/Q6`) and `stream_kind` (`raw/refined/filled`, rejecting `filled` for metrology).
- **[verification/sim_python/contest_v6.py](../verification/sim_python/contest_v6.py)**: Layered generator/evaluator/scorer, Wilson 95% CI, 6-column ablation, and SHA-locked frozen unseen entry (`--suite unseen_frozen`, NOT RUN during sprint).

### 4.2 Real Short Validation Logs (`.sim_out/v6/p2_analytic.log` & `.sim_out/v6/p2_metrology_mini.log`)

**1) Independent Analytical `d_cx=1.75 px` + 5% Holes Check (3.0 m tilted desk)**:
```text
[ANALYTIC_CHECK] d_cx=1.75px H_true=80.0mm H_est=79.608mm (err=0.490%) sigma_H=0.560mm normal_err=0.0190deg
PASS: contest_v6 analytic_check PASSED!
```

**2) Brand-New 16-Scene Dev Mini-Set (`M1..M4 × 0.5/1/2/3m`, 1280×720 D96 Q6, NOT the 400-scene unseen benchmark)**:

| Ablation Mode | Total Pass | Rej | 500 mm (CI95 / max\|H\|) | 1000 mm (CI95 / max\|H\|) | 2000 mm (CI95 / max\|H\|) | 3000 mm (CI95 / max\|H\|) |
|---|---:|---:|---|---|---|---|
| `v5_baseline` | 16/16 | 0 | 4/4 (`[51,100]%` / `0.09%`) | 4/4 (`[51,100]%` / `0.21%`) | 4/4 (`[51,100]%` / `1.32%`) | 4/4 (`[51,100]%` / `2.57%`) |
| `canon_only` | **16/16** | 0 | 4/4 (`[51,100]%` / `0.07%`) | 4/4 (`[51,100]%` / `0.22%`) | 4/4 (`[51,100]%` / `1.20%`) | 4/4 (`[51,100]%` / `2.64%`) |
| `joint_H` | **16/16** | 0 | 4/4 (`[51,100]%` / `0.33%`) | 4/4 (`[51,100]%` / `0.32%`) | 4/4 (`[51,100]%` / `1.30%`) | 4/4 (`[51,100]%` / `2.79%`) |
| `joint_outline` | 13/16 | 0 | 3/4 (`[30,95]%` / `0.33%`) | 3/4 (`[30,95]%` / `0.32%`) | 3/4 (`[30,95]%` / `1.30%`) | 4/4 (`[51,100]%` / `2.79%`) |
| `v6_no_hw` | 13/16 | 0 | 3/4 (`[30,95]%` / `0.33%`) | 3/4 (`[30,95]%` / `0.32%`) | 3/4 (`[30,95]%` / `1.30%`) | 4/4 (`[51,100]%` / `2.79%`) |
| `v6_full` | 13/16 | 0 | 3/4 (`[30,95]%` / `0.20%`) | 3/4 (`[30,95]%` / `0.31%`) | 3/4 (`[30,95]%` / `1.45%`) | 4/4 (`[51,100]%` / `2.74%`) |

**Honest Failure Diagnosis (Unresolved in `edge_hypotheses_v6`)**:
- `canon_only` and `joint_H` achieve **16/16 (4/4 per distance)** while solving `d_cx` bias (`0.49%` at `d_cx=1.75px`) and improving `M1 3m H` (`-1.37% -> -1.09%`) and `M1 3m V` (`-1.86% -> -1.50%`).
- However, `edge_hypotheses_v6` (`joint_outline` / `v6_full`) fails **3/16** — specifically `M4 (yaw=71.0°, 150×100×65 mm)` at `500/1000/2000 mm` (`L = -1.24% / -1.65% / +3.38%`), while passing at `3000 mm` (`L=+1.66%, W=+0.54%, H=-2.74%, V=-0.59%`).
- Direct diagnostic on `M4 z=500 mm` confirmed the exact cause: on the near bottom edge `(axis=1, sign=+1)`, `edge_hypotheses_v6` yields Peak #1 `(-114.37 mm, score=40.63)` vs Peak #2 `(-112.45 mm, score=37.73, exact GT)` because sampling `h_in / h_out` along `±2.0 px` on the 2D normal shifts the silhouette gate peak inward on steep-yaw bottom edges compared to axis-aligned silhouette sampling. **Follow-up action before freezing unseen evaluation**: align silhouette gate evaluation with `canon_only / joint_H` (`16/16`) or refine bottom-edge silhouette offset on steep yaw (`>60°`), then run the frozen 400-scene unseen benchmark.

---

## 5. P2 COM9 Stage-A Firmware, Stage-B Board Modules & Hardened UDP

### 5.1 Hardware Clock Audit (D18 Pin Discrepancy)
- Confirmed against `hardware/pds_board_vga64/live_uart_dual/live_uart_dual.fdc` and `docs/datasheets/MES2L676-200HP硬件使用手册_v1.2.pdf`: pin **`D18` is a physical `27.000 MHz` crystal oscillator**.
- `dual_uart_v6.v` (Stage A COM9 firmware) runs natively on `27 MHz` (`UART_DIV=29` -> `~931,034 baud 8N2`, zero PLL).
- `stereo_board_v6.v` (Stage B 720p full-speed core) explicitly documents that real-board 100/105 MHz execution requires an on-chip PDS PLL IP (`27 MHz -> core_clk`), plus PG2L200H DDR3 IP and RGMII/HDMI physical IPs (currently `BLOCKED` by missing Gigabit Ethernet & HDMI cables).

### 5.2 Files Implemented & Short Test Evidence
- **`software/host_pc/command_center_server.py:947`**: Fixed to pass `flip_hw=bool(pkt.get("flip_hw", False))` into `self.dual_proc.process(...)` (prevents double 180° flip!).
- **Stage A COM9**:
  - [hardware/fpga_sys/pair_timestamp_v6.v](../hardware/fpga_sys/pair_timestamp_v6.v)
  - [hardware/fpga_sys/uart_depth_replay_v6.v](../hardware/fpga_sys/uart_depth_replay_v6.v)
  - [hardware/pds_board_vga64/live_uart_dual/rtl/dual_uart_v6.v](../hardware/pds_board_vga64/live_uart_dual/rtl/dual_uart_v6.v) (Verilog-2001 lint `PASS`)
  - [software/host_pc/com9_verify_v6.py](../software/host_pc/com9_verify_v6.py) (`--self-test` `PASS`, `160x120 D32 Q6 valid=93.1% ref_crc=0x2949`)
- **Stage B Board Interfaces & Hardened Host UDP**:
  - [hardware/pds_board_vga64/rtl/dvp_async_v6.v](../hardware/pds_board_vga64/rtl/dvp_async_v6.v), [sccb_arb_v6.v](../hardware/pds_board_vga64/rtl/sccb_arb_v6.v), [hardware/fpga_sys/frame_store_v6.v](../hardware/fpga_sys/frame_store_v6.v), [stereo_board_v6.v](../hardware/pds_board_vga64/rtl/stereo_board_v6.v) (Verilog-2001 lint `PASS`)
  - [software/host_pc/udp_v5.py](../software/host_pc/udp_v5.py): Added strict per-row bounds (`row < h`, `offset + len <= row_bytes`), cross-slice metadata/dimension/frac consistency, partial/full duplicate conflict detection, and current-key timeout purge.
  - [software/host_pc/accept_v5.py](../software/host_pc/accept_v5.py): Hardened acceptance gate requiring `0` CRC / bounds / meta / conflict / timeout / dup / seq-gap errors and reporting `frames_delivered` vs `frames_complete_stereo`.

**Short RTL Log** (`.sim_out/v6/p2_com9_board.log`):
```text
[B1] pair_timestamp_v6 saw_pair=1 dline=2 (exp +2) paired=1 stale_drops=1 (exp >=1)
[B2] sccb_arb_v6 applied=1 errs=0 (exp 1, 0)
[B3] frame_store_v6 rd_pid=101 wr_s=2 rd_s=0 commits=2 err_drops=1
[B4] dvp_async_v6 rx_pixels=8 (exp 8) ovf=0 vs_tog=1
[B5] uart_depth_replay_v6 rx=384/384 done=1 rj_err=0000 crc=0x36bc
PASS: tb_p2_com9_board_v6 ALL 5 COM9/BOARD MODULE TESTS PASSED!
```

**Short Host Log** (`.sim_out/v6/p2_host_short.log`):
```text
720p default (L+D@30, R@10): 789.120 Mbps
720p dual@20:                631.296 Mbps
540p dual@30:                544.320 Mbps
PASS: udp_v5 hardened negative self-tests (bounds/meta/conflict/stale-key timeout) PASSED!
[com9_verify_v6] diag_crc=OK flip_hw=True dline=-1 | 160x120 D32 Q6 valid=93.1% ref_crc=0x2949
PASS: com9_verify_v6 self-test PASSED!
```

---

## 6. Unverified / Blocked Items & Post-Sprint Acceptance Commands

All items below were **strictly withheld** per sprint rules or hardware availability and are **NOT claimed as passed**:

| Item | Status | Exact Command to Run Post-Sprint |
|---|---|---|
| PDS 2025.2 3-seed PnR @ 105.26 MHz (`9.500 ns`) for `720p96_full_v6`, `720p96_ii1_v6`, `720p96_board_v6` | `NOT TESTED (PREPARED SCRIPT)` | `$env:V6_MODE="720p96_full_v6"; $env:V6_SEED="1"; $env:V6_CLOCK_NS="9.500"; & "D:\PDS_2025.2\PDS_2025.2-ads\bin\pds_shell.exe" -file "D:\FPGA\hardware\pds_championship\build_v6.tcl"` (repeat for seeds 2, 3 and modes `720p96_ii1_v6`, `720p96_board_v6`) |
| 1000-frame `tb_contract_v5.sv` & full v5 regression | `NOT TESTED` | `powershell -NoProfile -ExecutionPolicy Bypass -File verification\v5_verify\run.ps1` |
| Frozen 400-scene unseen blind benchmark (100/dist, target `>=95%`) | `NOT TESTED (PREPARED SCRIPT)` | `python -s -B -u verification\sim_python\contest_v6.py --suite unseen_frozen --width 1280 --height 720 --dmax 96 --frac 6 --unseen-count 100` |
| Real COM9 `dual_uart_v6` bitstream build & board capture | `NOT TESTED (NO AUTO-PROGRAM)` | Build `dual_uart_v6.v` in PDS (27 MHz D18), program via `cdt_cfg.exe`, then run `python -s -B software\host_pc\com9_verify_v6.py --port COM9 --baud 921600` |
| Real RGMII UDP v5 30-min soak & HDMI 720p HUD | `BLOCKED (MISSING CABLES & BOARD PLL/DDR/RGMII IP)` | `python -s -B software\host_pc\accept_v5.py --mode udp_soak --port 5005 --duration 1800 --target-fps 30` |
| Real matte 9×6 chessboard stereo optical calibration | `BLOCKED (MISSING CHESSBOARD)` | Pending physical calibration target arrival |
