# 全量离线马拉松 & 上板实测验收清单

所有产物自动汇总于 `D:\FPGA\board_test_kit\results\`，恢复额度后直接交由 Antigravity 验收：

## A 组（8 阶段无人值守马拉松）
- [ ] `MARATHON_STATUS.md`（8 阶段总进度与耗时看板）
- [ ] `A1_rtl_regression/tb_prod_chain_v61.log` & `legacy_summary.txt`
- [ ] `A2_pds_matrix/pds_matrix_summary.csv` + 10 组 `.snr/.ror/.rtr`
- [ ] `A3_verilator_720p/720p96_II1_run.log` & `720p96_II2_run.log`
- [ ] `A4_blind_400_seed20261217/`（`v61_full` / `joint_H` / `v5_baseline` 共 1200 次盲测 CSV/JSONL/summary）
- [ ] `A5_second_unseen_and_calib_stress/`（第 2 独立种子 400 场景 + 标定扰动 200 场景）
- [ ] `A6_algorithm_ablation/ablation_report.md` & `ablation_summary.csv`
- [ ] `A7_board_bitstreams/build_live_uart_v5.log` & `build_dual_uart_v6.log` + 两版 `.sbit`
- [ ] `A8_manifest_and_integrity/RESULTS_MANIFEST.json`

## B 组（盘古 200 上板实测）
- [ ] `01_build_and_program/` 编译烧录日志
- [ ] `02_com9_acceptance/com9_acceptance_normal.json` & `sample_pair_normal.png`
- [ ] `03_calib_pairs/calib_real.json` + 至少 15 组 `raw_XX_L/R.png`
- [ ] `04_real_boxes/case*/meta.json` + `L_mean8.png` / `R_mean8.png` + 8 帧原图
- [ ] `06_dual_uart_v6_diag/dual_uart_v6_diag_report.json` & `com9_verify_v6_live.log`（片内 D32 Q6 重放 + `dline` 诊断）
