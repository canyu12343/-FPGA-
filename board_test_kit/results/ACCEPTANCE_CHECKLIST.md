# 全量离线验证 & 上板实测验收清单

所有产物自动落在 `D:\FPGA\board_test_kit\results\`，恢复额度后交由 Antigravity 逐项核验：

## A 组（离线挂机大规模验证）
- [ ] `A1_rtl_regression/tb_prod_chain_v61.log` & `legacy_summary.txt`（D32+D96 非旁路全通过 + 1000 帧回归 + 01_code 615 文件 SHA-256）
- [ ] `A2_pds_matrix/pds_matrix_summary.csv` + 各组 `.snr/.ror/.rtr`（3 种子 9.5ns + II=1 10ns + board + 9.09ns）
- [ ] `A3_verilator_720p/720p96_II1_run.log` & `720p96_II2_run.log`（真实 1280×720 连续双帧吞吐证明）
- [ ] `A4_blind_400/unseen400_v61_full_s20261217_summary.json` & `_scenes.csv` & `_freeze_manifest.json`（400 场景冻结未见集盲测）

## B 组（盘古 200 上板实测）
- [ ] `01_build_and_program/build_live_uart_v5.log` & `prog_live_uart_v5.log`
- [ ] `02_com9_acceptance/com9_acceptance_normal.json` & `sample_pair_normal.png`
- [ ] `03_calib_pairs/calib_real.json` + 至少 15 组 `raw_XX_L/R.png`
- [ ] `04_real_boxes/case*/meta.json` + `L_mean8.png` / `R_mean8.png` + 8 帧原图
