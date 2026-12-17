# 上板实测验收清单（放回给 Antigravity 验收）

请将以下实测结果全部保留在 `D:\FPGA\board_test_kit\results\` 中：

- [ ] `01_build_and_program/build_live_uart_v5.log` & `prog_live_uart_v5.log`（编译与烧录成功日志）
- [ ] `02_com9_acceptance/com9_acceptance_normal.json`（CRC=0、flip_hw=1、ae_locked=1、静态噪声、亮度差、同步偏差）
- [ ] `02_com9_acceptance/sample_pair_normal.png`（确认肉眼正向直立画面）
- [ ] `02_com9_acceptance/com9_acceptance_right_eye_unplugged.json`（可选：断电拔右目测 `ae_locked=0` 容错证据）
- [ ] `03_calib_pairs/calib_real.json` + 至少 15 组 `raw_XX_L/R.png`（真实镜头内外参 & 真实基线 B）
- [ ] `04_real_boxes/case*/meta.json` + `L_mean8.png` / `R_mean8.png` + 8 帧原图（建议至少覆盖 500mm / 1000mm / 2000mm / 3000mm）
