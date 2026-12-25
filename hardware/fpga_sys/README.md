# 系统顶层与帧控制

[工程首页](../../README.md) · [内核](../fpga_core/README.md) · [物理板级工程](../pds_board_vga64/README.md)

[stereo_vision_top.v](stereo_vision_top.v) 负责算法流水线的系统连接。双摄引脚、板级时钟、物理 HDMI 和网口还要对照实际构建的板级顶层。只编译这里的顶层无法证明整机可运行。

| 子系统 | 入口 | 核对项 |
|---|---|---|
| 双摄配对 | [时间戳](pair_timestamp_v6.v) · [同步](stereo_sync_align.v) · [VTS 微调](vts_servo_fine_v9.v) | 同一对曝光、时间基准、行差和过期帧 |
| 输入与搬运 | [入流](pair_ingress_v7.v) · [帧存](frame_store_v6.v) · [DMA](frame_dma_v7.v) | 实例是否启用、地址范围、反压和坏帧恢复 |
| 校正 | [调度](remap_scheduler_v6.v) · [左右汇合](rect_join_v6.v) · [网格切换](grid_commit_v9.v) | 眼序、坐标、代次、短行与校正参数切换 |
| 出口 | [深度输出](stereo_egress_v7.v) · [近障预警](obstacle_5sector.v) | 发布帧与告警使用的像素是否同源 |

修改帧边界时优先读 [准入测试](tb_frame_admit_v4.v)、[帧契约测试](tb_contract_v5.sv)、[左右汇合测试](tb_prod_join_v6.sv) 和 [生产链测试](tb_prod_chain_v61.sv)。这些夹具覆盖不同配置。实板输入的末行损坏和下一帧恢复另见[传感器引脚验证](../../verification/v11_verify/portable_pins.py)及[坏行记录](../../docs/reports/board/V11_FRAME_RECOVERY.md)。

早期 UDP 帧格式和四分屏 HUD 在[旧版系统说明](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/fpga_sys/README.md)中。当前 OSC9 接收端应按[板级说明](../pds_board_vga64/README.md)核对，避免与旧版 UART 或独立取景固件混用。
