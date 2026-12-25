# FPGA 立体匹配内核

[工程首页](../../README.md) · [系统接口](../fpga_sys/README.md) · [同机工程的实际文件清单](../pds_board_vga64/contest_v11/same_camera/assembly.json)

这里同时保留几代 RTL。判断一个文件是否在当前位流里生效，要看目标工程生成时的源文件清单、参数与补丁。E97 的入口是 [portable_e97.py](../../verification/v11_verify/portable_e97.py)，固化的基础文件还会经过 [apply.diff](../pds_board_vga64/contest_v11/same_camera/apply.diff) 变换。

## 从哪一段开始查

| 现象 | 相关 RTL | 优先核对 |
|---|---|---|
| 校正图错行或边缘破损 | [双线性重映射](remap_bilinear.v) · [调度](../fpga_sys/remap_scheduler_v6.v) | 左右有效区、行提交、短行与帧间复位 |
| 画面左侧出现假近物 | [AD-Census](ad_census7_omni.v) · [聚合与选优](sgm_5path_wta_fused.v) | 窗口未填满或右图越界时，无效候选能否影响最小代价 |
| 行切换拖慢吞吐 | [正反向行缓存](fwd_line_swap_v5.v) · [反馈路径](sgm_feedback_v6.v) | 对照输入实际接纳、行尾排空和像素顺序，不能只看时钟上限 |
| Q6 读数不稳定 | [ZNCC 精化](zncc11_refine_v6.v) · [代价选择](sgm_5path_wta_fused.v) | 检查左右窗口、中心坐标、视差和置信度是否来自同一帧同一像素 |
| 桌面或电线变成箱体 | [平面门控](plane_gate_v5.v) · [连通域](ccl_3d_locator.v) · [候选逻辑](v11_live/) | 先复核硬件输出的范围，再检查 PC 如何使用候选 |

## 改动后的复核

1. 看 [重映射测试](tb_remap_v5.sv)、[行交换测试](tb_fwd_swap_v5.sv)、[WTA 测试](tb_sgm_5path_wta_fused.v) 或 [CCL 测试](tb_ccl_v5.sv)，确认参数和被测版本一致。
2. 沿 [stereo_vision_top](../fpga_sys/stereo_vision_top.v) 检查帧号、坐标、有效性和停顿是否一起传播。单模块通过后还要对齐系统输出。
3. 记录分辨率、候选数、定点格式与测试输入。D96 指候选范围，Q6 的一个有效码步长为 1/64 像素。码步长不能当作实测误差。

早期四路径、Q4 和旧板级演示的说明可查[整理前的内核文档](https://github.com/canyu12343/-FPGA-/blob/7d9b16c00a8dbfee97e90752f4032f9f61e84334/fpga_core/README.md)。
