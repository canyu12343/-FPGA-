# OmniStereo V21 低内存五路径扫描线立体匹配模块（Q6 黄金对照）

## 1. 概述与定位

本目录提供面向受限内存主机的单线程 C++17 扫描线立体匹配实现及其 Python 封装，以 `verification/sim_python/stereo_v6_golden.run_stereo_v6` 为逐码（bit-exact）参考，用于从同形状 `uint8` 双目灰度图完整重算严格 Q6 视差对照，支撑 720p / VGA 几何实验。

固定算法配置与 `run_stereo_v6` 默认生产配置完全一致：
- **7x7 十字均值 Census + 水平中心差分梯度 + AD -> u6 代价**（`0..62` 有效，`63` 无效），启用 `STRICT_MASK=True` 与 `STRICT_C63=True`；
- **5 路径 u7 精确 SGM**（`0° / 180° / 90° / 45° / 135°`，`P1=8`、`P2_BASE=44`、`P2_MIN=12`）；
- **掩码左 WTA + 反向对角线右 WTA + 非相邻独特性（`uniq_margin=4`）+ LRC（`lrc_thresh=1`）+ 邻域有效性保护 Q6 等角亚像素插值**；
- **5x5 1-2-1 修剪中值滤波**与 6-bit SGM 置信度拼装；
- **11x11 三候选定点 `log2`-ZNCC 亚像素精化**（`use_zncc=True`，严格 `11x11` 左窗 + `11x13` 右窗 `ok_l/ok_r` 门控）。

> **重要声明**：本实现仅以 `verification/sim_python/stereo_v6_golden.py`（及其中引用的 `stereo_v5_golden.py` SGM / ZNCC 常量）为逐码参考并完成合成数据逐像素验证，**未验证硬件 RTL，不声称与板端实现等价**。

---

## 2. 内存架构与复杂度

5 条 SGM 路径的纵向步进均满足 `dy >= 0`，因此所有前段计算（7x7 Census、u6 代价、5 路径 SGM 聚合、WTA/LRC）均可按行 `y = 0 .. H-1` 流式完成，**不分配任何 `H * W * D` 三维代价体或聚合体**：

- **`O(W * D)` 临时缓冲**：
  - `cost_row`（`uint8_t[W * D]`）
  - `s5_row`（`uint16_t[W * D]`）
  - `l2_row` / `l3_row` / `l4_row`（`uint8_t[W * (D + 2)]`，左右各 1 字节哨兵实现无分支 SGM 步进）
  - 720p（`W=1280, D=96`）下全部 `O(W * D)` 缓冲合计约 **730 KiB**。
- **`O(W)` 临时缓冲**：
  - 单行 Census 码、滑动 7x7 掩码列计数、右图梯度、单行 WTA/LRC 中间态，以及 ZNCC 阶段的 `O(W)` 滑动 `sumL/sumL2/sumR/sumR2` 与 11x11/11x13 掩码列计数（合计 < 80 KiB）。
- **`O(W * H)` 仅保留接口必需输出与调用方输入**：
  - 输入 `left`、`right`（以及可选 `ok_l`、`ok_r`，为 `None` 时不分配全 1 数组）；
  - 输出 `raw_q`、`med_q`、`sgm_conf`、`ref_q`、`ref_conf`、`refined`、`rect_inv`（720p 下 7 个输出数组合计约 **8.8 MiB**）；
  - `lrc_m` / `uniq_m` 位暂存于 `sgm_conf` 输出缓冲的 `[3:2]` 位，不额外分配整幅缓冲。

---

## 3. 目录文件说明

源码目录：`verification/v21_verify/scanline/`
- `scanline_v6.h`：C ABI 声明、ABI 版本号与错误码定义。
- `scanline_v6.cpp`：单线程 C++17 扫描线核心实现（尺寸/空指针/溢出/分配检查，无外部运行时 DLL 依赖）。
- `_paths.py`：固定仓库相对路径（禁止调用方覆写构建路径）、SHA-256 摘要计算、可用物理内存检查（`< 1.7 GiB` 拒绝启动）、进程峰/现 RSS 查询及低优先级设置（`BELOW_NORMAL_PRIORITY_CLASS`）。
- `_loader.py`：运行时受控加载器（不触发编译），校验清单与当前 C++ 源码及本地 DLL 的 SHA-256 摘要，校验文件路径与非符号链接，并以 `LOAD_LIBRARY_SEARCH_SYSTEM32` 受控加载。
- `__init__.py`：对外导出 `match(left, right, *, dmax=96, ok_l=None, ok_r=None) -> dict` 与 `INVALID_Q = 0xFFFF`。
- `build.py`：独立单进程构建脚本，以无 shell 参数列表调用本机 MinGW `g++`，编译产物与临时文件严格限定于 `D:\FPGA\.sim_out\v21\scanline_build\`。
- `test_scanline.py`：逐像素黄金对照单测（小图含边界、单眼无效、平局、D=32/96 及 ZNCC `refined` 校验）与全尺寸 VGA / 720p 纯合成测时。
- `README.md`：本说明文档。

编译产物目录（固定）：`.sim_out/v21/scanline_build/`
- `v21_scanline_v6.dll`：静态链接 GCC/winpthread 后的自包含本机 DLL（仅依赖 `KERNEL32.dll` 与 `msvcrt.dll`）。
- `v21_scanline_v6.manifest.json`：记录 ABI 版本、源码 SHA-256、DLL SHA-256、编译器信息与编译参数。

---

## 4. Python API 约定

```python
from verification.v21_verify.scanline import match

res = match(left, right, dmax=96, ok_l=None, ok_r=None)
```

- **输入**：
  - `left`, `right`：同形状二维 `np.uint8` 灰度图 `(H, W)`（`H, W > 0`），**不修改调用方输入**（非连续切片会在内部复制连续副本）。
  - `dmax`：整数视差范围，支持 `1 <= dmax <= 255`（常用 `32`、`96`，默认 `96`）。
  - `ok_l`, `ok_r`：可选，与输入同形状的 `np.uint8` 或 `np.bool_` 掩码（非零有效，`0`/`False` 无效）；为 `None` 时等价全有效。
- **输出 `dict`（7 个键，形状均为 `(H, W)`，无效视差码 `0xFFFF`）**：
  - `raw_q` (`uint16`)
  - `med_q` (`uint16`)
  - `sgm_conf` (`uint8`)
  - `ref_q` (`uint16`)
  - `ref_conf` (`uint8`)
  - `refined` (`uint8`)
  - `rect_inv` (`uint8`)

---

## 5. 构建与自检命令

所有命令均在仓库根目录 `D:\FPGA` 执行：

```powershell
# 1. 单独构建 DLL（不接受自定义路径；检查可用物理内存 >= 1.7 GiB）
python -B -X utf8 verification/v21_verify/scanline/build.py

# 2. 运行逐像素小图自检 + VGA / 720p 合成测时（默认设置 NUMBA_DISABLE_JIT=1）
python -B -X utf8 verification/v21_verify/scanline/test_scanline.py
```

---

## 6. 注意事项

- 运行期与构建期严格分离：修改 `scanline_v6.h` 或 `scanline_v6.cpp` 后，运行时会因源码摘要与清单不匹配而拒绝加载，需重新执行 `build.py`。
- 大图仅用扫描线模型，原 Python 参考会分配大块三维代价体。15 对小图的七字段逐像素对照通过，不能推断全部图像与硬件逐码一致。
- 使用 Windows x64、MinGW g++ 和支持 AVX2、POPCNT 的处理器。封装将单眼限制在 4,194,304 像素以内，避免误把很大的图片复制进测试进程。首次调用前应按上面命令在本机编译。清单只检查本机构建结果的一致性。
