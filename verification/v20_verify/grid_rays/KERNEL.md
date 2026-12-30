# VGA 双目格网的稀疏坐标修正

[数值内核](grid_rays.py)仅加载已登记的 VGA 标定及其绑定信息。相机参数、畸变、旋转、主点和基线保持原值。函数不接收图像、标签或箱体模型。

## 接口

将本目录置于 Python 模块搜索路径首位。在单线程环境中创建一次映射，稀疏坐标按批次调用。

```python
from grid_rays import load

G = load(cam)
dx, dy, valid = G(x, y, eye=0)
```

- `load()` 可只用登记值。传入 `cam` 时校验 `fx, fy, cx, cy, d_cx, baseline_mm` 和可选的成对宽高。不同相机直接报错。`G.camera` 只读。封存可纳入模块的 `SOURCES` 路径元组、`CALIB_SHA`、`FIT_SHA`、`GRID_SHA` 和 `GRID_CRC`。
- `eye` 取整数 0 左、1 右。`x, y` 是该眼校正图像的零基像素坐标，向右、向下为正。两者按 NumPy 广播，支持标量和任意形状的实数数组。返回同形的两个 float64 数组和一个布尔数组，标量输入得到零维数组。每批最多处理 1024 个位置。
- **正向定义**为 `理想校正坐标 = 输入坐标 + (dx, dy)`。同一只眼中的实测棱点按该式转换。理论投影已经处于理想坐标系。不要重复修正理论投影，也不要改写原始证据。反号对照由调用方独立设置。
- 含非有限值、越界或任一有效权重所需地址失效时，返回两个 NaN 和 False。调用方须检查有效位。需要逐点同输入对照时，任一失败应拒绝该次修正并保留原解。

## 从原生视差到两眼坐标

原生整数码 `q` 的左右列差为 `d = q/64`。若使用已减主点差的 `obs.code`，则 `d = obs.code + cam["d_cx"]`。参见 [support.py](../../../software/host_pc/geometry_v11/optics/support.py#L81)。登记相机的主点差为零，合成测试另含非零主点差。

```python
lx, ly, ok_l = G(u, v, 0)
rx, ry, ok_r = G(u - d, v, 1)
ok = ok_l & ok_r
physical = d - cam["d_cx"] + lx - rx
left_ray_x = (u + lx - cam["cx"]) / cam["fx"]
left_ray_y = (v + ly - cam["cy"]) / cam["fy"]
row_difference = ly - ry
```

这里的行差只是两条名义同行射线经格网映射后的几何差。它没有估计斜纹、亮度重采样、遮挡和匹配窗对视差的影响。也不能根据这项修正判断镜头是否发生移动。

## 整数地址与亚像素近似

1. [登记格网生成](../../../software/host_pc/calibration_pack_v9.py#L104) 按行存放 31 × 41 个节点，每节点依次为左 x、左 y、右 x、右 y，各用有符号小端 int16 的 Q12.4 **原图绝对坐标**。16 像素间隔处的节点及边界外延直接调用[原生成器](../../sim_python/calib_and_lut.py#L23)。重建字节数为 10,168，CRC32 为 `89bd83fb`，完整 SHA-256 固定在模块内。
2. 对整数校正坐标 p，按 [RTL](../../../hardware/fpga_core/grid_lut_interp.v#L198) 将四个节点用整数权重累加，末尾统一加 128 再算术右移 8 位，得到原图 Q4 地址 Q(p)。按[原始像素四邻域规则](../../../hardware/fpga_core/remap_bilinear.v#L159)要求 `0 ≤ Qx < 639×16`、`0 ≤ Qy < 479×16`。左右眼和地址次序另与[既有数值复核](../../../software/host_pc/geometry_v11/calibrated_grid.cpp#L31)核对。
3. 用生成格网时**同一套**镜头模型，将 Q(p)/16 光学反投影到理想校正图，减去 p。右眼仅用 P2 的前三列，第四列的基线平移已经进入真实双目视差。回投原图坐标差须不大于 10⁻⁷ px，这是数值求逆检查。
4. 对小数位置，先取相邻整数位置各自舍入后的格网误差，再按小数部分双线性插值。零权重位置不参与。板端只产生整数校正位置的读址，小数位置为连续化近似。内核没有模拟传感器、行缓存时序、灰度取整或视差搜索。

## 微测

```powershell
python -B -X utf8 verification/v20_verify/grid_rays/test_grid_rays.py -v
```

Win64 单核低优先级，可用物理内存须大于 1.85 GiB，进程提交上限 110 MiB。一次运行 5 项通过，峰值工作集 40.97 MiB，峰值提交 58.88 MiB。包括有符号舍入、无畸变恒等映射、边界与广播、非零主点差和双眼符号、先舍入再插值、登记格网摘要及稀疏光学往返。没有连接设备或使用实拍。
