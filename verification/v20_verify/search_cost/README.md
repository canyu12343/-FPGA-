# 单个面局部距离变换

[参考与局部函数](patch_window.py)都保留完整的 640×480 多边形光栅化。只在原图确有背景的方向外扩，不能在出画部分补零。启用 IPP 时，简单贴着轮廓裁切可能改变距离浮点值，横向改为保留 64 列对齐。必须逐个核对地址顺序，不能只比较点数。

```powershell
python -s -B -X utf8 verification/v20_verify/search_cost/test_patch_window.py
python -s -B -X utf8 verification/v20_verify/search_cost/patch_window.py
```

合成测试覆盖贴边、出画、旋转、非连续掩码、距离阈值及采样上限。局部变换节约的是单个面内的少量时间，没有处理首次找箱、提名竞争和曝光等待。生产端仍使用全画面参考路径。
