# 第一次 720p 申请的轮廓端点诊断

在仓库根目录运行。探针只写标准输出，固定使用一个逻辑核。自测只造小数组和内存字节流。

~~~powershell
$d = 'verification/v20_verify/extent_diagnosis'
python -B -X utf8 "$d/test_probe.py" -v
$e = python -B -X utf8 "$d/probe.py" | ConvertFrom-Json
$e.first_failed
$e.sides | Select-Object side, passes, diagnosis, start, limit
$e.sides[0] | ConvertTo-Json -Depth 8
~~~

## 输入和边界

[access.py](access.py) 只接受代码中固定 SHA-256 的 `view132/live.json`。通过 [audit_playback](../movie_live/audit_playback.py) 核对合成、非盲、无授权标记和申请时间线，再检查有关源码的回执哈希。SHA-256 绑定已知文件内容，不提供签发人身份认证。

第 35 帧申请，第 39～46 帧是同一次申请的八张 STILL，第 47～49 帧是独立 LIVE 复核，第 129 帧释放历史。探针按公开 `start.json` 的仪器参数、分片 01/02 和槽位 03/04 的封签核对输入。两份 `stream.bin` 做整槽 SHA-256 校验，只有 39～46 进入图像数组，逐帧复查原生和 LIVE CRC。其余字节仅参与整槽哈希。探针不加载生成计划、标签或整片，也不替代采集链的完整预检。

原始入口是 `Bridge → requested.Session → CaptureBook.add → still_fast.prepare → extent.Scene → extent.Occupancy.ends`。该回执使用 `fast_still=True` 和 `rebin=False`。同箱、同支撑面是回放声明，单次端点打分没有使用这些条件、物体尺寸、转角或标签。地面和重力方向由八张中的原生视差拟合。八图平均亮度来自校正后 `left/right`。未校正的 `raw_left/raw_right` 用于曝光重复和运动检查。

## 如何读数

- `first_failed` 由原版 `ends()` 和已通过端点数验证。代码按左、右顺序检查，左侧失败时右侧是探针的补充诊断。探针复算两侧分数，但不再拟合箱体或授权。
- `before_support` 是搜索窗内最高分，`best` 还受到前景内界限制。分数为纹理项与带方向的双眼相关性变化之和，再乘高斯位置权重。通过条件严格大于 0.18。`best_removed_by_support` 表示前者通过、后者没通过，不能据此认定被排除的内缝就是外边。`below_threshold_even_before_support` 表示搜索窗内最高分也没通过。
- `foreground.groups` 给出用于内界的五个虚拟列及其点数、覆盖的高度分区、局部虚拟视差。两个相邻列各有至少 3 点并覆盖至少 3 个分区，才使用首列向内 5 像素的限制。否则回到搜索窗内缘。
- `u,v` 是绕重力方向校正的虚拟投影坐标。对虚拟射线 `r = [u/f, v/f, 1] @ basis`，左图坐标为 `(cx + fx*rx/rz, cy + fy*ry/rz)`。右图横坐标再减去 `d0/rz + d_cx`，其中 `d0` 是主体虚拟视差中位数。右图采样位置属于光学匹配假设。实际视差只能从左图索引的原生 Q6 读取。
- `start_projection`、`limit_projection`、`projection` 分别把前景分位起点、内界、受限最佳点映射到两幅校正图，依次列出采样带顶部、中间和底部。若候选被内界改变，另给出 `before_support_projection`。`radius_in_rect_left_x_px` 说明 5 个虚拟像素在左图各行实际横跨多少像素。
- `columns` 在最佳点向外 8、4，原位，向内 4、8 个虚拟像素处统计双眼亮度及跨 2 像素的方向梯度。`native_left` 只统计图内、去重、最近邻采样点。使用原 `wire.reliable`，即 `0 < Q6 < 6144` 且 `conf & 0x12 == 2`。`repeat_5_and_2_each` 统计八图至少五次可靠且前后各四图至少两次可靠的点数。完整 Scene 另在 4 像素网格上检查视差幅度与右图余量。`disparity_minus_projection_px` 是可靠原生视差减去光学投影假设的中位差。所有附加统计均不反馈到打分。

首次运行定位到左侧 `best_removed_by_support`。该证据只说明当前搜索窗与内界触发了否决。仅凭回执或打分无法判断外轮廓真值，也不能把 644.54 ms 全部归为端点搜索。原审计中接纳约 342.35 ms，支持准备约 298.49 ms，联合求解未执行。
