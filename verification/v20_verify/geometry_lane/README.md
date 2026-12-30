# 在独立进程复核三次停稳的纸箱

[回到连续转箱记录](../../../docs/V20_ROOF_RECOVERY.md) · [主线程对照](../deadline/README.md) · [几何进程](../../../software/host_pc/geometry_v11/v20/geometry_lane/)

## 要定位的问题

同一段 605 帧合成转箱在 `compact_run2` 的末 92 帧有 75 帧超时，联合模型来不及出现。这里把确认、拟合和见证复核移到一个独立 Python 进程。主进程继续逐帧跟踪、确认开始和结束、撤销已移动的箱子。该开关只用于开发回放。它没有改变 FPGA 接收、浏览器绘制或现场工作站的默认值。

1. 计时前先启动唯一的子进程。只有一块 72,806,400 字节的匿名共享内存，含 8 次建模曝光与 3 次独立见证。不预取未来图像，控制管道不传照片。
2. 主进程在当前停稳窗口完整释放后交接。子进程脱离共享缓冲后独立核对顺序、内容、重复曝光与运动状态。计算期间任一撤销会使旧任务失效，绝不把迟到解派给下一只箱。
3. 独立复核 [快速冻结](../fast_freeze/README.md) 和 [留出检验](../fast_seal/README.md)。最终基准仍为原三次停稳和相同的密封几何。记录释放、复制、取出、求解、应答及撤销的顺序，错序、重复领取、超出窗口、失去来源均视为失败。
4. 记录工作集与提交内存。子进程限制分别为 390 和 465 MiB，两进程峰值工作集求和须低于 680 MiB，共享内存重复计算。前台参数只改变本轮回放进程的优先级。内存不足或中途撤销不能算一次达标。

## 复核

按[输入说明](../deadline/README.md)准备本机依赖、只读分片和单线程数学库。先用以下测试检查交接、等价性与错误回执。合成测试 4、3、2 项均通过。交接测试用真实的 Win64 启动方式，错误回执测试含六种破坏计时或身份的反例。

```powershell
$lane = 'verification/v20_verify/geometry_lane'
python -B -X utf8 "$lane/test_lane.py"
python -B -X utf8 "$lane/test_schedule.py"
python -B -X utf8 "$lane/test_review.py"
```

使用上游说明中的 `$initial`、`$movie` 和 `$roof`。换一个未使用的名称，保留首次失败的回执。核验旧记录不必再跑回放。

```powershell
$name = 'isolated_new'
python -B -X utf8 verification/v20_verify/deadline/overlap.py $initial $movie $name roof_motion2 $roof --compact --foreground --isolate
# 另开核验进程，填写对应 LIVE 行的摘要
$seal = Read-Host 'LIVE SHA-256'
python -B -X utf8 verification/v20_verify/early_review/completions.py $name $seal
python -B -X utf8 "$lane/review_lane.py" $name $seal
```

仍需整段每秒至少 40 次按时完成、最差滑动 10 秒至少 400 次、撤销前出现联合解且几何对照通过。只有完成时间能证明结果在当时可用。此门槛衡量主机回放，没有计入浏览器或 HDMI 的呈现。
