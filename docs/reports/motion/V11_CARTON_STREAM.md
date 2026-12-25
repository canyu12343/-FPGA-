# 纸盒按到帧求解

同一台 E97 真板，VGA D96 Q6，同一双目棱线算法。两段先后测量，放置、照明和硬件配置未主动改变，期间另一窗口和系统负载可能不同。它们不是相同原始帧回放。

| 观测量 | HTTP 请求触发 | 独立求解线程 |
|---|---:|---:|
| 120 秒硬件帧号跨度 | 3,602 | 3,602 |
| 120 秒整帧接收 | 3,602 | 3,602 |
| 网卡丢弃或错误增量 | 0 | 0 |
| 独立浏览器时长 | 52.00 s | 55.00 s |
| 更新不同帧 / s | 21.21 | 29.58 |
| 完整三边 / s | 18.84 | 26.29 |
| 15 秒真板接收 | 450 | 451 |
| 已尝试 / 未求解 | 330 / 120 | 446 / 5 |
| 完整三边 / 后沿拒测 | 286 / 44 | 393 / 53 |
| 求解中位 ms | 15.40 | 17.08 |
| 三边中位 mm | 125.97 × 43.93 × 80.56 | 125.98 × 43.90 × 80.59 |

两次采集跨度按 27 MHz 硬件时钟均约 30.016 Hz。15 秒窗口边界会相差一帧。右列独立浏览器在 1,627 个绘制帧中完成 1,446 次三边，181 次只报前面，帧号与标注核对错误为零。没有在缺测帧重复上次的模型。另测 26 次八帧静置，21 次通过，3 次缺最后模型，2 次几何不稳，成功组求解中位 194.14 ms。以上仅测吞吐与稳定性，未复核实物真值。

## 工作机制

- `workstation.py --workers 2 --isolate-input --cartons --fast-cartons` 默认启用。增加 `--poll-cartons` 对照旧的逐请求触发方式。
- `parcel_stream.Stream` 在纸盒页面有需求或用户发起 15 秒纸盒记录时接收新帧。浏览器绘制、抓取下一张图与求解并行。暂停访问后自动停止运算。慢客户端不形成积压。
- 每次接收只保留最后一条数值结果，取图时必须仍能在校验后的接收环中匹配原始缓冲、帧身份和配置。离开固定工位、开始跟踪、校验代次变化、超过期限都无法借用原模型。监听只允许本机同源请求。
- 接收、实际求解、成功输出、浏览器显示、漏算、模型拒测分开计。多个读者共用一次求解。超时或物体移走仍可显示明确拒测原因。

## 验证

```powershell
python -B verification/v11_verify/test_carton_stream.py
python -B verification/v11_verify/test_parcel_kernel.py
python -B verification/v11_verify/test_carton_window.py
python -B verification/v11_verify/test_carton_window.py --poll
python -B verification/v11_verify/test_carton_ledger.py
python -B verification/v11_verify/test_field_window.py
python -B verification/v11_verify/test_station.py --browser
python -B verification/v11_verify/test_auto_bench.py --browser
```

五个同时读取者只触发一次计算。测试分别改变 CRC、原始对象、标定、帧号、接收代和工位代次，旧模型全部失效。模拟 450 个曝光中 120 个为平面图案，图案期间零次三边输出。独立线程本次在其余 330 个立体样本中完成 329 次。场景中的平面拒测仍需要更慢的全图搜索，所以无法保证所有场景都接近 30 次求解/秒。
