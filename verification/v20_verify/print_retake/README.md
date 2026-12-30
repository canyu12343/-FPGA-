# 三视角印刷核对的第二停补拍

本目录检验[引导工作台](../../../docs/V20_MULTIVIEW.md)在第二停没找到共同印刷时，能否只重拍第二停，且不把弃用的曝光计入结果。所有输入在本地构造，不打开相机，不需要 FPGA，不读采集包。

在仓库根目录执行，Python 使用项目的 NumPy、OpenCV 及几何依赖。内存紧张时按顺序运行。

```powershell
python -B -X utf8 verification/v20_verify/print_retake/test_pair.py -v
python -B -X utf8 verification/v20_verify/print_retake/test_retention.py -v
node verification/v20_verify/print_retake/test_dialog.cjs
```

| 层级 | 通过标准 |
| --- | --- |
| 7 项印刷匹配 | 两眼直接匹配，交换模型轴、帧复用或相机改变要失败。A 和 B 不匹配时，不能只凭两者都匹配 C 放行。 |
| 4 项服务端 | 生成双目序列通过实际 CompareTrigger，故意令首个 A 与 B 匹配失败。新 B 与 C 仍需独立通过原有几何和印刷校验。连续失配、重用弃帧、换时间戳重放均不能通过。 |
| 14 项工作台 | 通过模拟接口验证人工确认、取消、目标消失、时限、回执和入账。正常补拍路径只入一行账，弃用的 8 帧不算一停。 |

补拍只给一次机会。操作者应在 15 秒内确认原箱，原组仍受三分钟时限约束。确认后重新累计静止证据，满足 250 ms 和 8 帧的条件，再申请新一轮精测。拒测时请检查印刷、反光、遮挡和箱底方向。

这组实验只证明错误处理路径。注入的失配不能用来估算实机补拍成功率，页面测试也不能当作连续上板帧率。
