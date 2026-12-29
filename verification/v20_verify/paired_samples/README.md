# 双立面采样对照

目标是判断确认下一帧时为什么丢掉第二个面。工作站只使用 [repeatable.py](../../../software/host_pc/geometry_v11/v20/reentry/repeatable.py) 的生产逻辑。本目录不自动连接设备，也不修改求解器。

## 复现顺序

1. 运行下方合成测试，包含同地址复用、假投影、缺分区、部分遮挡和超出新建支持等反例。
2. 在 E99 验证进程中，先经 `acquire.verified`、`acquire.cold`、`acquire.reviewed`、`local.certify`。记录 `local_certified`，持有 8 帧原始只读数据 `raw8`。将本目录放入 Python 模块路径，以下只在该初始窗口运行。任何后续帧都不能参与选择。
3. 在同一组新帧比较两套确认器。两组共用原有八帧亮度参照选择、遮挡保护和整面校验。外层使用 [surface_tally](../surface_tally/README.md) 统计失败位置。窗口必须连续，头、代次、帧号、时钟、整帧和两眼独立性都通过。两种算法的计算和诊断时间都不计入整机帧率。
4. 与原版对照时，旧版构造规则见 [第 410 次提交](https://github.com/canyu12343/-FPGA-/blob/65c7831/software/host_pc/geometry_v11/v20/reentry/repeatable.py)。让新旧程序分开选择初始采样，不能先看失败原因再切换。

```python
import paired_sites, fallback_sites, site_trace
from geometry_v11.v20.reentry import repeatable

nominal = repeatable.prospective(final)
why = site_trace.summary(final, raw8, nominal)
vote, detail = paired_sites.candidate(final, raw8, nominal)
restore, change = fallback_sites.candidate(final, raw8, nominal)
```

`route` 为 texture、shared、isolated 或 original，对应窄面纹理、重复性、独立立面和原取点。传入 nominal 时与本次构造的引擎核对面编号、每个地址及参考视差，不能传不同版本的对象。某个面的 `projection_accepted` 和 `projection_rejected` 相加才是投影比例的分母。四分区余量小于零表示不允许选用。第二面离散度门槛作用于 1.4826 × MAD。

## 为什么没有选另外两条路线

- 增加跨半窗的单点投票。另取 24 个窗口，9 个未到对照阶段。15 组中 11 组共换 63 处取点。两支都是 527/540，仍有 10 次同样的第二面残差问题。没有减少撤销。
- 若删掉纹理差的点后低于 39%，再补少量稳定点。另取 28 个窗口，24 个进入比较。两支都是 850/864。12 次第二面残差过大都发生在仍使用原引擎的 4 个窗口。实际触发原因是多出一个面，这套补点条件一次也没有命中。
- 生产改动保留未证实的顶面区全部正反证，详见[同帧检查与整机测试](../../../docs/V20_LIVE_BOARD.md)。各批来自同一台相机和同一静止物体，不能用分支之间不同批次的通过率做精度排名。

```powershell
python -B -X utf8 verification/v20_verify/paired_samples/test_paired_sites.py
python -B -X utf8 verification/v20_verify/paired_samples/test_site_trace.py
python -s -B -X utf8 verification/v20_verify/surface_tally/test_surface_tally.py
python -s -B -X utf8 verification/v20_verify/reentry/test_isolated.py
```
