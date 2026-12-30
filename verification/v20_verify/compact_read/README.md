# 对照压缩和定长 OSH4 LIVE 暂存

这里只测合成 LIVE 的暂存读取、完整性检查和解码。旧回放的 [56 帧超时段](../resume_budget/README.md) 有 431.679 ms 读取时间没有被上一次交接覆盖。旧时钟没有把文件读取、解压、散列和抢占分开。本实验检查取消暂存压缩是否值得继续验证。结果不能说明现场网口、求解、交接、绘制或最差十秒已经改善。

## 运行

在工程根目录使用 Win64 CPython 3.12、NumPy、zstandard，以及同一工作区已经登记并核对摘要的 OSH4 接收库和 project7 投影库。缺少库或摘要不符时直接失败，不会编译、下载或更改库。不要通过测试发现器在其他进程中导入运行。

```powershell
$p = 'verification/v20_verify/compact_read'
python -s -B -X utf8 "$p/test_read.py" -v
if ($LASTEXITCODE) { throw '暂存对照自检失败' }
python -s -B -X utf8 "$p/compare.py" --samples
if ($LASTEXITCODE) { throw '暂存对照未完成' }
```

去掉 `--samples` 只省略逐帧时标。两种入口均不接受外部数据、不接设备、不读取现场记录。两份临时文件在工具目录用 `TemporaryFile` 打开，退出关闭。固定使用一个进程、继承集合内一个逻辑核、Idle 优先级，数学库单线程。Win64 Job 提交上限 160 MiB，工作集硬上限 112 MiB。启动时可用物理内存至少 768 MiB、系统提交余量至少 1536 MiB。运行时逐帧复查至少 576 和 1024 MiB，并在检查点执行 60 秒超时。阻塞的系统调用返回前不能检查超时。保护设置失败会退出。

## 输入和校验

- [spool.py](spool.py) 固定生成 8 张 1280×720、每像素 7 字节的新输入。阶梯、局部随机条带、混合、全幅噪声各 2 张。每帧含 0、1、6143 和 65535 的 Q6 边界值。核对双眼身份、源 SHA-256、CRC、顺序和唯一性。每帧只持有当次输入，旧帧只留标量回执。
- [live_codec.py](live_codec.py) 用 [正式编码器](../compact/reference.py) 产生每帧 2,304,000 字节，要求与原生 `osh4_reduce` 输出逐字节一致。用 [project7](../../../software/host_pc/geometry_v11/v20/slot_project/project.cpp)、[原生解码](../../../software/host_pc/geometry_v11/v20/wire_native.py) 和 [参考解码](../../../software/host_pc/geometry_v11/v20/wire.py) 核对 Q6、置信位、可信掩膜、预览及投影计数。直接绑定已核对的 project7 ABI，避免引入几何和电影数据加载模块。
- 对应 [Channel.stream 和 public](../deadline/compact_channel.py)。压缩采用 zstd 级别 1、帧内校验和、固定解压窗口、压缩体 SHA-256 和严格尾部检查。定长文件直接保存同一份 LIVE，载荷 SHA-256 同时校验存储内容。两路都检查长度、预期身份、LIVE CRC 和 SHA-256、非法码及原生计数。每对计时结束后，核对原始载荷字节和四个只读输出平面。截断、错序、重复、尾部多余字节、损坏及计数不一致均须拒绝。
- 两份文件合计上限 37,388,288 字节。开始写入前另留 128 MiB 磁盘空间。只在生成阶段构造压缩体。没有 605 帧缓存、STILL、求解器或网络线程。

## 读数

一轮成对预热不计入统计，再顺序读六轮，共 48 对。每个帧号分别有三次先读压缩版和三次先读定长版。输出为单行 JSON。`summary` 汇总全部，`by_content` 按生成类型分层，`frames` 保存每帧来源和大小，`versions` 保存运行库和源码指纹。`start` 和 `end` 记录资源。

`read`、`packed_sha`、`inflate`、`crc`、`live_sha` 和 `restore` 以纳秒记录，和为同帧 `wall`。裸载荷的前两项压缩专属耗时为零。`cycles` 为 QueryThreadCycleTime 量到的整段线程周期，不能换算为墙钟。`packed_minus_plain_wall_ns` 是逐对相减后再汇总，正值表示定长较快。核对各类中位差、较慢一侧的 P95、累计线程周期和先后顺序。若只有高压缩率极端样本受益，或增加的读取抵消解压节省，不宜直接集成。

这是小文件、预热后、单线程的成本对照。操作系统可能缓存全部数据。完整 605 帧定长文件将占 1,393,920,000 字节，文件缓存、并发竞争和实际启动余量均不同。若值得继续，应在原单槽回放计时及全部验收条件下另做完整对照。

## 12 月 30 日结果与 LIVE8 入口

保留压缩暂存，另给 Win64 提供可选的 [LIVE8 还原器](../../../software/host_pc/geometry_v11/v20/live_decode/restore.cpp)。旧 DLL 和正式工作站保持原样。两次实验都用 8 张预热输入，在每张上各做 6 次顺序交替，合计 48 对，不能按 48 副独立相机取景解读。

| 同次运行比较 | 原方式中位 / P95，ms | 新方式中位 / P95，ms | 逐对节省中位，ms | 新方式较快 |
|---|---:|---:|---:|---:|
| 压缩读取 → 定长读取，均用逐点还原 | 5.654 / 7.708 | 5.070 / 5.802 | 0.566 | 39/48 |
| 压缩读取，逐点 → 八点同时还原 | 5.686 / 8.027 | 4.083 / 5.528 | 1.659 | 47/48 |
| 上一行中单独的还原函数 | 2.696 / 3.300 | 0.938 / 1.504 | 1.714 | 48/48 |

第二次对照含读取、压缩散列、解压、CRC、载荷散列、还原和计数检查。累计线程周期从 845,064,439 到 602,458,937。最慢一帧由 8.706 升至 9.006 ms，不能据中位数宣布消除了卡顿。两次实验峰值工作集均小于 60 MiB。每张输入均保留原始 Q6、掩膜和灰度验证，解码前不会回退到其他帧。

~~~powershell
$p = 'verification/v20_verify/compact_read'
foreach ($file in 'build_vector.py','test_vector.py','test_packets.py','compare_vector.py') {
  python -s -B -X utf8 "$p/$file"
  if ($LASTEXITCODE) { throw "中止于 $file" }
}
~~~

- 首次显式编译要求本机 MinGW x64，编译器目录默认 `D:/computer/mingw64/bin`，可通过 `PG200_MINGW` 指定。产物按 C++ 源码摘要定位，放在已忽略的 `.sim_out/v20/native/`。装载核对本地二进制回执，CPU 不支持 SSSE3、DLL 缺失或摘要变化会退出。本机编译结果 SHA-256 为 `25ef10b843433ccb2d4fe0a25fc4e792203bd2b9ec7504f91aaaea89fbffe189`。
- 暂存 7 项、向量 5 项和完整报文 4 项均通过。对照 65536 个 16 位字的各种落位、地址对齐、预览半字节、边界、非法码和计数优先级。八个像素对应 20 字节，两个 16 字节读取只取偏移 0 和 4。用 `live_decode.receiver(profile)` 代替同一实例的解码器才启用。保留包源、帧号、超时、CRC、连续段和 STILL 全字段校验。构造的报文逐包及批量都走正式组帧器，不产生网络流量。
- [原截止时间回放](../deadline/overlap.py)允许在原有 `--compact` 命令末尾加 `--vector-live`，另选空的输出名。会在开跑前逐帧与 project7 和 Python 参考核对，记录当前还原器、参考库、源码及输入指纹。不改识别、帧序、时钟和提交规则。需要另验完整 605 帧以及实际收包与绘制，本表没有这两项成绩。
