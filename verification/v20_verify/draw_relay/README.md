# 提前使用已到达的后继响应头

[DrawRelay](../../../software/host_pc/geometry_v11/studio/draw-relay.js) 默认关闭。接入点位于现有 [studio.js](../../../software/host_pc/geometry_v11/studio/studio.js)、[server.py](../../../software/host_pc/geometry_v11/studio/server.py)、[index.html](../../../software/host_pc/geometry_v11/studio/index.html) 和 [present.cjs](../../v19_verify/present.cjs)。[入口测试](patch_check.cjs)直接检查这几个文件，无需另装补丁。

## 哪一步可以提前

现有 `pipeline=1&lead=1` 在 A 的传输头到达时即可查询 B。此时 B 尚未获准继续查询。如果 B 的有效传输头先于 A 的完整校验到达，原 `advance` 会忽略它。A 通过准入后设置 `next.armed=true`，随后同步执行 `show(A)`。普通读体在 B 解码时还有一次机会，[固定缓冲池](../../../software/host_pc/geometry_v11/studio/browser-fast.js) 的解码器不再传 `advance`，还可能等到 B 的校验及调度回调才查询 C。

早到的头先记在 B 的弱引用项里。只有 A 的原校验、时效、上一刷新轮次和 `slabs.admit` 均通过且 B 已升格时，才调用 B 原来的 `advance` 一次。执行点紧邻 `show(A)` 之前。依旧只允许当前读和一个未升格的后继读。C 先完成也必须等待 B。没有新增帧队列、插帧、重复显示或用提示代替校验的操作。

- 只对紧邻的 32 位帧号且 64 位 tick 正向的传输头尝试提前，允许两者回绕。无提示、非相邻、已撤销或超过现有退场时限时保留原调度。
- 原闭包重查所有者、`currentLive()`、上个键和单后继限制。提前发出的 GET 若返回实时帧，额外检查父键、E99、接收代、曝光代、标定、帧号及 tick 前进。失败走原撤销入口。204 和明确重置沿用各自原语义。
- 原始响应头与正文匹配、双 CRC、XYZ、年龄、交接、动画帧及后续任务、暂停和隐藏撤销均保留。没有放宽 250 ms 外部时效或内部提前两次扫描的退场时限。模块不拥有原始字节或缓冲槽，不增加 `seen`、`rendered` 或任何得分。

## 观察与启用

服务启动时读取 `PG200_DRAW_RELAY`，只接受 `0`、`watch`、`1`，通过原 `/about` 的 `draw_relay` 字段送到页面。要求硬件、`stationXYZ` 和原 `lead` 均已启用。保留原 `?pipeline=1&lead=1&view=depth-xyz` 入口，独立于是否启用固定缓冲池。

建议先以 `$env:PG200_DRAW_RELAY='watch'` 启动新服务，测量机会数量和原等待分布。再以 `$env:PG200_DRAW_RELAY='1'` 启动同配置新服务复测。使用 `0` 可关闭。部署时按原流程重新登记资源和启动摘要。用 `window.studioStatus().drawRelay.mode` 核验实际模式，看到 `launched` 增长才确认提前请求已发出。

| 会话累计字段 | 含义 |
|---|---|
| earlyHeaders | 未升格时收到的头 |
| eligible | 后来在升格处可用的相邻头 |
| launched | 调用原闭包且实际发出下一次 GET |
| completed | 相关 B 完整通过后完成页面显示函数 |
| blocked | 提前请求返回的身份或顺序异常 |

这些计数不算新曝光。原观测器对通过全部检查的帧额外记录 `view.drawRelay.samples`。每行依次为页面记录下标、帧号 B、收到提示至 B 升格、升格至 A 的同步绘制结束、升格至发出 C、B 验证结束时刻减去发出 C 的时刻、B 校验后至进入显示的等待。后五项单位均为微秒。倒数第二项允许负值。未观察到 B 时不会虚构该行。

[summary.cjs](summary.cjs) 接受原核验程序已经验收的标量视图 `views[0].trace`。下例的 `minimum` 来自该次新记录的 [delivery_gaps](../reacquire_window/delivery_gaps.py)。

```js
const {summarize} = require('./verification/v20_verify/draw_relay/summary.cjs');
const entire = summarize(view);
const focused = summarize(view, minimum.start_ns, minimum.end_ns);
```

函数仅对左闭右开窗内的实际观测统计机会，首尾计数差明确保留为整场量。`beforePreviousDrawEnded` 是 C 在 A 同步绘制结束前发出的次数，`beforeVerified` 是 C 在 B 完整验证前发出的次数。若机会很少、C 在等待上游、撤销增加或正式最低窗没有改善，不应仅凭请求更早推广该方案。

## 轻量验证

在工作区根目录分开执行。每个命令只创建一个小型 Node 进程。

```powershell
node --max-old-space-size=48 --single-threaded verification/v20_verify/draw_relay/test_relay.cjs
node --max-old-space-size=48 --single-threaded verification/v20_verify/draw_relay/test_slab.cjs
```

[入口检查](patch_check.cjs) 直接读取现已接入的代码并检查脚本语法。[测试环境](fixture.cjs) 取实际 `request`、`readOne`、`tick`、`markTurn` 和撤销函数，以可控回调替代网络、屏幕与真实时间。

| 同三张合成曝光，单位 ms | 关闭 | 观察 | 启用 |
|---|---:|---:|---:|
| B 传输头可用 | 2 | 2 | 2 |
| B 升格 | 6 | 6 | 6 |
| C 发出 | 70 | 70 | 6 |
| C 首次被虚拟刷新回调观察到 | 133 | 133 | 100 |

[调度对照](test_relay.cjs) 假设 A 的同步绘制耗时 4 或 58 ms、B 的完整包在第 70 ms 可用、C 自发出到收到需 60 ms。两组均保持 70、71、72 的首次呈现顺序。虚拟网络按请求发出时刻独立推进，真实浏览器是否在长任务期间立即发出字节仍待实测。另一个发布受限用例中 C 的发出由 40 提前到 30 ms，但两组都在 54 ms 得到同一帧、67 ms 首次被观察，收益为零。另核对了乱序完成、回绕、重复升格、跨代、旧包、暂停、明确重置、等待超期、错头、已拒绝的待命包、绘制异常和统计身份。

[固定缓冲池对照](test_slab.cjs) 使用现有测试生成器生成 E99 合成包，实际运行 `BrowserFastBody.live`、`FramePacket.decode`、`XYZSlots.inspect` 和两项 CRC 核验。三帧均按序出现，最多同时占三槽，未耗尽。第四张破坏 XYZ 尾字节后，校验失败计数增加一次，关联后继被取消，剩余一槽只属于当前可见帧。两份测试均通过。本次没有实拍、浏览器或服务测试，不能据此宣称整机最低十秒帧率改善。
