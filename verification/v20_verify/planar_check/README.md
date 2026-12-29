# 720p 首次申请的 8+3 只读复核

仅供已绑定的 `view132` 合成开发回执做诊断。没有选择电影、申请、角度或帧号的参数。直接执行 [window.py](window.py) 仅检查回执、版本和公开分片元信息，不打开图像。自测只造 17×6 小数组。

~~~powershell
python -B -X utf8 verification/v20_verify/planar_check/window.py
python -B -X utf8 verification/v20_verify/planar_check/test_window.py -v
~~~

需要实际复核时，在仓库根目录的独立单进程中调用函数。加载后按原有支持面和轮廓条件处理首窗，候选冻结后才可使用后三帧。

~~~python
import sys
sys.path.insert(0, "verification/v20_verify")
from planar_check.window import load

first, held, cam, audit = load()
half_a, half_b = first[:4], first[4:]
# 以下仅用于复核已经固定的假设
from geometry_v11.v20 import review_once
witnesses = review_once.planes(held)
~~~

| 用途 | 到达序号，从 1 开始 | 物理索引，从 0 开始 | 槽内零基索引 |
| --- | --- | --- | --- |
| 前半窗 | 39–42 | 38–41 | slot03 的 5–8 |
| 后半窗 | 43–46 | 42–45 | slot03 的 9–10，slot04 的 0–1 |
| 独立 LIVE | 47–49 | 46–48 | slot04 的 2–4 |

第 35 帧申请，第 49 帧锁定窗口，第 129 帧才释放历史。沿用 [access.load](../extent_diagnosis/access.py) 的已知 LIVE SHA-256、仪器、源文件和封签检查，并核对 LIVE 读出依赖、11 帧 CRC 唯一性与首窗 16 个原生单眼指纹。整槽哈希覆盖全部字节，附加读取只在留出位置按 16 行分块重打包 LIVE，复查原生和 LIVE CRC，再经原 `wire.unpack` 解码。

`first` 为原有八张不可写 STILL。`held` 按 [trackproof.contract.bind](../../../software/host_pc/geometry_v11/v20/trackproof/contract.py) 的复核接口返回三个不可写映射，仅含 `disp_q` 和 `conf` 的 LIVE 位 `0x92`。原生左右图、预览和额外置信位均不返回。不得利用后三帧选择端点、调阈值或修复首窗拒绝。函数不重建原始时钟、设备签发记录或发布权限，不构成精度或身份认证。
