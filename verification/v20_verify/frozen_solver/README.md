# 本机复核 720p 配对升高实验

仅用于 `paired_lift` 的三组合成开发输入。A 的 `prediction_constrained01/manifest.json` 固定到 `2477b134…a45bd7`，逐字节核验全部 229 份源码。工作树有差异时只从指定的本地 Git 提交取出原 blob，仍须与 A 的 SHA-256 相同。保留原始 `target`、`trial.verify`、`predict_height`、`score_height` 的校验和资源限制。

在仓库根目录运行。示例中的 `01` 换成实际两位实验编号。B 的 28 个槽和 `catalogue.json` 由原工作树的 `paired_lift/generate.py` 生成。这里不执行生成或编译。

```powershell
$tool = 'verification/v20_verify/frozen_solver/frozen.py'
$code = '01'
python -I -B -X utf8 $tool $code --check
python -I -B -X utf8 $tool $code --prepare
python -I -B -X utf8 $tool $code --predict $catalogueSha
```

`--check` 只读公开源码和清单。独立根为 `.sim_out/v20/frozen_solver/<编号>/`。准备阶段复制经核验的源码和小型公开记录，同卷大文件采用文件硬链接。预测阶段才接入已封签 B 的公开输入，`$catalogueSha` 取原生成器输出的完整 `ALL` 摘要。原始路径和独立根中的硬链接共享内容，**禁止编辑这些输入或修改它们的文件属性**。新预测只写独立根下的 `.sim_out/v20/paired_lift/<编号>/prediction/`。

等待预测进程正常退出，记录 `verified prediction` 后的完整摘要为 `$predictionSha`。另起命令才会评分。

```powershell
python -I -B -X utf8 $tool $code --grade $predictionSha
```

评分先核对独立预测回执、7 个预测文件和目录摘要，再给原评分进程临时链接 14 个评分依赖及指定的三个合成计划。原评分器逐组重放后才读计划。临时链接随上下文退出移除，`score.json` 留在独立根的 B 编号目录。全程串行，重名或内容不符时停止，不覆盖旧预测和评分。

标准库小测试可用 `python -I -B -X utf8 verification/v20_verify/frozen_solver/test_frozen.py -v`，只操作测试临时目录。
