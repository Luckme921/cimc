# 波纹板 ROI 50 ｜相机点云与历史轨迹对照

**[下载完整数据 ZIP](https://github.com/Luckme921/cimc/archive/refs/tags/corrugated-roi50-v1.zip)** · [逐组浏览](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1) · [配对表](pairs.csv) · [候选清单](pool.csv) · [校验值](SHA256SUMS)

数据标签 `corrugated-roi50-v1`，提交 `71d170d55e93fdf182b1bab0e88b50fd8253f96c`。仓库需要相应访问权限。标签单独保存大文件，在 main 下载源码包不会包含这 100 份 PLY。解压后在含 `pairs.csv` 的数据根目录运行 `sha256sum -c SHA256SUMS`，应有 302 项通过。也可从已有仓库单独取出数据，在工作区根目录执行以下命令。

```bash
git fetch --no-tags origin refs/tags/corrugated-roi50-v1:refs/tags/corrugated-roi50-v1
mkdir -p operator_sessions
git archive --format=zip --output=operator_sessions/roi50-v1.zip corrugated-roi50-v1
```

## 先看哪几组

| 示例 | 选择理由 | 总轨迹点 |
|---|---|---:|
| [R50 · P1427](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R50_P1427) | 常见的六角点场景，可与 [P1427 日志](../runtime/preview/P1427.log) 和 [历史参数](../history/settings/P1427.conf) 对照 | 29 |
| [R01 · P1003](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R01_P1003) | 八个识别角点，输入顶点数最多 | 41 |
| [R06 · P1030](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R06_P1030) | 七个识别角点，适合观察视野端部 | 37 |
| [R17 · P1105](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R17_P1105) | 输入顶点最少，193,647 个 | 29 |
| [R34 · P1230](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R34_P1230) | 日志中最大轮廓间隙为 1.7618 mm，组内最高 | 29 |
| [R45 · P1329](https://github.com/Luckme921/cimc/tree/corrugated-roi50-v1/R45_P1329) | 同样识别六个角，但只有三处完整五点圆角，适合与 R50 比较 | 25 |

**快速看图**　[R01–10](plate-1.png) · [R11–20](plate-2.png) · [R21–30](plate-3.png) · [R31–40](plate-4.png) · [R41–50](plate-5.png)

下图为前十组。左侧为相机 ROI 点云的高度着色，右侧为历史输出，红色表示焊缝、粉色表示目标、白色表示枪体方向。两侧采用同一投影视角和比例，突出焊缝附近区域，颜色经增强。各行独立缩放，图像不用于量测。原始和结果 PLY 均未修改。

![前十组 ROI 与结果同视角对照](plate-1.png)

## 每组文件和来源

每个 R 目录对应一次采集，后缀 P 编号可回查[历史索引](../history/index.csv)。历史结果来自当次离线预览，未用新版软件重算。

| 文件 | 含义与来源 |
|---|---|
| `live_*.ply` | 相机端保存时完成 ROI 裁剪的原文件，保留相机坐标系 XYZ（mm）和法向量。最初来自工控机 scut_weld_data/pointclouds。未包含 ROI 外的原始全帧 |
| `result.ply` | 对应审批记录指向的同次预览结果，含场景和标记。字节与[原数据标签](../history/tags.csv)一致 |
| `points.csv` | 历史轨迹点表，含位置、姿态、实际偏移与过渡点。order 从 0 开始 |
| `settings.conf` | 从与审批哈希一致的配置中摘录的波纹板显式参数。复算时默认值还取决于 SDK 版本 |
| `preview.log` | 与历史 P 编号配套的脱敏离线提取日志，详见[来源表](../runtime/preview.csv) |
| `roi.txt` | 当次 live_viewer.log 保存行和 viewer_snapshot.yaml 边界，去除本机绝对路径。早期记录没有 full_cloud_saved 字段 |

## 样本范围和选择规则

2026-10-21 至 2026-12-28 共 22 个拍摄日期。全部为 rounded_features 模式。50 帧有 15,531,906 个输入顶点、1,514 个输出轨迹点，25、29、37、41 点轨迹分别为 2、41、3、4 组。100 份 PLY 合计 584,246,804 字节。

1. 在历史索引中找出带审批输入文件名的 212 条预览，排除 20 条配置哈希或相机保存日志证据不全的记录，再排除 2 条二次裁剪的记录。保留日志明确 ROI 开启、保存数少于全帧数、输入点数等于 SDK 保留数的 190 帧。逐帧核对原始顶点在记录边界内，允许 0.002 mm 的文本舍入误差。候选集的输入和结果分别按 SHA-256 检查，无重复。
2. 先纳入所有非 29 点案例（rare_count，9 组），再补充输入点数、最大轮廓间隙和焊缝点数的极值（extreme，新增 5 组）。
3. 以输入点数、ROI 保留比例、X 和 Y 范围宽度、焊缝点数、最大轮廓间隙、检测角点数为七维特征。逐列按 190 帧极差缩放到 0–1。对尚未覆盖的日期选离当日各维中位数最近的一帧（day_center，15 组）。随后逐次选与已入选样本最小欧氏距离最大的候选（spread，21 组）。并列时取 P 编号较小者。最后按采集文件名排序编号。
4. `pool.csv` 记录候选特征，sample 为空代表未选。配对表中 full_n / roi_n 为裁剪前后点数，六个 min/max 为相机轴边界（mm），red 为焊缝点数，gap 为日志 largest_gap（mm），corners 为检测角点数，modeled 为建模补点数，points 为轨迹行数，vertices 为结果 PLY 顶点数，ms 为预览 SDK 总耗时。config_hash 对应审批后的完整 YAML，不能用于校验摘录。tag 和 path 指向上一版去重结果归档，文件编号可能不同。

**科研使用边界**　这是为了覆盖不同几何与输出情况而选的成功案例集。所有入选帧的 modeled_gap_points 均为 0，不能据此评价严重空洞修复效果、总体成功率或机器人焊接质量。处理结果是软件输出，未经独立人工标注。训练或测试时只把 live 文件作为输入，结果、日志和参数分开管理。日期或文件名不同也可能对应同一工件，需按工件和拍摄批次核查数据泄漏。对外发表前请核对数据使用授权。
