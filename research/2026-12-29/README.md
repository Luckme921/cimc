# 鹅颈槽五种模式与双槽取景实验

**2026-12-29 · 华南理工大学智能焊接实验室**

[阅读 10 页汇报 PDF](鹅颈槽五种工作模式与验证进展.pdf) · [实验清单](runs.csv) · [逐点数据](targets.csv) · [双槽配对表](paired.csv) · [分组统计](summary.csv) · [原始输入索引](inputs.csv)

这组材料回答三个问题。五种模式各输出哪些点？同一帧分配内侧或外侧焊缝时，取景是否支持完整输出？波纹板新增工具 +X 标记后，原位姿是否保留？

这是一次按问题选取的历史点云离线回放，包含成功和失败样本。共 27 份不同输入、56 次配置运行、50 条输出轨迹、6 次拒绝、624 个目标位姿。没有新采集、机器人关节记录、实焊结果或人工标注真值。未进行真实硬件验证。

## 1. 汇报图对应的数据

图中使用 SDK 分类点云的局部投影，转换到统一观看方向，按分割类型重新配色。红色为提取的焊缝，青色和橙色线按 CSV 的焊点次序叠加。为便于读图，焊点图隐藏了进退点、工具轴和跨段连线。原始结果 PLY 保留完整标记。左图隐藏分类颜色的取景示意同样来自结果点云。图中线条不代表实际机器人插补轨迹。

| 编号 | 输出配置 | 工艺含义 | 总点数 | 数据 |
|---|---|---|---:|---|
| M01 | single | 整槽 123456，首尾各一过渡点 | 8 | [点表](modes/M01_features.csv) · [结果](modes/M01_result.ply) |
| M02 | pass_a | 单独 123 | 5 | [点表](modes/M02_features.csv) · [结果](modes/M02_result.ply) |
| M03 | pass_b | 单独 3456 | 6 | [点表](modes/M03_features.csv) · [结果](modes/M03_result.ply) |
| M04 | split | 同槽 A 接 B，两个焊点 3 可以分别补偿，示例补偿为零 | 11 | [点表](modes/M04_features.csv) · [结果](modes/M04_result.ply) |
| M05 | dual_groove | A 取槽 1，B 取槽 2，使用外侧竖缝 | 11 | [点表](modes/M05_features.csv) · [结果](modes/M05_result.ply) |
| M06 | dual_groove | A 取槽 2，B 取槽 1，使用内侧竖缝 | 11 | [点表](modes/M06_features.csv) · [结果](modes/M06_result.ply) |
| M07 | split | 同槽 A 反向 321、B 正向 3456，与 M04 对照 | 11 | [点表](modes/M07_features.csv) · [结果](modes/M07_result.ply) |

M01～M04 和 M07 共用 11 月 4 日的单槽点云，M05 和 M06 共用 12 月 28 日的双槽点云（也用于 L643）。模板样例使用 [gooseneck.yaml](../../src/weld_seam_perception/config/gooseneck.yaml) 的固定交线 X、零逐点补偿和关闭额外 ROI 的配置。除 M07 外分段方向均为正向。M05/M06 与批次实验中的方向、姿态和补偿有区别，不应混合统计。图中 3 是几何焊点号，与输出序号 P3 含义不同。

## 2. 双槽取景与配对结果

[batch](batch) 来自工作区 operator_sessions/20261229_dual_x 下 capture 和 dual 两个目录。仅选取该批次的 21 个鹅颈槽输入，每份输入各取两种槽号。档案保留原始 SDK 日志中的时间，后续重复运行只核对文件，不追加为新样本。

- 输入名以 capture 开头的 C 组为整幅原图。以 live 开头的 L 组按文件名末三位编号，完整映射见 runs.csv。
- A1 指槽 1 做 A、槽 2 做 B，A2 指槽 2 做 A、槽 1 做 B。两者均为 A 反向、B 正向、shared 姿态、竖缝长 40 mm，使用本批次补偿。
- 统一按相机坐标 X [−215, 160]、Y [−15, 130]、Z [430, 560] mm 裁剪。对已裁输入，相当于原有视野与该框取交集。只适用于本批拍照位。缺失的竖缝不能通过扩大二次裁剪框恢复。
- 每条轨迹成功的条件为 SDK 正常输出 11 个位姿。拒绝样本保留日志、参数及原因，未伪造坐标或填入零耗时。失败记录的参数依据本批固定调用选项恢复，已按原文件逐条复现。

| 分组 | 不同输入数 | A1 出点 | A2 出点 | 成功运行的中位耗时 / ms | 用途 |
|---|---:|---:|---:|---:|---|
| full | 11 | 11/11 | 11/11 | 174.378 | 同一拍照位连续采集，比较两种槽分配 |
| wide | 5 | 5/5 | 5/5 | 146.071 | 已裁剪但保留外侧竖缝，包含斜壁样本 |
| narrow | 4 | 0/4 | 4/4 | 132.576 | 外侧被裁掉，只有内侧组合可出点 |
| other_view | 1 | 0/1 | 0/1 | 缺失 | 换视角后未确认双平行立面与底面组合 |

复查例子可看 [整幅取外侧](batch/C1798461705746A1_result.ply)、[窄框外侧失败日志](batch/L423A1.log)、[同一窄框取内侧](batch/L423A2_result.ply)、[额外视角失败日志](batch/L178A1.log)。内外侧对应不同工艺，不能以自动切换槽号代替原定任务。双段 P5 和 P6 间要单独核对转场与停弧，当前文本协议只传位姿。

**论文使用边界**。21 帧产生 42 次配对尝试，不能当作 42 个独立工件。各组取景、原始密度和姿态可能不同，组间差异不足以证明因果。样本中有算法调试时用过的帧，独立性能评估需要另留工件和拍摄批次。时间为本机 SDK 单次日志值，含文件处理，不含拍照、ROS 调度、ABB 回传和机器人运动。没有固定负载、预热和重复次数的基准设计。出点数量和时间只能说明本批运行表现，定位误差、可达性、焊接质量需要另做真值对照。

## 3. 波纹板对照与 ROS 验证

| 文件 | 含义 |
|---|---|
| [W01](wave/W01_features.csv) | 六月测试视野 -2，圆角模式及边界点 |
| [W02](wave/W02_features.csv) | 9 月 24 日 capture_1790216105559，含空洞和边界片段 |
| [W03](wave/W03_features.csv) | 12 月 28 日现场原图和当时 ROI，与现场保存的轨迹比对 |
| [W04](wave/W04_features.csv) | 9 月 24 日 094336_444，圆角及缺测区域 |
| [W05](wave/W05_features.csv) · [W06](wave/W06_result.ply) · [W07](wave/W07_features.csv) | 同一帧 095031_427 的单角点、圆角、点焊三种输出，分别为 8、29、4 点 |
| [wave_comparison.csv](verification/wave_comparison.csv) | 7 组 165 个点的前后 CSV 摘要、独立目标点云及原有可视化顶点比较。每个目标仅追加 128 个 +X 箭头顶点 |
| [gooseneck_node.log](verification/gooseneck_node.log) · [corrugated_node.log](verification/corrugated_node.log) | 隔离的 ROS 2 算法回放，分别与 M05、W06 输出 CSV 一致。波纹板日志的空路径来自测试切换时清除上个保留消息，后续有效帧成功。未计入 56 次 |
| [旧日志一](verification/20261228_193341_6qfu8yrd_extract_001.log) · [旧日志二](verification/20261228_200752_h25qszj9_extract_003.log) | 修复前的原始错误文本。日志未列出唯一输入名，仅供追踪报错，不能用于计算修复前后的提升比例 |

W03 采用历史会话 20261228_194422_uox4udvu 中的 weld_seam.before.yaml，其他波纹板样本采用 12 月 29 日回放参数并关闭额外 ROI。档案中的参数文件仅含该算法相关选项，保留的关闭状态下坐标范围不生效。波纹板与鹅颈槽的工件坐标轴和补偿约定不同。

## 4. 文件与字段字典

| 入口 | 一行或一个文件表示什么 |
|---|---|
| [inputs.csv](inputs.csv) | 一份输入。原文件名、顶点数、字节数、原始 SHA-256。included=yes 的 6 份代表性 PLY 以 xz 无损压缩保存在 inputs。另 21 份需从原图库按文件名匹配 |
| [runs.csv](runs.csv) | 一次运行。id 主键，input 连接输入表，group 为分组，slot 为选中槽或双槽的 A 槽号，dir_a/b 为分段方向，status 与 reason 表示出点或失败，poses 含过渡点，weld_targets 只数焊点，sdk_ms 为毫秒 |
| [paired.csv](paired.csv) | 一份双槽输入的内外两种运行编号、结果与耗时。适合按帧配对分析 |
| [summary.csv](summary.csv) | 一组运行的次数、拒绝原因计数、成功运行耗时中位数、均值、样本标准差、最小值与最大值。modes 与 wave 混有不同模式，仅用于清点 |
| [targets.csv](targets.csv) | 一行对应一次运行中的一个目标，以 id 和 P 联合定位。P 从 1 起，等于原始 order 加 1。groove 为所属槽，pass_id 为路径段，weld_number 为几何焊点号，weld_enabled 为该点焊接标志。空字段表示不适用 |
| ID_features.csv | SDK 完整逐点输出。raw_x/y/z 为补偿前坐标，x/y/z 为补偿后相机系毫米坐标，qw/qx/qy/qz 为工具到相机的旋转四元数，workpiece_* 为工件系数据。尚未进行手眼变换 |
| ID_settings.conf · ID.log | 该运行的参数和输出日志。日志中的根路径用 &lt;WS&gt; 与 &lt;DATA&gt; 代替。参数与 SDK 编译默认值共同决定结果。旧日志路径只用于追溯 |
| ID_feature_points.ply | 仅目标点，包含过渡点。姿态和点序以同名 CSV 为准 |
| ID_result.ply | 完整分类和标记点云，共保留 10 份。runs.csv 的 prefix 为归档内相对前缀，source_prefix 标明原批次相对位置或新回放，result_ply 表示是否随库保存，result_sha256 可核对重新生成的完整文件 |

**点的来源**。point_source 中 measured_red_seam_point 表示算法选择的实测焊缝点，measured_red_seam_xy_fitted_corner_plane_z 表示平面内取实测点、高度采用拟合，measured_arc_near_chord 为弦附近实测点，ideal_line_intersection 为直线交点，modeled_small_hole_from_adjacent_lines 为邻线补洞，generated_safe_transition 为计算的进退点。position_offset_group 标明补偿组。实测来源描述补偿前的选点，不代表最终目标严格落在原始采样上。

## 5. 离线复现

代码基线 [6378284](https://github.com/Luckme921/cimc/commit/6378284d6a784b461294d9d8b4c88322a902674e) · 鹅颈槽 SDK 1.4.1 · 波纹板 SDK 2.4.15 · Ubuntu 22.04 x86_64 · ROS 2 Humble · PCL 1.12.1 · Intel Core i9-13900HK。使用工作区内已安装的两个 CLI。构建方法见[部署文档](../../快速部署.md)。以下命令从仓库根目录运行，无需连接设备。

~~~bash
cd research/2026-12-29
sha256sum -c SHA256SUMS
python3 analyze.py
python3 replay.py
# 把两种双槽结果保存到一个尚不存在的目录
python3 replay.py M05 M06 --output ../../operator_sessions/dual_replay_1229
# 有完整原图库时逐条复核全部 56 条
python3 replay.py --input-dir /home/mini/scut_weld_data/pointclouds
# 重绘 PDF。使用 Ubuntu 的 python3-gi、python3-gi-cairo、python3-cairo、python3-pil、python3-numpy 和 Noto CJK 字体
/usr/bin/python3 report.py ../../operator_sessions/briefing_rebuilt.pdf
~~~

默认回放覆盖 6 份随库输入的 18 次运行。成功时严格比较 CSV、独立目标点云和结果 PLY 的字节摘要，失败时检查拒绝类别和无轨迹输出，不要求运行时间相同。跨编译器或 PCL 版本可能出现数值和文件头差异，应先查看具体差异。analyze.py 检查点序、四元数长度和表间对应关系，再生成配对表和汇总表。原始参数仅用于本批离线研究，禁止将历史点表直接当作当前机器人任务。
