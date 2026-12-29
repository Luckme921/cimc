# 波纹板运行记录与数据溯源

[实验库](../README.md) · [逐次运行](runs.csv) · [按 SDK 汇总](summary.csv) · [原始日志摘录](events.csv) · [离线预览日志目录](preview.csv)

采集范围为本机保留的 2026-08-14 至 2026-12-28 焊缝提取节点记录。按一次开始提取计一行，包含历史文件回放和重复试验。手动预览日志另存，不叠加计数。统计不含未进入提取节点的采集失败，不能据此计算产线良率。

| 统计对象 | 记录数 | 中位数 ms | P95 ms |
|---|---:|---:|---:|
| SDK 成功提取的 total | 997 | 657.309 | 1113.764 |
| 可匹配的 ABB 请求至本机 sendall 完成 | 877 | 1456.643 | 1834.328 |

总计 1,065 次开始，997 次提取成功，67 次提取失败，1 次无结束记录。同一输入可能多次运行。两行统计覆盖不同子集，不能直接相减求拍照耗时。P95 采用线性插值（Python inclusive）。不同版本的 ROI、输入质量、工件摆放和系统负载不同，未控制变量。

## 如何追踪一次运行

- **成功样例**　在 runs.csv 查 `capture_1798457596155.ply`。SDK 2.4.14 输出 29 点，提取 686.979 ms，发送 2,222 字节，用时 1,528.666 ms。对应 [F0962 点表](../history/field/F0962.csv)。在仓库根目录运行 `python3 research/corrugated/fetch_ply.py F0962` 可校验并导出结果点云。该行无匹配 ACK，无法据此确认接收。
- **失败样例**　`capture_1791515140545.ply` 只有 2 个顶点，相机保存日志存在，节点报告法向量不可用，任务在 699.612 ms 后报告失败。该时长不能当作成功发送耗时。
- **中断样例**　`capture_1794819518622.ply` 的开始记录之后出现退出信号，结果记 unknown，未归为提取失败。
- **参数样例**　[预览 P1427 日志](preview/P1427.log) 可对照 [参数摘录](../history/settings/P1427.conf) 和 [逐点结果](../history/preview/P1427.csv)。预览是独立实验，不能把参数按时间就近套用到现场运行。

## 文件来源和字段

| 文件 | 来自哪里 | 用法与限制 |
|---|---|---|
| [runs.csv](runs.csv) | 本机 ~/.ros/log 下 weld_seam_node_*.log | run 和 finish_event 为开始、结束的文件名及原始行号。start_utc8 为开始时间，精确时间查 events。sdk 为启动版本。evidence 为 explicit 时日志明确 corrugated，sdk2 时按本项目 2.x 系列推断，排除明确 gooseneck 的文件。严格分析可只用 explicit |
| [inputs.csv](inputs.csv) | ~/scut_weld_data/pointclouds 下同名输入 | 998 个文件名、989 个不同 SHA-256。attempts 为运行次数，bytes 为大小，vertices 为 PLY 头顶点数。current_sha256 是归档时文件哈希，无法证明历史同名文件未被覆盖。本目录未上传全部原始输入 |
| [events.csv](events.csv) | 提取节点、chishine_camera_node 和 data_receiver_node 日志筛选 | 6,853 条事件，time_unix 为秒，event 为文件名加原始行号，message 只保留业务内容。去除路径前缀、IP，排除相机序列号及机器人拍照坐标。未保留全部控制台输出 |
| [sources.csv](sources.csv) | ~/.ros/log 的 932 份来源文件 | original_sha256 对应整份本地原日志，不是脱敏摘录的哈希 |
| [preview.csv](preview.csv) 和 [preview/](preview/) | 工作区 operator_sessions 的离线提取日志 | 481 条历史预览中 466 条匹配同目录日志和 CSV、PLY 输出名。按 P 编号存档，去除本机路径前缀及行末空白。source 为工作区相对路径，original_sha256 对应处理前日志。其余未配对 |
| [summary.csv](summary.csv) | runs 按 sdk 分组 | attempts、ok、failed、unknown 为提取计数，sdk_median_ms 为成功提取中位数，sent_count 和 sent_median_ms 只统计匹配且写出成功的记录 |

### 匹配规则

1. 同一节点日志的开始行与其后、下次开始前的结果行配对。outcome 为 ok、failed 或 unknown，failure 为错误摘要。seam 为焊缝点数，path 为输出轨迹总点数，sdk_ms 为 SDK 报告值。result_id 要求 [历史索引](../history/index.csv) 中 F 类结果名与输入对应、点数一致、文件修改时间与结束时间相差小于 2 秒且唯一，共匹配 944 行。时间匹配仍有误配可能。
2. camera_event 为同名输入在提取前不足 2 秒的唯一保存记录，共 987 行。有有效率记录时可在同一相机日志中查相邻事件。
3. abb_start 和 abb_finish 取同一接收节点日志的计时开始及结束。要求窗口内只有一次提取开始，按请求、保存、提取、结束、返回依次发生，返回与提取结束相隔不足 2 秒，时戳差与记录耗时相差不足 100 ms。共匹配 922 行。abb_outcome 有 877 条 sent 和 45 条 failed。abb_ms 对失败表示至报错的时长，send_bytes 为记录的写出字节数。
4. ack_event 为同一接收日志发送后 10 秒内、下一请求前点数匹配的回执候选，共 655 条。计时范围见 [接收节点源码](../../../src/cimc/cimc/data_receiver_node.py)。没有跨节点统一事务编号，不能将关联视为确定因果，空字段表示无适用值或未匹配。ACK 不能证明运动完成、起弧或焊接质量。

## 离线检查

在仓库根目录运行 `python3 research/corrugated/runtime/verify.py`，核验本目录文件 SHA-256、事件引用与时间顺序、点表索引和预览对应关系，并复算上表。只用 Python 标准库，不启动 ROS 或硬件。历史结果 PLY 存于独立 Git 标签，校验方式见[实验库](../README.md)。
