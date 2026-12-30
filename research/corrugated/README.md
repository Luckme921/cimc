# 波纹板实验库

**[波纹板 ROI 50 · 原始点云与结果成对下载](roi50/README.md)** · [配对索引](roi50/pairs.csv) · [前十组预览](roi50/plate-1.png)

**[波纹板焊接视觉系统 · 12 页项目导览与实验记录（PDF）](corrugated-guide.pdf)**

第 2–5 页看架构和四种模式，第 6–8 页查响应时间与任务实例，第 9–12 页按编号追溯点表、日志和数据来源。文内链接固定到归档版本，建议下载后使用目录跳转。

[系统运行日志、耗时和失败记录](runtime/README.md) · [按输入文件查运行](runtime/runs.csv)

[软件界面与按钮图解](ui/README.md) · [按文件名查实验](history/index.csv) · [按点组查实际参数](history/parameters.csv) · [批次清单](history/tags.csv)

## 同一帧七组对照

输入是 [live_20260924_095031_427.ply.xz](../2026-12-29/inputs/live_20260924_095031_427.ply.xz)，整帧处理。使用本机已安装的波纹板提取器，以 [W06 设置](../2026-12-29/wave/W06_settings.conf) 为基准。下图按 CSV 的工件 XY 绘制，橙色菱形为过渡点，点焊只标目标。图中连线方便读点序，不能代表实机插补。

![四种模式的工件坐标投影](examples/compare.png)

| 组 | 单项对比 | 含过渡点总数 | 参数与结果 |
|---|---|---:|---|
| A | feature_points，每角一点 | 8 | [参数](examples/A.conf) · [点表](examples/A_features.csv) · [PLY](examples/A_result.ply) |
| B | rounded_features，首末单点、内部四角各 5 点、5 个中点 | 29 | [参数](examples/B.conf) · [点表](examples/B_features.csv) · [PLY](examples/B_result.ply) |
| C | adaptive_contour，沿轮廓采样 | 68 | [参数](examples/C.conf) · [点表](examples/C_features.csv) · [PLY](examples/C_result.ply) |
| D | spot_weld，仅两个斜边中点和两过渡 | 4 | [参数](examples/D.conf) · [点表](examples/D_features.csv) · [PLY](examples/D_result.ply) |
| E | 相对 B，内部圆角 5 点改 3 点 | 21 | [参数](examples/E.conf) · [点表](examples/E_features.csv) · [PLY](examples/E_result.ply) |
| F | 相对 B，采样间距 3 改 2 mm，点位收紧 | 29 | [参数](examples/F.conf) · [点表](examples/F_features.csv) · [PLY](examples/F_result.ply) |
| G | 相对 D，左斜边 Z 偏移 2.5 改 3.5 mm | 4 | [参数](examples/G.conf) · [点表](examples/G_features.csv) · [PLY](examples/G_result.ply) |

D → G 的 P2 工件 Z 从 4.338287 变为 5.338287 mm，P1 同步增加 1 mm，另一侧两点不变。B 的 [日志](examples/B.log) 记录 26 个实测来源焊点、1 个建模补点。实测来源仍可能经过高度处理和偏移。各组同名 .log 记录提取过程，feature_points.ply 仅含标记，result.ply 含场景。点数随输入变化。

在已安装 SDK 的工作区根目录离线复算 B，修改第一行字母可切换组别。参数文件为 SDK 覆盖项，未列项依赖所用版本默认值。

```bash
group=B
out=$(mktemp -d)
xz -dc research/2026-12-29/inputs/live_20260924_095031_427.ply.xz > "$out/input.ply"
args=()
while IFS= read -r line; do args+=(--set "$line"); done < "research/corrugated/examples/$group.conf"
x86_weld_seam_test/install/bin/weld_seam_extractor "$out/input.ply" "$out" "$group" "${args[@]}"
echo "$out"
```

## 查历史记录

1. 在 [index.csv](history/index.csv) 搜原结果名或 session。F 代表 weld_results 目录，P 代表 operator_sessions 预览或回放。例 [F0001 点表](history/field/F0001.csv)、[P1427 点表](history/preview/P1427.csv) 和 [P1427 参数](history/settings/P1427.conf)。
2. 通过 ID 在 parameters.csv 查实际位置组、姿态组、工件 XYZ 偏移 mm、工作角和前倾角 °、工具 Z 定义和 X 方向。相同组合只列一次。逐点值和顺序以对应 CSV 为准。raw 为偏移前，workpiece 为工件坐标，x/y/z 为相机系毫米，qw/qx/qy/qz 为相机系姿态，weld_enabled 是算法标识。
3. 结果 PLY 按内容去重存于独立 Git 标签。index 的 tag 和 path 指向实际文件，重复结果可能共用其他编号。已有本地标签时可断网提取。在仓库根目录执行下列命令，文件写入 wave_download，已有文件不会覆盖。

```bash
python3 research/corrugated/fetch_ply.py F0001 P1236
```

缺少标签时工具从 origin 获取该批，验证提交与文件 SHA-256。远端尚未同步的批次需在原工控机提取。可直接查看 [8 月第一批](https://github.com/Luckme921/cimc/tree/wave-ply-field-2026-08-01) 和 [11 月预览第三批](https://github.com/Luckme921/cimc/tree/wave-ply-preview-2026-11-03)。新建工作副本可用 git clone --no-tags 避免拉取大批次。

### 数据边界

- 962 条目录结果及 481 条预览或回放，共 1,443 条非空点表，1,361 份不同结果 PLY。排除仅有表头的 weld_seam_capture_1788419264186_features.csv。mode_inferred 按特征类型推断，圆角 1230、单角 177、自适应 5、点焊 31，不能据此统计成功率或独立工件数。
- modified_local 为结果文件本地修改时间，vertices 为含标记顶点数，points 为轨迹行数。sha256_csv 和 sha256_ply 校验原文件。202 条记录由审批结果路径、点数和保存后 YAML 哈希匹配，settings 只摘录波纹板相关显式参数。confirmed_config_sha256 对应完整原配置，不能用摘录文件替代。preview_input 是审批记录的原文件名。
- roi_log 与 total_ms 来自对应预览日志，后者包括 PLY 读写，不含 ABB 通讯。空值表示证据缺失。历史文件混有不同算法版本和重复预览，未把当前配置倒填到历史实验。归档以结果为主，未包含全部原始采集帧。离线目标不能作为实际焊接精度、碰撞或可达性证明。
