# x86 焊缝提取算法与 SDK 2.4.15（波纹板工具轴显示）

结果 `*_result.ply` 中，白线从 TCP 指向枪体，黄绿色箭头沿各轨迹点的工具 +X，长 16 mm。箭头使用最终四元数，包括首末过渡点。CSV 与独立目标点云中不增加示意点。

本目录是 Ubuntu 22.04 x86_64 上的独立算法工程。它同时生成：

- `weld_seam_extractor`：直接输入 PLY、输出 CSV/PLY 的测试程序；
- `libweld_seam_sdk.so`：供 ROS 2 节点或其他 C++ 程序进程内调用的共享库；
- 可安装的头文件和 CMake package，外部工程可使用 `find_package(weld_seam_sdk)`。

2.4.4 延续 2.4.3 的四类工具姿态、工件偏置和首末边界保护，并修正五点圆角的贪心取点：前一个实测点不能占据下一个目标的 X 区域，同组目标沿期望 Y 方向不回退。可靠红点优先，只有两侧支撑充分且宽度受 `path.max_bridge_gap` 限制的小空洞才用连续切向模型补点。CSV 的 `point_source=modeled_small_hole_from_adjacent_lines` 和结果 PLY 的亮绿色十字星明确标记非实测点；点序回退/过近会整条拒绝。`path.rounded_visualization_only=true` 只写诊断 PLY、返回失败、不写可发送 ABB 的 CSV。

2.4.5 修正了 2.4.2 引入的“只看首末角到最远红点距离就拒绝整条路径”问题。首末角外若有连接到已确认角的持续同类直线，就在该直线上选实测焊接边界点和必要中点；短边缘红点不能自动延伸机器人路径。CSV 以 `feature_type=measured_boundary_seam_endpoint` 明确标记新增边界点。内部四类角仍需顺序完整、目标点序不能回退、空洞跨度仍受限制；这些检查失败时不会输出可发送 ABB 的轨迹。2.4.5 还将圆角邻近小空洞的几何补点窗口扩至两个采样间距，使 `live_20260924_094336_444` 的内角恢复为五点圆角。CSV 同时保存偏置前 `raw_*` 和最终机器人目标，便于区分识别误差与工艺偏置。

2.4.6 对首末确认角先尝试较密的 2 mm 五点圆角，只有可见轮廓足以放下整组点才展开，否则保留单点。完整圆角的五个 XY 仍按实测红缝或受限小孔拟合；同组实测局部 Z 极差不超过配置阈值时，取中位高度生成共面目标，CSV 用 `measured_red_seam_xy_fitted_corner_plane_z` 标记发生高度拟合的点。原有四类工具姿态生成方式不变。

2.4.7 按现场工艺恢复检测链首末确认角各一个焊接点；在 ROS YAML 中显式设置 `path.rounded_expand_supported_end_corners=false`，SDK 默认也为 false。内部五点圆角、共面高度和空洞处理不变。安全过渡点继续继承紧邻焊接点的姿态，避免安全点到第一点额外旋转。

2.4.8 区分“检测链首末确认角”和“实际焊接路径首末”：若确认角之外还有至少 40 mm 的受支持实测直线，则真正的首末焊点是直线端点，确认角属于路径内部，可展开五点圆角；短边缘直线仍保留角点单点。这样恢复 398、092948、085227 的下底边圆角及 730 的缺失圆角，同时保持 5559、444 和两组测试视野的首末角单点。四类姿态、内部空洞和共面高度规则不变。

2.4.9 在工作区增加**默认关闭的离线候选姿态**：`path.rounded_use_corner_pose_interpolation=true` 时，五点圆角中心精确使用旧版单角点姿态，其余四点在中心与前/后旧版角点姿态之间做最短旋转插值；`path.rounded_pose_outer_blend` 控制最外侧点朝相邻角点转动的比例（0–0.5，默认 0.25）。两个圆角之间的直线中点姿态取相邻圆角靠直线侧的两个实际输出端点姿态的球面中点；因此实验模式下中点的独立 `orientation.straight_*` 工艺角不再决定其姿态，但各组位置偏移仍有效。位置、四类中心姿态及旧版 `feature_points` 不变。该方案在历史点云上减轻了圆角外侧过倾斜，但部分圆角的焊枪轴线交汇偏差从旧版测试要求的 3 mm 增至约 5.5 mm，尚未通过该项严格回归，也没有 ABB 关节可达性验证。**当时未安装该候选版；当前已安装库为 2.4.10，但 ROS YAML 选择的是另一策略 `old_corner_constant`，并未启用此实验开关。**不可因库包含此选项就直接用于自动焊接。

2.4.10 另有 `path.rounded_pose_strategy=old_corner_constant`：每组完整圆角的 5 个点（或边界单点）全部复制该角在旧版 `feature_points` 下的姿态，仅改变 TCP 位置；斜边中点为相邻旧角点姿态的球面中点，水平边中点保留现有独立姿态。此策略应与 `path.rounded_use_corner_pose_interpolation=false` 一起使用；默认仍为 `legacy`。同组焊枪轴线平行，不适用“圆弧 5 条轴线交汇于一点”的旧测试；这不是 ABB 逆解、关节限位或碰撞已通过的证明。该姿态策略由 ROS YAML 显式启用，当前工作区 ROS 链接 2.4.13 SDK。

2.4.11 增加**默认关闭、仅供离线比较**的 `primary.local_bottom.enable`：从靠近全局底面且法向与底面一致的点，按工件 X 分箱取稳健高度，再线性插值修正红色焊缝候选点的高度门限。低支撑、异常分箱和远离支撑的区域退回原全局底面；工件坐标系和姿态公式均未更改，但候选红点变化仍可能改变最终目标位姿。该版本只在 `build/` 编译，**未安装到 ROS/ABB 链路**。十组历史 PLY 中局部底面偏差约在 -0.89～+0.37 mm，但个别角点目标随红点筛选变化超过 6 mm，不能据此认定精度提升或现场可用。先查看 `output/local_bottom_experiment_20261012/` 中两版结果，再决定是否继续研发。

2.4.12 给上述**实验开关**增加显著性门槛 `primary.local_bottom.activation_min_mm=1.0`：有足够底面支撑、但估计的最大局部修正仍不足 1 mm 时，继续使用全局平面，避免细小估计噪声经过硬门限放大成角点变化或路径失败。设置为 0 可复现 2.4.11 的原始实验行为。此门槛不是对未来较大弯曲工件的精度证明，也不会改变默认关闭时的生产行为；ROS 配置仍默认关闭此实验开关。

2.4.13 仅针对**路径首/末的实测直腰段**新增安全点姿态缓和：`orientation.transition_waist_flat_blend` 使非焊接安全点从相邻斜边姿态向同层平边姿态做最短旋转插值，`orientation.transition_waist_max_turn_deg` 限制它与第一/最后焊点的新增转角。SDK 默认 blend=0 保持旧行为；当前 ROS YAML 选 0.5、上限 15°。平边或角点边界不变；全部焊接点的位姿、所有点的 XYZ 和识别逻辑不变。CSV `pose_source=safety_waist_to_flat_blend` 可识别生效的安全点。新增旋转是否满足 ABB 逆解和枪体避碰，仍需现场低速验证；不得把离线测试当成可达性证明。局部底面实验开关仍默认关闭。

### 2.4.14 · 斜边中点点焊

新增可选`path.mode=spot_weld`，不改变既有模式默认值或红色焊缝识别：复用圆角路径的可靠左/右斜边中点，只输出“起始安全点 → 各斜边中点 → 末尾安全点”，不输出平边、圆角、边界端点。一个完整周期通常2个焊点+2个安全点；多周期按原工件X顺序输出。单斜边ROI在具有足够两侧特征时也可输出1个焊点+2个安全点。中点必须通过原实测吸附或受限小孔拟合支撑检查，不会用平边凑点；未输出圆角的采样缺失可忽略，但直线拟合、拓扑、实际焊点支撑和点序检查仍保留。

先完成原姿态策略，再筛选中点，因此`old_corner_constant`及实验SLERP策略不会因删除圆角而意外重算焊点姿态。位置偏移仍是`offset.straight_left_waist.*`和`offset.straight_right_waist.*`；`legacy`直线姿态下左右斜边独立工作角/前倾角生效，`old_corner_constant`则沿用两旧角姿态插值，应调相邻角的工艺角。安全点围绕首/末斜边中点重新生成，继承相邻中点位置补偿，再叠加`offset.start_transition.*`/`offset.end_transition.*`，继续使用原安全角补偿与直腰边界缓和。

点数上限只检查最终点焊列表，包含2个安全点，默认100；超限不截断。CSV安全点`weld_enabled=0`，斜边焊点为1；CSV、PoseArray和ABB毫米/wxyz格式不变。**此功能只生成位姿，不下发点焊工艺或自动起弧；ABB须在中间每点分别停稳、起/熄弧，跨点移动不带弧，且自行校验避碰。原文本协议不传`weld_enabled`，ABB按首末为安全点、中间为焊点解释，不能自动沿用连续焊程序。**

操作窗口先选择波纹板，再在“波纹板参数 → 路径算法”选`spot_weld`。预览采用当前输入，最终确认才写正式YAML；不主动改变已有现场模式。

```bash
# 完全离线，使用同一ROS配置；关闭额外ROI仅用于已裁剪的历史PLY，不写回YAML。
python3 scripts/offline_weld.py \
  /home/mini/scut_weld_data/pointclouds/live_20260924_095031_427.ply \
  operator_sessions/spot_weld_20261207/manual spot \
  --yaml src/weld_seam_perception/config/weld_seam.yaml \
  --set pipeline.algorithm=corrugated --set path.mode=spot_weld --set roi.enable=false
```

10组历史点云的对照和报告位于`operator_sessions/spot_weld_20261207/results/`：`*_spot_result.ply`仅标出点焊目标与安全点，`*_rounded_result.ply`为原圆角对照。`tests/spot_weld_regression.py`比较中点XYZ、姿态、位置补偿、来源、首末避让、各姿态策略、单斜边ROI及最终点数限制；可选`--baseline-extractor`验证旧版三模式不变。尚未进行真实硬件验证。

离线局部底面实验重跑比较（不连接相机、ROS 或 ABB）：

```bash
cd /home/mini/x86_ros2_ws
python3 x86_weld_seam_test/tests/local_bottom_experiment.py
```

报告是 `comparison.csv`；每组的 `*_global_result.ply` 与 `*_local_result.ply` 分别为原门限和实验门限。此脚本读取当前 ROS YAML 参数，但强制关闭 ROI，因为历史 PLY 来自不同拍照位；它不会修改 ROS YAML。

## 1. 文件说明

| 路径 | 作用 |
|---|---|
| `main.cpp` | 完整焊缝/拐点/姿态算法；既是 CLI 源码也是 SDK 实现 |
| `CMakeLists.txt` | 构建 CLI、共享库、安装包和 CMake 导出配置 |
| `include/weld_seam_sdk/weld_seam_sdk.hpp` | 稳定的 C++ SDK 公共接口 |
| `config/default.conf` | SDK 参数默认示例；ROS 现场实际覆盖值以 `src/weld_seam_perception/config/weld_seam.yaml` 为准 |
| `参数手册.md` | 全部运行参数的逐项中文含义、坐标方向和调参顺序 |
| `cmake/weld_seam_sdkConfig.cmake.in` | 供安装后的 `find_package` 使用 |
| `build/` | 本机编译目录，可删除后重新生成 |
| `output/` | 建议保存独立测试结果，不参与编译 |

## 2. 总处理流程

```mermaid
flowchart TD
    A["输入 PLY：XYZ，法向量可有可无"] --> B["单次读取 PCLPointCloud2\n检查 XYZ 与 nx/ny/nz"]
    B --> C["ROI：可选，先裁掉无关视野"]
    C --> D["0.5 mm VoxelGrid 降采样"]
    D --> E{"normal.mode"}
    E -->|"auto 且输入法向完整有效"| F["复用、单位化并朝向相机光心"]
    E -->|"auto 缺失/低质量"| G["NormalEstimationOMP，K 邻域重算"]
    E -->|"recompute"| G
    E -->|"reuse 但质量不足"| H["明确报错，不输出伪结果"]
    F --> I["RANSAC 搜索主平面并全分辨率精修"]
    G --> I
    I --> J["构建工件局部右手坐标系"]
    J --> K["稳定版红色焊缝点提取"]
    K --> L{"path.mode"}
    L -->|"feature_points"| M["四类周期拓扑、拐点与安全弦"]
    L -->|"rounded_features"| R["现场姿态 + 首末单点 + 内部圆角5点 + 角间中点"]
    L -->|"adaptive_contour"| P["中值轮廓、离群抑制、曲率自适应采样"]
    L -->|"spot_weld"| S["复用已验证斜边中点位姿，仅输出焊点和首末安全点"]
    M --> N["分类偏置、姿态与安全过渡点"]
    R --> N
    P --> N
    S --> N
    N --> O["CSV + 精确点 PLY + 粉红十字可视化 PLY"]
```

### 输入和输出数据

1. 输入是相机坐标系中的 PLY。坐标单位必须与现有算法一致，当前样本为 mm。
2. ROI 和几何检测都在 PLY 坐标系中进行；算法内部再根据 L 形底面、侧面建立工件局部坐标系。
3. CSV 的 `x,y,z` 仍是 PLY/相机坐标系下的 mm，四元数也表达同一相机坐标系下的工具姿态。
4. 后续手眼矩阵负责把整个位姿从相机坐标系变换到机器人基座或其他目标坐标系。本 SDK 不擅自应用手眼矩阵。

## 3. 法向量策略（2.2 新增）

`normal.mode` 有三种值：

| 值 | 实际行为 | 使用建议 |
|---|---|---|
| `auto` | 默认。输入 PLY 含高质量法向量就复用，否则自动回退重算 | 生产环境推荐 |
| `recompute` | 忽略 PLY 法向量，体素后按 K 邻域重新估计 | 对比旧稳定版、怀疑相机法向量时使用 |
| `reuse` | 强制使用输入法向量；字段缺失或有效率不足就失败 | 相机法向量质量已被严格验证时使用 |

相机 PLY 文件头常写 `nx/ny/nz`，PCL 标准字段是 `normal_x/normal_y/normal_z`。程序会在内存中归一化字段名，不复制点数据。输入法向量满足以下条件才进入复用快路径：

1. 三个分量同时存在；
2. XYZ 有限的点中，法向量有限且模长非零的比例不低于 `normal.reuse_min_valid_ratio`，默认 `0.995`；
3. 经过 VoxelGrid 后再次检查有效率；
4. 每个法向量重新单位化，并统一朝向 PLY 原点（通常是相机光心），避免左右腰符号因相机法向方向习惯而翻转。

`auto` 的设计目标是：有法向量时节省最耗时的法线估计，没有法向量、字段不完整或质量不可靠时自动保持旧版本稳定行为。

已对当前根目录 4 个原厂 PLY 做二进制字段统计：有效法向比例约为 `0.99957–0.99987`，有效法向模长均值约为 `1.0`，均高于默认 `0.995`，因此会进入复用快路径。新相机/新固件仍应观察终端实际日志，不应只根据文件扩展名判断。

终端会打印：

```text
Normals after VoxelGrid: source=reused_from_input, valid=.../...
```

或：

```text
Normals after VoxelGrid: source=recomputed, valid=.../..., K=20
```

计时现在互不重叠：

- `Normal processing time`：体素后的法向整理或重算耗时；PLY 字段读取/前置有效率检查计入总时间；
- `Primary seam extraction time (excluding normals)`：ROI、体素、平面和红色焊缝提取，不含法向阶段；
- `Secondary feature extraction time`：折线拐点、姿态和输出路径构造；
- `Total time including PLY I/O`：包含读取、全部算法和文件写出。

## 4. Ubuntu 22.04 编译

安装依赖：

```bash
sudo apt update
sudo apt install -y build-essential cmake libpcl-dev libeigen3-dev
```

普通 Release 编译：

```bash
cd ~/x86_weld_seam_test
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
```

如果可执行文件只在当前这台 13 代酷睿工控机使用，可增加 CPU 原生优化：

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DWELD_SEAM_NATIVE_OPTIMIZATION=ON
cmake --build build -j"$(nproc)"
```

`-march=native` 可能更快，但生成的二进制不保证能在较老 CPU 上运行。要交付给其他 x86_64 主机时保持该选项为 `OFF`。

## 5. 独立程序测试

```bash
./build/weld_seam_extractor \
  /absolute/input.ply \
  ./output \
  sample01 \
  --config ./config/default.conf \
  --set normal.mode=auto
```

参数优先级为：源码默认值 `<` 配置文件 `<` 命令行重复出现的 `--set key=value`。

例如临时打开 ROI，无需重新编译：

```bash
./build/weld_seam_extractor input.ply output test \
  --config config/default.conf \
  --set roi.enable=true \
  --set roi.min_y=-90 \
  --set roi.max_y=-30 \
  --set offset.protruding_left.x=2.5
```

使用同一历史 PLY 对比两种路径模式：

```bash
# 默认四类拐点路径
./build/weld_seam_extractor input.ply output corners \
  --config config/default.conf \
  --set path.mode=feature_points

# 备用连续轮廓路径；完整轨迹（含两个安全点）不会超过100点
./build/weld_seam_extractor input.ply output contour \
  --config config/default.conf \
  --set path.mode=adaptive_contour

# 推荐的稀疏圆角路径。N个确认角的默认点数为：
# 2个安全点 + 2个首末单点 + (N-2)*5个内部圆角点 + (N-1)个角间中点。
# 例如N=4时为17点。位置优先来自实测红点；有支撑的小空洞补点会标明来源。
./build/weld_seam_extractor input.ply output rounded \
  --config config/default.conf \
  --set path.mode=rounded_features

# 只看全范围 PLY 的候选结果：预期返回非零，只写 *_result.ply；
# 无 CSV/精确点 PLY，绝不可把诊断结果发给 ABB。
./build/weld_seam_extractor input.ply output inspect_only \
  --set path.mode=rounded_features \
  --set path.rounded_visualization_only=true
```

只测试法向策略：

```bash
# 自动复用或回退
./build/weld_seam_extractor input.ply output auto --set normal.mode=auto

# 强制重算，用于结果/耗时对照
./build/weld_seam_extractor input.ply output recompute --set normal.mode=recompute

# 强制复用，输入无有效法向时应明确失败
./build/weld_seam_extractor input.ply output reuse --set normal.mode=reuse
```

## 6. 输出文件

以输出前缀 `sample01` 为例：

| 文件 | 内容 |
|---|---|
| `sample01_features.csv` | 机器人路径点、点类型、XYZ、四元数、局部坐标和诊断字段 |
| `sample01_feature_points.ply` | 精确输出坐标点集合 |
| `sample01_result.ply` | 原点云着色、红色焊缝、粉红十字星和姿态方向辅助线 |

粉红色标记由多条线构成，但 CSV 输出坐标是十字中心，不是标记簇中任意一点。

`feature_points` 只输出四类焊接拐点：`PROTRUDING_LEFT`、`PROTRUDING_RIGHT`、`RECESSED_LEFT`、`RECESSED_RIGHT`。一般的不完整视野边缘不会制造拐点；周期模型只负责提出首末边界候选。候选附近须存在与预期类型一致的两条有效实测直线，且转折两侧均有足够分箱支持；证据不足就忽略候选。`rounded_features` 还会拒绝首末明显未覆盖的部分轨迹，要求重新选取拍照视野/ROI。

`adaptive_contour` 不要求四类拐点检测完整。其焊接行在 CSV 中标记为 `feature_type=adaptive_contour_point`、`point_source=robust_profile_adaptive_sampling`，姿态源为 `local_contour_tangent`。三种模式都在首尾增加安全过渡点；ROS 节点仍只读取统一的 `x,y,z,qw,qx,qy,qz`，因此手眼与 ABB 协议不变。

`rounded_features` 先运行与 `feature_points` 相同的四类周期角点检测，再到红色焊缝原始点集合中选择位置。检测链首末角固定为中心单点，内部有双侧支持的完整圆角才展开多个点；直线中点只生成在两个已确认角之间。小空洞仅在两侧直线和稳健轮廓支撑下拟合，不会把距离目标数毫米的错误实测点吸附进路径；拟合点在 CSV 与 PLY 明确标记。超过 `path.max_bridge_gap` 的未知段、内部四类跳类、点序回退或首末未覆盖均安全失败。相邻两角之间的同一物理直线只做一次鲁棒拟合，直线中点和相邻圆角边界共用该斜率以保持姿态连续。`raw_x/raw_y/raw_z` 和 `raw_workpiece_*` 保存偏置前坐标，原有 `x/y/z` 和 `workpiece_*` 保存工艺偏置后的最终目标。工具 X、工具 Z、四类 work/lead 角和正负方向仍保持现场成功版本的同一姿态函数。

旧 `feature_points` 每个物理拐角只输出一个离散点，左右腰切换时相邻 CSV 四元数出现 30–45° 变化属于该模式的几何定义。优先使用 `rounded_features` 在保持旧工具坐标系的前提下把圆角转姿分摊到 5 个点；`adaptive_contour` 仍保留 20 mm 弧长姿态平滑与 6° 切线步长限制，适合需要更密连续轮廓的离线对照。

## 7. 主要可调参数

完整、可直接运行的列表以 `config/default.conf` 为准。常用分组如下：

- `roi.*`：输入 PLY 坐标系下的长方体裁剪范围；`roi.enable=false` 表示全视野。
- `normal.*`：输入法向复用/重算策略、有效率阈值、K 邻域和线程数。
- `primary.*`：底面/侧面筛选、粗平面搜索、红色焊缝带宽、法向阈值和欧式聚类范围。
- `feature.*`：轮廓分箱、线段法向投票、孔洞桥接、线段长度、重复角点合并、带实测证据的边界补角、安全弦和安全过渡距离。
- `path.*`：输出模式、直线/曲率点距、轮廓与姿态平滑、姿态步长限制、空洞安全上限、`rounded_features` 首末单点/拓扑校验、统一工艺角和最多100点限制。
- `orientation.*`：四类拐点的工作角/前进角、工具正 Z 轴定义，以及工具 X 使用工件轴或旧角平分线。
- `orientation.start_transition/end_transition.*_offset_deg`：首末安全点相对相邻焊点的独立姿态增量；默认0保持平滑继承。
- `offset.start_transition.*`、`offset.end_transition.*`：两个安全过渡点的位置微调。
- `offset.protruding_left/right.*`、`offset.recessed_left/right.*`：四类真实拐点沿工件局部 XYZ 的位置微调。
- `offset.straight_protruding_flat/left_waist/recessed_flat/right_waist.*`：稀疏圆角模式四类直线中点的独立偏移。
- `offset.adaptive_contour.*`：连续轮廓全部焊接点的统一工件 XYZ 偏置。
- `visualization.*`：粉红十字半径、枪体方向线长度，只影响校验显示。

ROI 的数值是 PLY/相机坐标系，不是算法内部工件局部坐标系。例如要删除相机 Y 大于 300 mm 的点：

```text
roi.enable=true
roi.min_y=-inf
roi.max_y=300
```

## 8. 安装共享 SDK，供 ROS 2 使用

**当前 ROS 适配包只从本工作区 `x86_weld_seam_test/install` 找 SDK**，不要误把外部 `~/scut_weld_sdk_install` 的更新当作 ROS 已更新。先确认工作目录是 `/home/mini/x86_ros2_ws/x86_weld_seam_test`，再安装到本工程专用前缀：

```bash
cmake --install build --prefix /home/mini/x86_ros2_ws/x86_weld_seam_test/install
cd /home/mini/x86_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select weld_seam_perception --base-paths src
```

源码 `CMakeLists.txt` 的版本、`install/lib/libweld_seam_sdk.so*` 和 ROS 节点启动日志应分别核对；只改源码、只编译但未安装、或只安装而未重建 ROS 包都可能使现场继续运行旧库。外部独立仓库 `/home/mini/x86_weld_seam_test` 有独立 Git 历史，不会被这组命令自动安装。

其他 CMake 工程的用法：

```cmake
find_package(weld_seam_sdk 2.3 CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE weld_seam::sdk)
```

C++ 调用入口：

```cpp
weld_seam_sdk::RunOptions options;
options.input_ply = "/data/part.ply";
options.output_directory = "/data/result";
options.output_prefix = "part01";
options.config_file = "/data/default.conf";
options.parameter_overrides = {
    "normal.mode=auto", "roi.enable=false", "path.mode=feature_points"};
const weld_seam_sdk::RunResult result = weld_seam_sdk::run(options);
```

## 9. 性能与稳定性建议

1. 必须使用 `Release`，Debug 下 PCL 法向量和 RANSAC 会显著变慢。
2. 优先使用准确 ROI 减少体素和 RANSAC 输入点数；第一次部署保持全视野验证，再逐步收紧。
3. 先用同一 PLY 对比 `auto` 与 `recompute` 的红色焊缝、四类拐点和 CSV。结果一致后保留 `auto`。
4. `normal.reuse_min_valid_ratio` 不建议为追求速度大幅降低；少量零向量可能通过体素传播，进而影响平面法向聚类。
5. 外部程序不要同时并发调用同一个输出前缀，否则输出文件会互相覆盖。ROS 节点已经用互斥锁拒绝并发提取。

## 10. 常见问题

- `PCL not found`：安装 `libpcl-dev`，删除 `build/CMakeCache.txt` 后重新配置。
- 运行时找不到 `libweld_seam_sdk.so.2`：设置 `LD_LIBRARY_PATH`，或安装到 `/usr/local` 后执行 `sudo ldconfig`。
- `normal.mode=reuse requires...`：输入 PLY 无三分量法向或有效率不足；改回 `auto` 或 `recompute`。
- ROI 后为 0 点：ROI 是相机坐标系，检查正负方向和单位。
- 新相机姿态导致左右类别整体反转：先确认输入法向和 `normal.mode` 日志，再检查 `feature.protruding_is_larger_local_y`；不要先随意交换四组位置/姿态参数。
- 机器人在 XYZ 正确时仍出现大幅绕焊枪轴旋转：优先使用 `orientation.tool_x_reference=workpiece_x`，并按真实 TCP 的 X 轴方向选择 `orientation.tool_x_points_along_positive_workpiece_x=true/false`。Tool X 会投影到 Tool Z 的法平面，以保证输出始终是正交右手坐标系。
