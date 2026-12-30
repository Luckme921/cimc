# 华南理工大学智能焊接实验室 · x86 ROS 2 工作区

> Ubuntu 22.04 · ROS 2 Humble · Chishine 3D 相机 · 波纹板 / 鹅颈槽 · 手眼变换 · ABB TCP

本仓库的当前主线任务是：收到 ABB 的拍照位姿，采集点云，提取焊接轨迹，把相机坐标系下的位姿转换到机器人基坐标系，再将轨迹发回 ABB。焊机、电机和第三方焊接决策代码仍保留在仓库中，**不属于当前总 launch 的运行链路**。

> [!WARNING]
> 本工程可连接真实机器人。`send_to_abb=true` 表示会向 ABB socket 发送轨迹；是否存点、规划或运动由 ABB 端程序决定。离线预览、编译通过、socket 发送成功、ABB ACK，都不能证明机器人可达或焊接安全。首次现场验证须由现场人员确认安全模式、禁弧、低速和单点检查。

## 从这里开始

| 我想做什么 | 阅读位置 |
| --- | --- |
| 快速了解波纹板系统、看点云对照和核验运行记录 | **[波纹板项目导览与实验记录 · 12 页 PDF](research/corrugated/corrugated-guide.pdf)** |
| 下载波纹板 ROI 原始点云和对应处理结果 | **[50 组科研样本、配对表和对照图](research/corrugated/roi50/README.md)** |
| 在新 Ubuntu 22.04 工控机上部署、迁移与验收 | **[新工控机快速部署](快速部署.md)** |
| 启动人工 ROI/参数复核，再连续处理 ABB 请求 | [人工标定与自动运行](src/cimc/人工标定与自动运行.md) |
| 固定夹具、不打开标定窗口直接运行 | [实际启动与分节点测试手册](实际启动与分节点测试手册.md) |
| 查节点、话题、QoS 和数据单位 | [ROS 2 节点与接口](ROS2全部节点与接口说明.md) |
| 调焊缝 ROI、角点、姿态与偏移 | [焊缝节点说明](src/weld_seam_perception/README.md) · [当前 YAML](src/weld_seam_perception/config/weld_seam.yaml) |
| 查算法 C++、SDK 构建或独立 PLY 测试 | [工作区内算法源码](x86_weld_seam_test/README.md) |
| 鹅颈槽单槽、分段与双槽流水线，调节姿态和偏移 | [鹅颈槽独立 SDK](gooseneck_weld/README.md) · [鹅颈槽 YAML](src/weld_seam_perception/config/gooseneck.yaml) |
| 查波纹板系统日志、失败原因和响应时间 | [来源与统计口径](research/corrugated/runtime/README.md) · [逐次运行](research/corrugated/runtime/runs.csv) · [分版本汇总](research/corrugated/runtime/summary.csv) |
| 查看波纹板参数、结果 PLY 和界面操作 | [四种模式与实验索引](research/corrugated/README.md) · [13 张界面操作图](research/corrugated/ui/README.md) · [按组查偏移和角度](research/corrugated/history/parameters.csv) |
| 查鹅颈槽五种工作模式、历史点云、配对实验和运行日志 | [实验数据与复现说明](research/2026-12-29/README.md) |
| 查相机参数和实时 ROI 查看器 | [相机 ROS 包](src/chishine_camera_ros2/README.md) · [实时查看器](x86_chishine_live_viewer/README.md) |
| 查 ABB/手眼实现与第三方历史接口 | [cimc 包](src/cimc/README.md) · [第三方协议](第三方焊接通信协议.md) |

## 新工控机快速部署

当前提供的是**可从 Git 重建的源码部署流程**，不是一键 `.deb` 安装包。标准目标为 Ubuntu 22.04 **amd64/x86_64 桌面版**、系统 Python 3.10、ROS 2 Humble；推荐保留用户 `mini` 和路径 `/home/mini/x86_ros2_ws`，避免现有绝对路径失效。

| 阶段 | 操作 | 验收后再继续 |
| --- | --- | --- |
| 1 · 基础环境 | 安装 ROS 2 Humble、PCL、Eigen、Tk、中文字体 | [系统与依赖命令](快速部署.md#1-安装系统依赖与-ros-2-humble) |
| 2 · 拉取与迁移 | 克隆私有仓库，另外转移现场 YAML、标定矩阵和测试 PLY | [源码和设备参数](快速部署.md#2-克隆源码并检查相机-sdk)；不要只复制旧 `install/` |
| 3 · 构建 | **先波纹板 SDK → 鹅颈槽 SDK → 实时查看器 → 3 个 ROS 包** | [完整构建命令](快速部署.md#4-按顺序构建无需连接硬件)；显式指定仓库内相机 SDK |
| 4 · 离线验收 | 检查动态库、跑软件测试、历史 PLY 和独立参数窗口 | [离线验收](快速部署.md#5-纯软件与历史点云验收)；此时不运行 ABB 总 launch |
| 5 · 现场交付 | 设置网卡、复核 TCP/标定/ROI，先存点再低速空走 | [现场配置与启动](快速部署.md#6-现场网络与首次安全启动由现场人员执行)；最后才允许焊接 |

依赖安装完成后，使用已授权的 GitHub SSH 身份获取源码：

```bash
cd /home/mini
git clone git@github.com:Luckme921/cimc.git x86_ros2_ws
cd /home/mini/x86_ros2_ws
git rev-parse HEAD
```

仓库已包含相机 x86_64 SDK 最小子集和两种算法源码，**无需依赖旧电脑上工作区以外的 SDK 目录**；但历史点云、预览结果、未提交的现场参数不随 `git clone` 自动迁移。相机 SDK 有厂商授权限制；商业交付前须复核 [第三方许可](src/chishine_camera_ros2/THIRD_PARTY_NOTICES.md)。

> [!IMPORTANT]
> 新机部署不能直接启动总 launch 验证：仓库的手眼配置目前为 `send_to_abb=true`。先按[快速部署手册](快速部署.md)完成离线验收，再由现场人员确认网络、设备标定和机器人安全状态。实际完成的软件验证与未验证边界记录在[验收记录](快速部署.md#8-本次部署流程验证记录)。

## 当前运行链路

```mermaid
flowchart LR
    ABB["ABB TCP<br/>START_CAPTURE + 拍照时 Base←TCP"] --> RX["data_receiver_node"]
    RX -->|/abb/raw_text| TASK["weld_task_coordinator_node"]
    TASK -->|/camera/capture| CAM["chishine_camera_node"]
    CAM -->|PLY 写盘 + 路径话题| SEAM["weld_seam_node<br/>进程内调用 SDK"]
    SEAM -->|相机系 PoseArray| HE["handeye_abb_bridge_node"]
    TASK -->|拍照 TCP 位姿 + 单次授权| HE
    HE -->|robot_base PoseArray| CHECK["状态/离线核对"]
    HE -->|/abb/tx_text| RX
    RX -->|轨迹文本| ABB
```

运行阶段是 **5 个核心 ROS 节点**。人工模式确认后默认还会打开 1 个只读状态窗进程；标定窗口本身不是 ROS 节点。固定模式沿用旧 ABB launch，不打开该状态窗。默认不开多个 `ros2 topic echo` 调试进程，也不启动 `weld_controller_node`、`motor_control_node` 或旧 `weld_logic_node`。`data_receiver.yaml` 中 `third_party_link_enabled=false`，因此 192.168.3.5 通道不连接。

相机与算法之间的 ROS 消息是 **PLY 文件绝对路径**，不是完整点云；大点云经磁盘传递。焊缝 CSV/PLY 的 XYZ 为相机系 mm，ROS `PoseArray` 位置为 m，四元数按 ROS 字段 `x,y,z,w`；ABB 轨迹文本使用 mm 与 `qw,qx,qy,qz`。具体帧、矩阵方向和 topic 见[接口说明](ROS2全部节点与接口说明.md)。

## 两种正常启动方式

先在新终端加载环境，并确保实时相机查看器已经退出、ABB 程序处于现场确认的安全调试模式：

```bash
source /opt/ros/humble/setup.bash
source /home/mini/x86_ros2_ws/install/setup.bash
```

| 模式 | 命令 | 用途 |
| --- | --- | --- |
| 纯离线界面 | `ros2 launch cimc camera_weld_operator_abb.launch.py workflow_mode:=offline` | 只开参数/历史PLY窗口，不启动相机、ABB监听或ROS业务节点；确认只保存配置 |
| 人工复核（默认） | `ros2 launch cimc camera_weld_operator_abb.launch.py` | 可选历史 PLY 或实时相机 ROI；预览后确认配置，之后连续处理 ABB 请求 |
| 固定夹具 | `ros2 launch cimc camera_weld_operator_abb.launch.py workflow_mode:=fixed` | 直接使用已确认的 YAML，不打开标定窗口 |
| 旧的无 ABB 输出测试 | `ros2 launch cimc camera_weld_handeye_test.launch.py` | 仅在其独立安全配置满足预检时使用；不是当前 ABB 主链路 |

总 launch 默认 `echo_topics:=false`、`show_operator_status:=true`、`use_shared_memory:=true`。`show_operator_status` 仅对人工模式有效；需要终端逐话题日志可设 `echo_topics:=true`。Fast DDS 的 `DEFAULT` 传输使同机节点优先使用 SHM，并保留 UDPv4 发现/回退；若现场有 DDS 兼容问题，用 `use_shared_memory:=false` 继承原有环境。**不是 SHM-only，也不是点云零拷贝。**

人工模式会先开启 ABB TCP 监听，再等待操作员确认；确认前的 `START_CAPTURE` 不会排队执行。固定模式或直接运行旧 ABB launch 不提供这一人工确认关口。详细操作与安全条件见[人工标定说明](src/cimc/人工标定与自动运行.md)。

参数界面分为“工件与系统公共设置 / 波纹板参数 / 鹅颈槽参数 / 复核与启动”，公共栏目含相机、ROI、手眼与网络只读信息。ABB监听报Errno99说明本机没有所配监听IP，实机收发不可用但离线算法可用；接收节点会保留地址限制并等待重试，不再永久退出监听线程，也不会偷偷改为监听全部网卡。

## 参数在哪里生效

现场可调的相机、算法、手眼和网络参数来自以下 **`src` 下的配置文件**，launch 不另写一套这些参数。唯一的运行门禁例外是人工模式向 ABB 接收节点传入 `hold_capture_until_coordinator_ready=true`，确保人工确认前拒绝请求。改 YAML 后重新启动相应节点或 launch 即可；改 C++/Python 或 SDK 源码则必须重新构建。

| 模块 | 唯一现场配置入口 | 重点 |
| --- | --- | --- |
| 相机 | [`src/chishine_camera_ros2/config/camera.yaml`](src/chishine_camera_ros2/config/camera.yaml) | 深度范围、增益、曝光、帧时间、采集有效率 |
| 焊缝 | [`src/weld_seam_perception/config/weld_seam.yaml`](src/weld_seam_perception/config/weld_seam.yaml) | `algorithm_overrides` 中的 ROI、`path.mode`、角点姿态和偏移 |
| 手眼 | [`src/cimc/config/handeye_bridge.yaml`](src/cimc/config/handeye_bridge.yaml) | 矩阵文件路径、键名、方向、单位、`send_to_abb` |
| 协调 | [`src/cimc/config/weld_task_coordinator.yaml`](src/cimc/config/weld_task_coordinator.yaml) | 拍照命令、TCP 位姿单位、任务同步 |
| ABB TCP | [`src/cimc/config/data_receiver.yaml`](src/cimc/config/data_receiver.yaml) | 本机监听地址、ABB 来源 IP、第三方通道开关 |

当前焊缝 YAML 使用 `path.mode=rounded_features`，且已启用特定拍照位置的 X/Y ROI 和分类偏移；**不能把它当作所有工件、所有拍照位的通用参数**。`feature_points` 是旧单角点模式，`adaptive_contour` 是备用模式。SDK 2.4.14 新增 `spot_weld`：仅左右斜边中点＋首末安全点，操作界面可选，原模式不自动切换。四种模式输出格式相同，但点焊必须由ABB逐点起/熄弧，不能按连续带弧轨迹执行；操作、补偿和离线命令见[波纹板点焊说明](x86_weld_seam_test/README.md#2414--斜边中点点焊)。

鹅颈槽为独立算法后端，`algorithm_overrides` 中的 `pipeline.algorithm=gooseneck` 启用；省略或设为 `corrugated` 时保持波纹板算法。操作窗口增加算法选择与“鹅颈槽参数与逐点补偿”页。也可在原 launch 末尾加 `weld_params_file:=/home/mini/x86_ros2_ws/src/weld_seam_perception/config/gooseneck.yaml`，使用独立配置而保留波纹板现场参数。默认单槽 8 点，可选同槽双段 11 点或单独 A 段 5 点、B 段 6 点。**双槽流水线**选 `dual_groove`，同一帧取指定槽的 123 和另一槽的 3456，各段可独立反向，共 11 点。双段沿用原 ABB 位姿协议，P5、P6 是转场点，控制器需单独处理起熄弧。详见[分段参数和点序](gooseneck_weld/README.md#单槽分两段焊接)。工具X反向与姿态含义见鹅颈槽README，尚未进行真实硬件验证。

## 构建与算法版本

ROS 适配包 `weld_seam_perception` 直接链接工作区内 `x86_weld_seam_test/install` 的 SDK，见其 [`CMakeLists.txt`](src/weld_seam_perception/CMakeLists.txt)。它**不**从外部 `~/scut_weld_sdk_install` 自动取当前库。工作区算法源码的 CMake 版本与已安装 `.so` 可能不同；以节点启动日志的 `Weld seam SDK ... ready` 和工作区 SDK 安装目录中的库为实际运行依据。修改算法源码仅编辑文件而未重新安装 SDK、重建 ROS 包，现场运行结果不会随之变化。

日常仅构建受影响的包，例如：

```bash
cd /home/mini/x86_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cimc --base-paths src
source install/setup.bash
```

算法 SDK 的独立构建、安装和离线回归命令见[算法源码 README](x86_weld_seam_test/README.md)。另有独立 Git 仓库 `/home/mini/x86_weld_seam_test`，与本工作区 Git 仓库不是同一个仓库；修改前先确认正在编辑哪一份源码。不要为了刷新配置而删除整个 `build/`、`install/` 或 `log/`。

## 不连接硬件时如何检查

优先在独立 `ROS_DOMAIN_ID` 中只启动 `weld_seam_node`，向 `/camera/pointcloud_file` 发送历史 PLY 的绝对路径；这种测试不需要相机、ABB、焊机或电机，但**不要同时启动总 launch**。结果写入配置的 `output_directory`，重复输入会覆盖同名前缀结果。完整双终端命令已写在[焊缝 YAML 顶部注释](src/weld_seam_perception/config/weld_seam.yaml)和[测试手册](实际启动与分节点测试手册.md)。

主要观测：`/weld_task/status`、`/weld_seam/status`、`/handeye_bridge/status`、`/abb/raw_text`、`/abb/tx_status`、`/abb/task_timing`。`/abb/tx_text` 是准备发送的文本；`/abb/tx_status` 的 OK 仅表明本机 socket 写入；`TRAJECTORY_ACK` 才是 ABB 应用层确认，仍不代表机器人已运动。端到端计时从收到完整 `START_CAPTURE` 到轨迹 `sendall()` 返回，不含 ABB 端解析/执行。

## 文档维护约定

- 根 README 说明**当前主链路**；[测试手册](实际启动与分节点测试手册.md)放可复制操作步骤；[接口说明](ROS2全部节点与接口说明.md)放 topic/单位/QoS；包内 README 放实现边界和参数。
- `order.txt` 是现场命令备忘，可能含特定设备地址、ROI 或历史测试命令；不能代替上面的安全说明。
- 第三方焊接协议、焊机、电机和 SDK 历史备份属于保留资料，默认不在当前总 launch 中启用。变更默认启动行为时，请同步更新上述文档，不要把历史试验结论写成当前保证。
