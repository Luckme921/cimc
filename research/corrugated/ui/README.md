# 软件操作图册

[回到数据索引](../README.md) · [四种模式对照](../README.md#同一帧七组对照) · [现场流程](../../../src/cimc/人工标定与自动运行.md)

下图来自本工作区离线窗口。截图中的值只用于说明控件，手眼数值已隐藏。练习时打开纯离线模式，只看效果可直接取消退出。

```bash
cd ~/x86_ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch cimc camera_weld_operator_abb.launch.py workflow_mode:=offline
```

## 1　工件与系统公共设置

选择 `corrugated` 才会调用波纹板算法，`gooseneck` 调用鹅颈槽算法。仅切换参数页不会切换工件。先核对配置来源和页面底部的操作按钮。

![工件选择](system.png)

### 点云与 ROI

**选择历史 PLY** 选相机原始文件，避免把带颜色标记的结果再次输入。**清除已选 PLY** 取消选择，源文件保留。已裁好时将单 ROI 设为 false 并关闭区域列表。启用时六个边界是相机坐标毫米值，每轴下限小于上限，保留底板、侧壁和角两侧的支撑。

![单区](roi.png)

**实时预览相机并画 ROI** 需要相机。单区按 S 保存当前范围，Q 退出并回填。多区先保留完整一帧，再点 **在已选 PLY 中画一个区域**。下图是历史文件编辑器，S 只保存边界。

![离线区域编辑器](viewer.png)

| 按键 | 用途 |
|---|---|
| T / B / D / K | 开关裁剪、包围当前点云、清除边界、打印参数 |
| X Y Z → N 或 M | 选轴，再选下界或上界 |
| [ 或 ]，逗号或句号 | 减小或增大边界值，减小或增大调整步长 |
| S → Q | 保存再退出，返回主窗口确认数值 |

![区域列表](regions.png)

**复制上方单 ROI 到编辑框** 只填表。命名后点 **加入区域列表**，重复画下一区。双击或 **载入选中区域** 读回数值，修改后按 **更新选中区域**，**删除选中区域** 只删列表项。启用列表会覆盖单 ROI，按列表顺序预览。离线多区确认只保存 `src/cimc/config/operator_roi_profiles.yaml`。现场双区限定波纹板点焊和两个分离区域，必须核对跨区移动是否避开夹具。

### 相机成像参数

![成像](camera.png)

| 参数 | 改动效果 |
|---|---|
| depth_min_mm / depth_max_mm | 有效深度窗。先检查工件是否落在窗内 |
| depth_gain / depth_exposure | 增益和曝光时间（μs）。过高可能让亮面饱和，暗区缺点也可能源于遮挡 |
| depth_frame_time | 帧时间（μs），需与曝光匹配，增大可能降低刷新速度 |
| capture_max_attempts / min_valid_depth_ratio | ROS 拍照尝试次数和有效深度比例门槛，仅影响正式采集 |

历史 PLY 已经成像。修改曝光后须重拍才可比较，过去选过的试验组合是 100–600 mm、增益 2、曝光 14000 μs、帧时间 20000 μs。

### 手眼标定 / TCP

![标定](handeye.png)

**选择文件** 对应 matrix_file，matrix_key 指定矩阵名，matrix_translation_unit 指定平移单位。tcp_from_camera 直接使用，camera_from_tcp 由桥接求逆。更改后核对文件、工具及方向，再勾选确认。输出坐标系、发送开关、点数上限和矩阵值只读。离线点云预览不能证明基坐标正确。

## 2　波纹板参数

![路径](wave.png)

| 控件 | 参数及作用 |
|---|---|
| 路径模式 | path.mode 选单角 feature_points、圆角 rounded_features、轮廓 adaptive_contour、斜边中点 spot_weld |
| 安全点 +Y、+Z | feature.safe_transition_offset_y / z 为首尾相对焊点的工件方向位移，单位 mm |
| 内部圆角采样间距、点数 | path.rounded_corner_spacing 和 rounded_corner_point_count，分别控制沿弧分布及奇数采样数，端点和缺损处可能例外 |
| 凸角左、右及凹角左、右工作角 | orientation.组名.work_angle_deg，控制各类角点倾角，单位度 |
| 左右斜边工作角、前倾角 | orientation.straight_left_waist 或 straight_right_waist 下的 work_angle_deg、lead_angle_deg。old_corner_constant 策略从旧角姿态插值，独立角度需 legacy 且关闭圆角姿态插值才生效 |

![分类偏移](offsets.png)

每行对应 `offset.<组名>.x/y/z`，作用在工件轴，单位 mm。+X 沿路径，+Y 朝 L 侧，+Z 向上。安全点还会继承相邻点的偏移，实际合计以 CSV 为准。

| 组名 | 查找位置 |
|---|---|
| start_transition / end_transition | 首尾过渡 |
| protruding_left / protruding_right | 左右凸角 |
| recessed_left / recessed_right | 左右凹角 |
| straight_protruding_flat / straight_recessed_flat | 凸、凹平边中点 |
| straight_left_waist / straight_right_waist | 左、右斜边中点，点焊复用 |
| adaptive_contour | 自适应轮廓 |

## 3　鹅颈槽参数

![槽模式](groove.png)

single 一槽一次 1–6，split 一槽分 A、B，pass_a 仅 1–3，pass_b 仅 3–6，dual_groove 槽一走 A、槽二走 B。各段 forward 顺序、reverse 反序。groove_index 选槽，vertical_length_mm 调端部长度，clearance_mm 及分段 clearance 控制过渡距离。详见[五种模式图解](../../2026-12-29/鹅颈槽五种工作模式与验证进展.pdf)。

![角色偏移](roles.png)

orientation_mode 可选 fixed_workpiece_x、joint_bisector、shared，对应固定工件 X 参考、接头角平分、共享姿态策略。tool_x_positive 和 tool_z_to_body 控制轴向，body_tilt_deg、side_lean_deg 调倾角。每个角色的 dx/dy/dz 为**相机轴**毫米偏移，roll/pitch/yaw 为角度。分段焊点 3 和对应过渡分 A、B 独立设置，灰色项当前不适用。

## 4　复核、预览与保存

![复核](review.png)

**用当前参数离线预览** 按当前编辑值计算，生成到 operator_sessions 下，未确认时现场配置不变。改值后重新预览。勾选自动打开会调用 VS Code，双击历史或按 **打开选中历史结果** 可回看。

![核对点表](points.png)

选 P 行查看参数名，按偏移组筛选可定位整类点。**在 VS Code 打开原始 result.ply** 查看整体，**高亮选中点并在 VS Code 打开** 生成青色十字副本。也可打开本次结果文件夹或复制原始路径。P1 对应 CSV 的 order=0。

**取消本次启动** 放弃未确认设置。单区 **保存配置并结束离线验证** 可以写入修改过的焊缝、相机、手眼 YAML。人工模式确认后进入自动流程，固定模式直接用配置。只试参数时不要确认保存。

## 5　运行状态

![状态空窗](status.png)

这里展示无硬件时的空窗口。点时间线读最近 300 条事件原文，依次核对 ABB 请求、任务状态、算法耗时、发送状态和回执。发送成功只说明本机写出，回执也不能证明机器人已走完轨迹。
