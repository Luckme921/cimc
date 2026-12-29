# 鹅颈槽焊缝 SDK 1.4.1

Ubuntu 22.04 / ROS 2 Humble 的独立 C++ SDK，与波纹板 SDK 分开安装。来自用户在 Windows 验证的移植包，提取核心保留原来的几何逻辑。原始压缩包存于 [upstream](upstream/gooseneck_weld_portable.zip)，SHA256：`a0c5b9b7b4df92ece23932858db069263927120d4a213e04cc90c508be37b601`。桌面原文件未修改。

## 代码与运行入口

| 文件 | 用途 |
| --- | --- |
| [weld_extract.cpp](weld_extract.cpp) | 三平面、分槽、局部底板高度与红色焊缝筛选 |
| [gooseneck_trajectory.hpp](gooseneck_trajectory.hpp) | 每槽六个实测焊点、两个安全点、工具框架与逐点补偿 |
| [sdk.cpp](sdk.cpp) | PLY/ROI、参数校验、选择槽、CSV/PLY规范化与计时 |
| [SDK头文件](include/gooseneck_sdk/gooseneck_sdk.hpp) | `gooseneck_sdk::run()`，复用当前RunOptions/RunResult传输契约 |
| [ROS YAML](../src/weld_seam_perception/config/gooseneck.yaml) | 单次与双段的点序、方向、平移与旋转 |
| [回归测试](tests/regression.py) | 从原始包编译基线，比较真实点云与工具轴、补偿、距离 |
| [离线测试脚本](../scripts/offline_weld.py) | 直接读取ROS YAML，使用与操作界面相同的参数分流 |

当前ROS节点根据 `algorithm_overrides` 中的 `pipeline.algorithm` 分流：省略或 `corrugated` 是原波纹板，`gooseneck` 是本算法。波纹板源码、默认配置和手眼/ABB协议没有替换。节点进程内调用对应共享库；Python便利接口和人工界面使用同一SDK的CLI。

## 单槽分两段焊接

在“鹅颈槽参数 → 焊接路径”中选择模式。焊点号始终按原几何编号 1～6，P 号按本次输出顺序从 1 开始。旧配置省略 `gooseneck.pass_mode` 时沿用 single。

| pass_mode | 点数 | 正向路径，T 表示过渡点 |
| --- | ---: | --- |
| single | 8 | T1 → 1 → 2 → 3 → 4 → 5 → 6 → T6 |
| pass_a | 5 | T1 → 1 → 2 → 3A → T3A |
| pass_b | 6 | T3B → 3B → 4 → 5 → 6 → T6 |
| split | 11 | 同一槽，先输出 A 段，再输出 B 段，分别保留首尾过渡点 |
| dual_groove | 11 | 两个槽，指定槽输出 A 段，另一槽输出 B 段，各自保留首尾过渡点 |

- `gooseneck.pass_a_direction` 和 `gooseneck.pass_b_direction` 各选 `forward` 或 `reverse`。反向将整段倒序，过渡点跟随对应端点，工具坐标系仍按原几何定义。
- 单次的焊点 3 对应 `corner_2`。分段使用 `pass_a_weld_3`、`pass_b_weld_3`，分别相对本段所属槽的实测点和基准姿态补偿。旧配置缺少分段字段时，从对应的 `corner_2` 字段取初值，显式填写 0 可取消该项补偿。
- `pass_a_safe_3`、`pass_b_safe_3` 各自继承本段焊点 3 的补偿后位姿。沿 TCP 到枪体方向退让 `pass_a_clearance_mm` 或 `pass_b_clearance_mm`，再加相机 XYZ 平移和局部转角。默认 30 和 35 mm 供预览，实际间隙须按夹具核对。原 `clearance_mm` 控制 1、6 两侧。
- CSV 增加 `pass_id`、`pass_order`（段内从 0 开始）、`weld_number`（过渡为 0）。PLY 浅蓝线包含两段间转场，粉色为段内焊缝。重合点可按参数组单独高亮。
- **ABB 接口**。split 和 dual_groove 均发送一条 11 点位姿列表。A 段焊点在 P2～P4，B 段在 P7～P10。P1、P5、P6、P11 为过渡点。原文本没有起熄弧标记。若控制器只支持每条轨迹一次起熄弧，分别选择 pass_a 与 pass_b，分两次请求。该模式选择在节点启动时读取。

## 双槽流水线

同一张点云用一个 ROI，选择 `gooseneck.pass_mode=dual_groove`。沿朝相机 +X 的拟合横轴从小到大编号，工具 X 反向不会交换槽号。先用离线预览核对表格里的槽号和焊点号。

1.4.1 对双槽所需的竖缝增加斜侧壁检查。原搜索缺失顶部接触线时，先从两段深度估计侧壁走向，再用多层背板实测边缘核对。竖缝仍按接触线附近的实测点提取。日志分别列出左竖缝、右竖缝、底缝点数。未选用的一侧允许为零，缺少所需竖缝时不会自动换槽。

截取时从背板与侧壁交线向外留余量，斜壁的背缘可能超出前脸十几毫米。底板也要保留超出前脸 7 mm 以外的连续区域，用于估计局部底面。可参考 [order.txt 第 24 节](../order.txt) 的历史拍照位示例。

| `gooseneck.groove_index` | A 段 P1～P5 | B 段 P6～P11 |
| --- | --- | --- |
| 1 | 槽 1 的 1、2、3 | 槽 2 的 3、4、5、6 |
| 2 | 槽 2 的 1、2、3 | 槽 1 的 3、4、5、6 |

- 方向选择只反转各自一段。两个焊点 3 分属不同的槽，位置、姿态及退让补偿分别沿用 A、B 的配置。CSV 的 `order` 为全局序号，`groove` 为实际槽号，`groove_order` 为各槽内从 0 开始的序号。
- 两个槽无需都拍全。保留公共底板、背板、前脸，以及每个槽所需焊点和邻近侧缘。当前以高于底板 25 mm 的前脸分槽，每槽至少约 24 mm 连续横向支撑。高处局部遮挡时复查低处侧缘。仅双槽模式按距前脸 3 mm 的深度取侧边参考，降低分箱跳变，位置可能与单槽略有差别。
- A 可缺 4～6，B 可缺 1～2。两槽都必须保留焊点 3。A 缺 4 时，shared 和 joint_bisector 改用底板与前脸交线作横向参考并提示，fixed_workpiece_x 一直使用该交线。两个槽无法区分、槽数不等于 2 或所需角点缺乏支撑时，不发布残缺路径。
- **每拍重新编号**。例如上一拍槽 1 做 A，下一拍同一工件槽移到槽 2 后做 B。产线需保证移位方向、步距和触发一一对应，首尾件另行处理。系统不跨帧追踪实体槽，也不自动判断重复焊或漏焊。
- **P5 到 P6 是跨槽转场**。浅蓝线仅显示点间连接，SDK 不做碰撞检测。确认控制器按两段起熄弧、转场全程停弧，并复核两个退让点之间的枪体、夹具与工件净空。只有整条轨迹单次起熄弧的控制器不能直接用此模式自动焊接。

## 与波纹板的区别

| 项目 | 波纹板 | 鹅颈槽 |
| --- | --- | --- |
| 参考结构 | L底板、波纹侧面与周期四类角 | 两平行立面和底板，识别一个或多个U槽 |
| 红色焊缝 | 当前稳定SDK的平面/法向/轮廓流程 | XYZ几何，分层侧边接触线，局部底面中值及L圆角高度补偿 |
| 轨迹 | 三种path.mode，四类角/圆角与直线中点 | 单次 8 点、双段 11 点，或单独输出 A / B 段 |
| 默认姿态 | 当前配置的旧角点继承策略 | ROS推荐固定绿/黄平面交线X；SDK无参数时仍为原共享姿态 |
| 平移补偿 | `offset.*` 沿工件坐标轴 | `gooseneck.*.dx/dy/dz` 沿相机XYZ |
| ROS输出 | mm CSV、相机PoseArray(m)、wxyz列 | 相同，继续复用手眼与ABB节点 |

鹅颈槽参考工件坐标以背板/底面交线为原点线，X为参考横轴（朝相机X正方向），Z为底板朝上的法向，Y由右手关系求出。该坐标只用于诊断；机器人使用CSV的相机 `x,y,z,qw,qx,qy,qz`。它与波纹板的工件原点和轴正负定义不相同。

## 点序、姿态与补偿

| 序号 | 角色 | 来源 |
| --- | --- | --- |
| P1 | safe_start | 从起焊点沿开放侧退让 |
| P2 | weld_start | 左端竖缝实测点 |
| P3–P6 | corner_1…corner_4 | 依次沿U底部的四个实测红色焊缝点 |
| P7 | weld_end | 右端竖缝实测点 |
| P8 | safe_end | 从末焊点沿开放侧退让 |

焊点从本次筛选的红色样本中取近邻，有支撑距离检查；它们不是凭空生成的理想交点。安全点为计算点。位置补偿后目标会离开原始测量位置；CSV保存 `raw_*` 和实际偏移以便核对。原包将P7的weld_enabled写为0；集成CSV按“是否为焊点”统一为P2–P7=1。这不是起弧控制指令，ABB仍按既有程序决定动作。

`gooseneck.tool_x_positive=true` 是1.0.1起的默认值，保留原包工具X参考。原共享姿态下，按当前手眼矩阵，历史样本的该轴与拍照TCP +X点积约+0.941；此前1.0.0默认反向时约−0.941，会引入不必要的近反向姿态，因此已纠正。新增接头姿态会再作正交投影，不应继续要求该点积恒为0.941。`false` 仍可主动反向工具X/Y、保持Z不变（绕工具Z旋转180°），切换不改变零补偿点位。不能从两个算法里“workpiece X”这个名称直接推断实际TCP一致；物理相机安装、TCP和标定沿用原系统，首次联调仍需核对实际目标姿态。

`gooseneck.tool_z_to_body=false` 表示 +Z 从枪体指向TCP；true相反。`orientation_mode=shared` 且整体修正和逐点角补偿均为0时，所有点使用原包的同一共享框架；每点roll、pitch、yaw依次绕当前工具局部X、Y、Z旋转，单位度。改变工具X符号也会改变局部轴角补偿的物理含义，应先确定轴向再调角。

### 侧板避让姿态（1.0.2）

原包的8点共享角平分线姿态会使枪轴近似平行于左右侧板。单槽160336的已观测点云中，P2/P3从TCP往枪体方向15–80mm的轴线距左侧板点云仅约0.6–0.8mm；这只是线与可见点云的距离，不是完整枪体与工件的真实间隙，但不能忽略。

- `gooseneck.side_lean_deg`：0–20°，SDK默认0。1.0.2的ROS候选曾选10°，但只是小幅修正；1.1.0默认改为下节关节姿态、此额外修正归0。shared模式下P1–P4向槽左外侧、P5–P8向槽右外侧倾斜；横向直线P4→P5有约2倍外倾角的姿态插值。
- `gooseneck.body_tilt_deg`：−30–30°，默认0。在原约45°参考姿态上修正；正值朝底板朝上法向抬枪、远离底板但更靠近前立面；负值相反。**它不能替代左右侧板外倾**。
- 修正顺序：原共享框架 → 整体抬枪 → 左右侧板外倾 → 逐点roll/pitch/yaw。取点、ROI、点位、安全点XYZ、点序、手眼和ABB协议均不变。
- Z向侧面倾斜时，X不可能既完全固定又与Z正交。实现取原X参考在新Z垂直平面内的最近投影，保留正反方向；10°外倾时X也约偏转10°，**不是180°翻转**。逐点角补偿会进一步改变轴向。
- orientation_mode=shared且两项均0即可复现1.0.1的位姿，不必回退识别算法。SDK不传参数仍为shared/0/0，原包基线回归继续有效。

### 关节角平分姿态（1.1.0，保留用于对比）

`gooseneck.orientation_mode=joint_bisector`不再让所有点沿同一共享轴。左侧向左、右侧向右：

- P2/P7竖缝：对应侧板外法向与背板开放侧法向的单位向量之和，得到相邻两面的角平分线；P1/P8安全点继承对应竖缝姿态。
- P3–P6底部转角：底板朝上法向、相应背板/前立面开放侧法向、侧板外法向等权合成；正交三面时为三面等角方向，不谎称是两面角平分线。
- 只在离焊缝圆角较远、具有足够高度/深度支撑的侧板点上另行拟合姿态法向。采样与点数、内点比例、参考轴夹角有检查；不改变红缝分类、取点或XYZ。支撑不足时退回参考横轴估计，并在日志、CSV、界面预览中警告。
- 此模式的角平分方向本身已明显外倾；side_lean是额外修正，不能沿用旧版10°而不检查。1.2.0独立YAML已改为下节固定交线X模式。
- 工具X始终取原X参考的最近正交投影，保留正反符号，但会明显转动。Z明显侧倾与X严格固定无法同时满足；不能把旧拍照Z接近度作为此模式的验收条件。
- body_tilt先在每个关节姿态上朝底板法向修正，side_lean再向对应侧板外法向额外偏转，最后施加逐点roll/pitch/yaw。安全点XYZ仍按原流程生成；姿态是否适合接近/退让、路径插值、可达性与枪体碰撞需另验收。

CSV追加orientation_mode、joint_surface_count、side_normal_*、side_normal_source、joint_reference_normal_*。measured_side_plane表示有支撑的侧面拟合；reference_plane_fallback表示几何估计，不能当作同等置信度实测面。

### 固定绿/黄两面交线X（1.2.0，当前ROS推荐配置）

现场要求工具X不随点改变，沿绿色底板和黄色前立面相交的红色焊缝方向。旧`joint_bisector`为了向左右侧板外倾，会把X投影到各自Z的垂直平面，因此X随点旋转；这不满足此次严格固定X的要求。**不是手眼矩阵或ABB协议把X单独转错。**

`gooseneck.orientation_mode=fixed_workpiece_x` 使用两拟合面的法向叉积得到交线，而非两个实测角点的连线。8点共享同一个有向工具X；枪体基准采用这两面的开放侧法向角平分方向，工具Z与X正交，Y=Z×X，输出右手正交框架。单独切换此模式不改红缝筛选、六个焊点XYZ、退让规则或点序。

| 参数 | 固定X模式下的含义 |
| --- | --- |
| `tool_x_positive=true` | 交线方向朝相机+X；false反向X/Y而不反向Z（零角补偿时） |
| `tool_z_to_body=false` | TCP +Z为枪体→焊丝尖端；白线仍画TCP→枪体 |
| `body_tilt_deg` | 在垂直X的截面内整体修正枪角，保持X不变 |
| `各角色.roll` | 绕固定工具X逐点修正枪角，保持X不变 |
| `各角色.pitch/yaw`、`side_lean_deg` | 必须为0；非零会破坏严格固定X，SDK/界面明确提示，不静默丢弃 |

严格固定X意味着Z不能再沿X左右倾斜，因此不能同时保留旧模式的左右侧板角平分姿态。若现场需要该侧倾，应明确选择旧模式并重新核验，不要将两种约束当作同一件事。波纹板的`workpiece_x`也是参考轴经投影构建工具框架，并不保证每个点的实际X完全相同；本次没有改动其已稳定的算法。

CSV追加`reference_intersection_x/y/z`和`tool_x_intersection_error_deg`，后者与有向交线比较，错误翻转180°不会被当作0°。`pose_source=fixed_base_front_intersection`。界面仍将本算法的dx/dy/dz标为相机轴，不能误当成波纹板工件轴补偿。

当前坐标链保持 `Base←Tool = Base←拍照TCP × 拍照TCP←Camera × Camera←Tool`。CSV的XYZ为毫米，ROS PoseArray为米，ABB文本为毫米和`qw,qx,qy,qz`，对应`q1,q2,q3,q4`；四元数须单位化。ABB的orient与CRobT定义见[官方RAPID参考手册](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf)。发送拍照位姿和执行目标必须使用与手眼标定一致的Tool/WObj，不能再次混用tool0与实际焊枪TCP。

2026-12-02现场配置原先为反向X、反向Z，且safe_start有pitch=-45/yaw=30；修改前完整配置保存在`operator_sessions/fixed_x_20261202/`。依据用户确认+Z为枪体→焊丝尖端，改为Z=false；当前手眼和215306点云中，正向交线与拍照TCP +X约20°，反向约160°，改为X=true。仅将破坏固定X的首安全点pitch/yaw清零，原有四处roll=45°和ROI/位置补偿保留；这些roll使该组端点枪体轴与底板夹角约0.42°，而零角补偿约45.42°，仍需人工检查枪体间隙。改变X/Z符号时有角补偿的物理效果会变；不能把“单独切换姿态模式XYZ不变”的结论套到同时修改所有参数。

白线始终是TCP→枪体；当`tool_z_to_body=false`时与工具+Z相反。45°只是普通角接的常见工艺参考，不是防撞依据；喷嘴半径、焊丝伸出、枪颈形状、机器人逆解与完整工件都未建模，不能把轴线间距当作枪体净空。[Miller角接焊枪定位说明](https://www.millerwelds.com/en-US/resources/knowledge-hub/mig-welding/how-to/understanding-the-basics-of-mig-welding-for-mild-steel)

两端安全点的位置先继承邻接焊点的XYZ补偿，再叠加本点补偿；退让方向仍按原包从竖缝开放侧计算。安全点自身的姿态角补偿独立，不自动复制邻接焊点的角补偿。平移上限±100mm、角度±180°是输入校验范围，不是机械臂可达范围。

## 长度、退距、槽号和ROI

- `gooseneck.vertical_length_mm=40`：两端竖缝从局部底面起的高度上限。实际末端吸附实测点，可能略小于设定值；不是整条轨迹总长。
- `gooseneck.clearance_mm=30`：首末安全点退距mm，默认30。
- `gooseneck.groove_index=1`：按参考横轴位置从小到大选择一个槽，按 pass_mode 输出路径。dual_groove 下该值只指定 A 段，B 自动取另一槽。
- `roi.*`：沿用相机XYZ/mm裁剪。独立鹅颈槽YAML默认全范围；已裁剪数据可直接处理。全幅数据应包含槽、底板和两平行参考立面。底板或立面支持不足时，原算法即不能可靠提取，不能仅删除几何检查。
- `gooseneck.<角色>.dx/dy/dz/roll/pitch/yaw`：单次 8 个角色，另有 4 个分段专用角色，见 YAML 示例。

SDK支持ASCII/二进制PLY，由PCL读取XYZ，法向非必需。原始压缩包仅支持严格的二进制XYZ+法向字段；本集成只规范化输入输出，几何提取仍依据XYZ。SDK内部在独立临时目录生成，成功后发布结果，原始点云文件不被覆盖。

`config_file` 可指向本SDK格式的key=value文件；不要把波纹板.conf传给鹅颈槽。一般保持空串，直接使用ROS YAML的algorithm_overrides。参数在节点启动时读取，改完需要重启对应节点。

## 编译、安装与离线测试

在工作区根目录：

```bash
cmake -S gooseneck_weld -B build/gooseneck_sdk -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/home/mini/x86_ros2_ws/gooseneck_weld/install
cmake --build build/gooseneck_sdk -j2
cmake --install build/gooseneck_sdk
source /opt/ros/humble/setup.bash
colcon build --packages-select weld_seam_perception cimc --base-paths src
```

完全离线，不启动ROS：

```bash
python3 scripts/offline_weld.py \
  /home/mini/scut_weld_data/pointclouds/live_20261104_160336_814.ply \
  operator_sessions/gooseneck_manual single \
  --yaml src/weld_seam_perception/config/gooseneck.yaml
```

同一命令加 `--set gooseneck.tool_x_positive=false`、更换前缀为 `reversed_x` 可对比反向X。固定X模式补偿示例：`--set gooseneck.corner_2.dx=1.5 --set gooseneck.corner_2.roll=5`；pitch/yaw仅在明确选择旧模式后可用。双槽用 `live_20261104_160017_391.ply`，加 `--set gooseneck.groove_index=2`。这些临时覆盖不修改正式YAML。

输出 `<前缀>_features.csv`、`_result.ply`、`_feature_points.ply`、`_settings.conf`。settings记录实际ROI/补偿/方向和检测到的槽数。CSV包含槽号、角色、原始和补偿位置、四元数、工具X及物理枪体轴。result.ply保留分割颜色和红色焊缝，叠加本次输出的全部轨迹；黄绿色箭头为工具+X、白线为物理枪体方向。

1.0.2 CSV追加`body_tilt_deg`、`side_lean_deg`和`body_angle_to_base_deg`，最后一个字段按最终逐点补偿后的物理枪体轴与底板平面计算夹角（正值朝底板上方）。`pose_source=outward_side_lean_frame`表示启用侧板外倾，`tilted_transverse_frame`表示仅整体抬枪；界面选中行可查看角度。

## 界面和launch

原命令继续默认波纹板。人工界面在算法页选 `gooseneck`，进入“鹅颈槽参数与逐点补偿”，预览并确认后才写入本次传入的配置文件。选择历史PLY和预览不会保存正式参数。此前“未在YAML中启用的参数编辑后不写入”的默认值比较错误已修复，写入后回读校验并打印配置路径。

希望独立保存两种工件参数时，在现场原launch后加：

```bash
ros2 launch cimc camera_weld_operator_abb.launch.py \
  weld_params_file:=/home/mini/x86_ros2_ws/src/weld_seam_perception/config/gooseneck.yaml
```

固定模式再加 `workflow_mode:=fixed`；旧无界面的ABB launch也支持weld_params_file。两套完整launch不能同时运行。本次没有替换默认launch，也没有改手眼矩阵或ABB文本协议。

不连接相机/ABB的参数界面：同一launch加`workflow_mode:=offline`，不启动任何ROS业务节点，确认只保存配置并退出。新版主栏目为“工件与系统公共设置 / 波纹板参数 / 鹅颈槽参数 / 复核与启动”。从仅含波纹板参数的旧YAML首次选择鹅颈槽时，会把独立gooseneck.yaml中缺省且未编辑的字段载入本次输入，预览后确认才保存；已有鹅颈槽调参不自动覆盖。

## 本次离线验收

`python3 gooseneck_weld/tests/regression.py` 从原始zip编译基线，比较四份真实点云（两单槽、两双槽），每个槽的XYZ和原X姿态一致；另验证X/Y翻转、Z保持、四元数单位长度和右手性、逐点补偿、竖缝长度、安全退距、确定性和无效槽号拒绝。两份不满足参考平面条件的样本在原包和新SDK中均拒绝，未把它们计为成功。

1.0.2另对四份点云的每个槽验证±15°抬枪、10°左右外倾和组合修正：所有XYZ不变，左右枪体分量方向正确，工具X取最近投影，改变X/Z符号不改变物理避让方向，0修正仍与原包相同。这里只验证数值和接口，不证明实际无碰撞。

1.2.0执行`python3 gooseneck_weld/tests/fixed_x_regression.py --output operator_sessions/fixed_x_20261202/results`：四份历史点云的六个槽及12月2日现场槽，共7组，检查8点X相同、四元数右手性、Z/物理枪轴反向、仅模式切换XYZ不变、正负开关、roll/整体倾角保持X以及不兼容补偿拒绝。测试另从彩色PLY的绿/黄两面独立拟合法向核对交线，不只依赖SDK自身CSV。保留joint/shared/fixed三套结果供查看；`current_config/current_result.ply`使用现场完整参数，`results/live_20261202_215306_519_slot1_fixed_x_result.ply`为零角补偿对比。

1.0.0结果在 `operator_sessions/gooseneck_integration/`，其single默认X为旧的反向候选；1.0.1当前TCP约定下的结果在 `operator_sessions/gooseneck_same_tcp_validation/`，请优先查看该目录。`test/offline_backends.py` 位于ROS适配包下，使用隔离ROS域224，仅运行算法节点和测试订阅器，核对话题和离线CLI结果一致；不会运行相机、手眼、ABB接收或执行器节点。`src/cimc/test/test_gooseneck_tcp_contract.py` 另使用生产桥接回调、当前手眼和模拟拍照位姿在内存中验证8点到ABB毫米/wxyz文本，全部发布器为内存记录器，不创建ROS节点或socket。

编译、软件回归与离线ROS接口验证不能验证实际TCP定义、ABB逆解或碰撞。尚未进行真实硬件验证。
