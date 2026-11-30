# CLAUDE.md — uav_sim 仿真工作空间

PX4 SITL + Gazebo 11 + Livox Mid-360 仿真：FAST_LIO 定位 → PX4 EKF2 外部视觉融合 → Fast-Drone-250（ego-planner + px4ctrl）
在 5×5 m 比赛场地（图纸 `/root/1.png`，规则 `/root/2.png`）里自主避障飞行。给人看的使用说明在同目录 `README.md`；本文件给 AI 助手看。

## 工作规则（必须遵守）
1. **只在容器内操作**：通过宿主机执行 `docker exec uav_sim bash -c "..."`；不要修改宿主机上的已有文件
   （宿主机上只有 `~/uav_sim/CLAUDE.md` 是我们建的入口文件）。
2. 非交互执行前先 `source /root/uav_sim_ws/src/mission/mission_scripts/env.sh`。
3. **极简原则**：只做用户要求的；用户没批准的不做。目前用户**没要**的：锁 yaw（traj_server）、自定义任务状态机、
   点云自滤除和录包脚本（TODO，等用户给需求）。
4. **不改上游代码**：参数覆盖都放在 `mission/uav_mission`，确实必须改的上游代码见下文补丁表。
5. 一步一步来，每次改动后实际跑一遍（见「验证方法」），有报错就贴日志修完再往下走。用中文交流。
6. `pkill -f <模式>` 写在 `bash -c "..."` 里会匹配到这个 shell 自己的命令行，把自己也杀掉 → 用 `stop_all.sh`，或者 `pkill -x`。

## 环境
| 项目 | 内容 |
|---|---|
| 容器 | `uav_sim`（osrf/ros:noetic-desktop-full，`--net=host`，NVIDIA GPU，X11 `DISPLAY=:0`）|
| PX4 | `/opt/PX4-Autopilot`，**v1.13.2**。相对宿主机原版只有两处改动：新增机架 `10019_mid360_drone_350`，以及同目录 CMakeLists.txt 里加的一行（原版 iris 模型没动）|
| Livox SDK | `/opt/Livox-SDK2` v1.2.5（从宿主机 docker cp）|
| 编译 | `cd /root/uav_sim_ws && catkin_make -j4 -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS1`；PX4：`DONT_RUN=1 make px4_sitl_default gazebo -j4` |
| 上游源码缓存 | `/root/src_cache/`（Mid360_simulation_plugin、完整的 Fast-Drone-250），需要和上游对比时用；`upstream_git/` 里是 FAST_LIO（含 ikd-Tree）和 livox_ros_driver2 原来的 `.git`（用法见其中的 UPSTREAM.txt）|
| 版本管理 | `/root/uav_sim_ws` 是一个 git 仓库（2026-11-30 首次提交），收录 `src/`、CLAUDE.md、README.md；`build/ devel/ logs/ bags/` 不收。PX4 不在仓库里 |

## 目录结构
```
/root/uav_sim_ws/  CLAUDE.md  README.md  bags/  logs/
src/
├── drivers/livox_ros_driver2                  # 只用来提供 CustomMsg
├── simulation/livox_laser_simulation          # Mid-360 的 Gazebo 插件
├── simulation/mid360_drone_350                # models/{mid360_drone_350（独立 SDF，7 寸机架，见下文「仿真机架」）,tfluna_lidar}，
│                                              #   worlds/{competition_field,mid360_boxes}.world，scripts/gen_competition_field.py
├── slam/FAST_LIO
├── planning_control/                          # Fast-Drone-250 子集，源码未改：bspline_opt path_searching plan_env
│                                              #   plan_manage(=ego_planner) traj_utils px4ctrl quadrotor_msgs uav_utils
│                                              #   cmake_utils odom_visualization pose_utils
└── mission/
    ├── lio_to_mavros      # lio_level.py（雷达倾角旋回水平）、odom_to_vision_pose.py（/Odometry -> /mavros/vision_pose/pose）
    ├── uav_mission        # launch/{localization,planning_control}.launch  rviz/uav_sim.rviz
    │                      # config/{fastlio_mid360_sim.yaml, waypoints_example.yaml}
    │                      # scripts/{goal_relay.py, bspline_to_path.py, waypoints_to_ego.py}
    ├── mission_scripts    # env.sh start_sim.sh start_all.sh takeoff.sh goto.sh land.sh stop_all.sh
    └── cloud_self_filter  # TODO 占位目录（没有 package.xml）
```

## 坐标系
- `field`：场地角（起飞那一侧），x 朝图纸上方，y 朝左，z 离地。= Gazebo 世界坐标 = RViz 的 Fixed Frame。
- `world`：水平的规划坐标系，原点 = 起飞时 Mid-360 的位置。ego-planner 和 px4ctrl 都在这个坐标系里工作。
- `camera_init`：FAST_LIO 自己的坐标系 = 启动时的 Mid-360 IMU 坐标系。雷达前倾 25° 安装，所以它也是斜的：
  `world→camera_init` = 绕 y 轴俯仰 `lidar_pitch_deg`（静态 TF）。FAST_LIO 原始输出在 `/lio/*`，`lio_level.py` 转成 world 后发布。
- 静态 TF `field→world` = (TX, TY, TZ)，由 `start_sim.sh` 按场景给出：比赛场地 (0.5, 0.5, 0.12)，方块场景 (0, 0, 0.17)
  （TZ = 飞机停在地上时 Mid-360 离地高度，7 寸模型实测 0.119 m；方块场景有一层沥青地面，高 5 cm）。
- `goal_relay.py`：`/goal_field`（RViz 2D Nav Goal / goto.sh 发来的，场地坐标）→ 转成 world 坐标发到 `/move_base_simple/goal`。
  它会把 z 置 0，因为 ego-planner 会拒绝 z < -0.1 的目标，而且本来就忽略 z、固定飞 1.0 m。
- `waypoints_to_ego.py`：把场地坐标的航点文件减去 (TX, TY, TZ)，生成 ego-planner 的 `fsm/waypoint*` 参数（`logs/mission_ego.yaml`）。

## 数据流
- **定位**：Gazebo Mid-360 插件 → `/livox/lidar`（CustomMsg，10 Hz）+ `/livox/imu`（200 Hz）→ FAST_LIO → `/lio/Odometry`、
  `/lio/cloud_registered`（camera_init，斜的）→ `lio_level.py` → `/Odometry`（world，水平；位置 = Mid-360 中心，
  姿态 = 水平 base_link，twist 里是世界系速度）+ `/cloud_registered`（world）→ odom_to_vision_pose → `/mavros/vision_pose/pose` → PX4 EKF2
  （视觉位置 + 视觉航向 + 测距仪定高）。下视测距仪 tfluna_lidar（最大 8 m）由 mavlink_interface 直接发给 PX4。
- **控制**：目标 → ego-planner（地图来自 `/cloud_registered`，planner 收到的轨迹在 `/drone_0_planning/bspline`）→ traj_server
  → `/position_cmd` → px4ctrl（反馈用 `/Odometry`）→ `/mavros/setpoint_raw/attitude` → PX4（OFFBOARD）。
- **显示**：odom_visualization（飞机模型和飞过的路径）；`bspline_to_path.py` 把 B 样条按 de Boor 采样成 `/planning/planned_path`。
  ego 自带的 `optimal_list` 显示的是控制点连线，不是轨迹，所以不用它。

## 对上游代码的改动（重新拉取上游时要重新打这些补丁）
| 包 | 上游版本 | 改动 |
|---|---|---|
| livox_ros_driver2 | tag **1.2.4**（b6ff7d1） | 把 package_ROS1.xml 复制为 package.xml。**不要升级**：新版需要更新的 SDK，用 v1.2.5 编译会失败（真机如果是 Mid-360**S**，需要同时升级 SDK 和 driver，见 TODO）|
| livox_laser_simulation | fratopa aae8ee3 | 发布 `livox_ros_driver2::CustomMsg`（删掉了自带的 msg 定义）；删掉写死的 `libprotobuf.so.9`；加 add_dependencies。CSV 路径用的是编译时的 `__FILE__`，**移动这个包后必须重新编译** |
| FAST_LIO | hku-mars 7cc4175 | 只改代码：livox_ros_driver → livox_ros_driver2；`publish_odometry` 里把 `state_point.vel` 写进 twist；CMake 加 add_dependencies（否则全新编译时消息头还没生成）。**`config/mid360.yaml` 保持原样**（真机要用）；仿真参数在 `uav_mission/config/fastlio_mid360_sim.yaml`（extrinsic_T 设为 0，pcd_save 关掉）|
| Fast-Drone-250 | ZJU-FAST-Lab 8ff6427 | 源码未改（`diff -r` 与 src_cache 一致）。所有覆盖都在 `uav_mission/launch/planning_control.launch` |

`planning_control.launch` 里的覆盖：
- 复用 `advanced_param_exp.xml`；里程计用 `/Odometry`，点云用 `/cloud_registered`；`max_vel`/`max_acc` 是 launch 参数。
- `flight_type` 由 mission 参数决定：没给 mission 是 1（手动目标），给了是 2（航点）。
- `fsm/realworld_experiment` 也由 mission 决定：手动目标模式必须是 false，因为 2D Nav Goal 模式从不订阅 trigger；
  航点模式必须是 true，要等 px4ctrl 起飞完成后发的 trigger，否则还在地面上就开始规划，px4ctrl 会拒绝起飞。
- **高度带**（Mid-360 中心离地）：`grid_map/ground_height = fly_z_min - takeoff_z`，`map_size_z = fly_z_max - fly_z_min`。
  launch 和 `start_all.sh` 默认都是 **1.0~1.4 m**、`MAX_VEL` **1.0**（用户 2026-11-30 定的）。上限 1.4：比赛规定飞行高度不超过 1.5 m，
  机身最高点约在 Mid-360 中心上方 4 cm，柱子也只有 1.5 m 高；下限 1.0：雷达前倾时不能再低（见下文）。
  不加高度带的话，规划器会从柱子上方飞过（2 m 柱子时实测最高 2.79 m），绕障时还会压到 0.35 m。
- **地图 / 避障余量**（按 7 寸机架，桨尖外接圆半径 0.237 m）：`grid_map/resolution=0.05`、`obstacles_inflation=0.149`、
  `optimization/dist0=0.4`（上游 0.15 / 0.299 / 0.5）。膨胀按整格做、而且是方形（切比雪夫距离）：`ceil(inflation/resolution)` 格，
  柱面正好落在体素边界上，雷达点会落在两侧，实际再多 1 格 → 0.15~0.20 m。
  **为什么这么小**：围墙贴边后，去降落区的每条路线都要过一个对角斜缝（柱角对柱角 0.707 m，x、y 各 0.5 m），
  方形膨胀 ≥ 0.25 m 就把它封死、整个场地规划不出路（原来的 0.10×3 = 0.30 m 就是这样）。代价是膨胀小于桨尖半径，
  轨迹绕柱角时会贴着切过去（见「已知问题」）。分辨率 0.05 时 ego-planner 约占 360 MB 内存（0.10 时约 130 MB）。
- **「地图外 = 障碍」**：`getInflateOccupancy()` 对地图外的点返回 -1，被当成占据，所以高度带上下界以外都算障碍
  （z 正好等于下界也算）。A* 起终点（按 0.1 m 网格取整后）落在占据格里时，会沿 start-end 连线往外推；
  连线带 z 分量时会推出高度带，之后永远「在障碍里」，一直推出 10 m 的 A* 池 → `Ran out of pool`（单次重规划失败，
  下一次重规划自动恢复，不会急停）。飞机本身掉出高度带 → `drone is in obstacle`（2026-11-30 炸机时就是这样）。
- **ego 的局部地图每帧重置、只填当前帧点（点云输入模式没有记忆）**，所以雷达看不到的地方在规划器眼里就是空的：
  - 水平安装（最低 -7°）：飞在 1.1~1.3 m 时近处柱子下半截不在地图里（柱子「悬空」），高度带 0.5~1.6 时轨迹会从下面钻、
    贴着下界飞；1.0~1.6 时不再下扎，但带薄，A* 往外推更容易推出带外（0.5 m/s：0.5~1.6 → 2 次 `Ran out of pool`，1.0~1.6 → 15 次）。
  - **前倾 25°（现在的配置，用户 2026-11-30 选的方案 1）**：前方能看到 -32°，但**正后方最低 +18°、侧后方（离机头 >105°）
    低于水平的全看不到** → 身后飞行高度上的柱子会从地图里消失。高度带 0.5~1.6 实测**撞了一次柱子**（低空在 P6/P8 死角
    来回调头，P6 转到侧后方后从地图里消失，转回来时已在膨胀区内，外廓贴上 P6）。**前倾时高度带下限要保持 1.0**。
  - 前倾 + 1.0~1.6 实测（旧场地：0.45 m 柱子、墙在边线外 0.5 m）：外廓离柱 0.18~0.28 m（水平时 0.14~0.30 m），但 `Ran out of pool`
    没减少（2~44 次/飞行，44 次那次全在起飞点上空开始规划的一瞬间），因为它的成因是高度带薄，不是看不到柱子。
- 航点 z 要在高度带里，离上下界至少 0.15 m（示例航点 z=1.2，正好在 1.0~1.4 中间）。
- px4ctrl：`no_RC=true`、`hover_percentage=0.47`（7 寸模型 PX4 hover_thrust_estimate 实测 0.469）。

`localization.launch` 里的覆盖：
- FAST_LIO 的 `/Odometry`、`/cloud_registered` remap 到 `/lio/*`，`lio_level.py` 旋回水平后用原名发布，下游（ego、px4ctrl、
  位姿转发、RViz、脚本）都不用改。px4ctrl **必须**拿到水平机体姿态：它用 `imu.q * odom.q⁻¹` 把期望姿态换到 PX4 坐标系，
  直接给雷达姿态会多出 25° 俯仰；EKF2 的视觉航向同理。`lidar_pitch_deg:=0` 时就是原样转发（水平安装对比用）。
- `filter_size_surf/map = 0.2`（原来 0.5）：前倾后 0.5 m 体素下 FAST_LIO 在台上静止、启动 1.5 s 内就漂约 0.17 m（3/3 次，
  整个 world 平移，避障不受影响但到点差这么多）；0.2 → 约 0.035 m。
- 前倾后雷达会扫到前桨（0.1~0.3 m），靠 FAST_LIO 的 `blind: 0.5` 滤掉（`/cloud_registered` 里没有自机点）。
- RViz 用 launch-prefix 延迟 5 秒启动。比 ego-planner 先起来的话，障碍物地图那个 PointCloud2 显示项可能永远订阅不上（实测复现过）。
- 用的是 `occupancy_inflate`：点云输入模式下 ego-planner 只填膨胀后的地图，原始 `occupancy` 是空的。

PX4 机架 10019（基于 10016_iris）：`MIXER quad_x`（iris 是 quad_w）、`MC_ROLLRATE_P/I/D=0.06/0.08/0.0012`、
`MC_PITCHRATE_P/I/D=0.075/0.1/0.0015`（iris 0.15/0.2/0.003）、`MPC_THR_HOVER=0.47`、
`EKF2_AID_MASK=24`、`EKF2_HGT_MODE=2`、`EKF2_EV_DELAY=5`、`COM_RCL_EXCEPT=6`（没有遥控器时悬停/起飞类模式和
OFFBOARD 不触发遥控器丢失保护；**这个是仿真专用的，真机不要照搬**）。

## 仿真机架（`models/mid360_drone_350/mid360_drone_350.sdf`）
对标实机 DolphinRC 7X（7 寸长 X，轴距 295 mm）+ Mid-360（前倾 25°）+ TF-Luna。**独立 SDF**：从 PX4 `iris.sdf` 拷贝后修改，不再 `<include>` iris。
- 尺寸：base_link 碰撞盒 0.24×0.22×0.08 m；电机 (±0.112, ±0.097, 0.03)；桨半径 0.089 m → 含桨外廓 0.40×0.37 m、对角 0.475 m
  （iris 0.52×0.70 m、0.77 m）。电机编号/转向与 iris、quad_x 一致（0 右前 CCW，1 左后 CCW，2 左前 CW，3 右后 CW）。
- 质量 1.45 kg（base_link 1.125 + Mid-360 0.265 + 其余小件）；惯量按部件估算，整机约 Ixx/Iyy/Izz = 0.0049/0.0074/0.0087 kg·m²。
- 电机 `motorConstant=1.1e-5`、`momentConstant=0.016`：悬停约 569 rad/s（PWM≈1468，油门 0.47），推重比约 3.4。
  PX4 SITL 映射：电机转速 ω ≈ PWM − 900（PWM 1075~1950）。旧 iris+Mid-360 是 1.83 kg、悬停 PWM≈1777，推重比只有 ~1.4，
  大倾角时电机饱和、掉高（2026-11-30 炸机的物理原因）。
- 每单位力矩指令的角加速度约是 iris 的 5 倍 → 10019 里 roll/pitch 角速度环增益按比例降到约 0.4 倍。
  实测悬停角速度 RMS < 0.01 rad/s、姿态抖动 < 0.2°，无振荡。
- Mid-360 在 base_link 上方 0.08 m（停地时离地 0.119 m = TZ），**绕自身中心前倾 25°**（SDF `mid360_link` pose pitch 0.4363）：
  视场 -7~+52° 变成正前方 -32~+27°、两侧约 -6~+46°、正后方 +18~+77°。倾角必须和 `localization.launch` 的
  `lidar_pitch_deg` 一致；`lio_level.py` 启动时用 Livox IMU 的重力方向自检，不一致会打 WARN（实测 25.1°）。
  切回水平安装对比：SDF 里 `mid360_link` 的 pitch 改 0，并给 localization.launch 传 `lidar_pitch_deg:=0`（`lio_level.py` 变成原样转发）。
  TF-Luna 在碰撞盒底面上方 5 mm（关节名 `tfluna_lidar_joint` 不变）。
- 改模型尺寸/质量后要同步：`start_sim.sh` 的 TZ、`planning_control.launch` 的 `hover_percentage`、10019 的 `MPC_THR_HOVER` 和角速度环增益。

## 比赛场地（competition_field.world）
- 规则（`/root/2.png`）：场地不小于 5×5 m，9 个 0.5×0.5×1.5 m 的长方体障碍物，位置与图纸（`/root/1.png`）一致；
  起点右下角 (0.5, 0.5)、终点左上角 (4.5, 4.5)；**飞行高度不得超过 1.5 m**。
- 柱子：图纸上每根柱子都有一个角在 1 m 网格交点上，生成脚本按「交点 + 方向」摆放（换尺寸时柱子仍贴着网格线）。
- 围墙高 2.5 m，**内侧贴着 5×5 m 边线**（用户 2026-11-30 要求），外观 80% 透明、不投影，不挡 Gazebo 里的视线；
  雷达用的是碰撞体，透明不影响扫描。围墙贴边后，柱子和墙之间只剩 0.5 m，场地周边绕不过去，只能穿柱子间的缝。
- **4 m 高的天花板（只有碰撞，没有外观）**：Mid-360 正装在顶部时最低一线只有 -7°，围墙挡住了远处的地面，
  没有天花板的话 FAST_LIO 的 z 会漂约 0.5 m（实测）。去掉围墙或者加上天花板都能解决（实测 z 误差 ≤ 0.04 m）。
  **真机也一样**：在有实心墙、没有可见天花板的场地里，正装的 Mid-360 高度会漂。
- 改柱子尺寸/高度、墙高、墙离边线的距离、墙的透明度、天花板：`python3 src/simulation/mid360_drone_350/scripts/gen_competition_field.py --help`

## 踩过的坑（改东西前先看）
- PX4 v1.13：编译用 `make px4_sitl_default gazebo`；EKF2 用旧参数名（AID_MASK/HGT_MODE）；后台启动必须加 `interactive:=false`。
- 世界文件的 `real_time_update_rate` 必须是 250 的整数倍 → 用 1 kHz，这样 200 Hz 的 IMU 正好落在步长上。
- 测距仪：mavlink_interface 订阅 `~/<model>/link/<关节名去掉 _joint>`，测距仪插件发布到 `~/<model>/link/<被 include 的模型名>`
  → 关节叫 `tfluna_lidar_joint`，模型叫 `tfluna_lidar`。
- MAVROS 不算地面站 → 没有遥控器又没有 QGC 时会触发 `no RC and no datalink` → 所以设了 COM_RCL_EXCEPT=6。
- PX4 保存的参数在 `/root/.ros/eeprom/parameters_10019`；PX4 增量编译不会重新安装没改动的机架文件，直接改过安装副本的话，要从 ROMFS `cp` 回去。
- RViz 退出时会把界面状态写回 .rviz 文件（之前把 ego-planner 的 default.rviz 改脏过）→ `stop_all.sh` 先 `pkill -9` RViz；
  我们的配置里设了 `PromptSaveOnExit: false`。
- `/mavros/state` 偶尔心跳超时断连零点几秒（约 25 次运行里 1 次），断连期间 `armed: False` → `land.sh` 的「已上锁」判断
  必须同时要求 `connected: True`（已改；以前会在空中误判为已在地面直接退出）。
- **roslaunch 退出后节点会残留**（FAST_LIO、ego-planner、traj_server、px4ctrl、静态 TF、`lio_level.py` 等被 init 收养，每轮约 0.7 GB）：
  2026-11-30 连跑几十轮把宿主机内存耗尽、整机死机。`stop_all.sh` 现在最后会 `pkill -9 -f "[_]_name:="`（roslaunch 起的节点命令行都带
  `__name:=`）；批量测试时每轮之后用 `ps -eo args | grep -c '[_]_name:='` 确认是 0。
- 宿主机重启后 X11 只允许本机用户连接，容器里的 root 弹不出窗口（`sitl.log`：`qt.qpa.xcb: could not connect to display :0`，
  gzclient 崩溃）→ 宿主机执行 `xhost +local:`。
- `stop_all.sh` 里的 `pkill -9 -f rviz` 会匹配任何命令行带 `rviz:=false` 的 shell（包括 `docker exec ... bash -c "...rviz:=false..."`），
  会把调用它的 shell 一起杀掉 → 这种命令写成脚本文件再执行。
- 方块场景的 `asphalt_plane` 是中心在 z=0、0.1 m 厚的方块：7 寸机的碰撞盒只有 8 cm 高，在 z=0 生成会整个埋进去被推到下面
  → `start_sim.sh` 里方块场景生成高度 `SZ=0.1`（比赛场地仍是 0）。
- RViz 的 Orbit 视角 `Yaw=π`、Target Frame=field 时，画面和图纸方向一致（x 朝上，y 朝左），已截图核对过。
- **px4ctrl 只在 AUTO_HOVER 接受 LAND**：CMD_CTRL 时会拒绝 → `land.sh` 每 3 秒重发，等这段轨迹飞完。
- 用 QGC 切走 OFFBOARD 后，无遥控器的 px4ctrl 察觉不到，仍然停留在 AUTO_HOVER/CMD_CTRL → 要重启整套系统。
- ego-planner 航点模式：中间航点进入 `thresh_no_replan_meter`（1 m）范围就切到下一个；飞完最后一个后清掉 trigger、停在原地，不会循环。
- 截图看 RViz：宿主机执行 `DISPLAY=:0 xwd -id <窗口id>`（用 `xwininfo -root -tree | grep RViz` 找窗口 id）。
  xwd 文件头里 bpp=24 但每像素占 4 字节时，要按 "BGR" 模式、stride=bpl 读，否则画面会出现条纹。

## 验证方法（改动后至少跑一遍）
```bash
S=/root/uav_sim_ws/src/mission/mission_scripts
docker exec uav_sim $S/start_all.sh                 # 每一步都应打印 ✓（默认比赛场地）
docker exec uav_sim $S/takeoff.sh
docker exec uav_sim $S/goto.sh 4.5 4.5              # 1.0 m/s 约 13~18 s 到达；外廓(含桨)离柱 0~0.11 m（见「已知问题」）
docker exec uav_sim $S/land.sh
docker exec uav_sim $S/stop_all.sh
docker exec -e MISSION=/root/uav_sim_ws/src/mission/uav_mission/config/waypoints_example.yaml uav_sim $S/start_all.sh   # 航点模式
docker exec -e UAV_WORLD=boxes uav_sim $S/start_all.sh                                                                   # 回归：方块场景
```
地面真值用 `/gazebo/model_states`（模型名 `mid360_drone_350`，field 坐标）。EKF 融合状态：
`cd /opt/PX4-Autopilot/build/px4_sitl_default && ./bin/px4-listener estimator_status_flags`（cs_ev_pos、cs_ev_yaw、cs_rng_hgt 应为 True）。

## 已知问题 / TODO
- **7 寸机在规范场地里避障余量不足（用户 2026-11-30 决定先接受现状）**。围墙贴边后必须穿过 0.707 m 的对角斜缝，
  0.475 m 的 7 寸机即使从正中间过，每侧也只剩约 0.12 m；方形膨胀又只能 ≤ 0.2 m（见上文「地图 / 避障余量」）。
  实测（前倾 25°、1.0 m/s、高度带 1.0~1.4、分辨率 0.05 / 膨胀 0.149）5 次里 3 次擦到柱子：
  goto 外廓离柱 0.055 / 0.001 / 0.108 m（发目标到到达 18.1 / 14.6 / 13.2 s）；示例航点任务 0.004 m（没收敛到终点，差 0.26 m）、
  0（撞柱也碰墙，之后 EKF2 发散、最高飞到 1.67 m 超限高）。分辨率 0.10 / 膨胀 0.10 那组也撞过一次（绕 P4 柱角切过去）。
  调 ego 参数解决不了（方形膨胀的矛盾）；可能的方向：降速后再测、换更小的机架（真机 DolphinRC 7X 在实际场地里是同样的问题）。
- **TODO（用户 2026-11-30 定为待办）：PX4 高度源**。PX4 自己的 Land 落地后有时不上锁（`HGT_MODE=2` 下 6 次里 2 次；测距仪 < 0.2 m 时无效，高度漂）；
  起飞头约 1.2 s 测距仪还 < 0.2 m，EKF 高度最多滞后 0.49 m 再跳回（7 寸模型实测，px4ctrl 用 FAST_LIO 不受影响）。
  v1.13 没有气压计+测距仪同时融合，只有 `HGT_MODE=0`+`RNG_AID` 的切换（水平速度 < `EKF2_RNG_A_VMAX`=1 m/s 才用测距仪，
  MAX_VEL=1.0 时会来回切）；真正多源融合要 v1.14（`EKF2_*_CTRL`/`EKF2_HGT_REF`）。以前在 iris 上测过的方案，都**没有采用**：
  B：`HGT_MODE=3`（视觉）+ `RNG_AID` → 12 秒落地上锁，但在 v1.13 里等于纯视觉定高（EV 分支没有 range aid）；
  C：`HGT_MODE=0`（气压计）+ `RNG_AID` → 飞行中用测距仪定高，32 秒落地上锁，但落地后 z 乱跳。
  下一步：用 7 寸模型把 B、C 各跑一遍对比（起飞瞬态、巡航误差、PX4 Land 上锁时间/成功率），只改 10019。
- **`Ran out of pool` 仍然有**（成因见上文「地图外 = 障碍」「ego 的局部地图」）：单次重规划失败、自动恢复。旧场地前倾后每次飞行
  2~44 条；新场地（分辨率 0.05）正常飞行 0~24 条。方案 1（前倾）没有减少它。方案 ②（短时累积点云的节点喂给 ego）
  **用户 2026-11-30 决定不做**。改 ego 的 A* 起终点处理属于改上游代码，没做。
- 前倾后在**开阔、特征少**的地方 FAST_LIO 水平方向会漂：方块场景终点悬停（前下方是平地、身后是 box_1）误差涨到 0.36~0.64 m
  （水平安装同一位置 0.17 m）。比赛场地四周有墙和柱子，巡航误差 RMS 0.05~0.07 m。
- FAST_LIO 约 0.05~0.1 m 漂移。起飞前静止也可能漂：水平安装、0.5 m 体素时同条件各 3 次新模型 0.005~0.009 m、iris 0.015~0.04 m
  （开 Gazebo GUI 的一次 0.15~0.19 m）；前倾 + 0.5 m 体素 3/3 次漂 0.17 m，改 0.2 m 体素后约 0.035 m；Mid-360 插件的点时间戳是人工排的（0~100 ms）；仿真实时率约 0.9。
- 真机迁移注意：Mid-360**S** 需要更新的 SDK 和 driver（driver 新版才支持 Mid-360s）；`COM_RCL_EXCEPT`、`no_RC`、
  `hover_percentage`、`extrinsic_T=0` 都是仿真专用的。
  前倾安装在真机上同样需要 FAST_LIO remap 到 `/lio/*` + `lio_level.py`（真机 launch 不是 localization.launch，要照着加），
  而且 FAST_LIO 启动时飞机必须放平（世界系按启动时的姿态定，`lio_level.py` 的重力自检会提示）。
- TODO（等用户给需求）：`mission/cloud_self_filter`、录包脚本（`bags/`，比赛要求提交 rosbag）。
