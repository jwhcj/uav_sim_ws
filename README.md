# uav_sim 使用指南

> 适合第一次接触 PX4 / QGC / OFFBOARD 的人：先讲「是什么」，再讲「怎么做、会看到什么、出问题怎么办」。
> 下面的命令都在**宿主机终端**里执行（`docker exec uav_sim ...`）。为了少打字，先设一个变量：
> ```bash
> S=/root/uav_sim_ws/src/mission/mission_scripts
> ```

---

## 0. 一张图看懂这套系统

```
         ┌─────────── Gazebo 仿真世界（会弹 3D 窗口）：5×5 m 比赛场地 ───────────┐
         │ 无人机 mid360_drone_350（7 寸机架）：顶部 Mid-360 激光雷达 + IMU，底部 TF-Luna 测距仪 │
         └──────┬───────────────────────────────────────────┬────────────────────┘
   /livox/lidar │ /livox/imu                                │ 测距值（不经过 ROS，直接给飞控）
                v                                           v
        ┌──────────────┐  /Odometry   ┌─────────────┐  MAVROS   ┌──────────────────────┐
        │  FAST_LIO    │─────────────>│lio_to_mavros│──────────>│ PX4 飞控（软件仿真）  │
        │ (激光定位)    │              └─────────────┘ 视觉位姿   │ EKF2 融合出自身位置   │
        └──┬───────┬───┘                                         └──────────▲───────────┘
           │       │ /cloud_registered（点云）                               │ 姿态 + 油门
 /Odometry │       v                                                         │ （OFFBOARD 模式）
           │  ┌──────────────┐ /position_cmd ┌─────────────┐                 │
           │  │ ego-planner  │──────────────>│  px4ctrl    │─────────────────┘
           │  │ (轨迹规划)    │ 期望位置/速度  │ (位置控制器) │
           │  └──────▲───────┘               └──────▲──────┘
           │         │ 目标点：RViz 2D Nav Goal / goto.sh / 航点文件    │ 起飞/降落：takeoff.sh / land.sh
           └─────────────────────────────────────────────────────────┘ （px4ctrl 也用 /Odometry 做反馈）

QGroundControl（宿主机上的地面站软件）：通过 UDP 直接连 PX4，用来「看状态」和「紧急接管」。
```
Mid-360 是**前倾 25°** 装的：FAST_LIO 算出来的位姿和点云是斜的，`lio_to_mavros` 里的 `lio_level.py` 先把它们旋回水平，再交给规划、控制和飞控。

## 1. 先搞懂几个概念

| 名词 | 是什么 | 在这里起什么作用 |
|---|---|---|
| **PX4** | 开源飞控固件，真机上跑在飞控板里 | 这里用 **SITL**（软件在环）：在电脑上运行同一份飞控程序，传感器和电机由 Gazebo 仿真 |
| **Gazebo** | 物理仿真器 | 模拟飞机、雷达、IMU、测距仪和比赛场地 |
| **MAVROS** | ROS 和 PX4 之间的翻译 | ROS 节点通过 `/mavros/...` 话题和服务跟 PX4 通信 |
| **EKF2** | PX4 内置的状态估计器 | 融合 IMU、外部视觉位置（来自 FAST_LIO）和测距仪，得出 PX4 自己认为的位置 |
| **FAST_LIO** | 激光雷达惯性里程计 | 用雷达和 IMU 算出飞机位置 `/Odometry`，同时输出点云 `/cloud_registered` |
| **ego-planner** | 局部轨迹规划器 | 你给目标点，它根据点云规划一条避开障碍物的平滑轨迹 |
| **px4ctrl** | 位置控制器 | 把轨迹转换成「姿态 + 油门」指令发给 PX4；负责自动起飞和降落 |
| **QGC**（QGroundControl） | 地面站软件 | 看飞控状态、警告、参数；必要时切模式接管飞机 |
| **解锁 / 上锁**（Arm / Disarm） | 电机允许转 / 禁止转 | 解锁后电机开始转，上锁后电机停转 |

### PX4 飞行模式（这里会接触到的）

| 模式 | 谁在控制 | 在这套仿真里 |
|---|---|---|
| **OFFBOARD** | 外部电脑（px4ctrl）通过 MAVROS 持续发指令，PX4 照着执行 | ✅ 正常飞行就在这个模式下，由 `takeoff.sh` 自动进入，**不要在 QGC 里手动切** |
| **Hold**（悬停） | PX4 自己，用 EKF2 定位原地悬停 | ✅ 可在 QGC 里切，用于接管 |
| **Land**（降落） | PX4 自己，原地降落 | ✅ 紧急接管用（有一个已知问题，见第 9 节） |
| **Takeoff**（起飞） | PX4 自己，起飞到 2.5 m | 只在第 8 节的练习里用 |
| Position / Altitude / Manual / Stabilized / Acro | 需要遥控器摇杆 | ❌ **不要切**，没有遥控器会立刻触发失控保护 |
| Return（返航） | PX4 自己 | ❌ 不建议，它会先爬升到返航高度 |

### OFFBOARD 是怎么回事
- 意思是「飞控听外部电脑的」。外部电脑必须**持续不断**地发指令（px4ctrl 最高 100 Hz），PX4 才会执行。
- 指令中断超过 1 秒（`COM_OF_LOSS_T`），PX4 会认为外部电脑出事了，自动切到 **Land 原地降落**，飞机不会乱飞。
- 标准步骤是：先持续发指令 → 切 OFFBOARD → 解锁。px4ctrl 收到起飞指令后会自动完成这三步。
- 真机上 OFFBOARD 一般要用遥控器拨杆授权；这里没有遥控器，所以 px4ctrl 开了 `no_RC`，PX4 也设了 `COM_RCL_EXCEPT=6`。

### px4ctrl 的状态（日志里能看到）
`MANUAL_CTRL`（地面待命）→ 收到起飞指令 → `AUTO_TAKEOFF`（怠速 3 秒后爬升 1 m）→ `AUTO_HOVER`（悬停）
→ 收到规划轨迹 → `CMD_CTRL`（跟踪轨迹）→ 轨迹飞完回到 `AUTO_HOVER` → 收到降落指令 → `AUTO_LAND` → 落地上锁，回到 `MANUAL_CTRL`。
**px4ctrl 只在 `AUTO_HOVER`（悬停）时接受降落指令**，正在飞一段轨迹时会拒绝（见第 3 节第 5 步）。

---

## 2. 每次开机后的准备（只做一次）
```bash
xhost +local:            # 允许容器在桌面上弹窗口。宿主机每次重启后都要重新执行
docker start uav_sim     # 启动容器（容器设置的是不自动启动）
```
**可选：设置快捷命令**。把下面几行加到宿主机的 `~/.bashrc` 末尾，然后执行 `source ~/.bashrc`：
```bash
export S=/root/uav_sim_ws/src/mission/mission_scripts
alias uav_start='docker exec uav_sim $S/start_all.sh'
alias uav_takeoff='docker exec uav_sim $S/takeoff.sh'
alias uav_land='docker exec uav_sim $S/land.sh'
alias uav_stop='docker exec uav_sim $S/stop_all.sh'
uav_goto() { docker exec uav_sim $S/goto.sh "$1" "$2"; }
alias uav_shell='docker exec -it uav_sim bash -c "source $S/env.sh; exec bash"'   # 进入容器并加载好 ROS 环境
```

---

## 3. 一次完整的飞行（手动给目标）

### 第 1 步：启动
```bash
docker exec uav_sim $S/start_all.sh
```
- 大约 1 分钟，终端打印 `[1/2]`、`[2/2]`、`[3/3]`，每一步后面都应该是 `✓`。
- 弹出两个窗口：**Gazebo**（比赛场地：9 根灰色柱子、贴着场地边线的半透明白色围墙、地面网格线、两块蓝色起降区）和 **RViz**（约 5 秒后才出现，第 4 节详细介绍）。
- 默认场景是比赛场地。要用以前那个 4 个方块的测试场景：`docker exec -e UAV_WORLD=boxes uav_sim $S/start_all.sh`

### 第 2 步（推荐）：打开 QGC 看着
在宿主机打开 QGroundControl（应用菜单里找，或终端输入 `QGroundControl`），它会自动连上，见第 6 节。

### 第 3 步：起飞
```bash
docker exec uav_sim $S/takeoff.sh
```
QGC 里模式变成 **Offboard**、状态变成**已解锁** → 螺旋桨怠速约 3 秒 → 爬升到离地约 1.1 m 悬停。终端打印「✓ 已起飞并悬停」，大约 10 秒。

### 第 4 步：给目标点（三选一）
- **RViz**：点顶部工具栏的 **2D Nav Goal**（快捷键 `G`），在场地上**按住左键拖一下**再松开，起点就是目标位置，方向不影响。
- **命令**（场地坐标，单位 m）：`docker exec uav_sim $S/goto.sh 4.5 4.5`
- **航点任务**：见第 5 节。

飞机会自己规划、绕开柱子飞过去，到了之后悬停；然后可以接着给下一个目标。
- **飞行高度**：手动目标固定飞到规划坐标 1 m（离地约 1.1 m），这是 ego-planner 代码里写死的。要指定高度，用航点任务。
- **高度带**：规划器只在 Mid-360 离地 **1.0 ~ 1.4 m** 之间找路，所以不会从 1.5 m 高的柱子上方翻过去，也不会超过比赛 1.5 m 的限高、不会压到地面附近。

### 第 5 步：降落
```bash
docker exec uav_sim $S/land.sh
```
- 如果飞机正在悬停，会马上原地降落，落地后自动上锁，打印「✓ 已落地并上锁」。
- 如果飞机**正在飞向目标**，px4ctrl 会拒绝降落。这时脚本会打印「正在飞向目标…继续等待」，等这段轨迹飞完、回到悬停后自动开始降落。
  需要**立刻**降落的话，用 QGC 切 Land（第 6 节）。
- 落地后可以再次 `takeoff.sh`。

### 第 6 步：关闭
```bash
docker exec uav_sim $S/stop_all.sh
```
**每次重新 start 之前都要先 stop**。QGC 可以一直开着。

---

## 4. RViz 怎么看（`uav_mission/rviz/uav_sim.rviz`）

默认视角与比赛图纸方向一致：**场地原点在右下角，x 轴朝上，y 轴朝左**。左侧 Displays 面板里每一项都可以勾选开关：

| 显示项 | 是什么 |
|---|---|
| Field grid 5x5m | 场地网格，1 m 一格，和图纸上的格子一一对应 |
| Field origin | 场地原点坐标轴（红 = x，绿 = y，蓝 = z） |
| Takeoff point / FAST_LIO origin | 起飞点 (0.5, 0.5)，也是 FAST_LIO 和规划器坐标系的原点 |
| **Drone** | 飞机模型（蓝色四旋翼），位置来自 FAST_LIO |
| **Flown path** | 绿线，已经飞过的路径 |
| **Planned trajectory** | 橙线，规划器**当前要飞的轨迹**（就是控制器实际跟踪的那条曲线） |
| Goal / waypoints | 目标点、航点（小球） |
| Lidar scan | 当前一帧雷达点云，按高度着色 |
| Planner obstacle map | 规划器眼中的障碍物（0.05 m 小方块，已按约 0.15~0.2 m 膨胀，半透明） |

视角操作：左键拖动 = 旋转，中键拖动（或 Shift + 左键）= 平移，滚轮 = 缩放。看丢了就点右侧 Views 面板里的 **Zero** 回到默认视角。
（Fast-Drone-250 自带的 `default.rviz` 是给 VINS 用的：没有飞机模型，所谓「轨迹」实际显示的是 B 样条控制点的连线，所以这里另做了一份配置。）

### 查看任意位置的坐标
- **RViz**：点工具栏的 **Publish Point**，然后把鼠标移到点云或障碍物上，**窗口底部状态栏会显示该点的坐标**
  （场地坐标系，就是比赛图纸的坐标）。点一下会把这个点发布到 `/clicked_point`，
  可以在 `uav_shell` 里用 `rostopic echo /clicked_point` 查看。
  注意：只能在「有东西」的地方取点，比如点云、障碍物方块；空白地面上没有可以拾取的几何体。
- **RViz 量距离**：工具栏的 **Measure**，依次点两个点，状态栏会显示它们之间的距离。
- **Gazebo**：Gazebo 的世界坐标**就是**场地坐标。在 3D 窗口里点选一根柱子或飞机，左侧 World 面板 → Models → 该模型 → pose 就是它的坐标。
  Gazebo 没有「鼠标指到哪里就显示坐标」的功能，要查任意点请用 RViz。
- **飞机当前位置（场地坐标）**：在 `uav_shell` 里执行 `rosrun tf tf_echo field body`

---

## 5. 航点任务（比赛用：提前写好航点，起飞后自动按顺序飞）

1. 复制示例文件，然后编辑（**场地坐标**，z 是离地高度，必须在 1.0 ~ 1.4 m 之间）：
   ```bash
   docker exec uav_sim cp /root/uav_sim_ws/src/mission/uav_mission/config/waypoints_example.yaml /root/uav_sim_ws/src/mission/uav_mission/config/my_mission.yaml
   docker exec -it uav_sim nano /root/uav_sim_ws/src/mission/uav_mission/config/my_mission.yaml
   ```
   ```yaml
   waypoints:
     - [2.6, 1.0, 1.2]
     - [4.5, 4.5, 1.2]    # 最后一个航点 = 降落区
   ```
2. 用航点任务模式启动（终端会打印每个航点从场地坐标换算到规划坐标的结果）：
   ```bash
   docker exec -e MISSION=/root/uav_sim_ws/src/mission/uav_mission/config/my_mission.yaml uav_sim $S/start_all.sh
   ```
3. `takeoff.sh`：起飞到位约 2 秒后，px4ctrl 会自动发出开始信号，飞机按顺序飞所有航点，飞完后停在最后一个航点上空。
4. `land.sh`：在终点降落。

ego-planner 的航点规则：
- **中间航点**：飞到离它 1 m 以内就切到下一个，不会精确经过；需要精确经过就多加几个点，或者调 `fsm/thresh_no_replan_meter`。
- **最后一个航点**：会精确到达。
- 航点不要放在障碍物的膨胀范围内（膨胀是方形的，x、y 方向各离柱子、围墙表面 > 0.3 m 才保险，最好 ≥ 0.5 m）。
- 航点高度 z 要在规划高度带里面，离上下界都至少 0.15 m；正好等于下界也会被当成障碍物（示例航点用的是 1.2 m）。
- 航点数量不限。
- 航点任务模式下，RViz 的 2D Nav Goal 不起作用。

实测（7 寸模型，雷达前倾 25°，示例任务，最大速度 1.0 m/s，高度带 1.0~1.4 m，新场地）：**不可靠**，2 次里 1 次外廓擦到柱子、没收敛到终点，1 次撞柱。原因见第 13 节。

---

## 6. QGroundControl（QGC）怎么用

### 连接
打开 QGC 就行，什么都不用设：仿真里的 PX4 会把数据发到 UDP 14550 端口，QGC 默认就监听这个端口。连上后左上角会显示飞行模式和就绪状态。

### 主要看这几样
| 位置 | 内容 |
|---|---|
| 左上角 | 当前飞行模式（Offboard / Hold / Land …）和是否解锁 |
| 顶部消息图标 | **PX4 发出的所有提示和警告**，排查问题最有用 |
| Q 图标 → Vehicle Setup → Parameters | 查看参数，例如 `EKF2_AID_MASK`、`EKF2_HGT_MODE`、`COM_RCL_EXCEPT`。**只看不改**（改动会保存进 PX4，影响下次启动）|
| Q 图标 → Analyze Tools → MAVLink Inspector | 原始数据，例如 `DISTANCE_SENSOR` 就是测距仪读数 |

地图上的飞机位置不对是正常的：仿真里没用 GPS，PX4 只有相对起飞点的本地坐标。关于 GPS、遥控器的提示也可以忽略。

### 紧急接管
点左上角的模式名称 → 选 **Land**（原地降落）或 **Hold**（原地悬停），PX4 会立即接管。
接管之后，px4ctrl 察觉不到自己已经不在控制了，所以要**先 `stop_all.sh` 再 `start_all.sh`**，才能再用 px4ctrl 飞。

### 不要做的操作
- ❌ 切 Position / Altitude / Manual / Stabilized / Acro（需要遥控器）
- ❌ 手动切 Offboard，或在 px4ctrl 控制时手动解锁/上锁
- ❌ 在空中点上锁（Disarm）：电机会直接停转
- QGC 的 Takeoff（起飞）按钮在这套仿真里没有实测过，起飞请用脚本。

---

## 7. 怎么调速度
默认最大速度 1.0 m/s（Fast-Drone-250 真机配置是 0.5 m/s）。启动时用环境变量调整即可，不需要改文件：
```bash
docker exec -e MAX_VEL=0.5 -e MAX_ACC=6.0 uav_sim $S/start_all.sh
```
| 参数 | 作用 | 默认 | 建议 |
|---|---|---|---|
| `MAX_VEL` | 规划轨迹的最大速度（m/s）| 1.0 | 新场地、7 寸模型、雷达前倾实测 1.0：goto 发目标到到达 13~18 s，实际峰速 1.3~1.5 m/s，外廓离柱子 0~0.11 m（会擦柱子，见第 13 节）。2.5 是 2026-11-30 炸机那次用的值 |
| `MAX_ACC` | 最大加速度（m/s²）| 6.0 | 一般不用改；轨迹转弯太急可以调小 |
| `FLY_Z_MIN` / `FLY_Z_MAX` | 规划高度带（Mid-360 离地，m）| 1.0 / 1.4 | 上限：比赛限高 1.5 m（机身最高点约比 Mid-360 中心高 4 cm），也必须低于柱子高度（1.5 m），否则会从柱子上方飞过。**雷达前倾时下限不要低于 1.0**：0.5 时实测撞过一次柱子（身后的柱子雷达看不到，见第 13 节）。航点高度要在带内 |

速度相关、但需要改文件才能调的参数：
- 起飞速度和起飞高度：`planning_control/px4ctrl/config/ctrl_param_fpv.yaml` 里的 `takeoff_land_speed`（0.3 m/s）和 `takeoff_height`（1 m）。
- 控制器增益和最大倾角：同一个文件里的 `gain/Kp*`、`gain/Kv*`、`max_angle`。速度调得很快、跟踪跟不上时再考虑。
- 规划前视距离：`mission/uav_mission/launch/planning_control.launch` 里的 `planning_horizon`（6 m）。

速度越快，FAST_LIO 的去畸变误差（第 10 节）和轨迹跟踪误差都会变大。所以每次提速后都要看一下 RViz 里的绿线（实际飞过的）和橙线（规划的）是否贴合。

---

## 8. 练习：只用 PX4 自己的自动控制飞（不用 px4ctrl 和 ego-planner）
```bash
docker exec uav_sim $S/start_sim.sh       # 只启动仿真和定位（含 RViz）
docker exec uav_sim bash -c "source $S/env.sh; rosservice call /mavros/set_mode '{custom_mode: AUTO.TAKEOFF}'; rosservice call /mavros/cmd/arming 'value: true'"
#   QGC 显示 Takeoff → 自动爬升到 2.5 m → 切到 Hold 悬停
docker exec uav_sim bash -c "source $S/env.sh; rosservice call /mavros/set_mode '{custom_mode: AUTO.LAND}'"
docker exec uav_sim $S/stop_all.sh
```

---

## 9. 出问题时怎么办

### 飞行中的紧急情况（按优先顺序）
1. `land.sh`：飞机在悬停时马上降落；正在飞一段轨迹时，要等这段飞完。
2. **QGC 切 Land 或 Hold**：立刻由 PX4 接管。
3. `stop_all.sh`：直接停掉整个仿真（只有仿真里能这么做）。

### 已知问题：PX4 自己的 Land 落地后有时不上锁
- 现象：用 QGC 切 Land 降落，飞机已经停在地上了，却一直是**已解锁**状态。
- 原因：测距仪离地小于 0.2 m（TF-Luna 的最小量程）时测不出距离，而 PX4 只用测距仪定高，于是高度估计会漂。
  原配置下实测 6 次里出现了 2 次。`land.sh` 不受影响。
- 处理：确认飞机在地面上，然后执行强制上锁（空中执行会直接停桨！这条命令还没在卡住状态下实测过）：
  ```bash
  docker exec uav_sim bash -c "source $S/env.sh; rosservice call /mavros/cmd/command '{command: 400, param1: 0, param2: 21196}'"
  ```
  不行就直接 `stop_all.sh`。

### 常见问题排查
| 现象 | 可能原因 / 处理 |
|---|---|
| 不弹 Gazebo / RViz | 宿主机重启后没执行 `xhost +local:`。执行后 stop 再 start |
| `start_all.sh` 提示「仿真已经在运行」 | 先 `stop_all.sh` |
| 卡在「等待 MAVROS 连上 PX4」 | 看 `sitl.log`；出现 `Exiting NOW` 说明 PX4 退出了，stop 再 start |
| `takeoff.sh` 失败 | 脚本会打印 px4ctrl 的提示。常见的 `Reject AUTO_TAKEOFF` 原因：飞机不是静止状态，或者起飞前已经点过目标。stop 后 start 重来 |
| 给了目标飞机不动 | 必须先起飞；目标不能在障碍物里；看 `ego_px4ctrl.log` 里的 `[FSM]` 行。航点任务模式下手动目标无效 |
| 日志里有 `drone is in obstacle` | 飞机离障碍物太近（小于约 0.2 m）或掉出高度带时规划会失败。偶尔出现属正常，持续出现就 land 后重飞 |
| RViz 里看不到障碍物方块 | 规划器要起飞后才有地图 |
| 一直刷 `IMU/ODOM frequency lower than 100Hz` | 正常警告，不影响 |
| QGC 连不上 | 仿真要先启动；UDP 14550 不能被别的程序占用 |

---

## 10. 坐标系
| 坐标系 | 原点 | 谁在用 |
|---|---|---|
| `field` | 场地右下角（起飞那一侧），x 朝图纸上方，y 朝左，z = 离地高度 | 比赛图纸、Gazebo 世界、RViz 显示、`goto.sh`、航点文件 |
| `world` | 起飞点上方 0.12 m（FAST_LIO 启动时 Mid-360 的位置），水平 | ego-planner、px4ctrl、`/Odometry`、`/cloud_registered` |
| `camera_init` | 同一个原点，但跟着前倾 25° 的雷达是斜的 | FAST_LIO 内部（原始输出在 `/lio/*`，由 `lio_level.py` 转成 world）|

`field → world` 只差一个平移 (0.5, 0.5, 0.12)。RViz 的 2D Nav Goal、`goto.sh` 和航点文件都会自动完成换算。
真机上 FAST_LIO 的原点是**通电启动时**的位置和朝向，所以必须在起飞区、机头朝场地 x 方向启动。

## 11. 常用查看命令（先 `uav_shell` 进入容器）
```bash
rostopic hz /livox/lidar /livox/imu /Odometry            # 约 10 / 200 / 10 Hz
rostopic echo -n1 /mavros/state                          # connected / armed / mode
rosrun tf tf_echo field body                             # 飞机在场地坐标系里的位置
rostopic echo /clicked_point                             # RViz Publish Point 点到的坐标
cd /opt/PX4-Autopilot/build/px4_sitl_default
./bin/px4-listener estimator_status_flags | head -40      # cs_ev_pos / cs_ev_yaw / cs_rng_hgt 应为 True
./bin/px4-listener distance_sensor                        # 测距仪（地面上会停在最小值 0.2）
```

## 12. 文件都在哪（容器内）
| 内容 | 位置 |
|---|---|
| 一键脚本 | `src/mission/mission_scripts/`：start_all / start_sim / takeoff / goto / land / stop_all |
| 启动文件、RViz 配置、FAST_LIO 仿真参数、航点文件 | `src/mission/uav_mission/`：`launch/`、`rviz/`、`config/` |
| 雷达倾角 | SDF 里 `mid360_link` 的 pitch（0.4363 = 25°）和 `uav_mission/launch/localization.launch` 的 `lidar_pitch_deg` 必须一致 |
| 飞机模型 | `src/simulation/mid360_drone_350/models/mid360_drone_350/mid360_drone_350.sdf`（7 寸机架，尺寸/质量/电机参数见文件开头注释）|
| 比赛场地 | `src/simulation/mid360_drone_350/worlds/competition_field.world`。由 `scripts/gen_competition_field.py` 生成，可用参数改柱子尺寸/高度、墙高、墙离场地边的距离、墙的透明度、天花板高度，例如 `python3 .../gen_competition_field.py --wall-transparency 0.5` |
| 运行日志 | `/root/uav_sim_ws/logs/`：`sitl.log`（PX4 / Gazebo）、`localization.log`（FAST_LIO / 位姿转发 / RViz）、`ego_px4ctrl.log`（规划 + 控制）|
| PX4 机架参数 | `/opt/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/10019_mid360_drone_350`（改完要重新编译 PX4，见 CLAUDE.md）|
| PX4 保存的参数（在 QGC 里改过的值） | `/root/.ros/eeprom/parameters_10019`，删掉就恢复默认 |
| 给 AI 助手看的说明 | `/root/uav_sim_ws/CLAUDE.md` |

手动录包（录包脚本还没写）：在 `uav_shell` 里执行
`rosbag record -O /root/uav_sim_ws/bags/test.bag /livox/lidar /livox/imu /Odometry /cloud_registered /position_cmd /mavros/local_position/pose /mavros/state`
（Ctrl+C 停止；点云数据量很大，容器所在磁盘只剩十几 GB）。

## 13. 已知限制
- **仿真飞机按 DolphinRC 7X（7 寸长 X，轴距 295 mm，1.45 kg）建模**：含桨外廓 0.40 × 0.37 m，对角 0.475 m（原来的 iris 是 0.77 m）。
- **Mid-360 前倾 25° 安装**：正前方能看到 -32°（地面和柱子下半截都看得到），但**身后低于水平的地方看不到**，
  而规划器的障碍物地图只有当前这一帧（没有记忆）→ 身后的柱子会从地图里消失。所以高度带下限要保持 1.0 m。
  切回水平安装做对比：见 CLAUDE.md「仿真机架」。
- **7 寸机在规范场地里避障余量不足（已知、暂时接受）**：围墙贴边后，去降落区必须穿过柱角对柱角 0.707 m 的斜缝，
  0.475 m 的 7 寸机从正中间过每侧也只剩约 0.12 m；规划器的方形膨胀又只能设到约 0.15~0.2 m（再大斜缝就被封死、规划不出路），
  小于桨尖半径，绕柱角时会贴着切过去。实测 1.0 m/s：goto 3 次外廓离柱 0.055 / 0.001 / 0.108 m，航点任务 2 次 1 次擦柱、1 次撞柱。
  真机 DolphinRC 7X 在实际场地里是同样的问题。
- **规划日志里偶尔会有 `Ran out of pool` / `a star error`**（单次重规划失败、下一次自动恢复）。
  原因：高度带以外在规划器眼里都是障碍物，带又比较薄。前倾没有减少它；给规划器加「记忆」（累积点云）的方案暂不做。
- 前倾后在开阔、没什么东西的地方（例如方块场景）FAST_LIO 水平方向会漂 0.3~0.6 m；比赛场地四周有墙和柱子，没有这个问题。
- 比赛场地的围墙贴着 5×5 m 边线、80% 透明（只是外观，雷达照样扫得到）；4 m 高处还有一层只有碰撞、看不见的天花板（理由见 CLAUDE.md）。
- PX4 自己的 Land 有时落地后不上锁（第 9 节）。
- FAST_LIO 有约 0.1 m 的漂移（偶尔起飞前静止时就漂到 0.15~0.2 m，这时到点后真实位置会差这么多）；Mid-360 仿真插件的点时间戳是人工排的，快速飞行时会带来少量去畸变误差。
- 仿真实时率约 0.9。
- 还没实现：点云自滤除（`mission/cloud_self_filter`）、录包脚本。
