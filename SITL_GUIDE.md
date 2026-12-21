# Sunray-150 城市燃气管网巡检 · 整机仿真交付说明

本阶段在原 SunrayLab 上新增了官方机体飞行入口。原简化动力学实验保留在 results/trial-SJmvN3qj，旧说明见 README.md。本文只统计新的 Gazebo Classic、PX4 SITL、MAVROS、官方 MID-360 插件联合运行结果。所有气体读数均为合成无量纲数据。

## 先看结果

用本地浏览器打开 Replay.html，选场景后按播放。初巡轨迹为绿色，回访为黄色，返航为蓝色。截取的回放从悬停后开始，到进入降落前结束。SITL.png 是动态飞行中采集的 PX4 uORB 与任务日志监视页截图，Track.png 是回放截图。本批使用无界面 gzserver，没有 Gazebo 三维窗口录像。Statistics.html 可离线查看定位和点云统计。

|整机记录|巡检到点|初巡|巡检至返航点|平均横向偏差|最小水平净距|合成气源匹配|回访到点|
|---|---:|---:|---:|---:|---:|---:|---:|
|静态三柱 fleet-FRk4kUKe|6/6|47.36 s|78.85 s|9.27 cm|3.59 cm|2/2|2|
|途中加柱 fleet-OPJ92rq5|6/6|48.38 s|81.68 s|12.38 cm|4.89 cm|2/2|2|
|分叉弯道 fleet-WVJ9fzV4|8/8|39.60 s|56.13 s|7.26 cm|51.24 cm|无源，零误报|0|

三组均记录起飞、悬停、降落和自动上锁。每个目标按水平距离小于 9.5 cm 判到达。分叉场景往返各经过一次交点，弯道用三段弦近似四分之一圆。前三组主线均有 5/5 段被 PCL 支持，分叉场景另核验 1 条支线。动态场景 30 个悬停样本平均高度 1.061 m，高度标准差 0.66 cm。降落上锁位置约为 (0.385, 0.399, 0.041) m，与起飞点水平相差约 23 cm，未验证精确降落。

计时口径取 flight.csv 首行到最后一个初巡目标或返航点，不含启动、起飞、悬停、落地。report.json 的 elapsed 还包括预采点云。平均偏差按初巡样本到最近管段的平面距离计算，包含从悬停点到管首的接近过程。净距按轨迹线段到圆柱轴线最短距离减柱半径 0.15 m 和机体估算半径 0.15 m，新增柱只从添加时刻计入。该近似不覆盖姿态扫掠或采样间所有运动。最小余量偏小，不能外推为真机安全距离。

动态任务在 Gazebo 时间 50.56 s 收到添加成功回执，50.588 s 对应的最新机体状态下识别到新柱，50.64 s 记录新路径。按未取整日志算，回执至路径更新间隔 84 ms。各时间源为仿真时钟，不能当作硬件端到端延迟。第 3 个固定柱稍后才被识别。动态两处弧长估计为 0.62286 和 3.64500 m，真值 0.62 和 3.62 m。第二处回访点为避柱向侧面偏移 22 cm。回访验证到点，不做二次实测确认。

## 在现有电脑上运行

- 解压后保留 SunrayLab 内部目录结构，双击其中的 Patrol.cmd。默认动态场景，Windows 入口使用 WSL 发行版 Ubuntu-20.04、用户 jiao。每轮分配独立的 ~/sunray-lab/fleet-*，本机编译文件不覆盖。查看 results/fleet-*/audit.json 的 passed 和退出状态，成功后可打开本轮 Replay.html。
- WSL 在 SunrayLab 下可选运行下列任一场景。各轮顺序执行，不与 Connect.cmd 或其他 PX4 仿真同时启动。脚本会在本机端口被占用时中止。
  
      bash run_patrol.sh dynamic
      bash run_patrol.sh static
      bash run_patrol.sh branch

- 被动连接验证用 bash connect.sh 和 python3 audit_connection.py。批次 inspect/connect-v78oVNy7 记录 SUNRAY_SITL_TELEMETRY_PASS、SITL_EXIT=0、TILT_EXIT=0。MAVLink 插件对地址再次转换字节序时，sitl_probe.py 在临时 SDF 补偿，并核对回环监听。首轮遥测中的 xy_valid 为假，官方机型默认 EKF2_GPS_CTRL=0、EKF2_EV_CTRL=15，新增 vision_sim.py 将机体位姿转换为起点相对外部视觉输入。飞行测试取到有效水平位置。未改厂商仓库和真机参数。
- 一键脚本检查本机 ROS 和 Gazebo 端口 11806、11807 及 TCP 4560。MAVROS 使用 127.0.0.1 UDP 14540 与 14580，GCS 为空。只在本次 PX4 日志确认仿真连接、ROS 仿真时间和指定 FCU 地址匹配时发仿真指令。禁止改指向真实飞控。发生异常先看 task.log、vehicle.log、server.log、mavros.log、ego.log 和 pcl.log。exit.txt 记录仿真进程结果，独立审计另行判定。

## 环境与依赖

在本机 WSL 2 Ubuntu 20.04.6、ROS Noetic、Gazebo 11.15.1、MAVROS 1.20.1、PCL 1.10、C++17、Python 3.8、NumPy 1.24.4、SciPy 1.10.1 验证。工程包含自研源码、启动文件、旧版环境脚本、原始记录和回放。官方源码、编译产物及虚拟环境沿用本机，不随包分发。

1. 新环境参考 Sunray20/README.md 的基础安装和 SunrayLab/deps.sh 的软件包清单。ROS 需 gazebo_ros、mavros、mavros_extras、pcl_ros、catkin 等。当前环境已具备，不需要重装。
2. 官方仓库版本与链接见 SunrayLab/README.md 和 model_manifest.json。要求 ~/sunray-lab/Sunray 含 Simulation 及 External_Module/geographic-lib/geoids/egm96-5.pgm，~/sunray-lab/px4/build/px4_sitl_default 含 bin/px4 和 build_gazebo-classic，ros_build/devel 含 Livox 插件、traj_utils 和 EGO 节点。旧版 prepare.sh、compile.sh、sitl.sh 记录各步骤，未在全新电脑复装验证。
3. 脚本搜索 ~/sunray-sim-runs/run-*/env/bin/python 中可导入 SciPy 的解释器。本机使用 run-2ZuSIBSL。PCL 优先复用 ~/sunray-lab/trial-SJmvN3qj/ws，缺失时 fleet.sh 在临时目录编译；独立 matrix.sh 使用原工作空间。移动机器后须恢复相同依赖路径或调整变量。

## 消息、坐标与模块

    Gazebo uav1 → /gazebo/model_states → vision_sim.py → /mavros/vision_pose/pose → PX4 EKF
        ↑                                   ↓ 原点 (0.5,0.6,0.041) m
        └── TCP 4560 ↔ PX4 SITL ↔ MAVROS ↔ /mavros/local_position/odom、imu/data、state
    官方 Livox → /uav1/livox/lidar → airloop.py（刚体变换、地面高度筛选）
        ├─ /lab/scans → pipe_cylinder_node → tracks.csv → bridge.supported → joint_fit
        ├─ /lab/world + /lab/odom + /goal_1 → EGO → /drone_0_planning/bspline
        └─ 圆柱障碍拟合 → planner.route ─┬─ 融合可用曲线 → patrol.py
    初巡轨迹 → gas.simulate → joint_fit ─┘  回访与返航目标 → /mavros/setpoint_position/local

C++ 负责 Gazebo 插件、Livox 扫描、PCL 圆柱拟合与跟踪、EGO 核心和 MAVROS。Python 负责 ROS 任务接口、目标状态机、点云变换与聚类、局部路径、气体仿真、估计、回访、审计和回放。core/sensor.cc 与 mission.py 继续服务旧简化模型，不参与这里的机体控制。

全局 map 与 EGO world 在本实验共用 ENU 轴和原点，米制；PX4 uORB 原生局部位置为 NED，MAVROS 做转换。任务记录以 ROS 仿真秒为单位，tracks.csv 使用整型纳秒。雷达取最近的 Gazebo 位姿配准，没有逐点去畸变。飞行姿态和位置控制使用 PX4，外部视觉、配准、规划里程计及位置修正依赖仿真真值，尚未验证纯机载定位。

固定机位每种俯仰角采集 20 帧，0°、45°、90° 每帧平均近管点为 0、32、59.95。飞行模型关闭相机，在临时 Livox 模型把激光传感器俯仰改为 90°，保留 IMU 与机身，光心偏移为 (0.036, −0.0155, 0.175) m。筛选 0.4 至 8 m 回波，平地高度 0.012 至 0.085 m 累积最多 18 帧，0.24 至 1.52 m 用于障碍检测。该高度截取仅适用已知平地。tracks.csv 中 observed=1 表示当前观测，axes.csv 用中心、方向和长度导出圆柱轴线两端。已知管网顶点提供巡检顺序，识别结果约束反演管段，暂不支持未知地图从零建图。

EGO 收到点云、里程计和子目标。任务层在新曲线方向一致且前视步长向量与自研路径步长之差小于 0.22 m 时，以 55% 权重融合，否则使用可见图路径。静态、动态、分叉分别有 152/987、102/1019、324/710 行使用曲线。两组多柱日志均出现 EGO EMERGENCY_STOP，任务层仍可按自研路径前进。新增柱的绕行由自研规划器触发。当前方案不能证明 EGO 独立完成避障，紧停仲裁应列为下一阶段优先项。


## 气体与感知的独立复验

整机初巡完毕后，按刚飞过的轨迹批量合成浓度，拟合结果在同一次飞行里驱动回访。气体探头位置近似为机体坐标直接减 0.25 m 高度，不随姿态旋转。主任务使用一阶响应与噪声，没有额外注入通信延时。气体真值供模拟与评分，反演在有点云支持的段上搜索，最多估计三个源。用弧长一对一匹配，容差 0.25 m。

下表均复用 fleet-OPJ92rq5 初巡轨迹，不计为新增整机飞行。每套 0、1、2、3 源各 12 组，种子 2000 至 2011，两套无源对照相同。每组风矢量在 (0.45,0.06) m/s 基础上各分量扰动 ±0.045，响应时间 0.20 至 0.46 s，延时 20 至 120 ms，按 40 ms 补偿。合成噪声标准差 0.008，随机丢弃约 6% 浓度样本，并叠加线性位置漂移。两套抽样消耗的随机数不同，不构成仅改变单个变量的配对实验。

|实验|真源匹配|误报数|漏报数|召回率|漏报率|至少一次误报的组占比|
|---|---:|---:|---:|---:|---:|---:|
|固定源位合计|72/72|0|0|100%|0%|0/48|
|随机无源|0/0|0|0|不适用|不适用|0/12|
|随机单源|9/12|1|3|75%|25%|1/12|
|随机双源|18/24|0|6|75%|25%|0/12|
|随机三源|25/36|4|11|69.44%|30.56%|3/12|

固定源从 0.62、3.62、6.68 m 依次取值。随机源最小间隔 0.45 m。随机组共 52/72，召回率 72.22%，漏报率 27.78%，误报占全部报出点的 5/57。匹配成功的单、双、三源平均误差为 1.93、2.51、2.45 cm。误差统计不包括漏报。另做 12 轮双源风向突变试验，每轮把初巡按样本数三等分并分别改变风矢量，拟合器仍假设常风。匹配 22/24，漏报 2，误报 10，成功匹配平均误差 8.23 cm。需要优先处理时变风下的伪峰与不确定性。

- results/matrix-WRRUlfDa 存放固定源、PCL 回放与表格，results/random-0ZvMLlaP 为随机源，results/gusts-9tXNoDXQ 为变风。matrix.csv 为逐组结果，metrics.json 为汇总，gusts.csv 保存三段风矢量。固定源原始 CSV 未单列真值，按上面的顺序取值。
- 官方低空点云在 clouds.npz 中按累积窗口存档。回放 174 个窗口中，146 个有实际跟踪观测。约 30% 窗口丢失、1.5 mm 点噪声、最多 4 cm 横向坐标漂移一起注入时，三组仍支持全部五段。遮去 1.7 至 2.3 m 的 x 区间后，第 2 段丢失，剩余 4/5。该遮挡试验为相同掩膜的重复。独立生成的直管、曲管、分叉表面点云也由同一 C++ 节点处理，每形状 3 个种子，曲管每 10 帧有 8 至 9 帧观察到局部圆柱。不能据此认定曲率或分叉拓扑已从点云恢复。
- 重跑原始批次审计和压力测试，在 SunrayLab 的 WSL 终端执行。下列命令中的临时目录用于避免覆盖旧实验。

      py=$HOME/sunray-sim-runs/run-2ZuSIBSL/env/bin/python
      "$py" test_fleet.py
      python3 test_archive.py
      bash matrix.sh results/fleet-OPJ92rq5
      base=$PWD
      dir=$(mktemp -d "$base/results/extra-XXXXXXXX")
      (cd "$dir" && export OPENBLAS_NUM_THREADS=1 && "$py" "$base/core/matrix.py" random "$base/results/fleet-OPJ92rq5" && "$py" "$base/core/wind_test.py" "$base/results/fleet-OPJ92rq5")

## 排错记录和下一步

旧批次 fleet-kAz5TnMq 中规划膨胀半径大于管线顶点至柱心距离，触发提前降落。随后采用柱半径加 0.25 m 的中心线限制。复跑 fleet-4Qp4NgWh 在约 56 s 因发现另一柱重新规划，起点略进入已有障碍的规划缓冲区，图搜索无路。记录保留，未计为成功。新增 core/egress.py 对仍在机体包络之外的起点生成先径向退出、再接入可见图的路径，若退出段侵入其他缓冲区则拒绝。用失败批次末帧重现原错误，验证修复与 24 个方向的退出路径。fleet-RxXtXgkd 在 MAVROS 参数尚未注册时退出，现等待最多 20 秒并保持地址校验。test_fleet.py 另对三个归档及缺上锁记录、无轨迹支持、错误估计、漏回访、碰撞和无 EGO 参与六种损坏样本复核。旧档案的八项测试也通过。

后续真机联调前需单独评审以下事项。本次没有真机操作。

- 用独立定位或里程计替换 Gazebo 真值，核对 NED 与 ENU、时钟同步、扫描去畸变和外参，评估下视盲区及机体遮挡。
- 明确 EGO 紧停与备用规划的优先级，加入感知超时、最小间距、制动距离和失联保护验证。当前逻辑仅验证仿真中的圆柱障碍，无法覆盖线缆、行人或一般移动物体。
- 标定真实气体探头、风向、响应、延迟和漂移，检查旋翼下洗与背景气体。针对随机漏检与时变风误报增加复测判据，支线单独建立气源弧长索引。当前分叉场景未验证支线泄漏定位。
- 完成硬件在环、地面台架、独立急停与返航误差验收，并由团队按实际场地与法规另行评估。本工程脚本仅用于本机仿真。

## 复现数据图与代码索引

在 SunrayLab 下，先对复制的结果目录执行 audit_fleet.py，再用 air_replay.py 指定输出文件和已审计目录。summarize.py 写出 Statistics.html 和各目录 axes.csv。下面给出三场景打包时的命令。若要保持归档只读，请先复制到新的工作目录。

    runs="results/fleet-OPJ92rq5 results/fleet-FRk4kUKe results/fleet-WVJ9fzV4"
    "$HOME/sunray-sim-runs/run-2ZuSIBSL/env/bin/python" audit_fleet.py $runs
    python3 air_replay.py Replay.html $runs
    python3 summarize.py results/matrix-WRRUlfDa results/random-0ZvMLlaP $runs

|文件|适合查什么|
|---|---|
|fleet.sh、run_patrol.sh|临时仿真环境、进程清理、端口检查、启动与验收顺序|
|core/patrol.py、vision_sim.py|MAVROS 连接、模拟视觉、起飞、悬停、降落、25 Hz 目标发布|
|core/airloop.py、egress.py、planner.py|雷达外参、障碍聚类、路由、曲线融合、状态转换、回访点|
|core/branch_world.py|分叉与弯道的几何及无源配置，仅写入临时工作区|
|core/lidar/pipe_detection2、bridge.py|PCL 检测、跟踪及地图匹配|
|core/gas.py、joint_fit.py、matrix.py、wind_test.py|前向模拟、源位和风偏联合反演、扰动及变风实验|
|events.json、flight.csv、gas.csv|规划事件、仿真机体位置与目标、合成探头轨迹与读数|
|report.json、audit.json、vehicle.log|任务输出、独立复核和飞控事件，三者需结合查看|

## 最后一次一键复跑

批次 fleet-KKQmM8WA 经 bash run_patrol.sh dynamic 启动，自动审计全部通过，退出码 0，生成 results/fleet-KKQmM8WA/Replay.html。本次在临时 EGO 启动文件将栅格分辨率从 0.12 调为 0.06 m、障碍膨胀参数从 0.25 调为 0.18 m，保持可见图的 0.25 m 额外间距设置。上表为调参前的三组，同一版本尚未重复所有场景。新一轮初巡 53.792 s，至返航点 84.512 s，最小水平净距 4.86 cm，新增柱回执至路径更新 164 ms。巡检 6/6，管段 5/5，合成双源误差 0.54 和 5.00 cm，回访两次并降落上锁。EGO 曲线参与 160/1053 行，日志仍出现紧停。此次未触发径向退出分支，该分支由失败快照回归验证。两次动态完成时间和间距均有差异，不据此推断调参必然改善性能。
