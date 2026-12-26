# 居民楼燃气管网巡检仿真

以 CitySim 居民楼 apartment_140 为对象，测试 Sunray-150 仿真机体从起飞到沿外墙巡检、避障、异常回访和降落的完整过程。沿用了原始街区里楼、树、路灯和电杆的相对位置。原地图没有燃气管网。管网尺寸、阀门、施工柱和气源均为实验设定。仅用于仿真。

## 先看成果

| 文件 | 用途 |
|---|---|
| WallReplay.html | 浏览器离线播放，切换不同实验，拖动时间条同步查看俯视航迹、最近的深度图、雷达点与定位误差 |
| Residential.blend | 可编辑的楼体和管网。物体按来源分组，管线在 GAS 集合内 |
| WallFlight.blend | 由已完成试验的 Gazebo 位姿生成的三维回放。打开后按 Shift + 左方向键回到开头，空格播放，数字小键盘 0 切换相机 |
| WestFlight.png | Blender 回放渲染帧。青色线为记录轨迹，橙红色柱为临时障碍 |
| District.png、Detail.png | 管网整体和阀门细节渲染 |
| Residential.cmd | 在本机已配置的 WSL 中启动六立管任务，等待自动审计与回放生成 |

**建模边界**　西、东两面外墙各有 6 根立管，每根有 3 条入墙支管。总管离地 2.50 m，立管顶端离地 8.55 m，两面之间通过架空管相连。14 个带手柄阀门为示意件。91 段圆柱中心线合计 159.12 m，92 个拓扑节点连为一体。此长度不重复计算管箍、阀体和套管。原始楼高约 14.79 m。核验脚本逐段对照 Blender 端点与管网清单，并检查 36 个套管与楼体及支管网格相接。测试只覆盖西侧部分高度，没有验证东墙和绕楼段，也没有模拟楼内管路、压力或流量。

## 本批整机结果

REPORT_ROWS

时间取首条巡检计划到降落准备点到达的仿真秒数，另列整个定位评分时段。航程和误差均取自各自的记录，未混用原来的简化模型。六立管批次的首轮与复跑使用相同中心线，复跑增加了墙端套管，并将固定夹延伸至原楼墙面。归档结果保留各自实际运行的 residential.world。三立管批次用于对照。

**如何理解分数**

- audit.py 将独立记录的 Gazebo 三维坐标按融合时间戳线性插值。RMSE 是三维位置误差平方均值开方，P95 是 95% 样本不超过的误差。它们不代表泄漏点误差，也不代表实机精度。
- 每次到点按融合位置距目标小于 0.115 m 触发。审计再次核对真值与计划点的距离，验收限为 0.22 m。到达顺序、回访数、传感器有效更新、采样间隔、EGO 参与和 PCL 观测也需通过检查。
- 施工柱位于局部坐标 (−2.75, −4.85) m，半径 0.20 m，高 4.40 m。净距只在添加后计算，取真值平面轨迹各线段到柱心最短距离，扣除柱半径及 0.15 m 机体保守估算半径。墙侧余量按 x = −0.85 m 平面再扣除机体半径估算。两项都不是三维整机碰撞认证。感知更新间隔和绕行计划耗时按仿真时钟记录。
- 双源任务考察西侧起点后 4.3 m 总管，三源任务覆盖 12.6 m。弧长由 y = −6.3 m 起计。误差按一对一匹配计算，容差 0.25 m。回访目标与估计点共享沿墙坐标，机体保留离墙距离，验证的是到达复查位置，没有做第二次气体定量确认。

## 怎样复跑

本机已配置 Windows 11、WSL 2 Ubuntu 20.04.6、ROS Noetic、Gazebo Classic 11.15.1、MAVROS 1.20.1、PCL 1.10、Python 3.8、NumPy 1.24.4、SciPy 1.10.1。Blender 使用免安装版 3.6.23。Windows 入口默认发行版 Ubuntu-20.04 和 Linux 用户 jiao。打开 Blender 文件或 HTML 无需运行 ROS。

1. 先完整解压。进入 residential 目录，双击 Residential.cmd。窗口显示本轮 results/fleet-* 路径。PASS 表示飞行结束、审计通过且 Review.html 已生成。仅有 exit.txt 为 0 不代表通过审计。
2. 需要选场景时，在该目录的 WSL 终端运行下列任意一条。请顺序运行。每轮单独建目录，不覆盖历史记录。

       bash run.sh full
       bash run.sh dynamic
       bash run.sh clean
       bash run.sh static

   full 是六立管、途中加柱、三源任务。dynamic 是三立管、途中加柱、双源。clean 是三立管、无柱、无泄漏。static 是预留的无柱双源选项，未作为单独验收场景。
3. 脚本复用 ~/sunray-lab 下的 Sunray、px4/build/px4_sitl_default 和 ros_build/devel。原机体模型、D435i 深度传感器定义、Livox 插件、EGO、轨迹消息和地理数据来自本机厂商工作空间。PCL 优先使用 ~/sunray-lab/trial-SJmvN3qj/ws，缺失时在临时目录构建包内的 pipe_detection2。Python 自动搜索 ~/sunray-sim-runs/run-*/env/bin/python。本包不含完整 WSL 镜像或厂商构建环境，未验证全新电脑安装。
4. 离线检查可在 WSL 的工程目录执行。下列命令使用本机虚拟环境。对新批次将路径替换为实际生成的目录即可。

       py=$HOME/sunray-sim-runs/run-2ZuSIBSL/env/bin/python
       "$py" test_wall.py
       "$py" audit.py results/fleet-TuBLU7e2
       "$py" replay.py Review.html results/fleet-TuBLU7e2 results/fleet-WxpjXpsY

   重建场景请在工程副本里运行，避免改动交付文件。

       unset MAP
       python3 district.py
       BL=$HOME/sunray-lab/maps-gGXWModN/blender-3.6.23-linux-x64/blender
       "$BL" -b --python-exit-code 1 -P blend.py
       "$BL" -b Residential.blend --python-exit-code 1 -P check_blend.py
       "$BL" -b Residential.blend --python-exit-code 1 -P motion.py -- results/ANIM_ID

## 运行逻辑与数据接口

    CitySim 住宅模型 + district.py → residential.world → Gazebo 11
       ├─ MID-360 /uav1/livox/lidar ─┐
       ├─ 深度图 /facade/depth ──────┼→ fusion.py → /district/pose → inspect_wall.py
       │   MAVROS IMU 与速度 ────────┘      ├→ /mavros/vision_pose/pose → PX4 EKF
       │                                  ├→ /lab/scans → C++ PCL → tracks.csv
       │                                  └→ /lab/world、/lab/odom → EGO
       └─ /gazebo/model_states → truth.py → reference.csv → 事后评分与回放
    /goal_1 → EGO → /drone_0_planning/bspline → 受约束的前视目标
    初巡采样轨迹 → wall_gas.py → joint_fit.py → 异常回访位置
    任务目标 → MAVROS /mavros/setpoint_position/local → PX4 SITL ↔ Gazebo

**定位**　使用已知外墙平面、立管位置和初始停机点做地图辅助定位。MID-360 虚拟扫描轴俯仰为 45°。前视深度源取厂商 D435i 模型的 depth 传感器，使用 Gazebo OpenNI 插件发布 320×240 深度图，约 90° 水平视场。它不等价于真实双目硬件。IMU 姿态用于反投影，局部速度用于短时预测。雷达和深度都参与墙距与沿墙位置修正，雷达向下回波拟合地平面估高。近地时停止沿用 PX4 的下降速度，直接使用最近可靠的地面估计。输出坐标为米制局部 ENU，起飞点 (−3.2, −6.3, 0.041) m。雷达使用 ROS 到达时间，未做逐点去畸变。这里没有验证无先验 SLAM、任意角度起飞或长时间传感器中断。

**感知与避障**　联合点云先做墙前区域裁切，再由 C++ 做圆柱拟合和跟踪。六立管模式要求每根立管至少在两个不同时间有观测支持，之后才进入合成气体定位。已知管网决定基本巡检顺序。施工柱是任务脚本在到达 A 后插入的仿真测试物；控制端等待点云识别，再依柱体实测位置决定绕行。它没有验证任意时刻、任意形状动态障碍。EGO 跟踪局部点云，给出 B 样条。只有前视方向和幅度通过检查时才在当前步中融合 48% 的曲线位移。静止曲线触发悬停；无可用新曲线时仍有受约束的航点引导。未声称 EGO 单独控制全程。

**降落修复**　早期试验 fleet-dzxzi6UW 已经飞完并上锁，但触地后继续使用向下的速度预测，融合高度最低跌至 −0.155 m，真实回弹约 0.535 m。该轮没有通过定位与降落检查。修复后使用独立地面回波峰、近地直接估高、低速接近和较低的仿真降落速度。参数仅写入当前临时 PX4 实例。运行只使用回环 TCP 4560、UDP 14540/14580 和独立 ROS 与 Gazebo 端口 11806/11807，不连接真实飞控。



## 泄漏定位和独立压力测试

整机任务中，按初巡已记录的融合位置批量生成合成浓度和带噪声风速，再在同一次飞行内估计总管沿线异常位置并回访。风矢量分三段变化，模拟探头位于机体参考点下方 0.25 m，响应时间为 0.35 s，浓度噪声标准差为 0.007。估计器不知道源数和位置，最多搜索三个源。三源模式另用非负最小二乘的粗网格结果初始化联合拟合，剔除间隔过近或幅度过低的重复峰。

这些数值只说明合成条件下的表现。气体前向模拟和反演使用同一族近似扩散模型及同一条估计轨迹，未计入墙面绕流、真实旋翼下洗、不同仪器交叉灵敏度或实际成分。没有测量真实甲烷浓度。回访只验证路径执行，不是泄漏复测。没有做立管上未知高度的三维气源反演。

下表来自独立的旧地面管网压力测试。它与住宅楼任务的气源、轨迹和模型参数不同，不能合并统计。

| 数据与算法 | 匹配 | 误报 | 漏报 | 匹配平均绝对误差 |
|---|---:|---:|---:|---:|
| 旧动态轨迹，12 轮变风，常风估计 | 22/24 | 10 | 2 | 8.23 cm |
| 相同浓度序列，增加模拟风观测 | 24/24 | 0 | 0 | 1.06 cm |
| 旧动态轨迹，48 轮随机源位，常风估计 | 52/72 | 5 | 20 | 2.38 cm |
| 相同浓度序列，增加模拟风观测 | 54/72 | 4 | 18 | 2.24 cm |
| 另生成两遍下风侧扫描，再用风观测 | 68/72 | 7 | 4 | 2.89 cm |
| 两遍扫描并启用分峰，调试组 | 72/72 | 0 | 0 | 1.18 cm |
| 两遍扫描并启用分峰，96 组新种子 | 144/144 | 1 | 0 | 0.98 cm |

**结论边界**　只改估计器，原航迹随机源召回率从 72.22% 提高到 75%，还存在盲区。后面三行使用额外合成采样，在给定风向沿已知管道下风侧平移 0.55 m 和 0.85 m，探头高度分别为 0.50 m、0.68 m。没有让无人机飞这两条路径，也没有模拟障碍约束。新种子覆盖 0 至 3 源各 24 组，1 个误报发生在双源组；无源对照无误报。结果不能外推至任意未知风况。

运行下列命令可重建 benchmark 里的配对、双遍采样、分峰和留出测试。建议在工作副本运行，避免覆盖归档的统计表。

    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    py=$HOME/sunray-sim-runs/run-2ZuSIBSL/env/bin/python
    "$py" stress.py
    "$py" coverage.py
    "$py" resolution.py
    "$py" resolution.py test

## 工程和数据索引

| 文件 | 用途 |
|---|---|
| district.py、layout.json、residential.world | 程序生成管网、中心线和 Gazebo 场景。SDF 的 model:// 引用由内附 assets 提供 |
| blend.py、check_blend.py、motion.py | Blender 导入、贴图打包、几何核验和基于日志的刚体轨迹回放。无人机外观做减面与传感器外壳示意，不模拟旋翼转速 |
| fly.sh、mount.py、sitl_probe.py | 临时运行目录、模型加载、机体与虚拟传感器、回环连接和进程清理 |
| fusion.py、geometry.py、inspect_wall.py | 融合定位、地面拟合、施工柱检测、三维航点状态机和控制 |
| wall.launch、pipe_detection2、ego.launch | 圆柱拟合参数、PCL 源码和官方规划节点配置 |
| gas.py、joint_fit.py、wall_gas.py | 合成气体、时变风观测、泄漏估计与回访输入 |
| reference.csv、fusion.csv | 独立仿真真值和融合估计。时间为 ROS 仿真秒。各传感器异步更新，空测量用 NaN 表示 |
| tracks.csv、axes.csv | PCL 跟踪及通过几何筛选的轴线两端点，时间为纳秒，observed 为 1 才计为当前观测 |
| frame_*.npz | 约每 1.5 秒归档一次。深度图隔行隔列下采样为 160×120，scan 为姿态补偿后的机体相对点集 |
| events.json、flight.csv、measurements.csv、gas_report.json | 任务时序、目标及融合轨迹、初巡合成测量、估计和评分 |
| audit.json、vehicle.log、task.log、ego.log、detector.log | 各项验收、PX4 状态、步骤与控制器日志。进程退出后可能出现 ROS 通信关闭提示，需结合终态复核 |

**回归与限制**　test_wall.py 包含地面重捕获、绕行净距、管段图、常风等价性、禁止读取真值话题的源码检查和归档损坏测试。归档测试分别去掉落地记录、有效雷达、有效深度、PCL、任务点、估计或规划证据，以及注入负高度和异常回弹。它验证评分器会拒绝损坏的记录。源码检查不能替代飞行中的失效注入测试。剩余工作包括断流和姿态异常处置、复杂移动障碍、未知地图定位、姿态扫掠余量、东侧及高位全覆盖、真实气体传感器校准与硬件在环复核。本项目没有连接真机。

来源与许可见 NOTICE.md、assets 下的许可证和各模型 model.config。离线打开 HTML 时无需加载任何网络内容。
