# 低空智联 · Sunray-150 三维巡检地面站

本版只在本机 WSL 2 的 PX4 SITL 仿真中运行。没有真机控制入口。沿用 CitySim 的住宅楼，燃气设施和气源由项目模拟，资产出处见上级 NOTICE.md。地面站使用随包提供的 Three.js 和 Vue，各自许可见 web/vendor。

## 直接看结果

用 Edge 或 Chrome 打开 Station.html。右下角可按当前回放帧导出 PLY 点云和 GLB 彩色网格。初始显示末帧，播放键从头开始。滚轮缩放，左键旋转，右键平移。在彩色网格上点“测距”后选两点。点右侧异常坐标可移到对应位置。三架次联合页面中的航迹分开绘制，各段时间依次排列。优先用单次页面检查目标细节。

Survey.glb 表示相机实际看见的表面。Survey.ply 另含雷达回波，蓝色为雷达，sensor 字段 1 表示雷达，0 表示 RGB-D。DigitalTwin.blend 包含表面、圆柱候选、估计航迹和模拟异常点。按空格播放，按数字小键盘 0 切换相机。无人机用简化标记表示，回放约四倍速。几何间隙和看不到的背面予以保留。

## 在已有环境中复现

保留解压后的 residential 目录结构。在 station 目录双击 Survey.cmd 跑西墙，District.cmd 依次跑西墙、北侧、东墙并拼接。看到服务启动后访问 http://127.0.0.1:8815/ ，各架次服务独立启动，换架次后刷新。结束后打开各自 results/fleet-*/map/Station.html。联合结果放在最后一次任务的 joint 目录。可在 WSL 中单独运行下列命令。

```bash
bash station.sh test
bash station.sh north
bash station.sh east
bash station.sh replay results/fleet-4jpKQxWt
```

replay 持续提供只读服务，按 Ctrl+C 停止。下列命令使用已记录数据，工作目录同上。

```bash
bash station.sh combine joint results/fleet-4jpKQxWt results/fleet-sFg2YX0A results/fleet-sfceJj8l
python3 audit_joint.py joint
blender -b --python-exit-code 1 -P twin.py -- joint
```

依赖本机 Ubuntu-20.04 的 jiao 用户、ROS Noetic、Gazebo Classic 11、MAVROS、已有 ~/sunray-lab 下的 PX4、Sunray、ros_build、EGO 和 ~/sunray-sim-runs/run-*/env Python 3.8 环境。需要 NumPy、SciPy 和系统 OpenCV，station.sh 会把缺失的服务依赖安装到 ~/sunray-lab/station-libs。Blender 脚本用 3.6.23 验证。厂商二进制与整套系统未收录。运行时不要改写正在执行的 shell 脚本。使用独立 ROS 端口 11806、Gazebo 端口 11807、PX4 TCP 4560 和本机 UDP 14540/14580。

## 数据流与能力边界

* live.py 接收 /uav1/livox/lidar、/facade/depth、/facade/image_raw、/mavros/imu/data 和 /mavros/local_position/velocity_local。激光雷达在仿真中下倾 60 度。使用 ROS 仿真接收时间配对，缺少逐点时间，未进行逐点运动补偿。原始相机 320×240，关键帧深度与色彩为 160×120。
* slam.py 用雷达地面拟合约束高度和倾角，深度平面约束朝向与墙距，速度预测、竖直特征及局部点云配准估计沿墙位移。要求起始朝向墙面和可观测地面。没有全局位姿图优化。定位和飞行不读取设计管网或 Gazebo 真值。
* /lab/scans 送入 C++ PCL 圆柱检测，features.py 汇总多帧支持。圆柱可能是支架。/lab/world 与 /lab/odom 提供给 EGO，survey.py 在局部扫描航点引导下融合满足方向及步长约束的样条。北侧根据已观测主管边界向两侧最多补扫 1 m，近距保护触发会中止并降落。
* 机端写入带估计位姿的关键帧，电脑端 server.py 读取同机共享目录，reconstruct.py 增量体素融合并对相邻有效深度像素三角化，通过 WebSocket /frames 发送新增点和面。没有经过无线链路或实机带宽测试。
* 北侧在中段扫描后根据合成浓度和风速反演疑似源，并依次返回对应的沿管位置。东西墙只估计，无自动回访。气体模拟与拟合共享测得的横管和估计轨迹。合成精度无法推算真实泄漏定位精度。
* pad.py 设置仿真出生位置。combine.py 只在飞后用起飞点和朝向拼接。任务采用分架次、有界扫描，不具备从未知起点自主绕楼转角的能力。truth.py 记录仿真轨迹，score.py 对时间插值后独立评分，audit_joint.py 仅在飞后读取设计清单计算覆盖。Report.html 提供误差曲线和覆盖统计。
* 真机前仍需独立完成内外参和时钟标定、振动与遮挡测试、失联处置、气体传感器响应验证和飞行安全评审。请勿把仿真脚本接入真实飞控。
