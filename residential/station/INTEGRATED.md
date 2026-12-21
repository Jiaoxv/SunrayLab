# Sunray-150 分层巡检与合成异常回访

本版只用于隔离仿真。沿用已有 WSL Ubuntu-20.04、ROS Noetic、PX4 SITL、Gazebo、Sunray 模型、PCL、MAVROS 和 Python 环境，具体依赖见 README.md。工程包只含本版试验记录；README 和 PHASE2 中引用的旧架次在历史版本中。

## 使用方法

在解压后的 residential/station 中双击 Integrated.cmd，或进入 WSL 的同一目录运行 bash integrated.sh。启动后在浏览器访问 http://127.0.0.1:8815/ 。本地浏览器接收增量关键帧，飞行结束后自动生成 results/fleet-*/inspection/Station.html。服务退出后打开这个文件回放。任务期间请保持终端开启。从头运行试验使用独立的临时目录。运行 bash station.sh test 可执行自动化测试。

本次数据为 fleet-QvcguvZm。网页提供网格、点云、管段候选和异常位置。点击异常坐标可定位到对应区域。飞后模型的圆柱为依据橙黄色和深度估计的示意，半径为显示值，未验证每一根管道的覆盖。没有用旧架次填充缺失表面。

## 飞行与数据来源

1. adaptive_task.py 在西墙、北侧和东墙依次执行低空扫描，东西墙增加 6.55 m 目标高度的上层扫描。返程经过东北和西北角，沿原路返回，没有沿南墙飞行。
2. loop_slam.py 使用激光雷达、深度、IMU 姿态和速度预测。pipe_route.py 对最近关键帧中的橙黄色深度点做多帧统计。沿墙每步不超过 2.3 m 并在可见边界内保留 0.26 m。两个去程转角由垂直于主管的横段估计。没有直接读取设计管网或仿真真值。巡检顺序、朝向、扫描范围、树下通行走廊和高度仍由人工指定，未验证任意建筑的未知地图探索、动态避障或真机适配。
3. features.py 根据本段估计航迹与主管构造合成气体实验，依次运行浓度及风速采样、反演和回访。合成器每段注入三个源，反演器最多拟合三个，回访顺序由反演值生成。此过程按段批处理，未接入连续硬件气体读数。
4. loop_audit.py 使用独立参考轨迹核验起降、转向、巡检最低高度与落点。adaptive_audit.py 检查分层扫描、转角及回访数量。verify_mission.py 用参考位置另算沿管误差和水平距离。visits.csv 的 along_estimated_m 为控制目标与估计位置之差，along_reference_to_target_m 使用仿真位置；horizontal_standoff_m 仅为水平法向距离；along_reference_to_injected_m 比较仿真位置与注入点的沿管坐标。注入点也来自估计管线，不能当作独立的现实气源真值。
5. 发生定位失效、管线缺失或不满足安全范围时，试验会中止。仿真策略仅有有限的前向深度和位置保护，不提供真实飞行安全保证。

## 复核数据

在已有虚拟环境中安装 requirements.txt 所列依赖并使系统 OpenCV 可导入。进入 station 后执行以下命令。最后一条使用 Blender 3.6。

```bash
d=results/fleet-QvcguvZm
python -c 'from adaptive_server import Feed,finish,Path; f=Feed(Path("results/fleet-QvcguvZm")); f.run(); finish(f,Path("inspection"))'
python verify_mission.py "$d" inspection
blender -b --python-exit-code 1 -P twin.py -- inspection
```

## 本轮实测说明

完成 1 次解锁、4 次空中转向、1 次着陆解除武装。低空按观测推进 24 次，东西墙各做 1 段上层扫描，三段共 9 次合成异常回访。按到达事件瞬间对照参考轨迹，最大沿管目标偏差 33.01 cm；若按 30 cm 阈值计，8/9 达标。控制器依据在线估计判定到达，九次都在 16 cm 以内。两种口径需分开。最小前向深度读数约 0.60 m，只适用于视野中心，不能用作全机安全间距证明。

本轮解除武装后，ROS 定时器在话题关闭时又发了一次指令，日志保留了该异常。归档目录内的 adaptive_task_used.py 是试验原版。源码 adaptive_task.py 已在退出前停止并等待定时器，本轮飞行后未重新进行整机复跑。
