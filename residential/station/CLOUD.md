# 低空智联 · 点云转场、融合轨迹和变风定位

打开交付目录中的 Review.html 查看三项结果。Station.html 保留原始实时融合位姿的离线回放。graph/Survey.glb 和 graph/Survey.ply 使用飞后优化位姿重新融合，单位为米。页面引用的文件请放在同一目录层级。

## 启动

沿用 CHAIN.md 的本地 WSL、ROS Noetic、PX4 SITL、Gazebo、Sunray 和 Python 依赖，厂商环境未打包。仅在隔离的本地仿真运行。在配置好的电脑双击 station/Cloud.cmd，或进入 station 运行下列命令。

```bash
bash station.sh test
bash exploration_run.sh vertical chain cloud
```

仿真期间可在 http://127.0.0.1:8815/ 查看实时建图。结束后在 results/fleet-*/inspection 内查看报告。主控仍依赖任务模式 vertical 与 chain，Cloud.cmd 已带上全部参数。历史入口继续使用旧逻辑。

## 点云转场

- 在低空巡检时通过管色 RGB-D 点和融合位姿识别两段正交管的交点。复测通过后，cloud_mission.py 从交点、机头方向和观察距离生成转向点及下一段的入口。回程按已访问的转角逆序重算局部运动。
- cloud_nav.py 每次取机体附近激光雷达和深度相机点云，在相对高度 −0.55 至 0.52 米内检索最近障碍。向前最多看 1.55 米，每条候选路径分两段采样。11 个横向偏移中优先直行，采样距离小于 0.64 米的候选不能使用。点云超过 0.34 秒、缺少局部观测或没有候选时保持位置。无可用路径超时后沿用隔离仿真降落逻辑。
- navigation.csv 每行是一次实际输出，含时间、目标、位移指令、点云帧龄、最小水平采样净距和横向候选偏移。横向偏移是候选路径的参数，不能直接当作实飞偏移量。采样距离未扣除机体尺寸，点云没有覆盖的空间仍可能存在障碍。60 组二维测试为简化运动积分，不能代表 60 次飞行。
- 已去除新模式中两个转角的绝对通道坐标和通道坐标验收窗。仍限制西侧起飞、西转北、北转东以及原路返回。巡检高度、退距、搜索范围与飞行包线仍有预设。局部规划只应用于指定低空转场、接近和返航段，升降和跨层衔接保留原控制策略。未实现任意建筑、任意分支或封闭死路中的全局自主规划。

## 地面站 SLAM

- graph_slam.py 从归档关键帧构建局部点云。将相机点按采集时间和速度补偿后与激光雷达点合并，体素化后做邻域主成分分析，保留近竖直表面。以点到平面距离做多尺度配准，使用法向约束、邻帧和旧区域重访关系联合求解水平平移修正。修正量按时间插值。高度和姿态沿用实时估计。
- 早期弱先验导致若干架次侧向漂移增大。用 GsBzNu6E、kAM6Eq25、HJBty9Cd 三条历史轨迹比较不同先验，固定为 0.40。EZH7OMF1、QvcguvZm 和本轮记录用于独立复核。前几次任务的软件版本和路线并不完全相同，逐架次比较同一批观测的实时与飞后结果，不能按跨架次绝对误差推断因果关系。
- graph_check.py 只在飞后读取参考日志。原始和优化轨迹使用相同的时间点和起点对齐，无旋转或尺度拟合。三维误差曲线、修正量和图约束分别见 comparison.csv、offsets.csv、links.csv。图优化没有用于实时飞控。

## 气体模拟与反演

gust.py 使用连续时变风、随机平滑阵风、风速测量噪声、0.24 至 0.48 秒一阶响应、0.12 至 0.32 秒传输延迟及时间抖动。浓度含高斯噪声、基线漂移和稀疏脉冲。实际仿真任务在每段低空航线结束时用该段轨迹合成观测、反演沿管源位置并生成回访点。阈值、起止范围和强度均基于无量纲教学模型。

对照试验按接收时刻关联位姿和风速，改进组使用仪器采样时间戳、风速平滑和异常脉冲抑制。两组使用同一批模拟数据，传感器时间戳假设已同步。反演器最多寻找三个源，不接收实际源数量或位置。每侧分别模拟 0 至 3 个源，每类 8 个随机种子，相邻源至少间隔 0.65 米。按 0.25 米阈值做一对一匹配，平均误差只统计命中项。飞控回访的 0.30 米阈值另计。合成与反演共用简化烟羽模型，结果不能用于实际燃气检测精度承诺。

## 离线复现

在 station 中使用配置好依赖的 Python 环境。完整飞行的原始帧和日志在 results 下，重建三维回放可先执行 CHAIN.md 中的离线步骤并替换 d。随后执行下列命令。历史数据只需要 graph_slam.py 和 graph_check.py。

```bash
d=results/fleet-JAHHgA0S
r="$d/inspection"
python cloud_audit.py "$d" "$r"
python graph_slam.py "$d" "$r/graph"
python graph_check.py "$d" "$r/graph"
python graph_export.py "$d" "$r/graph"
python gust_trials.py "$d" "$r/gust_trials.json"
python nav_trials.py "$r/nav_trials.json"
for id in GsBzNu6E kAM6Eq25 HJBty9Cd EZH7OMF1 QvcguvZm; do
  python graph_slam.py "results/fleet-$id" "$r/$id"
  python graph_check.py "results/fleet-$id" "$r/$id"
done
python detour_replay.py "$d" "$r/detours.json"
python cloud_report.py "$r"
```

交付的两个压缩包可解压到同一父目录，二者共用 residential 层级。Sunray-Graph-Logs.zip 中的历史原始数据供多架次 SLAM 复核。该包仅含历史关键帧和轨迹日志，重跑旧气体试验还需上阶段 Sunray-Chain.zip 内的 measurements.csv。previous_gust_trials.json 保留上阶段采样轨迹的变风试验，gust_trials.json 为本轮采样轨迹的复验。

detour_replay.py 将本次四个转场片段分别融合成静态局部点云。沿各段加入三种位置的立柱或一面连续墙，并提供无障碍对照。回放使用相对于机体高度的水平切片，按简化运动学模型积分，统计采样中心到点云的最小距离。该回放可使用整段已录数据，与在线逐帧接收、整机仿真和真机试验不同。

## 首次运行中止记录

第一次新模式仿真 fleet-T5UCfmlB 在约 616 秒时地面估计跳变并失去新鲜融合位姿，触发仿真降落，未计作通过。diagnostics 目录保留日志。之后增加相对垂向速度预测的高度创新检查和稀疏地面点的备选平面拟合，并将东侧下降点移到本次扫描范围中部。未放宽定位超时或近障保护。

floor.json 是额外的单步回放诊断。数组依次对应旧、新地面估计，使用同一前一时刻的在线位姿及记录帧速度预测，仅比较高于 2 米且相邻融合间隔不超过 0.15 秒的关键帧。missing 单独统计无估计的帧，rms 和 maximum 使用双方均有结果的帧，单位米。首次中止记录中包含降落过程，当旧位姿已偏离真实高度时，两种方法的最大单步误差均超过 1 米。该回放不等同于重新运行控制器，不能证明所有地面遮挡均已解决。单步复核可使用 floor_check.py，首个参数为输出 JSON，其后是一个或多个原始记录目录。
