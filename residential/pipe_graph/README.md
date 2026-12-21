# Sunray-150 外墙管网识别与观测复核

本模块从居民楼仿真归档重建墙面附近的水平管和竖管，计算圆柱半径、可见区间与候选连接。它只做离线分析。模块不连接 ROS、飞控或真实设备，不发送巡检目标。生成模拟数据的任务与本模块分开运行。

## 先看西墙双高度对照

在独立压缩包根目录打开 `analysis/Review.html`，选择“西墙双高度”和“西墙仅低位”，点击立管行查看拟合直径和待复查高度。取消真值叠加可以单看几何识别结果。导出的 JSON 只包含识别器输出。CSV 和带有 `.score` 的文件属于事后评分。

同一批次 fleet-4jpKQxWt 在仿真 67.616 秒开始计划爬升。截取该时刻之前的 119 帧，再用完整的 282 帧分别重建。两个版本独立从空图启动，均匹配到 6 根立管和 6 个向上三通候选。沿墙低位目标高度为 2.83 m，高位为 6.67 m。

| 同批次取样范围 | 可见立管长度 | 西墙立管长度占比 | 已配准帧位置 RMSE |
|---|---:|---:|---:|
| 爬升前 | 13.575 / 36.300 m | 37.40% | 1.37 cm |
| 全程 | 35.175 / 36.300 m | 96.90% | 1.21 cm |

增加了 21.600 m 的多帧观测支持。全程仍有 1.125 m 空缺，集中在 2.500–2.550 m 的主管交接处和 2.925–3.075 m 的阀门附近。W0 的第二处缺口较短，至 3.000 m 止。坐标分箱会影响边界，不能由缺口推断管道断裂。位置 RMSE 只描述本模块的离线配准，飞行时使用的地面站定位器由另一套程序评估。

## 复现

在已解压的包根目录运行。直接使用原工程时在 `SunrayLab/residential` 运行，并将数据目录指向相应的 `results/fleet-*` 或 `station/results/fleet-*`。Python 只需 NumPy 与 SciPy。已在 Windows Python 3.10.11、NumPy 2.2.6、SciPy 1.15.3 以及 WSL Ubuntu 20.04 Python 3.8.10、NumPy 1.24.4、SciPy 1.10.1 检查。

```powershell
# 单批识别。删除或移走 evaluation 目录也可以独立运行此步
python -m pipe_graph.replay frames/fleet-4jpKQxWt west.json
python -m pipe_graph.replay frames/fleet-4jpKQxWt low.json --before 67.616

# 独立评分。局部坐标记录需要参考轨迹旁边的 pad.json
python -m pipe_graph.score west.json evaluation/fleet-4jpKQxWt/reference.csv evaluation/fleet-4jpKQxWt/layout.json west.score.json

# 重建整套结果。输出路径需使用新名称
python -m pipe_graph.report . rerun --compare fleet-4jpKQxWt 67.616

# 等同于在包根目录运行 Verify.cmd
$env:PIPE_GRAPH_ARCHIVES = (Get-Location).Path
$env:OPENBLAS_NUM_THREADS = "1"
python -m unittest -v pipe_graph.test_pipe_graph
```

WSL 或 Linux 可用 `PIPE_GRAPH_ARCHIVES=. OPENBLAS_NUM_THREADS=1 python -m unittest -v pipe_graph.test_pipe_graph`。未设置归档目录时仅运行 12 项独立测试，跳过包含 8 批输入的归档测试。识别命令未发现可靠轴线时仍会写入拒绝记录，退出码为 2。写入已有文件会报错以保护记录。

## 数据边界

- `frames/` 保存 8 批、共 1,223 份 NPZ。仅保留原始观测字段，未复制融合位置、墙面位置或管道跟踪结果。早期归档的 scan 已按姿态旋转，仿真飞行本身使用过先验地图。这些旧数据可以检验本模块，不能证明飞行器已脱离地图独立导航。
- `evaluation/` 中每批有 reference.csv、layout.json 和来源摘要。新起飞坐标系附 pad.json。评分将东西墙分别变换到朝墙的坐标系，沿墙只按首个可用时间戳做一次平移。检测器不读取这组文件。新地面站记录的场景文件已与原工程住宅场景逐字节比对，再配用对应管网清单。
- `analysis/risers.csv` 汇总轴线和半径误差。`analysis/gaps.csv` 列出真值范围内未观测到的高度，适合实验复核。before_s 非空的行是同一次任务的截断对照，不应重复计为另一轮飞行。simulation_exit 非零的行属于中断任务。两张表都不能直接作为未知环境下的自主飞行输入。
- 各次任务来自同一居民楼仿真。成功的 5 批包括西墙双高度、两次西墙局部六立管记录和两次短程记录。另有西墙 CZYtNMhP、zNxcuWVf 和东墙 mCQGCaOU 三组中断样本。东墙仅 191/270 帧完成配准，位置误差不包含被拒绝帧。失去连续地标后保留已生成的图并停止补点。中断样本不计为通过整机验收。
- 数据为 SunrayLab 项目在 Gazebo 的模拟传感器输出，场景基于 Open Robotics CitySim apartment_140，燃气管道由本项目构造。包内没有厂商软件、3D 原始模型或实测燃气数据。

## 方法及接口

1. `detection.py` 按现有 320×240 相机隔行隔列后的像素位置反投影。使用雷达拟合地面并借深度点拟合主立面。近距离回波不足时将地面搜索半径从 7 m 扩至 11.5 m，仍要求足够多的平面点。墙面为 x=0，地面为 z=0，首个已配准采样的 y=0。
2. 在离墙 0.16–1.60 m 的工作范围内，沿两个主方向统计轴向占用。在候选横截面上用 RANSAC 和径向残差估计圆心与半径。接受半径约 30–105 mm 的候选。现阶段假设单个正面、平地以及水平和竖直管道。无法区分燃气管、外形相近的其他管线或支架。
3. `mapping.py` 以竖管匹配约束沿墙平移。三帧以上才输出轴线，每个 7.5 cm 长度单元至少有两帧支持，保留连续两个及以上单元，轴线支持长度至少 0.45 m。分离区间在 spans 中独立存储。连接候选检查离墙距离和交会点附近各方向的观测，三通候选不代表物理连通已确认。
4. `PipeMap.add(t, lidar, optical)` 接收递增秒数和两个 N×3 米制点集，均以机体为原点、已应用一次姿态补偿。返回局部位置或 None。使用 `snapshot()` 获取纯 Python 字典。每个立面使用独立实例。超过 3.5 秒无法配准后需要重新建立局部地图，目前不跨大段失联强行拼接。
5. `station_lines(graph, wall_x, first_y)` 把快照转换为地面站采用的轴线端点格式。传入地面站独立测得的墙面 x 和首个成功配准帧的 y，两坐标系须同向、共用地面基准。hits 是整条轴线的支持帧数，t 是快照最后接受时间。保留空缺，不会自动写入地面站。
6. `score.py` 使用 10 cm 门限做一对一匹配，要求竖管有高度重叠。每段支持区间先与真值范围相交再计算并集。覆盖率分母仅为所选外墙的 6 根立管长度，不含支管、主管、绕楼段及楼内管道。本模块没有验证泄漏探测能力、连续绕楼或实机精度。
