# 在线识别管网转角与末端 · 单架次试验

本次记录为 fleet-GsBzNu6E。只在隔离的 Sunray-150 PX4 SITL 中验证。住宅楼来自 CitySim，管路、移动挡板、风场及气体浓度为仿真设置。工程包内只有本次数据，README、PATROL 等历史说明中引用的其他架次不在本包。

## 看结果

先用桌面版 Edge 或 Chrome 打开 Station.html，点击播放或拖动时间轴。Report.html 末尾列出沿管回访误差、决策时刻和特征触发位置。Crossing.html 展示移动挡板试验。DigitalTwin.blend 可用 Blender 3.6 打开。几何来自本架次实际观测，回放中拟合的管线为飞后示意，未做全网覆盖验收。未看到的楼面会有空缺。

## 复现

保留解压后的 residential 目录层级，进入 station。依赖本机 WSL Ubuntu-20.04、ROS Noetic、PX4 SITL、Gazebo、Sunray、PCL、MAVROS、系统 OpenCV 和已有虚拟环境，详见 README.md。厂商软件和仿真系统本体未打包。双击 Exploration.cmd 或运行 bash exploration_run.sh 可重跑。终端提示后打开 http://127.0.0.1:8815/ 。仿真结束后打开新目录 results/fleet-*/inspection/Station.html。bash station.sh test 可复查 26 项自动化测试。使用已配置服务依赖的 Python 环境可离线复核和导出。

```bash
d=results/fleet-GsBzNu6E
python -c 'from adaptive_server import Feed,finish,Path; f=Feed(Path("results/fleet-GsBzNu6E"));f.run();finish(f,Path("inspection"))'
python exploration_audit.py "$d" inspection
python crossing_report.py "$d" inspection
python patrol_summary.py inspection
python exploration_report.py inspection
python wind_check.py "$d"
blender -b --python-exit-code 1 -P twin.py -- inspection
```

## 本轮变化与限制

* exploration_task.py 在低空推进期间持续轮询已提交的 RGB-D 关键帧。frontier.py 在机体对齐坐标中寻找横管与转折或下引管。多次确认后，online_frontier.py 计算留出观察距离的扫描终点，控制器可以在途中缩短当前目标。去程两个转角还需近距离复核。首次试验因北侧遮挡未确认弯头而中止并降落。修订后临近北侧末端降低观察高度，证据不足可上下换视角。未确认时禁止继续转向。
* 已知条件包括初始朝向、三面墙的顺序、直角右转、走廊、高度和安全界限。上层仍有预设起始点，返程穿过北侧，不经过南墙。无法据此声称可在任意未知建筑自动探索。移动挡板只验证横穿停让，不包含永久障碍绕行。安全控制仅供虚拟环境使用。
* 低空推进过程使用估计位置和仿真传感器。飞行不读设计管网或 Gazebo 位置真值。转角坐标和边界以各段局部轴表达，东墙方向相反。参考轨迹只在飞后核验。判断沿管误差用 visits.csv 的 along_reference_to_injected_m 列，不能把它当成机体到管道的三维距离。
* 每段注入三个合成源，反演最多三个。采用 0.002 的风速修正尺度，按段处理观测。对相同记录进行离线配对，旧参数 0.035 与新参数的平均反演绝对误差分别约 8.88 和 0.87 cm。生成和反演共用简化模型；测风偏差、真实气体扩散及传感器响应未独立验证。换参数对照仅比较同一批测量数据，不代表更换参数后完整航迹会保持不变。

本轮记录时长 684.396 仿真秒，定位 RMSE 17.15 cm，峰值 31.62 cm，落点水平偏差 1.92 cm。九次回访相对于注入点的沿管偏差平均 10.72 cm，最大 21.83 cm。西墙在特征确认前曾发出最远至安全边界的阶段目标，实际飞行过程中根据确认结果提前缩短该目标。因此 exploration.json 的 all_endpoints_sensor_limited 为 false，表示仍有初始目标用到了边界。不能据此认定完全取消预设条件。每项指标来自一次仿真，重复性仍待测试。
