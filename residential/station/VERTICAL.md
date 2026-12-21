# 低空智联 · 立管补扫与管网观测核验

在已配置的 Windows 电脑上双击 station/Vertical.cmd，或者在 WSL 的 station 目录运行 `bash exploration_run.sh vertical`。沿用 Exploration 的隔离 PX4 SITL、ROS Noetic、Gazebo、Sunray、PCL 和 Python 依赖。启动时地面站监听本机 8815 端口，飞行结束后在对应 results/fleet-*/inspection 目录打开 Station.html、Report.html 和 Coverage.html。仿真需要约 20 分钟，实际耗时随机器负载变化。厂商环境不包含在工程包中。默认 Exploration.cmd 仍走原任务。

## 在线决策

- 低空段按原有 SLAM 位姿和 RGB-D 管色点检测主管。vertical_frontier.py 在主管附近按横向距离分组，要求候选在单帧内竖直跨度达到 0.65 米、至少 10 个点，再跨至少 3 个时间戳合并。每根候选取第三高的可见上沿，降低孤立高点的影响。
- 中层高度由各立管上沿中位数减 0.24 米得到，相对横管高度限制在 1.95 到 2.24 米。再向上增加 2.35 米，高层指令上限为 7.08 米。横向端点依据候选范围并受原通道约束。没有候选时不请求补扫。当前只有东西两处具备执行补扫的预设通道，北面出现立管时须重新核查通道。
- 地面站导出的 events.json 保留 vertical 决策和每个候选的支持帧数。vertical.json 将补扫请求与飞后参考高度对照。立管数量只用于飞后检查。扫描顺序、转角通道、主干搜索边界与回程仍有预设。低空漏检可能导致整根立管被跳过。
- topology.py 单独逐帧回放，假设沿局部正 Y 扫描、墙面正交。三次连续新观测确认后建议左转、右转或在下接管处结束。遇到两侧都有分支时暂缓，允许转角处存在不超过 3 米的视野缺口，可能误连邻近管段。它没有给飞控发送指令。topology.json 中 closed 表示检测到末端或回到已见节点，不代表全网覆盖。

## 飞后复核

network_audit.py 只对正常退出的仿真计算几何观测率。用参考位姿和发射原点将相机点还原到仿真设计坐标，按最近管轴分配管色点。管轴约每 1 厘米采样，点到轴距离与半径之差不超过 3.5 厘米。每个不超过 10 厘米的管段小格默认至少需 3 个不同深度时间戳，按长度加权。相邻帧不一定代表不同视角。阀门、管夹、接头和遮挡均可影响结果。管色阈值仅适合当前仿真。可见率并不验证泄漏检测、完整三维重建或实机安全。

在 station 目录沿用 README 所述的 Python 环境，可执行以下复核。将 d 指向已结束且带有 inspection 报告的架次。

```bash
bash station.sh test
python network_audit.py results/fleet-GsBzNu6E baseline
python vertical_audit.py "$d" "$d/inspection" baseline
```

独立复核需要对应原始关键帧和仿真日志。若解压后的原始数据目录还没有 inspection，先执行以下命令生成回放，再执行上面的复核。

```bash
python -c 'import sys; from adaptive_server import Feed,finish,Path; d=Path(sys.argv[1]).resolve(); f=Feed(d); f.run(); finish(f,d/"inspection")' "$d"
python exploration_audit.py "$d" "$d/inspection"
python crossing_report.py "$d" "$d/inspection"
python patrol_summary.py "$d/inspection"
python exploration_report.py "$d/inspection"
```
