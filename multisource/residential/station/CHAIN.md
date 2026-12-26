# 低空智联 · 在线选路和下接管补扫

## 使用

在已配置的仿真电脑上运行 station/Chain.cmd，或在 WSL 的 station 目录运行 `bash exploration_run.sh vertical chain`。沿用 VERTICAL.md 所述环境。只支持隔离的本地 PX4 SITL。飞行期间可访问 http://127.0.0.1:8815/ 查看建图。任务结束后打开新建 results/fleet-*/inspection 内的 Station.html。侧栏的自主决策按钮可跳到对应时刻，Report.html 底部列出选路判据和参考航向。Coverage.html 可调整最少观测帧数。若单独移动报告，请保留同目录中的其他页面。厂商环境不随压缩包分发。

## 哪些决策来自传感器

1. chain_route.py 在低空扫描期间将提交的 RGB-D 帧和融合位姿交给 topology.Chain。5 秒滑窗内拟合横管和垂直于横管的延伸方向。候选需要三次新帧支持，位置离散不超过 18 厘米。多种方向同时成立时暂不选路。视野缺口最多允许 3 米，因此不排除误连邻近管线。
2. 确认右转或左转后，先在当前立面完成回访和分层扫描。若有可用过渡通道，靠近后再测弯头，两次沿管坐标差不超过 55 厘米，且通道坐标在预设范围内才执行观测给出的航向。遇到末端或重复节点则停止扩展，依次反向通过已经走过的通道。无已验证通道时停止扩展，按已有栈返回并记录 incomplete。到达搜索边界仍无法确认特征，或发生运行异常时沿用原有仿真降落逻辑。
3. 检出下接管后，检查最近 16 个关键帧中距下接管轴线 18 厘米内、高度 2 至 50 厘米的管色点。至少 3 帧各有 2 个点才跳过补扫，否则在原通道下降到 1.28 米，停留约 4.55 秒后升回原层。只对触发的下接管执行一次。该规则不保证填满所有缺口。
4. 起点仍在西墙，水平巡检沿局部正 Y，假设正交立面。可执行的转场仅西转北和北转东，未验证的左转不能自动通行。转场路径、搜索边界、巡检层高约束仍按该住宅区设置。当前场景南墙没有设计燃气管。不能据此推断任意楼栋均可自主飞行。

## 复核

chain.json 记录在线确认时间、选路时间、三个投票帧、实际转向和离线重放匹配。时间均以仿真时钟计，地面站时间轴以首帧为零。vertical.json 中 shadow_only 是独立重放，实际控制记录来自 events.json 内的 frontier、route 和 turn。route_verified 检查实际执行与重放，flight_verified 仍按原三面九点固定场景验收。提前结束的短路线不满足三面验收。几何可见率使用飞后参考位姿和设计图，不能代表泄漏检出率。

用 station.sh 所用的 Python 环境执行以下命令。d 指向本次日志，base 指向对照架次的覆盖数据目录。

```bash
bash station.sh test
d=results/fleet-HJBty9Cd
base=baseline
python network_audit.py results/fleet-kAM6Eq25 "$base"
python -c 'import sys; from adaptive_server import Feed,finish,Path; d=Path(sys.argv[1]).resolve(); f=Feed(d); f.run(); finish(f,d/"inspection")' "$d"
python exploration_audit.py "$d" "$d/inspection"
python crossing_report.py "$d" "$d/inspection"
python patrol_summary.py "$d/inspection"
python exploration_report.py "$d/inspection"
python vertical_audit.py "$d" "$d/inspection" "$base"
python chain_audit.py "$d" "$d/inspection"
```
