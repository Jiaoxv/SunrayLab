# 燃气管网分层与合成支管校验

> 脚本：`scripts/04_synthetic_network.py`（几何规则在 `scripts/citygeom.py`，Blender 复用同一套窗位/层高规则）｜产物：`data/processed/network_synthetic.json`、`data/processed/network_validation.json`｜日志：`logs/network.log`。

## 1. 分层原则

| 层 | 数据性质 | 属性 | 是否可推断泄漏/连通 |
|---|---|---|---|
| GRDF 公开参考层（45 段 / 1411.4 m 缓冲区） | 真实公开数据（仅几何 + `etat_serv`） | 埋深/管径/压力/材质/阀门/接户 = **未知**（`null`） | 否；仅参考展示，不做线段相交连通分析 |
| 合成住宅支管层（256 元素 / 14 栋住宅） | **程序化模拟**，固定种子 20261222，全部 `layer: synthetic_gas, source: synthetic` | 假定值逐项标注（埋深 1.2 m、PE 引入管 r=0.03 m、钢立管 r=0.022 m、离墙 0.12 m、绕楼高度 2.9 m） | 否；仅演示“从干管到表箱”的合理拓扑 |
| 仿真示踪源（2 个） | 模拟源，位于合成绕楼管端点（B07、B03） | 仅存于任务 `meta.truth`，默认关闭、不下发流 | 仅离线真值评估用 |

## 2. 合成规则（每栋住宅一条支管）

1. **三通 tee**：投影到最近 GRDF 参考段上（14/14 检查距离 ≤ 0.02 m，见 `network_validation.json.checks.tee_on_grdf_main`）。
2. **引入管 service_line**：从 tee 埋地（z 相对地面 −1.2 m）到建筑外立面外侧的室外弯头。
3. **弯头 elbow + 穿墙套管 sleeve**：埋地转竖直，进入首层墙体。
4. **立管 riser**：沿外墙距墙面 0.12 m 上升至 +2.9 m。
5. **阀门 valve**（+0.55 m）→ **表箱 meter**（+1.45 m，`size 0.26×0.20×0.34 m`）→ 顶部弯头。
6. **绕楼水平管 wrap_pipe**：经转角斜接弯头转向相邻边，总绕行约 6 m（个别楼 1–2 段），末端 **端帽 endcap**；沿管设 **支架 bracket**（96 个）。

## 3. 元素统计（`network_validation.json.stats`）

| 类型 | 数量 | 类型 | 数量 |
|---|---|---|---|
| tee | 14 | valve | 14 |
| service_line | 28 | meter | 14 |
| elbow | 31 | wrap_pipe | 17 |
| sleeve | 14 | bracket | 96 |
| riser | 14 | endcap | 14 |

合计 **256** 元素，合计管长 **187.0 m**，服务住宅 **14/14**（含边界 B01；B02–B14 在 300 m 窗口内）。

## 4. 校验结果（全部通过）

| 检查 | 结果 |
|---|---|
| 断头（dangles，无解释的管端） | 0 |
| 拓扑/几何问题（problems） | 0 |
| 地上穿墙（wall_penetrations_above_ground） | 0 |
| 悬空点（floating_points） | 0 |
| 与窗户冲突（window_conflicts） | 0 |
| 最小窗隙（min_window_clearance_m） | 0.285 m |
| 弯头规则 | 每段 polyline 为显式弯头/三通/端帽之间的直段，端点共享处连续性检查通过 |
| 三通位于 GRDF 参考主线上 | 14/14 ≤ 0.02 m |

迭代记录（`logs/network.log`）：早期版本悬空点 329、窗冲突 7、窗隙 0.000；原因是 `point_in_ring_dist` 用顶点距离近似导致绕楼高度随机抬高、并由 HIGH 偏移修改；改为到边线段距离 + 固定 `WRAP_H` 常量偏移后降为 0 冲突、最小窗隙 0.285 m（保留 7 次迭代日志作为修复证据）。

## 5. 建模与展示

- **Blender / GLB**：合成管网为 `Gas_Synthetic_Pipes`（管体，材质 `pipe_gas_yellow`）与 `Gas_Synthetic_Components`（阀门红、表箱白、金属灰），可直接开关对象查看；`GRDF_Reference` 独立对象（材质 `grdf_orange`）。
- **Gazebo**：`pipes_synthetic.obj` 仅视觉、无碰撞（避免影响飞行）；GRDF 参考线在 standard/showcase 中为贴地参考带。
- **地面站**：左侧图层“合成燃气支管（模拟）”“GRDF 公开参考管网（无埋深）”独立开关；叠加线/测点锚（表箱、阀门、三通）与 GLB 管体同步显隐。点击楼栋卡片显示该楼“已接入（模拟）”或“无（GRDF 仅参考）”。
- 物理限制：示踪量为无量纲模拟（一阶高斯羽流稳态近似 + 一阶滞后 + 噪声），未实现真实气体扩散、密度/浮力/障碍物绕流；建筑网格不改变“风场”求解。
