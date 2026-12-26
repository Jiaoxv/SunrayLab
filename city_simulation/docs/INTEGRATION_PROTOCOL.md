# 集成协议总览（INTEGRATION_PROTOCOL）

版本：LyonCity_V2 2.0 · 协议 v1 · 2026-12-22

## 1. 架构

```text
ROS / PX4 / SLAM (WSL, Codex)
        │  ros_bridge.py（独立进程，Codex 编写，见 docs/CODEX_INTEGRATION.md）
        ▼  ws://…/ws/v1/ingest   协议 v1（二进制帧 + JSON 头）
FastAPI 地面站 127.0.0.1:8830
  ├─ ground_station/protocol.py      帧封装与校验
  ├─ ground_station/hub.py           去重 / 续传缓冲 / 增量重建 / 派生状态
  ├─ ground_station/reconstruction.py 体素融合、离群点过滤、TSDF、表面网、导出
  ├─ ground_station/store.py         SQLite 任务库（任务、帧、遥测、事件、样本）
  ├─ ground_station/legacy_import.py Sunray-Next 567 帧历史导入；LyonCity 任务注册
  └─ ground_station/server.py        /api/v1/*、/ws/v1/*、旧接口透传、静态资源
Three.js r160 + Vue 3 前端（web_v2/）
        ▲  /ws/v1/live（实时，after=N 续传） / /ws/v1/replay（历史） /api/v1/*（REST）
```

## 2. 数据来源标识（界面必须区分）

| 标识 | 含义 | 触发方式 |
|---|---|---|
| `LIVE` | 实时连接（桥接程序 `source=live`） | `/ws/v1/ingest?...source=live` |
| `SIMULATED` | 模拟 / 合成数据（示例脚本、SITL 未接入前） | `source=simulated` |
| `REPLAY` | 历史任务回放（含真实仿真飞行记录） | `/ws/v1/replay` |
| `EVALUATION` | 离线评估模式（唯一允许读取真值） | `POST /api/v1/mode {mode:evaluation}` |

## 3. 数字孪生三层隔离

| 层 | 内容 | 来源 | 默认 | 接口 |
|---|---|---|---|---|
| **Reference** 城市公开参考数据 | BD TOPO 建筑轮廓/高度、道路、GRDF 公开管网、合成外墙管网 | `data/processed/city_local.json`、`network_synthetic.json` | 开 | `/api/city`、`/api/v1/layers` |
| **Measured** 无人机观测与重建 | 点云、SLAM 地图、表面重建、轨迹、覆盖、气体样本、泄漏估计、缺陷 | `/ws/v1/ingest`、历史导入 | 开（有数据时） | `/ws/v1/live`、`/api/v1/maps/*`、`/api/v1/missions/*` |
| **Ground Truth** 仿真真值 | 泄漏源、参考位姿、示踪浓度体、LyonCity S1/S2 | 导入时写入 `truth` 列 | **关** | 仅 `GET /api/v1/truth/{id}` 且评估模式 |

规则：

1. `/api/v1/missions*`、`/ws/v1/live`、`/ws/v1/replay` 永不返回真值字段（测试 `mission_api_never_returns_truth`、`replay.lyoncity_2363_no_truth`）。
2. 巡检模式下真值接口返回 403。
3. 缺失数据（建筑年代、管道压力、埋深、用途）显示「未知 / 未提供」，不填充。
4. 气体为无量纲示踪物，任何界面与导出不得换算为 ppm / %LEL。
5. 泄漏点只能来自 `leak` 数据类型（算法输出）；LyonCity 演示候选标记 `source=demo_proxy, status=low_confidence`。

## 4. 任务生命周期

```text
POST /api/v1/missions            → pending
ingest 首帧 / mission_state      → init → explore → building_id → wall_patrol → pipe_id → recheck → return
control finish / POST finish     → finished | aborted   + 完整性报告
GET  /api/v1/missions/{id}/integrity
```

## 5. 历史数据

| 任务 | provider | 内容 | 回放方式 |
|---|---|---|---|
| `sunray_next_multi2` | store | 567 帧（966,466 点、1,126,615 三角形）+ 遥测 + 116 事件 + 2 泄漏定位 + 2,919 气体样本；真值：2 源、参考位姿、浓度体 | `/ws/v1/replay`、`POST /api/v1/maps/{id}/build` 离线重建 |
| `city_patrol_demo` | lyoncity_file | 2,363 帧城市模拟巡检（演示代理候选，真值 S1/S2 仅评估模式） | `/ws/v1/replay`、旧接口 `/ws/stream` |

## 6. 接口版本管理

- 协议版本 `protocol_version=1`；REST 前缀 `/api/v1`、WS 前缀 `/ws/v1`。
- LyonCity V1 的 `/api/*`、`/ws/stream`、`/assets`、`/static` 原样保留（169 项旧测试继续通过）。
- 新增字段向下兼容；破坏性变更需升级版本号并保留旧版本至少一个发布周期。

## 7. 相关文档

`docs/WEBSOCKET_PROTOCOL.md` · `docs/COORDINATE_SYSTEM.md` · `docs/ROS_BRIDGE_CONTRACT.md` · `docs/CODEX_INTEGRATION.md` · `docs/API_REFERENCE.md` · `reports/ground_station_comparison.md`
