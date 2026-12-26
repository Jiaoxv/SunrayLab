# REST API 参考（API_REFERENCE）

基址 `http://127.0.0.1:8830`。除特别说明外均返回 JSON；`{id}` 为任务号。

## 系统

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/v1/health` | 健康检查：`ok, protocol_version, mode, missions[], uptime_s` |
| GET / POST | `/api/v1/mode` | 读取 / 切换 `inspection`（默认）或 `evaluation` 模式；POST body `{"mode":"evaluation"}` |
| GET | `/api/v1/config/frames` | 坐标架定义（`configs/v2_frames.json`） |
| GET | `/api/v1/layers` | 图层目录：`id, name, group(reference|measured|truth), available, note` |

## 任务

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/v1/missions` | 任务列表（含 `city_patrol_demo` 文件任务）；`truth` 恒为 null |
| POST | `/api/v1/missions` | 新建任务 `{id?, name, vehicle_id, frame_id, source, note}` → `pending` |
| GET | `/api/v1/missions/{id}` | 任务详情 + `live`（meta、重建统计）；无真值 |
| POST | `/api/v1/missions/{id}/finish` | 结束任务 `{success:true|false}` → 完整性报告 |
| GET | `/api/v1/missions/{id}/integrity` | 帧数、各流序号范围、缺口、重复、时间倒序、`complete` |
| POST | `/api/v1/missions/{id}/state` | 设置任务状态 `{state}` |
| DELETE | `/api/v1/missions/{id}?confirm=1` | 删除任务及全部帧（历史导入任务 403） |
| GET | `/api/v1/missions/{id}/telemetry?after_t=&limit=` | 遥测序列 |
| GET | `/api/v1/missions/{id}/events` | 事件时间轴 |
| GET | `/api/v1/missions/{id}/leaks` | 泄漏估计（算法输出，`unit=dimensionless`） |
| GET | `/api/v1/missions/{id}/defects` | 缺陷列表 |
| GET | `/api/v1/missions/{id}/gas?after_t=` | 气体样本 |
| GET | `/api/v1/missions/{id}/image/{kind}` | 最新 `image` / `rgbd` 的 JPEG（`kind=image|rgbd`） |
| GET | `/api/v1/vehicles` | 无人机列表与在线状态、最新位置、电量、链路 |
| GET | `/api/v1/truth/{id}` | 仿真真值 —— **仅评估模式**，否则 403 |

## 地图与重建

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/v1/maps` | 各任务重建摘要 |
| GET | `/api/v1/maps/{id}` | `format=meta`（默认）：重建统计 + 原点元数据 |
| GET | `/api/v1/maps/{id}?format=bin&voxel=` | 点云二进制 `float32[n×3]+uint8[n×3]`，响应头 `X-Count` |
| POST | `/api/v1/maps/{id}/build` | 用全部存储点云帧离线重跑增量重建 |
| POST | `/api/v1/maps/{id}/mesh` | `{method:"occupancy", voxel:0.1}` 由观测体素生成表面网（未观测区域保持空白） |
| GET | `/api/v1/maps/{id}/mesh?format=glb|obj|bin` | 下载网格 |
| POST | `/api/v1/reconstruction/{id}/tsdf` | `{voxel:0.05, trunc:0.3, length:[..], origin:[..]}` RGB-D TSDF 融合（需 `rgbd` 帧带内参与位姿） |

## 导出（`/api/v1/export`）

参数：`mission_id`、`format=ply|pcd|glb|obj|csv|json`、`layer=cloud|mesh|trajectory|events|gas|leaks`、`voxel`（可选降采样）。
所有文件附带坐标原点、坐标轴、单位、时间范围、数据来源、处理参数。

## 报告

| 方法 | 路径 | 说明 |
|---|---|---|
| POST | `/api/v1/reports/{id}` | 生成巡检报告（HTML，标注「仿真巡检报告」） |
| GET | `/api/v1/reports/{id}?format=html|pdf|json|csv` | 获取报告；`pdf` 通过本机 Chrome 无头打印 |

## 旧接口（LyonCity V1，原样保留）

`GET /api/health`、`/api/city`、`/api/missions`、`/api/mission/{id}`、`/api/truth/{id}`、`/api/export/{ply,geojson,csv,nav}`、`/api/config/origin`、`WS /ws/stream`、静态 `/assets`、`/static`，旧界面 `/legacy/`。

## WebSocket

| 路径 | 方向 | 说明 |
|---|---|---|
| `/ws/v1/ingest?mission_id&vehicle_id&source` | 入 | 协议 v1 数据帧 + `control` 消息；逐帧 `ack` |
| `/ws/v1/live?mission_id&after=N` | 出 | 实时流，`meta` + 二进制 + JSON，断线续传 |
| `/ws/v1/replay?mission_id&speed&after` | 出 | 历史回放 |
| `/ws/stream` | 出 | 旧版 JSON 流（兼容） |

详见 `docs/WEBSOCKET_PROTOCOL.md`。
