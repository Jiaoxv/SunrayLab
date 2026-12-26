# WebSocket 协议 v1（`/ws/v1/ingest`、`/ws/v1/live`、`/ws/v1/replay`）

协议版本：**1**（`protocol_version` 字段必须为 1，其他值直接拒绝）。
实现：`ground_station/protocol.py`（编解码与校验）、`ground_station/hub.py`（去重/续传/重建）。
参考客户端：`examples/send_*.py`、`examples/replay_mission.py`。

## 1. 帧封装（所有二进制消息）

```text
偏移 0   : uint32 LE  json_len
偏移 4   : JSON 头，UTF-8，用空格补齐到 4 字节倍数（长度 json_len）
偏移 4+N : payload（长度 = 剩余字节）
```

JSON 头必填字段：

| 字段 | 类型 | 说明 |
|---|---|---|
| `protocol_version` | int | 固定 1 |
| `mission_id` | str | 任务号，如 `mission_001`；不存在时自动创建 |
| `vehicle_id` | str | 无人机编号，如 `SUNRAY-150` |
| `sequence` | int ≥ 0 | **每条 `(vehicle_id, data_type)` 流独立计数**，从 0 起单调 +1 |
| `timestamp` | float | 秒；ROS 时间（SITL 为仿真时间）；单调，倒序会被计数 |
| `frame_id` | str | 几何 payload 的坐标系，见 `COORDINATE_SYSTEM.md`（默认 `map`） |
| `data_type` | str | 见 §2 |
| `encoding` | str | 见 §2 |
| `time_sync` | object（可选） | `{"clock":"ros\|sim\|wall","sent_wall":epoch_s}` |

约束：小端；JSON 中不允许 NaN；无效值用 `null`（JSON）或 NaN（浮点数组），**不得**用 0 / −1 代替；头 ≤ 64 KB，payload ≤ 64 MB。

## 2. 数据类型与 payload

| data_type | encoding | payload 布局 | 头部附加字段 |
|---|---|---|---|
| `telemetry` | `json` | JSON 对象（§3.1） | — |
| `pose` | `f32x8` | float32×8：`t,x,y,z,qx,qy,qz,qw` | — |
| `pointcloud` | `xyz` | float32[n×3] | `n` |
| `pointcloud` | `xyzrgb` | float32[n×3] + uint8[n×3] | `n` |
| `pointcloud` | `xyzrgba` | float32[n×3] + uint8[n×4]（alpha=传感器号） | `n` |
| `pointcloud` | `sunray-incremental` | float32[n×3] + uint8[n×4] + uint32[nf×3]（历史归档透传） | `n,nf,count,i` |
| `rgbd` | `jpeg+depth16` | uint32 rgb_len + JPEG + uint16[w×h] 深度(mm，0=无效) | `width,height,intrinsics:[fx,fy,cx,cy],pose:{R:[9],t:[3]}` |
| `image` | `jpeg` | JPEG 字节 | `width,height`（可选） |
| `depth` | `depth16` | uint16[w×h] 深度(mm) | `width,height` |
| `gas` / `wind` / `slam` / `pipeline` / `leak` / `defect` / `event` / `surface_patch` / `mission_state` | `json` | JSON 对象（§3.2） | — |

**禁止**把高频完整点云或图像放进 JSON 数组持续发送；必须走二进制 encoding。

### 3.1 `telemetry` JSON 字段

```json
{"position":[x,y,z], "quaternion":[x,y,z,w], "yaw_deg":123.4, "velocity":[vx,vy,vz], "speed_h":3.0, "speed_v":0.1,
 "altitude_agl":10.2, "distance_m":128.4, "flight_mode":"AUTO.MISSION",
 "battery":{"voltage_v":15.8,"current_a":8.5,"remaining":0.82}, "link":{"rtt_ms":12.0,"loss_pct":0.2},
 "slam":{"state":"tracking","confidence":0.93,"matches":420}, "state":"wall_patrol"}
```

只有 `position` 必填；`quaternion` 存在而 `yaw_deg` 缺失时由地面站计算。

### 3.2 其他 JSON 类型关键字段

- `gas`：`signal`（无量纲示踪读数）、`unit`（当前必须为 `dimensionless`）、`position`（可选）。
- `wind`：`wind:[wx,wy]` m/s。
- `slam`：`state`、`confidence`(0–1)、`matches`、`points`、`lag_ms`。
- `pipeline`：`segments:[{a:[x,y,z],b:[x,y,z],r:半径,axis:"x|y|z"}]`。
- `leak`：`points:[{position,confidence,status:"confirmed|candidate|low_confidence",radius_m}]`、`wind`、`unit`。**只能由搜索算法输出**，不得来自场景真值。
- `defect`：`id, position, kind:"corrosion|crack|valve_damage|other", confidence, image_seq`。
- `event`：`kind`（takeoff / plan / arrive / turn / found / anomaly / localized / uncertain / landing …）、`label`、`position`。
- `surface_patch`：`quads:[[building_id, edge, u0, u1, z0, z1], ...]`。
- `mission_state`：`state` ∈ `pending, init, explore, building_id, wall_patrol, pipe_id, recheck, return, finished, aborted`，`target_building`（可选）。

## 3. 入站 `/ws/v1/ingest`

```text
ws://host:8830/ws/v1/ingest?mission_id=...&vehicle_id=...&source=live|simulated|replay
```

1. 连接后服务端发送 `{"type":"ready","protocol_version":1,"mission_id":...}`。
2. 客户端发送二进制帧；服务端对**每一帧**回复 JSON `ack`：
   - `{"type":"ack","ok":true,"duplicate":false,"sequence":n,"accepted":k,"duplicates":d,"gaps":g,"revision":r}`
   - 重复序号：`"duplicate":true`（不计入 accepted，`duplicates` +1）
   - 非法帧：`{"type":"ack","ok":false,"error":"..."}`（连接不断开，`invalid` +1）
3. 控制消息（文本 JSON）：`{"type":"control","action":"finish","success":true|false}` → 回复 `{"type":"finished", "integrity":{...}}`。
4. 背压：服务端在独立线程处理重建，处理速度决定 TCP 接收窗口；客户端发送队列应有上限（建议 >10 帧时丢弃最旧点云帧并保留遥测）。
5. 重连：序号**继续递增**；如需补发，从最后一次 `ack.sequence + 1` 重传，重复帧会被自动过滤。

## 4. 出站 `/ws/v1/live`

```text
ws://host:8830/ws/v1/live?mission_id=...&after=N
```

- 连接后先发 `meta`（§5），再按发布顺序补发 `out` 缓冲中第 N 条之后的消息（断线续传），随后持续推送。
- 若 `after` 早于环形缓冲起点，则改发**快照**：`meta` + 一帧 `reset=true` 的完整点云 + 最新 `telemetry`。
- 环形缓冲上限 256 MB；重复帧为 0（按发布序号顺序发送）。
- 任务结束：最后一条为 `{"type":"end",...}`，随后服务端关闭连接。

二进制出站帧沿用 §1 封装，`data_type="pointcloud"`，头部附加：

| 字段 | 含义 |
|---|---|
| `type` | `cloud` / `rgbd` / `image` |
| `reset` | `true`：浏览器用本帧**替换**整个点云缓冲；`false`：追加 |
| `count` | 替换/追加后的累计点数 |
| `n` | 本帧点数 |
| `start` | 追加起始索引（`reset=false` 时） |

## 5. `meta` 消息

```json
{"type":"meta","revision":12,"mission_id":"mission_001","source":"live","provider":"store","state":"wall_patrol","done":false,
 "accepted":120,"duplicates":0,"invalid":0,"gaps":0,"time_backwards":0,"points":48210,
 "recon":{"frames":120,"points_in":2400000,"points_kept":2310000,"points_dropped_range":...,"points_dropped_outlier":...,"voxel_m":0.05,...},
 "leaks":1,"events":14,"gas_samples":1200,"finished_at":null,"server_time":...}
```

`revision` 每接受一帧 +1；浏览器在 `revision` 变化时刷新状态，与 Sunray-Next 的 `Feed.revision` 机制一致。

## 6. 出站 `/ws/v1/replay`

```text
ws://host:8830/ws/v1/replay?mission_id=...&speed=8&after=0
```

- `provider=store` 的任务：按 `timestamp` 间隔 / speed 推送存储帧，点云逐帧进入重建器（重建过程可见）。
- `provider=lyoncity_file` 的任务（`city_patrol_demo`）：由适配器把 JSON 帧转换为 `telemetry`/`gas`/`event`/`leak`/`surface_patch`/`pointcloud` 消息；真值永不下发。
- 结束：`{"type":"end","mission_id":...,"done":true}`。`source` 字段标明 `simulated` / `simulated_history`，前端显示 `REPLAY`。

## 7. 时间同步与去重策略

- 单一时间基准：`timestamp`（ROS/仿真时间，秒）。服务端另有 `server_time`（墙钟）用于显示"更新时间"，两者不混用。
- 去重：按 `(mission_id, vehicle_id, data_type, sequence)`；`sequence ≤ last` 视为重复。缺口（`sequence > last+1`）计入 `gaps`，在 `GET /api/v1/missions/{id}/integrity` 报告。
- 完整性：`done && gaps==0 && time_backwards==0 && stored==accepted` → `complete=true`。
