# ROS 桥接契约（ROS_BRIDGE_CONTRACT）

地面站与 Codex 的 ROS 桥接程序之间的验收契约。桥接程序是**独立进程**，只依赖 `rospy`、`numpy`、`websockets`。

## 1. 输入（桥接程序订阅）

| 话题 | 类型 | 用途 | 必需 |
|---|---|---|---|
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 位置 + 四元数（map/ENU） | 必需 |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | 速度 | 必需 |
| `/mavros/state` | `mavros_msgs/State` | 飞行模式、连接 | 必需 |
| `/mavros/battery` | `sensor_msgs/BatteryState` | 电压/电流/剩余 | 必需 |
| `/mavros/global_position/rel_alt` | `std_msgs/Float64` | 相对高度 | 建议 |
| `/livox/lidar`（或 `/scan`） | `sensor_msgs/PointCloud2` | 激光点云（转 `map`） | 建议 |
| `/camera/color/image_raw`、`/camera/depth/image_rect_raw` | `sensor_msgs/Image` | RGB-D | 建议 |
| `/mavros/statustext/recv`、`/mavros/sys_time` | — | 链路延迟估计 | 可选 |
| SLAM 地图 / 里程计 | `PointCloud2` / `Odometry` | SLAM 地图与状态 | 可选 |

## 2. 输出（桥接程序发送）

协议 v1（`docs/WEBSOCKET_PROTOCOL.md`），目标 `/ws/v1/ingest?mission_id=...&vehicle_id=SUNRAY-150&source=simulated`。

## 3. 验收清单（Codex 自测，全部满足即视为接通）

| # | 项目 | 判据 |
|---|---|---|
| 1 | 连接 | 收到 `ready`，`protocol_version=1` |
| 2 | 遥测 | 10 Hz `telemetry`；`GET /api/v1/missions/{id}/telemetry` 返回 ≥ 1 条且含 `position`、`quaternion` |
| 3 | 坐标 | 起飞悬停时 `position ≈ [0,0,~1.5]`（world 原点起飞）；向 +X（东）飞 x 增大 |
| 4 | 航向 | 机头朝北时 `yaw_deg ≈ 0`，朝东 ≈ 90 |
| 5 | 点云 | 二进制 `xyzrgb` 帧，`GET /api/v1/maps/{id}` 的 `recon.points > 0`，`points_dropped_range` 合理（0.25–15 m 之外被裁剪） |
| 6 | 去重 | `integrity.duplicates == 0`，`gaps == 0` |
| 7 | 时间 | `time_backwards == 0`；`timestamp` 为 ROS 仿真时间 |
| 8 | RGB-D（可选） | `POST /api/v1/reconstruction/{id}/tsdf` 返回 `triangles > 0` |
| 9 | 结束 | `finish` 后 `integrity.complete == true` |
| 10 | 真值 | 桥接程序不发送任何真值；`GET /api/v1/truth/{id}` 在巡检模式返回 403 |

## 4. 性能建议

- 点云 ≤ 5 Hz、≤ 100k 点/帧；先在 WSL 内做体素降采样（≥ 2 cm）再发送。
- RGB-D ≤ 5 Hz，640×480 时 depth u16 = 614 KB、JPEG ≈ 60–120 KB。
- 发送队列上限 10 帧；队列满时丢弃最旧的**点云/图像**帧，遥测帧永不丢弃。
- 不要在一个 WebSocket 上混用多个 `vehicle_id`；多机请各开一条连接。

## 5. 版本与兼容

- `protocol_version` 目前为 1。新增字段向下兼容；新增 `data_type` 或改变 payload 布局需升级版本，地面站会拒绝未知版本并回复 `ok:false`。
- 旧接口保持不变：`/ws/stream`、`/api/*`（LyonCity V1）与 Sunray-Next `/frames` 归档均可在 V2 中回放。
