# CODEX_INTEGRATION — 如何把 ROS / PX4 / SLAM / 传感器数据接入地面站

> 读者：负责 WSL / ROS Noetic / Gazebo Classic / PX4 SITL / SUNRAY-150 / MAVROS / SLAM 的 Codex。
> 地面站侧已经实现并测试了本文全部接口（协议版本 1）。**Codex 只需要写一个独立的桥接程序，不需要、也不应修改地面站代码。**

## 0. 一句话结论

在 WSL 里写一个 `ros_bridge.py`（rospy → websockets），把 ROS 话题转成地面站协议 v1 的二进制帧，推到：

```text
ws://<地面站IP>:8830/ws/v1/ingest?mission_id=<任务号>&vehicle_id=SUNRAY-150&source=simulated
```

每帧格式固定为 `[u32 json_len][JSON 头(4 字节对齐)][二进制 payload]`，地面站逐帧回复 `ack`。坐标系统一用 **MAVROS `map` 坐标系 = 城市局部 ENU**（米），时间用 **ROS 时间（秒）**。

## 1. 启动与网络

| 项目 | 做法 |
|---|---|
| 启动地面站（Windows） | 双击 `Start_GroundStation.cmd`（127.0.0.1:8830）。若桥接程序运行在 WSL2 且未开启镜像网络，用 `Start_GroundStation.cmd --lan` 或 `python ground_station\server.py --host 0.0.0.0 --port 8830`（仅在本机受信任网络使用） |
| WSL2 访问 Windows | Windows 主机 IP：`ip route | grep default | awk '{print $3}'`；WSL 镜像网络模式下可直接 `127.0.0.1` |
| 校验 | `curl http://<IP>:8830/api/v1/health` → `{"ok":true,"protocol_version":1,...}` |
| Origin 限制 | 浏览器跨域连接会被拒绝（1008）；Python `websockets` 客户端不带 Origin，可直接连接 |
| 依赖 | WSL 内 `pip install websockets numpy`（通常已存在） |

## 2. 必须遵守的三条约定

1. **坐标系 `frame_id="map"`**：MAVROS `local_position` 的 `map` 系（ENU，X 东、Y 北、Z 上，米）。Gazebo world 的原点就是城市局部原点（EPSG:2154 E=840710, N=6521090, 高程 170.34 m）。PX4 起飞点必须设在 world 原点，否则 `map` 与城市坐标系错位。**不要**把 NED 发过来，MAVROS 已完成 NED→ENU。
2. **时间 `timestamp`**：ROS 时间（SITL 为仿真时间），单位秒，float64。四元数顺序 `[x, y, z, w]`，Hamilton 约定，机体系→map 系。
3. **序号 `sequence`**：每条 `(vehicle_id, data_type)` 流从 0 开始 +1 递增；重连后**继续递增**（不要归零）。重复序号会被丢弃并计数，序号缺口会在完整性检查中报告。

## 3. 话题 → 数据类型映射

| ROS 话题 | data_type / encoding | 频率建议 | payload |
|---|---|---|---|
| `/mavros/local_position/pose` + `velocity_local` + `/mavros/state` + `/mavros/battery` + `/mavros/global_position/rel_alt` | `telemetry` / `json` | 10 Hz | JSON：`position`, `quaternion`, `velocity`, `yaw_deg`, `altitude_agl`, `distance_m`, `flight_mode`, `battery{voltage_v,current_a,remaining}`, `link{rtt_ms,loss_pct}` |
| `/mavros/local_position/pose`（高频） | `pose` / `f32x8` | 可选 30–50 Hz | float32×8：`t,x,y,z,qx,qy,qz,qw` |
| `/livox/lidar` 或 `/scan`（PointCloud2，先转到 map 系） | `pointcloud` / `xyzrgb` 或 `xyz` | ≤ 5 Hz，≤ 100k 点/帧 | float32[n×3] (+ uint8[n×3]) |
| `/camera/color/image_raw` + `/camera/depth/image_rect_raw` | `rgbd` / `jpeg+depth16` | ≤ 5 Hz | `u32 rgb_len` + JPEG + `uint16[w*h]` 深度（mm，0=无效）。头部带 `width,height,intrinsics:[fx,fy,cx,cy],pose:{R:[9],t:[3]}`（TSDF 重建需要） |
| `/camera/color/image_raw` | `image` / `jpeg` | ≤ 5 Hz | JPEG 字节 |
| 气体传感器（无量纲示踪） | `gas` / `json` | 10 Hz | `{"signal":0.21,"unit":"dimensionless","position":[x,y,z]}` |
| 风速估计 | `wind` / `json` | 1 Hz | `{"wind":[wx,wy]}` |
| SLAM 状态 | `slam` / `json` | 1 Hz | `{"state":"tracking","confidence":0.9,"matches":420,"points":123456,"lag_ms":12}` |
| SLAM 地图 / 里程计（可选） | `pointcloud` / `xyzrgb`，`frame_id="map"` | ≤ 1 Hz | 与激光同格式，界面归入「SLAM 地图」 |
| 管道识别结果 | `pipeline` / `json` | 事件触发 | `{"segments":[{"a":[..],"b":[..],"r":0.053,"axis":"z"}]}` |
| 泄漏源估计（算法 AI） | `leak` / `json` | 事件触发 | `{"points":[{"position":[..],"confidence":0.8,"status":"confirmed","radius_m":0.3}],"wind":[..],"unit":"dimensionless"}` |
| 缺陷识别 | `defect` / `json` | 事件触发 | `{"id":"D1","position":[..],"kind":"corrosion","confidence":0.7,"image_seq":123}` |
| 任务事件 | `event` / `json` | 事件触发 | `{"kind":"takeoff|found|anomaly|localized|landing","label":"...","position":[..]}` |
| 任务阶段 | `mission_state` / `json` | 变化时 | `{"state":"wall_patrol","target_building":"B07"}`，状态取值见下 |
| 立面覆盖面片（可选） | `surface_patch` / `json` | 1 Hz | `{"quads":[[building_id, edge, u0, u1, z0, z1],...]}` |

任务状态机：`pending → init → explore → building_id → wall_patrol → pipe_id → recheck → return → finished`（异常 `aborted`）。

## 4. 结束与完整性

飞行结束后发送控制消息：

```json
{"type":"control","action":"finish","success":true}
```

地面站返回 `finished` 与完整性报告（帧数、重复、缺口、时间倒序），并可在 `GET /api/v1/missions/{id}/integrity` 复查。**重复帧目标为 0、缺口为 0。**

## 5. 最小桥接骨架（复制即可用）

```python
#!/usr/bin/env python3
# ros_bridge.py — minimal ROS -> LyonCity_V2 bridge (run inside WSL, after ROS + MAVROS are up)
import json, struct, time, asyncio, numpy as np, rospy, websockets
from sensor_msgs.msg import PointCloud2, Image
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2          # ros-noetic-sensor-msgs-py

URL = "ws://<WINDOWS_HOST_IP>:8830/ws/v1/ingest?mission_id=mission_001&vehicle_id=SUNRAY-150&source=simulated"
seq = {}
def frame(dt, enc, payload, t, **extra):
    s = seq[dt] = seq.get(dt, -1) + 1
    h = dict(protocol_version=1, mission_id="mission_001", vehicle_id="SUNRAY-150", sequence=s, timestamp=t,
             frame_id="map", data_type=dt, encoding=enc, **extra)
    js = json.dumps(h, separators=(",", ":")).encode(); js += b" " * (-len(js) % 4)
    return struct.pack("<I", len(js)) + js + payload

async def main():
    async with websockets.connect(URL, max_size=None) as ws:
        print(await ws.recv())                                  # ready
        loop = asyncio.get_running_loop()
        q = asyncio.Queue(maxsize=50)
        def cb_pose(msg):
            p, o = msg.pose.position, msg.pose.orientation
            q.put_nowait(frame("telemetry", "json", json.dumps(dict(position=[p.x, p.y, p.z], quaternion=[o.x, o.y, o.z, o.w])).encode(), msg.header.stamp.to_sec()))
        def cb_cloud(msg):
            pts = [(x, y, z) for x, y, z, _ in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)][:100000]
            arr = np.asarray(pts, "<f4").tobytes()
            q.put_nowait(frame("pointcloud", "xyz", arr, msg.header.stamp.to_sec(), n=len(pts)))
        rospy.init_node("lyoncity_bridge")
        rospy.Subscriber("/mavros/local_position/pose", Odometry, cb_pose)
        rospy.Subscriber("/livox/lidar", PointCloud2, cb_cloud)
        while not rospy.is_shutdown():
            try: data = q.get_nowait()
            except asyncio.QueueEmpty: await asyncio.sleep(0.01); continue
            await ws.send(data); print(await ws.recv())        # ack
asyncio.run(main())
```

注意：`rospy` 回调在独立线程，示例用队列转到 asyncio 线程发送；生产版本请把 PointCloud2 用 `numpy.frombuffer` 向量化解析并做 NED/ENU 检查（MAVROS 已是 ENU，激光话题需用 TF 转到 `map`）。

## 6. 先不接 ROS 也能验证：Windows 端示例脚本

```bat
D:\LyonCityTools\venv\Scripts\python.exe examples\send_telemetry.py --mission mission_demo
D:\LyonCityTools\venv\Scripts\python.exe examples\send_pointcloud.py --mission mission_demo
D:\LyonCityTools\venv\Scripts\python.exe examples\send_rgbd.py --mission mission_demo
D:\LyonCityTools\venv\Scripts\python.exe examples\send_gas_data.py --mission mission_demo
D:\LyonCityTools\venv\Scripts\python.exe examples\replay_mission.py --mission sunray_next_multi2 --speed 20
```

打开 `http://127.0.0.1:8830/` → 「飞行监控 / 实时建图」，数据来源标识为 `SIMULATED`（示例）或 `REPLAY`（历史）。真实桥接请用 `source=live`，界面显示 `LIVE`。

## 7. 真值与边界

- 地面站**不会**向普通任务接口返回任何仿真真值；泄漏源真值只在「离线评估模式」下由 `GET /api/v1/truth/{id}` 读取。桥接程序不要发送真值；算法评估请由算法 AI 单独导出。
- 地面站不做任何飞行控制，不回写 ROS；`/ws/v1/ingest` 是单向的。
- 不要修改 `gazebo/`、`web/`、`digital_twin/station_server.py`；新增需求以适配器或新 `data_type` 提出协议升级（`protocol_version` 递增）。

相关文档：`docs/WEBSOCKET_PROTOCOL.md`（字段全集）、`docs/COORDINATE_SYSTEM.md`（坐标换算）、`docs/ROS_BRIDGE_CONTRACT.md`（验收清单）、`docs/API_REFERENCE.md`。
