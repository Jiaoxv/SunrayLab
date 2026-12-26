# 两套自研地面站功能审计与融合方案

- 审计时间：2026-12-22 20:20 (+0800)
- 审计对象（只读，未修改）：
  - **A. Sunray-Next 巡检地面站**：`C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential\station\`
  - **B. LyonCity 城市数字孪生地面站**：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\city_simulation\`（`digital_twin\station_server.py`、`web\`）
- 审计方法：直接阅读源码、离线交付包 `Sunray-Next\Next\multi2\` 的真实数据文件，以及 LyonCity `reports\test_summary.json`（169/169）。
- 结论：**A 强在"实时数据链路 + 增量重建 + 断线续传"，B 强在"城市级三维孪生 + 图层 + 真值隔离 + 自动化测试"。两者协议互不兼容，必须新增统一数据层（协议 v1），再把两套历史数据以适配器方式接入，原有接口保持不变。**

## 1. 逐项对比

| 项目 | A. Sunray-Next 巡检站 | B. LyonCity 城市孪生站 | 融合决策 |
|---|---|---|---|
| 前端框架 | Vue 3（全局构建）+ Three.js（非模块版），`index.html` 68 行 + `ui.js` 289 行（压缩风格） | 原生 JS + Three.js r160（ES Module）+ GLTFLoader / OrbitControls，`app.js` 1383 行 | 新前端 `web_v2` 用 Vue 3 + Three.js r160 模块版；A 的增量缓冲区算法（`grow/append`）与 B 的 GLB/图层代码思想移植到新前端 |
| 后端框架 | FastAPI + uvicorn，端口 8815（回放 8827、仿真 8826），需 WSL 内 Python | FastAPI + uvicorn，端口 8830，Windows venv `D:\LyonCityTools\venv` | 统一为 Windows 端 FastAPI（8830），V2 应用挂载 B 的全部旧路由，新增 `/api/v1/*`、`/ws/v1/*` |
| WebSocket 协议 | `/frames?after=N`：先发 JSON 元数据（每次 `revision` 变化重发），随后发二进制帧 | `/ws/stream?mode=replay\|live&mission=&speed=&after=N`：JSON 元数据 + JSON 帧 `{type:"frame",...}` + `{type:"end"}` | 协议 v1：JSON 信封 + 二进制帧；保留两套旧端点不动（兼容层） |
| 二进制数据格式 | `[u32 json_len][json 元数据(4 字节对齐)][xyz f32×3n][rgba u8×4n][tri u32×3nf]`，`count` 为累计点数，`n/nf` 为本帧增量 | 无二进制，全部 JSON（`pts` 为数组） | v1 采用 A 的"长度前缀 JSON 头 + 紧凑数组"封装，点云 `xyz f32 + rgb u8`，图像为 JPEG 字节 |
| 飞行状态字段 | `t,p[3],q[x,y,z,w],matches,dt(ms),revisits,lidar,wall,velocity[3],leg,color,valid` | `t,p[3],yaw(deg),v[2],agl,tracer,cov,obs,tot,hits` | v1 `telemetry` 字段取并集：位置、四元数、航向、水平/垂直速度、相对高度、航程、匹配数、SLAM 状态等 |
| 建图数据格式 | 增量点云 + 增量三角网格（只对深度图相邻像素三角化，不跨空洞） | 立面栅格 `quads`（building_id, edge, u0,u1,z0,z1）+ 128 个面片 | v1 `map` 同时支持 `pointcloud`（传感器点）与 `surface_patch`（B 的立面覆盖）两种数据类型 |
| 点云传输方式 | 服务端 `Incremental.integrate` 融合后只发**新增点**，体素键 RGB-D 0.036 m / 雷达 0.083 m | 每帧 JSON 携带 `pts`（含类型码 0 地面 1 立面 2 管道命中 3 轨迹） | v1 入站原始点云二进制；出站增量点云二进制（沿用 A 的 `count/n` 累计语义） |
| 巡检任务管理 | 无任务库；以运行目录 `fleet-xxxx` 为单位，`pad.json/gas.json/alerts.json/mission.json/events.json` | 任务为 JSON 文件 `data/missions/*.json`，无状态机 | 新增 SQLite 任务库与状态机（待执行→初始化→自主探索→…→任务结束） |
| 缺陷识别 | `defect_model.py`（OpenCV 随机森林，1600 张合成训练图）+ `/component` 单部件分类 | 无 | 保留为独立适配器（算法 AI 负责），v1 定义 `defect` 数据类型与接口 |
| 泄漏源定位 | `events.json` 的 `localized` 事件、`multi.json` 的 `points/errors`，由搜索算法产生 | 演示代理候选 C01–C05（非算法），真值 `meta.truth` 单独存放 | v1 `leak` 数据类型只接收算法输出；真值只允许走 `truth` 专用接口（离线评估模式） |
| 数据导出 | `Survey.ply`、`Survey.glb`、`trajectory.json`、离线 `Station.html` | `/api/export/ply`、`geojson`、`csv`、`nav`（WGS84） | v1 `/api/v1/export` 支持 PLY/PCD/GLB/OBJ/CSV/JSON，并附带坐标原点、轴、单位、时间范围、来源、参数 |
| 历史回放 | 客户端播放/拖动时间轴；离线归档自包含 | 服务端 `mode=replay` 按倍速推流；`after=N` 续传 | v1 `/ws/v1/replay` 兼容两种历史任务 |
| 坐标系统 | 局部 XYZ，Z 向上，米（house_3 西墙局部系，Y 为北） | 局部 ENU：X 东、Y 北、Z 上，原点 EPSG:2154 (840710, 6521090)，高程 170.34 m；glTF 轴换算 (x,z,−y) | v1 统一到 B 的城市局部 ENU；A 的数据导入时登记其局部原点（`frame_id`），显示为独立建图坐标架 |
| 异常恢复机制 | `Feed.revision` 元数据修订、`record_signature` 监听迟到文件、`finish_grace` 5 s 收尾、客户端指数退避重连 250 ms→2 s、`after=N` 续传、帧序号 `i` 连续性校验 | 服务端 `after` 续传、`ConnectionClosed` 捕获、客户端自动重连（测试 10/11 截图验证） | 全部保留并写入 v1：`sequence` 去重、`after_seq` 续传、`revision` 元数据、结束完整性检查 |
| 性能表现 | 567 帧 / 966,466 点 / 1,126,615 三角形（multi2 实测），浏览器增量缓冲区预分配翻倍 | 9.8 MB GLB、2363 帧 JSON 推流；169 项测试约 46 s | v1 目标见 `PERFORMANCE_REPORT.md`（如实记录） |

## 2. 必须保留的已验证机制（逐条落地位置）

| 机制 | 来源 | v1 落地 |
|---|---|---|
| `Feed.revision` 元数据更新 | A | `ground_station/hub.py: MissionState.revision`，`/ws/v1/live` 在修订变化时重发元数据 |
| WebSocket 断线续传 `after=N` | A、B | `/ws/v1/live?after_seq=N`、`/ws/v1/replay?after_frame=N` |
| 帧序号管理与重复帧过滤 | A（`i` 连续性） | `hub.py: IngestHub.ingest()` 按 `(mission, vehicle, data_type)` 的 `sequence` 去重，重复帧计数为 0 接收 |
| 飞行结束数据完整性检查 | A（`finish_grace`、`check_feed.py`） | `POST /api/v1/missions/{id}/finish` + `GET /api/v1/missions/{id}/integrity`（序号缺口、时间单调、帧数） |
| 历史任务回放 | A、B | `ground_station/legacy_import.py` 将两套历史任务导入统一任务库 |
| 实时点云增量更新 | A | `ground_station/reconstruction.py: Reconstructor` 体素融合，仅发布新增点 |
| 567 帧历史复飞数据兼容 | A | 从 `multi2\Station.html` 提取原始 567 帧二进制归档导入（`legacy_import.py`） |

## 3. 融合方案（架构）

```text
Codex: ROS / PX4 / SLAM ──► ros_bridge（独立进程，Codex 编写）
                              │  ws://127.0.0.1:8830/ws/v1/ingest  (协议 v1)
                              ▼
LyonCity_V2 地面站（FastAPI, 8830）
  ├─ /ws/v1/ingest   入站：遥测/点云/RGB-D/气体/事件…（二进制）
  ├─ /ws/v1/live     出站：实时（after_seq 续传）
  ├─ /ws/v1/replay   出站：历史回放（LyonCity 任务 + Sunray-Next 567 帧）
  ├─ /api/v1/*       任务库(SQLite)、图层、重建、导出、报告、完整性
  ├─ /ws/stream、/api/*、/assets、/static   ← LyonCity 旧接口原样保留
  └─ /legacy/        旧版 LyonCity 界面（可回退）
web_v2/（Vue 3 + Three.js r160）← 唯一主入口 http://127.0.0.1:8830/
```

- 数据三层隔离：`reference`（城市公开数据）/ `measured`（无人机观测与重建）/ `truth`（仿真真值，默认关闭，仅 `/api/v1/truth/*` 且 `mode=evaluation` 时可读）。
- 模拟数据、历史回放、实时连接在界面分别用 `SIMULATED` / `REPLAY` / `LIVE` 标识。
- 原两套地面站目录保持只读、可恢复：A 未改动；B 的 `digital_twin/station_server.py` 与 `web/` 未改动（V2 以新增文件方式叠加）。

## 4. 历史数据字段核实（Sunray-Next `Next\multi2\`）

| 文件 | 实际字段 | 用途 |
|---|---|---|
| `Survey.ply` | binary_little_endian，966,466 顶点，`x y z (f32) r g b sensor (u1)`，Z 向上米；sensor 0=RGB-D，1=雷达 | 已融合测量点云（Measured） |
| `Survey.glb` | glTF 2.0，POSITION + COLOR_0 + 索引，Y-up | 重建网格展示参考 |
| `trajectory.json` | 567 条：`t,p,q,matches,dt,revisits,lidar,wall,velocity,leg,color,valid,i,count,dist,n,nf,faces` | 飞行遥测与帧索引 |
| `fusion.csv` | 2931 行：`t,x,y,z,vx,vy,vz,matches,revisit,wall,age_floor,age_wall,delay,depth_dt,snaps` | 高频融合位姿 |
| `reference.csv` | 14674 行：`t,x,y,z,qx,qy,qz,qw` | 仿真参考位姿（**真值层**） |
| `instrument.csv` | 2919 行：`t,x,y,z,signal`（无量纲示踪） | 气体曲线 |
| `navigation.csv` | 1982 行：`t,label,age,x,y,gx,gy,step_x,step_y,clearance,offset` | 导航状态 |
| `events.json` | `[t, kind, value, pos]`，kind 含 plan/arrive/turn/found/sense/anomaly/localized/… | 事件时间轴、复检轨迹 |
| `multi.json` | `run,expected,found,matches,errors,points,sources,wind,alerts` | 泄漏定位结果（`sources` 为真值） |
| `volume.npz` | `c(55,38,33), origin, h, wind, sources, solid, divergence, mass_error` | 示踪浓度体（**含真值 source**，仅评估模式） |
| `coverage.json` | `frames,groups{Header,Rise,all},edges[...]` | 管道巡检覆盖率 |
| `Station.html` | 内嵌 gzip+base64 的 567 帧二进制归档 | 原始帧流（用于续传/去重回放测试） |

**缺失项**：`multi2` 中没有原始 RGB-D 深度图帧（只有融合后的点与彩色 JPEG 缩略图），因此**无法用该数据验证真实 RGB-D TSDF 融合**；TSDF 仅能用明确标记的合成深度数据做接口与算法测试，报告中如实标注。

## 5. 状态分类

- 已实际验证通过：源码审计、字段核实、567 帧归档提取（见 `reports/INTEGRATION_REPORT.md`）。
- 已实现但待联调：v1 入站接口（等待 Codex 的 ROS 桥接）。
- 外部依赖阻塞：无。
