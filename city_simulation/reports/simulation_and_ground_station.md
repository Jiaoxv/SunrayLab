# 模拟巡检任务与自研数字孪生地面站

> 代码：`digital_twin/city_sim.py`、`digital_twin/station_server.py`、`web/{index.html,css/style.css,js/app.js}`｜数据：`data/missions/city_patrol_demo.json`｜验证：`tests/test_api_ws.py`（45 项）、`tests/test_web_ui.py`（41 项，headless Chrome）｜截图：`reports/screenshots/`。

## 1. 模拟巡检任务（`city_patrol_demo`）

- **性质**：固定种子模拟演示，**不是实飞、不是 Gazebo/PX4 运行结果**；任务 JSON 与页面均标注 `SIMULATED`。
- **航线**：16 个路点在 36 栋建筑间按 5 m 栅格 A* 规划（建筑外扩 2.6 m 缓冲、逐段 string-pull 平滑）；总长 1417.6 m，速度 3.0 m/s，巡航离地 10 m，dt=0.2 s（5 Hz），2363 帧 / 0–472.4 s（`meta.duration_s=472.6` 为 2363×0.2）。
- **机载“传感器”**：立面按 1.0 m × 1.5 m 栅格（32260 个），每帧对 24 m 内、朝向可见窗格做射线投射（含遮挡检查与 ±3 cm 噪声）；覆盖 8001 格（24.8%）；地面每 3 帧 6 条环带采样；对 19 m 内的合成管网点做命中（type 2，共 578 帧有新增）。点云累计 12733 点，色彩按 type（0 地面 / 1 立面 / 2 管点）区分。
- **重建示意**：按被观测立面的 (楼, 边) 范围合并为 128 个立面四边形面片（`quads`），随覆盖推进分批发出；地面站用半透明青色面片叠加显示。
- **示踪读数**：两个模拟源（S1 B07、S2 B03 的合成绕楼管端点）的一阶高斯羽流叠加（风 (0.90, −0.35) m/s，强度 2.1/0.75，σ=0.65+0.16·along）经一阶滞后 0.35 与噪声形成读数（无量纲）；阈值 0.085；峰值 1.458（帧 769，t=153.8 s）。
- **演示候选**：读数超阈值时取 34 m 内最近住宅的最近合成管点作为候选位置，得 C01–C05（B11、B07、B05、B03、B04），`conf` 按峰值与命中帧数计算。**这是演示代理，不是泄漏搜索算法**（另一条开发线负责）。
- **事件**：起飞、示踪峰、5 个候选（C01 t=61.2、C02 153.0、C03 345.4、C04 346.2、C05 377.8）、降落；时间轴刻度与上一/下一事件按钮使用候选事件。
- **真值隔离**：`meta.truth` 仅在两处：磁盘任务 JSON 与 `/api/truth/{id}` / `/api/mission?truth=1`；`/api/mission` 默认、`/api/missions` 与 WebSocket `meta`/`frame` 均剔除 `truth`（`tests/test_api_ws.py` 断言）。前端只有用户显式打开“仿真真值源”图层才懒加载 `/api/truth`。

## 2. 地面站后端（FastAPI，仅 127.0.0.1）

启动：`D:\LyonCityTools\venv\Scripts\python.exe digital_twin\station_server.py --port 8830`（或项目根 `Start_GroundStation.cmd`）。

| 接口 | 说明 |
|---|---|
| `GET /`、`/static/*`、`/assets/*` | 单页地面站（Three.js r160 + 原生 ES 模块）、City.glb、CSS |
| `GET /api/health` | 存活与任务列表 |
| `GET /api/city` | 建筑（含用途/高度/高度来源/年代/套数/轮廓/高度区间）、合成管网 256 元素、GRDF 45 段、地形 31×31、统计 |
| `GET /api/missions` | 任务元数据列表（无 truth） |
| `GET /api/mission/{id}` | 任务帧与元数据；`?truth=1` 才附离线真值；默认无 truth |
| `GET /api/truth/{id}` | 离线真值源（仿真真值层专用，附“不下发控制/流”说明） |
| `GET /api/config/origin` | 与 `configs/origin.json` 完全一致 |
| `GET /api/export/ply?frame=N&kind=all|lidar|pipes` | ASCII PLY：当前帧之前累计点云 + 轨迹（type 0/1/2/3 着色） |
| `GET /api/export/geojson?frame=N&layer=all` | 合成管网 256 + GRDF 45 + 建筑 36 + 截至帧 N 的重建面片；坐标局部 ENU 米，附原点元数据；GRDF 未知属性为 null |
| `GET /api/export/csv?frame=N` | 遥测（t、x/y/z、yaw、vx/vy、agl、tracer、coverage、obs、tot、new_hits） |
| `GET /api/export/nav` | WGS84 航迹 CSV（每 5 帧，lat/lon/alt NGF + 局部 xyz） |
| `WS /ws/stream?mode=live|replay&mission=…&speed=…&after=N` | 帧流。校验 Origin 同源（否则 1008/握手拒绝）、`after ∈ [0, 200000]`、任务存在；`meta` 标记 `pose_frame` 为局部 ENU；`mode=replay` 按 `dt/speed` 节拍从 `after` 开始发送；`mode=live` 由后台 `LiveRun` 线程按 `dt/speed` 生产，`Feed.revision` 变更时重发 `meta`；结束发 `{"type":"end","frames":2363,"sent":…,"done":true}`；流内永不含 truth |

**断线续传**：客户端记录最后收到的索引 `lastIdx`；断开 1.2 s 后自动以 `after=lastIdx+1` 重连并累加 `wsRetry`。浏览器实测（48×）：replay 中途断线 → 1 次重试 → 续传至结束共收 2363 帧无丢无重；live 断线 → `after=last+1` 续传（服务端补发停机期间积压帧）。`Feed.revision` 重连时 `meta` 重新下发。

## 3. 地面站前端（Three.js，深色仪表盘）

- **三维场景**：`/assets/City.glb`（44 个节点：36 栋楼 `B01–B36` + 地形/河流/道路/绿化/树 + 合成管网 + GRDF）；glTF Y-up，局部 ENU 以 `(x, z, -y)` 对应（仅此一次映射）；轨道相机（阻尼、俯仰限制）、指北针随相机方位旋转（标注网格北/真北 1.314°）、动态比例尺（透视投影计算）。
- **图层（11 个开关）**：建筑（BD TOPO 轮廓/高度）｜地形/道路/绿化/索恩河｜住宅编号标签｜合成燃气支管（叠加线+表箱/阀门/三通锚点）｜GRDF 公开参考管网（贴地参考线）｜巡检轨迹与无人机（1px 精确轨迹线 + 管状粗轨迹按进度揭示 + 四旋翼模型/旋翼/扫描锥）｜实测点云（Points，type 着色）｜重建面片（按观测进度 drawRange）｜示踪读数光球（尺寸/颜色/透明度随 tracer）｜示踪候选标记（到达 `t_first` 后点亮八面体+标签）｜**仿真真值源（默认关闭，懒加载，离线）**。
- **楼栋筛选与详情**：用途分段（全部 36 / 住宅 14 / 其他 22）同时过滤列表与场景可见性；搜索框按 ID/用途过滤，回车选首项；点击列表或三维场景（射线拾取 GLB 网格）高亮屋顶/棱线并弹出楼栋卡片（CLEABS、用途、高度与来源、层数、套数、建成年份（缺失显示“未知”）、占地、材质代码、局部坐标、窗口位置、合成燃气接入信息、示踪候选、数据来源）；悬停显示拾取提示；`×`/空白处取消选择。
- **时间轴**：播放/暂停（空格）、上一/下一候选事件、事件刻度条（候选橙红）、可拖动滑块（本地模式任意跳转；WS 模式限已接收帧）、时间 `t = … s`、模拟时钟 `T+HH:MM:SS`、`FRAME n / 2363`、速度 1/4/12/24/48×；方向键逐帧/Shift±10。
- **遥测与指标**：X 东/Y 北/Z 高/AGL、航向/地速/本帧新增点/累计点云；示踪大数字（阈值 0.085，“低于阈值/超阈值”）+ 最近 300 s 折线；候选 C01–C05 置信条（点击选楼并跳转 `t_first`）；立面栅格覆盖率与进度条、已观测/总栅格、重建面片数、8 栋住宅面片计数条；数据流状态/收帧计数/重连次数/续传 after；导出链接（随当前帧更新）。
- **视角按钮**：总览、俯视、街区、跟随后视（带建筑碰撞规避：逐高度/方向避开楼体与视线遮挡）、燃气立面（自动用 B07 表箱所在立面外法向取景）。
- **数据流切换**：本地回放（浏览器内帧推进，使用完整 `/api/mission` 本地数据）/ 模拟实时流（WS mode=live）/ 回放流（WS mode=replay）；切回本地时恢复完整 2363 帧。
- **调试/自动化钩子**：`window.__twin`（`info()/setFrame/seekTime/play/pause/setSpeed/setMode/setLayer/setUsage/selectBuilding/setView/disconnect/nodeVisible/selChildren/truthChildren`），供 `tests/test_web_ui.py` 验证；页面 `body.dataset` 同步关键状态。

## 4. 浏览器实测截图（`reports/screenshots/`，全部由 headless Chrome 159 实测生成）

| 文件 | 场景 |
|---|---|
| `01_overview_frame0.png` | 初始加载：总览、全部图层、帧 0、2363 帧、图例/列表/面板 |
| `02_overview_c01_tracer_306.png` | t=61.2 s：C01 候选点亮、示踪 0.141 超阈值、覆盖率 2.5% |
| `03_facade_b07_pipes_card_2200.png` | 燃气立面视角：B07 卡片、合成立管/表箱/绕楼管、点云、青色重建面片、C02 标记 |
| `04_follow_drone_tracer_peak_769.png` | 跟随视角 t=153.8 s：无人机、示踪峰值 1.458 光球、管状轨迹、扫描锥 |
| `05_follow_reconstruction_1400.png` | 跟随视角 t=280 s：轨迹管、点云、重建面片 |
| `06_street_reconstruction_2200.png` | 街区视角 t=440 s：覆盖 24.8%、119 面片、12408 点 |
| `07_truth_layer_overview_2200.png` | 打开“仿真真值源（默认关闭）”图层：总览出现 2 个红色真值标记 |
| `08_filter_residential_list.png` | 用途筛选“住宅”：列表 14 行、场景仅住宅 |
| `09_layers_off_clean_city.png` | 关闭合成/GRDF/点云/面片/示踪/候选/标签：干净城市底模（地下透视对照） |
| `10_ws_replay_resumed.png` | WS 回放流断线续传后：已连接、帧计数 306、重连 1 次、after=72 |
| `11_ws_live_resumed.png` | WS 模拟实时流断线续传后：重连 1 次、after=32 |

展示用 Blender 渲染见 `blender/previews/`（4 张：西南鸟瞰、北街坊街景、B07 燃气立面特写、俯视），配准图见 `reports/registration_overview.png`、`orthophoto_registration.png`。

## 5. 明确的能力边界

- 点云/重建/示踪/覆盖率均为**模拟数据**，不是实测或 Gazebo 传感器输出；未实现 SLAM/融合定位、真实气体扩散、多机协同。
- 未接实机、未操作原生 PrometheusGroundStation、未上传/发布数据；`integration/Sunray-Next/residential` 仅隔离对照，原算法源码未改。
- 地下管道透视通过图层开关实现（合成/GRDF 可整体关闭）；模拟任务生成器不读取显示状态，管道不会遮挡任务射线或雷达。
