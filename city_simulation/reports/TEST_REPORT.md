# 自动化测试与验证报告（TEST_REPORT）

> 结论：**自动化 169/169 通过**（静态数据 83、API/WS 45、headless Chrome 界面 41）；Blender 后台重开 `ok: true`；Gazebo 仅离线 XML/URI 校验通过。**失败 0 项；未测/阻塞项见第 6 节**（`wsl.exe` 被本机安全策略列入黑名单，Gazebo/PX4/ROS 运行时无法执行）。

| 类别 | 数量/结论 | 证据 |
|---|---|---|
| 通过：自动化测试 | 169/169（3 个套件，exit code 0） | `reports/test_summary.json`、`reports/test_static_data.json`、`reports/test_api_ws.json`、`reports/test_web_ui.json`、`logs/test_*.log` |
| 通过：Blender 后台重开 | `ok: true` | `reports/blender_reopen_check.json`、`logs/blender_verify.log` |
| 通过：Gazebo 离线导出校验 | `xml_ok: true, problems: []`（运行时未测） | `data/processed/gazebo_export_report.json`、`logs/gazebo.log` |
| 通过：浏览器实测截图 | 11 张 1920×1080 | `reports/screenshots/01…11_*.png` |
| 失败 | 0（历史失败与修复见第 5 节） | `reports/test_summary.json.failed = []` |
| 未测 | Gazebo 运行时加载/物理/实时率/传感器、PX4 SITL 飞行、ROS Noetic 话题/时间同步、真实气体扩散、实机与原生地面站 | 第 6 节 |
| 阻塞 | `wsl.exe` 程序黑名单（`PROGRAM BLOCKED BY SECURITY POLICY`）；`reg.exe` 同样被拒 | `logs/gazebo.log`、`reports/blender_reopen_check.json.runtime_blocker`、`integration/CHANGES.md` |

## 1. 测试环境与运行方式

| 项 | 值 |
|---|---|
| 主工作目录 | `C:\Users\111\Documents\Codex\2026-12-19\new-chat\city_simulation` |
| 交付副本 | `C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity` |
| OS / Shell | Windows 10/11，Git Bash + PowerShell 5.1 |
| Python | `D:\LyonCityTools\venv\Scripts\python.exe` — 3.10.11（包版本见 `requirements.txt`） |
| Blender | `D:\LyonCityTools\blender-4.2.3-windows-x64\blender.exe` — 4.2.3 LTS（headless `-b --factory-startup`） |
| 浏览器 | Chrome 159（`--headless=new --use-angle=swiftshader --enable-unsafe-swiftshader`，CDP 驱动 `tests/cdp.py`） |
| 最后整轮运行（主目录） | `2026-12-22T20:00+0800` 起，约 48 s（见 `reports/test_summary.json`）；交付副本另跑一轮 169/169（`20:01` 起，见 `DELIVERY_README.md` 第 5 节） |

```powershell
# 一条命令跑全部自动化测试（不依赖常驻服务；测试自起临时端口与 headless Chrome）
D:\LyonCityTools\venv\Scripts\python.exe tests\run_all.py
# 或：.\Run_Tests.cmd
```

- `tests/run_all.py` 依次以子进程运行三套脚本，stdout/stderr 写 `logs/test_{static_data,api_ws,web_ui}.log`，各套机器可读结果写 `reports/test_{static_data,api_ws,web_ui}.json`，汇总写 `reports/test_summary.json`。
- `test_api_ws.py`、`test_web_ui.py` 各自在随机空闲端口启动 `digital_twin/station_server.py` 并在结束时终止，不占用 8830。
- 每项检查均记录 `name / ok / detail`，独立可核。

## 2. 套件一：静态数据与资产（`tests/test_static_data.py`，83/83，0.2 s）

| 项号 | 组 | 验证内容（代表值） |
|---|---|---|
| 01–09 | 原点与坐标职责 | E/N/alt = 840710 / 6521090 / 170.34；EPSG:2154 + WGS84；`configs/origin.json.engine_frames` 6 个职责键（gis_preprocess_py / blender / gltf_exporter / gazebo_world / maVros / ground_station）齐全 |
| 10 | 街区配置 | `area.json` 一致：Vaise_Block_W2，14 住宅 / 22 其他 |
| 11–33 | 数据来源与原始文件 | 6 层元数据（GRDF、BD TOPO 建筑/道路/植被、RGE ALTI、BD ORTHO）；每个原始文件存在且 SHA256、字节数与 `data/metadata/sources.json` 一致（GRDF 6,738,598 B；batiment 582,374 B；route 832,245 B；végétation 103,785 B；RGE ALTI 12,167 B）；许可字段存在；BD ORTHO 49 瓦片缓存 |
| 34–38 | 城市与建筑 | 36 栋（31 在内 + 5 边界相交）；14 栋住宅（B01 仅边界）；住宅高度 19.2–38.6 m（B07=38.6）；住宅 `logements` 合计 324；环坐标有限且闭合（≥4 点） |
| 39 | 原点一致 | `city_local.json` 原点 = `configs/origin.json` |
| 40–44 | GRDF/道路/植被/地形 | GRDF 45 段全 `En service`、埋深/管径/压力/材质保持 null；道路 127、植被 10；RGE ALTI 31×31；相对高程 −6.12…20.23 m |
| 45–49 | 坐标数值校核 | WGS84↔ENU 往返最大 2.79e-9 m；BD TOPO vs RGE ALTI 平均 −0.537 m（p95 1.99 m）；网格北 (−2.2912, 99.8872)/100 m；Lambert-93 100 m 平面 = 100.0866 m 大地线；GRDF `geo_point_2d` vs `geo_shape` 质心平均 2.77 m |
| 50–58 | 合成管网 | 256 元素；id 唯一；全部 `layer=synthetic_gas, source=synthetic, seed=20261222`；类型计数 tee 14 / service_line 28 / elbow 31 / sleeve 14 / riser 14 / valve 14 / meter 14 / wrap 17 / bracket 96 / endcap 14；14 栋接入；坐标有限；校验 `dangles 0, problems 0, wall_penetrations_above_ground 0, floating 0, window_conflicts 0`；最小窗隙 0.285 m；合成声明存在 |
| 59–69 | 模拟巡检任务 | `mode=simulated`、2363 帧、dt 0.2、t=0…472.4（`duration_s=472.6=2363×dt`）；帧内无 `truth` 键；真值仅 `meta.truth`（S1 B07、S2 B03）；候选 C01–C05 = B11/B07/B05/B03/B04；12,733 点 / 128 面片；覆盖率 8001/32260；示踪峰值 1.458@帧 769（t=153.8 s）；事件含 5 候选 + takeoff/landing；免责声明存在 |
| 70–74 | Gazebo 离线资产 | 三档 world 存在；world/model.sdf/model.config XML 可解析；全部 `model://` mesh URI 解析到本地文件（problems=[]）；报告 `runtime_tested: false` 且注明 wsl 阻塞；visual/collision 网格分离 |
| 75–79 | Blender / GLB / 预览 | `City.blend` 13,218,100 B；`City.glb` 9,816,464 B 且 glTF v2 头合法；`web/assets/City.glb` 与 `blender/City.glb` 字节一致；GLB 44 节点（36 楼 + Terrain + Roads + Gas_Synthetic_Pipes + GRDF_Reference + …）；`blender/previews/` 4 张非空预览 |
| 80–83 | 隔离副本 | `integration/CHANGES.md`、`COPY_MANIFEST.json` 存在；清单登记隔离副本文件；`CHANGES.md` 写明隔离与不改原算法 |

## 3. 套件二：API / WebSocket / 导出（`tests/test_api_ws.py`，45/45，12.3 s）

服务以临时端口启动（上次 51016），日志 `logs/test_api_ws_server.log`。

| 项号 | 组 | 验证内容（代表值） |
|---|---|---|
| 01–06 | 静态资源 | `/api/health` ok；`/` 返回地面站 HTML；`/static/js/app.js` 200（62,707 B）；`/static/css/style.css` 200；`/static/vendor/three.module.js` 200；`/assets/City.glb` 200 且 glTF magic、9,816,464 B |
| 07–08 | 404 | 未知任务 `/api/mission/nope` → 404；未知真值 `/api/truth/nope` → 404 |
| 09–13 | 城市数据 | `/api/missions` 列出 `city_patrol_demo`；`/api/city` stats = 36 栋 / 14 住宅 / 256 合成 / 45 GRDF 段 1411.4 m / 127 道路；原点与 `origin.json` 一致；network 256 元素、served 14；terrain 31×31 |
| 14–18 | 任务与真值 | `/api/missions` 元素不带 `truth`；`/api/mission` 默认剥离 truth 且 2363 帧、帧内无 truth 键；`?truth=1` 返回 2 个离线源；`/api/truth` 返回 S1 B07 / S2 B03 与离线说明；`/api/config/origin` = `configs/origin.json` |
| 19–24 | PLY 导出 | `kind=all` 200 text/plain，`filename="city_cloud_city_patrol_demo_500.ply"`；顶点数 2908 = 载荷且每顶点 6 字段；轨迹 501 帧且末帧 = `frames[500].p`；含 0/1/2 三类颜色；`kind=lidar` 排除管道点（type 2） |
| 25–28 | GeoJSON 导出 | FeatureCollection：synthetic 256 / grdf 45 / buildings 36 / survey 27；GRDF 的 depth/diameter/pressure/material 为 null；合成要素 `source=synthetic`、几何合法；顶层带局部 ENU 原点说明 |
| 29–30 | CSV 遥测 | 表头 13 列 + 501 行；末行与 frame 500 一致 |
| 31–33 | NAV CSV | WGS84 行数 = `frames[::5]` 473；首行 (45.774544, 4.810607) 近原点；坐标落在 300 m 窗口（~0.004°） |
| 34–38 | WS replay | `after=2300`：首条 meta、63 帧（2300…2362 连续）、末尾 `end sent=2363`；meta 与帧均不含 truth；meta 声明局部 ENU pose_frame |
| 39–42 | WS live | 收到 meta + ≥8 帧节拍流；断开重连（`after=last+1=8`）先收 meta 再收连续 8、9、10…；续传帧无 truth |
| 43–45 | 越权拒绝 | 外来 `Origin`、`after=-1`、未知 `mission` 均握手被拒（403，服务端以 1008 关闭） |

## 4. 套件三：headless Chrome 界面（`tests/test_web_ui.py`，41/41，32.6 s）

真实 Chrome 打开临时端口页面、CDP 截图与注入，验证后截图落在 `reports/screenshots/`（每张 1920×1080）。

| 项号 | 组 | 验证内容（代表值） |
|---|---|---|
| 01–04 | 加载与初始化 | GLB 加载完成、0 JS 错误；离线任务 2363 帧 / 12733 点 / 128 面片；GLB 44 命名节点；初始 `FRAME 1/2363`、本地回放、loading 隐藏、真值层关（“本地回放 · 浏览器内帧推进 · 12×”） |
| 05–10 | 图层开关 | 11 个图层复选框；关 buildings 隐藏 B07；synth/grdf/context 节点随开关显隐；恢复可见 |
| 11–12 | 真值层 | 勾选后请求 `/api/truth` 渲染 2 个离线源（8 个子节点）；关闭后隐藏 |
| 13–15 | 用途筛选 | 住宅：列表 14/36、视口隐藏 22；其他：列表 22/36、B07 隐藏 B15 可见；全部恢复 36 行与全部楼栋 |
| 16–19 | 搜索/选中/卡片/拾取 | 搜 `B07` 列表 1 行；点击选中后卡片显示 38.6 m、1955、77 套、`meter-B07-1`、已接入；关闭清空选中；射线拾取绑定存在 |
| 20–29 | 本地回放与视角 | 播放 24× 推进且暂停有效；下一事件跳到 C01(t=61.2, B11)；定位 345.4 s → 帧 1727、示踪 0.139、C03 激活、覆盖 19.3%；点 C02 选中 B07 并跳到 t=153.0；帧 306 导出链接随帧；B07 燃气立面视角卡片可见、12408 点 / 119 面片 / 24.8%；帧 2200 遥测/导出链接一致；跟随视角 @769 示踪峰值 1.458、C02 激活、相机距机 35.2 m 且在墙外；真值层在总览渲染；关图层后干净城市 + 轨迹 |
| 30–34 | WS replay 断线续传 | `mode=replay` 从 0 开始流式；人为断开后重试计数=1、状态“连接断开 · 1.2 s 后以 after=76 续传 …”；约 1.2 s 自动重连并以 `after=76` 续传（lastIdx=87）；流结束 received=2363 / lastIdx=2362 无丢帧无重复；切回本地回放恢复 2363 帧 |
| 35–39 | WS live 流 | live 模式节拍帧；断开后状态以 `after=32` 续传；重连后 before=31 → after=32、lastIdx=335；续传帧稠密无重复（received=414=lastIdx+1）；切回本地恢复 |
| 40–41 | 稳定性 | 整个会话无 runtime JS 错误、无 console 错误、无未捕获异常 |

### 截图清单（`reports/screenshots/`）

| 文件 | 场景 |
|---|---|
| `01_overview_frame0.png` | 总览初始帧（加载完成、图层与图例） |
| `02_overview_c01_tracer_306.png` | 总览帧 306，C01 激活、示踪光球与羽流 |
| `03_facade_b07_pipes_card_2200.png` | B07 燃气立面视角 + 楼栋卡片 + 合成管网/GRDF 层 |
| `04_follow_drone_tracer_peak_769.png` | 跟随视角帧 769 示踪峰值 |
| `05_follow_reconstruction_1400.png` | 跟随视角帧 1400，增量点云与重建面片 |
| `06_street_reconstruction_2200.png` | 街区视角帧 2200，重建面片 |
| `07_truth_layer_overview_2200.png` | 总览帧 2200，真值层手动打开（默认关闭） |
| `08_filter_residential_list.png` | 用途筛选“住宅”，列表 14/36 |
| `09_layers_off_clean_city.png` | 关闭地下管网/测量层后的干净城市 + 轨迹 |
| `10_ws_replay_resumed.png` | WS replay 断线重连 `after=76` 续传中 |
| `11_ws_live_resumed.png` | WS live 断线重连 `after=32` 续传中 |

## 5. 独立验证与历史失败修复

### 5.1 不在 `run_all.py` 内的独立验证

| 验证 | 命令 | 结果 | 证据 |
|---|---|---|---|
| Blender 后台重开 | `blender.exe -b --factory-startup --python blender\verify_city.py -- --blend blender\City.blend --json reports\blender_reopen_check.json` | `ok: true`：Blender 4.2.3 LTS；49 对象（44 网格、4 相机、1 灯）；36 楼命名齐全；27 材质；4542 玻璃窗面；95492 多边形 / 估算 190532 三角形；边界 364.82×355.51×44.49 m；楼高 8.18–42.26 m（B07 42.26 m 含屋顶附属）；缺失外部资源 0 | `reports/blender_reopen_check.json`、`logs/blender_verify.log` |
| Gazebo 离线导出校验 | `python scripts\06_export_gazebo.py` | `xml_ok: true`、`problems: []`；三档 world + 模型 mesh URI 全部可解析；`runtime_tested: false`（阻塞原因写明） | `data/processed/gazebo_export_report.json`、`logs/gazebo.log` |
| 独立底图配准 | `python scripts\03_orthophoto_check.py` 后人工目视 `reports/orthophoto_registration.png` | BD TOPO 建筑/道路/GRDF 与 BD ORTHO 影像对齐，无整体平移/旋转/缩放错位；仅作独立检查，不进入模型/地面站 | `reports/orthophoto_local.png`、`reports/orthophoto_registration.png`、`reports/registration.md` |
| 交付副本启动与复验 | 在 `outputs\LyonCity\` 下 `cmd /c Start_GroundStation.cmd`（端口 8830），再 `python tests\run_all.py` | 一键启动成功（PID 1272）；`/api/health` 200、`/` 200（8,724 B）、`/assets/City.glb` 200（9,816,464 B，`glTF`）、`/api/missions` 200 无 truth、`/api/truth` 200（2 源）、`/api/city` stats 36/14/127/45/256/14、`/api/export/ply?frame=500` 200（98,405 B，2908 顶点）；副本内测试 **169/169**（83+45+41，约 46 s）；`DELIVERABLES_MANIFEST.json` 444 文件逐项校验一致 | `DELIVERY_README.md` 第 5 节、交付副本 `reports/test_summary.json`、`logs/` |

### 5.2 历史失败 / 问题的根因与修复（均由测试或截图检查发现）

| 问题 | 根因 | 修复 | 验证 |
|---|---|---|---|
| `/assets/City.glb` 404 | 后端只挂载 `/static → web/`，未挂 `/assets` | `station_server.py` 增加 `app.mount("/assets", StaticFiles(web/assets))` | `test_api_ws` 05、`test_web_ui` 01 |
| WS 客户端断开时服务端打印 `ConnectionClosedError` traceback | 仅捕获 `WebSocketDisconnect` | 顶部导入 `websockets.exceptions.ConnectionClosed` 并加入 `except` 元组 | `test_web_ui` 30–39、`logs/test_*_server.log` |
| GRDF `geo_point_2d` 定位偏差大 | CSV 该列为 `lat, lon` 顺序而非 `lon, lat` | 预处理按 `lat, lon` 解析后再投影 | `test_static_data` 49（平均 2.77 m） |
| 合成支管/窗冲突误报 | 旧 `point_in_ring_dist` 只判中心点、非到边距离 | 改为点到环边最短距离；7 轮迭代记录在 `logs/network.log` | `test_static_data` 56–57（0 冲突、窗隙 0.285 m） |
| 首版截图：跟随视角被楼体遮挡 | 相机固定偏移落入楼体 | `followPosition()` 8 方向 × 6 高度避让 + 沿视线 7 步检查 | `test_web_ui` 27、截图 04/05 |
| 首版截图：示踪光球/候选标记/重建面片过大过实，挡住无人机 | 半径与不透明度未调 | 光球 0.9+1.7·tv、光晕 1.3+2.3·tv、opacity 上限 0.32；候选半径 1.35、opacity 0.25；面片 opacity 0.34；轨迹加管状粗轨迹按进度显示 | 截图 02/04/06 目视 |
| `test_static_data` 2 处断言失败 | 免责声明大小写；末帧 t=472.4 而 `duration_s=472.6=2363×dt` | 统一小写比较；断言改为 0…472.4 步进 0.2 且时长=帧数×dt | `test_static_data` 59–60、65 |
| `test_web_ui` 首跑 40/41 | 断言写“1965”/“12 个图层”，实际 B07 `date_apparition=1955`、11 个图层；卡片缺失值原显示“—” | 卡片缺失年代/套数改为“未知/未知（BD TOPO 未提供）”；断言改为 38.6 m / 1955 / 77 / `表箱 meter-B07-1` / 已接入、11 个图层 | `test_web_ui` 05、17，41/41 |
| `configs/origin.json`、`area.json` 残留早期街区统计 | 筛选迭代后未回写 | 更正为最终 36 栋 / 14 住宅 / 22 其他 / 45 段 GRDF 等 | `test_static_data` 01–10 |
| 交付副本一键启动失败：`'LYON_PORT"' 不是内部或外部命令`、`'station_server.py'` 等拆行报错 | `Start_GroundStation.cmd`/`Run_Tests.cmd` 以 UTF-8 无 BOM 保存，中文 Windows cmd.exe 按 CP936 解析中文行，字节吞掉引号/括号导致命令被截断 | 两个 `.cmd` 重写为 **GBK + CRLF**（`chcp 936`）；`Start_GroundStation.ps1` 重写为 **UTF-8 with BOM + CRLF**（PowerShell 5.1 需 BOM） | 交付副本 `Start_GroundStation.cmd` 启动成功并完成第 5.1 节全部请求；主目录同脚本复测端口 8831 通过 |

## 6. 未测与阻塞（如实记录）

### 6.1 阻塞

- 本机安全策略把 `wsl.exe` 列入程序黑名单，Git Bash 与 PowerShell 调用均被拒绝：`Program Blacklisted: wsl.exe` / `PROGRAM BLOCKED BY SECURITY POLICY`；`reg.exe` 同样被拒。因此无法进入 WSL Ubuntu-20.04 使用 ROS Noetic、Gazebo Classic 11.15.1、PX4 SITL、原 `run-*/env` Python、Blender 3.6.23。
- 替代：Windows 本机 Blender 4.2.3 LTS、独立 venv Python 3.10.11、Chrome headless。Gazebo 交付为离线 SDF/world/mesh，`gazebo_export_report.json.runtime_tested = false`；世界文件与三档模型已通过 XML/URI 校验，运行命令写在 `gazebo/city_vaise/GAZEBO_CITY.md`。
- 解除条件：在安全策略中放行 `wsl.exe`（或换到可用 WSL 的机器），按 `GAZEBO_CITY.md` 的 `GAZEBO_MODEL_PATH` 加载 `city_vaise_{lite,standard,showcase}.world`。

### 6.2 未测项（无数据/无环境，未伪造结果）

| 项 | 原因 |
|---|---|
| Gazebo 运行时加载耗时、实时因子、CPU/内存 | 阻塞（无 WSL/Gazebo 运行时） |
| Gazebo 物理碰撞、传感器话题频率、有效点数/深度范围、时间同步 | 同上；本轮未生成传感器与气体仿真插件（沿用原 Sunray/PX4 链路） |
| PX4 SITL 起飞—绕楼—降落飞行、MAVROS NED→ENU 实链 | 同上；任务为软件模拟（`meta.mode=simulated`），轨迹为 A* 路点 + 运动学积分，不是 PX4 飞控输出 |
| ROS Noetic 相机/雷达外参、多传感器时间同步 | 同上 |
| 真实气体扩散/浓度 | 无实测与物理模型标定；示踪为合成高斯羽流，仅用于界面演示 |
| 真实燃气管网埋深/压力/管径/材质/阀门/接户 | GRDF 公开数据不包含，一律 `null`/“未知”；合成支管为假设值（埋深 1.2 m、PE/钢、离墙 0.12 m、绕楼 2.9 m），不代表真实设施 |
| 实际泄漏定位与泄漏搜索算法 | 属另一条隔离开发线；候选 C01–C05 为演示代理，真值源 S1/S2 仅离线，不参与流、控制或定位 |
| 实机飞行、原生 Sunray 地面站联调 | 仅本地仿真与独立地面站；隔离副本未修改算法源码（`integration/CHANGES.md`） |
| 控制点实测精度 | 仅数值往返（2.79e-9 m）、跨源高程差与独立底图目视配准，不能替代实地测量 |

## 7. 复现与核对入口

```powershell
$City = 'C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity'
D:\LyonCityTools\venv\Scripts\python.exe "$City\tests\run_all.py"   # 重新生成日志/结果/截图
Get-Content "$City\reports\test_summary.json"                        # 汇总（ok / 各套 passed/total/failed）
```

- 汇总：`reports/test_summary.json`；单项明细：`reports/test_{static_data,api_ws,web_ui}.json`；原始输出：`logs/test_{static_data,api_ws,web_ui}.log` 与 `logs/test_*_server.log`。
- 日志与报告索引：`logs/INDEX.md`；阶段进度：`STATUS.md`；数据/坐标/管网/地面站说明见 `reports/` 其余文档。
