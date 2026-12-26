# 开发进度 STATUS（LyonCity / city_simulation）

- 更新时间：2026-12-22 22:10 (+0800)
- 主工作目录：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\city_simulation`
- 旧版交付副本：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity`（保留不动）
- 新版交付目标：`...\outputs\LyonCity_V2`（**尚未打包**）

## V2（地面站融合 + 城市数字孪生升级）— 进行中

交接文档：`AI_HANDOVER.md`；待办：`NEXT.md`；改动流水：`CHANGELOG.md`。

| 阶段 | 状态 | 说明 |
|---|---|---|
| P0 审计 / 协议 v1 / CODEX_INTEGRATION.md / 历史导入 | ✅ | `docs\CODEX_INTEGRATION.md` 已写；导入 567 帧、966,466 点、2,919 条气体样本 |
| P1 服务器 + 真值隔离 + 任务库 | ✅ | `tests_v2\test_api_ws.py` 48/48 |
| P1 重建（体素 / TSDF / 表面网）+ 导出 | ✅ 代码 | 浏览器内按钮尚未实测 |
| P1 专业级 UI（12 页） | ✅ | `tests_v2\test_web_ui_v2.py` 31/31；截图 18 张 |
| P2 巡检报告 | ⚠️ | HTML / JSON / CSV 可用；PDF 接口已修未复验，示例 PDF 未生成 |
| P2 Blender City_v2 | ❌ 未开始 | — |
| P3 测试汇总 / 性能报告 / 一键入口 / 打包 | ❌ 未开始 | 旧版 169 项待重跑 |

---

## V1（原 LyonCity 数字孪生地面站）

- 更新时间：2026-12-22 20:03 (+0800)
- 交付副本：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity`
- 当前阶段：**阶段 9 已完成（交付打包 + 交付副本复验）**
- 总体结论：阶段 0–9 全部完成并有运行证据（主目录测试 169/169，交付副本复验 169/169 且一键启动/接口/导出通过）；Gazebo/PX4/ROS 运行时因 `wsl.exe` 黑名单**阻塞**，列为未测；失败项 0。

## 总览

| 阶段 | 状态 | 核心产物 |
|---|---|---|
| 0 环境准备与隔离基线 | ✅ 完成 | `integration/Sunray-Next/residential` 只读副本（262 文件，16.39 MB）、`COPY_MANIFEST.json`、`CHANGES.md`、`D:\LyonCityTools\venv`、Blender 4.2.3 |
| 1 公开数据获取 | ✅ 完成 | `data/raw/*` 缓存、`data/metadata/sources.json`、`logs/fetch.log` |
| 2 坐标/街区/预处理 | ✅ 完成 | `configs/origin.json`、`area.json`、`data/processed/city_local.json`、`preprocess_report.json`、`reports/registration_overview.png` |
| 3 独立底图配准 | ✅ 完成 | `reports/orthophoto_local.png`、`orthophoto_registration.png`、`logs/orthophoto.log` |
| 4 合成住宅燃气管网 | ✅ 完成 | `data/processed/network_synthetic.json`、`network_validation.json`（256 元素，0 问题）、`reports/synthetic_network.md` |
| 5 Blender 建模 / GLB / 预览 / 后台重开 | ✅ 完成 | `blender/City.blend`、`City.glb`、`previews/*.png`、`web/assets/City.glb`、`reports/blender_reopen_check.json` |
| 6 Gazebo 离线三档资产 | ⚠️ 仅离线校验 | `gazebo/city_vaise/`、`GAZEBO_CITY.md`、`gazebo_export_report.json`（`runtime_tested:false`，wsl 阻塞） |
| 7 模拟巡检任务 | ✅ 完成（模拟） | `data/missions/city_patrol_demo.json`（2363 帧、12733 点、128 面片、5 候选、2 离线真值） |
| 8 数字孪生地面站 | ✅ 完成 | `digital_twin/station_server.py`、`web/index.html`、`web/js/app.js`、`web/css/style.css`、截图 11 张 |
| 9 自动化测试 / 报告 / 打包 / 交付复验 | ✅ 完成 | `tests/`、`reports/test_summary.json`（169/169）、`reports/TEST_REPORT.md`、`README.md`、`DELIVERY_README.md`、`NOTICE.md`、`Start_GroundStation.cmd`、`Run_Tests.cmd`、`scripts/07_package_outputs.py`、`outputs\LyonCity`（444 文件 + `DELIVERABLES_MANIFEST.json`） |

## 阶段明细

### 阶段 0 · 环境与隔离（19:0x）
- 命令：只读复制 `C:\Users\111\Doubao\chats\2026-12-22\new-chat-1\Sunray-Next\residential` → `integration/Sunray-Next/residential`，排除 `station/results`（5.9 GB）、`__pycache__`、`*.log`、`*.pyc`、`*.npz`、`*.ply`、`*.glb`、`*.blend` 与 >8 MB 历史产物。
- 输入版本：原基线只读未改；Python 3.10.11 venv、Blender 4.2.3 LTS、Chrome 159、Node 22。
- 改动文件：新增 `integration/COPY_MANIFEST.json`（262 文件 SHA256）、`integration/CHANGES.md`（隔离说明、写死路径记录、阻塞记录）。
- 结果：泄漏搜索/盲巡/复检算法源码（`blind_*.py`、`features.py`、`reconstruct.py`、`server.py` 等）未改动；未修改 `station/web`。
- 阻塞：`wsl.exe` 被安全策略列入黑名单（`Program Blacklisted`），无力调用 WSL 内 ROS Noetic / Gazebo Classic 11.15.1 / PX4 SITL / 原 `run-*/env`；`reg.exe` 同样被拒。
- 日志：`integration/CHANGES.md`。
- 下一命令：`python scripts\01_fetch_data.py`。

### 阶段 1 · 公开数据获取（19:19–19:21）
- 命令：`D:\LyonCityTools\venv\Scripts\python.exe scripts\01_fetch_data.py`（已缓存时跳过下载，`--refresh` 强制）。
- 输入：GRDF `cartographie-du-reseau-grdf-en-service`（INSEE 69123 CSV 导出，18763 行，6,738,598 B）；IGN BD TOPO V3 WFS `batiment`/`troncon_de_route`/`zone_de_vegetation`；IGN RGE ALTI `ign_rge_alti_wld` 31×31；IGN BD ORTHO WMTS z19 49 瓦片。
- 改动文件：`data/raw/grdf/*`、`data/raw/bdtopo/*`、`data/raw/rgealti/alti_grid_31x31.json`、`data/raw/orthophoto/*`、`data/metadata/sources.json`（URL、时间、大小、SHA256、许可、限制）。
- 结果：全部原始文件落盘并记录哈希/许可；GRDF 属性仅服务状态，无埋深/压力/管径/材质/阀门，明确标注参考展示。
- 日志：`logs/fetch.log`。失败：无。
- 下一命令：`python scripts\02_preprocess.py`。

### 阶段 2 · 坐标、街区筛选与预处理（19:22–19:23）
- 命令：`python scripts\02_preprocess.py`。
- 输入：阶段 1 原始数据。
- 改动文件：`configs/origin.json`、`configs/area.json`、`data/processed/city_local.json`、`data/processed/preprocess_report.json`、`reports/registration_overview.png`、`scripts/citygeom.py`。
- 结果：原点 EPSG:2154 (840710, 6521090)，高程 170.34 m NGF-IGN69，WGS84 (4.810876342, 45.774900408)；往返最大 2.79e-9 m；街区 Vaise_Block_W2（Lyon 9e）36 栋（31 内 + 5 相交）、14 栋住宅 19.2–38.6 m（B07=38.6，13 在内 + B01 边界）、住宅套数 324；道路 127、植被 10；GRDF 缓冲 45 段 1411.4 m 全部 `En service`；BD TOPO vs RGE ALTI 平均 −0.537 m / p95 1.99 m；GRDF `geo_point_2d` 为 `lat, lon` 顺序已修正（平均 2.77 m）。
- 失败/修复：首版误按 `lon, lat` 解析 GRDF 中心点导致偏差大 → 按实际列序解析并以 `geo_shape` 为几何。
- 日志：`logs/preprocess.log`。
- 下一命令：`python scripts\03_orthophoto_check.py`。

### 阶段 3 · 独立底图配准（19:24）
- 命令：`python scripts\03_orthophoto_check.py`。
- 输出：`data/raw/orthophoto/`（49 瓦片）、`reports/orthophoto_local.png`、`reports/orthophoto_registration.png`、`logs/orthophoto.log`。
- 结果：0.25 m/px 局部网格、±165 m；影像叠加 BD TOPO 建筑/道路/GRDF 目视对齐，无整体平移/旋转/缩放错位；底图仅用于独立检查，不进入模型/地面站。
- 失败：无。下一命令：`python scripts\04_synthetic_network.py`。

### 阶段 4 · 合成住宅燃气管网（19:25）
- 命令：`python scripts\04_synthetic_network.py`（固定种子 20261222）。
- 输出：`data/processed/network_synthetic.json`、`network_validation.json`、`reports/synthetic_network.md`；脚本 `scripts/04_synthetic_network.py`（docstring 输出路径已更正）。
- 规则：仅对 14 栋住宅；假设埋深 1.2 m、PE/钢外半径 0.030/0.022 m、离墙 0.12 m、绕楼 2.9 m；每栋 tee→service_line→elbow→sleeve→riser→valve→meter→wrap_pipe→端帽 + bracket。
- 结果：256 元素（tee 14 / service_line 28 / elbow 31 / sleeve 14 / riser 14 / valve 14 / meter 14 / wrap 17 / bracket 96 / endcap 14），管长 187.0 m；校验 0 断头、0 问题、0 穿墙、0 悬空、0 窗冲突、最小窗隙 0.285 m、tee 14/14 ≤0.02 m；全部 `source: synthetic`。
- 失败/修复：迭代 7 轮（悬空点 329→0；窗冲突 7→0；窗隙 0→0.285 m；环距判定改为到边距离），过程记录在 `logs/network.log`。
- 下一命令：`blender.exe -b --factory-startup --python blender\build_city.py -- --blend blender\City.blend --glb blender\City.glb --previews blender\previews`。

### 阶段 5 · Blender 建模、GLB 与后台重开（19:26–19:28，验证 19:49）
- 命令：见上；`Copy-Item blender\City.glb web\assets\City.glb -Force`；`blender.exe -b --factory-startup --python blender\verify_city.py -- --blend blender\City.blend --json reports\blender_reopen_check.json`。
- 改动文件：`blender/build_city.py`、`blender/verify_city.py`、`blender/City.blend`（13,218,100 B）、`blender/City.glb`（9,816,464 B，与 `web/assets/City.glb` 一致）、`blender/previews/01…04_*.png`、`reports/blender_reopen_check.json`、`logs/blender_verify.log`。
- 结果：49 对象（44 网格、4 相机、1 灯）、36 楼（B01–B36，真实 BD TOPO 轮廓/高度 + 窗户/阳台/雨棚/空调机/屋顶附属）、27 材质、4542 玻璃窗面、95492 多边形 / 估算 190532 三角形、边界 364.82×355.51×44.49 m、楼高 8.18–42.26 m；后台重开 `ok: true`、缺失外部资源 0、缺失贴图 0。
- 失败/修复：清理 `City.blend1` 与旧命名 `previews/03_facade_east.png`；确认仅导出时一次 `(x,y,z)→(x,z,−y)`。
- 下一命令：`python scripts\06_export_gazebo.py`。

### 阶段 6 · Gazebo 离线资产（19:29）
- 命令：`python scripts\06_export_gazebo.py`。
- 输出：`gazebo/city_vaise/{models/city_vaise_lite,standard,showcase,worlds/*.world,meshes,GAZEBO_CITY.md}`、`data/processed/gazebo_export_report.json`。
- 结果：三档 world + 模型 XML 可解析、`model://` mesh URI 全部解析、visual/collision 网格分离；`problems: []`、`xml_ok: true`、`runtime_tested: false`。
- 失败/阻塞：无 Gazebo 运行时（`wsl.exe` 被拒），未测加载/物理/实时率/传感器；未生成传感器与气体仿真插件。若解除阻塞按 `gazebo/city_vaise/GAZEBO_CITY.md` 加载。
- 日志：`logs/gazebo.log`。下一命令：`python digital_twin\city_sim.py 20261222`。

### 阶段 7 · 模拟巡检任务（19:30–19:31）
- 命令：`python digital_twin\city_sim.py 20261222`。
- 输出：`data/missions/city_patrol_demo.json`（813,907 B）、`digital_twin/city_sim.py`。
- 结果：`meta.mode=simulated`；16 路点 A*（5 m 栅格、2.6 m 建筑缓冲、逐段平滑）1417.6 m、3 m/s、离地 10 m、dt 0.2 s；2363 帧（t=0…472.4 s，`duration_s=472.6=2363×0.2`）；立面 1.0×1.5 m 栅格 32260、观测 8001（24.8%）；点 12733；面片 128；合成示踪高斯羽流（风 (0.90,−0.35) m/s、阈值 0.085、峰值 1.458@帧 769 / t=153.8 s）；候选 C01 B11 / C02 B07 / C03 B05 / C04 B03 / C05 B04（演示代理，非泄漏搜索算法）；事件 takeoff / tracer_peak / candidate / landing；真值源 S1 B07、S2 B03 仅在 `meta.truth` 与 `/api/truth`。
- 失败：无。下一命令：启动 `station_server.py` 并运行测试。

### 阶段 8 · 地面站后端 / 前端 / 浏览器实测（19:31–19:49）
- 改动文件：`digital_twin/station_server.py`（FastAPI + WS+/api/export/*+/assets 挂载+断开异常捕获）、`web/index.html`、`web/css/style.css`（`.cand.on` 等）、`web/js/app.js`（约 1800 行，Three.js r160 + GLTFLoader/OrbitControls）、`web/vendor/*`、`reports/screenshots/01…11_*.png`。
- 测试脚本：`tests/cdp.py`、`tests/test_static_data.py`、`tests/test_api_ws.py`、`tests/test_web_ui.py`、`tests/run_all.py`、`Run_Tests.cmd`。
- 结果：`tests\run_all.py` → 169/169（static 83、api_ws 45、web_ui 41），`reports/test_summary.json.ok = true`。
- 失败/修复（详见 `reports/TEST_REPORT.md` 5.2）：`/assets/City.glb` 404→挂载 `/assets`；WS 断线 traceback→捕获 `ConnectionClosed`；截图发现跟随视角遮挡、示踪光球/候选/面片过大过实→分别加楼体避让与调小尺寸/不透明度；静态断言免责声明大小写、末帧 t=472.4 vs duration 472.6；UI 断言年代 1955、11 图层、卡片缺失值显示“未知/未知（BD TOPO 未提供）”；配置残留旧统计已更正。
- 日志：`logs/test_*.log`、`logs/test_*_server.log`、`logs/server_test.log`。
- 下一命令：`python scripts\07_package_outputs.py` 并复验交付副本。

### 阶段 9 · 文档、测试报告、打包与交付复验（19:50–20:03，完成）
- 文档：`reports/data_manifest.md`、`reports/registration.md`、`reports/synthetic_network.md`、`reports/simulation_and_ground_station.md`、`reports/TEST_REPORT.md`、`logs/INDEX.md`、`requirements.txt`、`NOTICE.md`、`README.md`、`DELIVERY_README.md`、`STATUS.md`。
- 一键入口：`Start_GroundStation.cmd`、`Start_GroundStation.ps1`、`Run_Tests.cmd`。
- 清理：`blender/City.blend1`、旧 `previews/03_facade_east.png`、`logs/_all_results.txt` 等临时产物。
- 主目录测试：`python tests\run_all.py` → 169/169（static 83、api_ws 45、web_ui 41），`reports/test_summary.json.ok = true`。
- 打包：`scripts/07_package_outputs.py`（排除 `__pycache__`/`*.pyc`/`*.blend1`/`_*.png` 等，`DELIVERY_README.md`→副本 `README.md`，写 `DELIVERABLES_MANIFEST.json` 的 path/size/sha256 并自校验）→ `outputs\LyonCity` 444 文件。
- 交付副本复验（20:00–20:02）：
  - 一键启动 `outputs\LyonCity\Start_GroundStation.cmd`（8830）起初失败：UTF-8 无 BOM 的 `.cmd` 被 CP936 cmd.exe 拆行（`'LYON_PORT"' 不是内部或外部命令`）。**修复**：两个 `.cmd` 改写为 GBK+CRLF（`chcp 936`），`.ps1` 改写为 UTF-8 with BOM+CRLF；复测主目录 8831 与交付副本 8830 均正常启动。
  - 从交付副本访问：`/api/health` 200、`/` 200（8,724 B）、`/assets/City.glb` 200（9,816,464 B，`glTF`）、`/api/missions` 200 无 truth、`/api/truth/city_patrol_demo` 200（S1/S2）、`/api/city` stats 36/14/127/45/256/14、`/api/export/ply?frame=500` 200（98,405 B，2908 顶点）；服务端日志无异常，停止后端口释放。
  - 交付副本内 `python tests\run_all.py` → 83/83、45/45、41/41 = **169/169**（约 46 s），截图在副本内重生成。
  - 复验后测试产物变化 18 个（`logs/test_*`、`reports/test_*`、`reports/screenshots/*`），0 个多余文件、无 `__pycache__`；已同步回主目录并重新打包，清单逐项大小/SHA256 复核一致。
- 日志：`logs/package.log`、`logs/test_*.log`、`logs/INDEX.md`。
- 下一命令（如需再次复验）：`cd outputs\LyonCity && .\Start_GroundStation.cmd`；或 `python tests\run_all.py`。

## 失败项
- 无（自动化断言全部通过；历史问题均修复并列入 `reports/TEST_REPORT.md` 5.2）。

## 阻塞 / 未测（不视为通过）
- **阻塞**：`wsl.exe`（及 `reg.exe`）被本机安全策略列入黑名单 → WSL Ubuntu-20.04 的 ROS Noetic、Gazebo Classic 11.15.1、PX4 SITL、原 `run-*/env` Python、Blender 3.6.23 均不可调用。
- **未测**：Gazebo 运行时加载/物理/实时率/传感器话题；PX4 SITL 起飞-绕楼-降落与 MAVROS NED→ENU 实链；ROS 相机/雷达外参与时间同步；真实气体扩散；实机与原生 Sunray 地面站联调。
- **性质说明**：任务为软件模拟（非 PX4 输出）；示踪为合成高斯羽流；候选为演示代理；GRDF 管线的埋深/压力/管径/材质/阀门保持未知；合成支管为假设参数；均已在界面与报告中标注。
