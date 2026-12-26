# LyonCity 交付副本使用说明（`outputs\LyonCity`）

> 里昂 Vaise 街区（300 m × 300 m）城市三维仿真、合成住宅燃气管网与数字孪生地面站。**本地软件仿真与展示，非实飞、非真实管网数据**；另一条开发线的泄漏搜索算法保持隔离、未改源码。
> 本副本由 `outputs\LyonCity` 的主工作目录 `city_simulation\` 经 `scripts\07_package_outputs.py` 全量复制生成（排除缓存），`DELIVERY_README.md` 即本文件（副本内为 `README.md`）。文件清单与 SHA256 见 `DELIVERABLES_MANIFEST.json`。

## 1. 一键启动地面站（Windows）

```powershell
Set-Location -LiteralPath 'C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity'
.\Start_GroundStation.cmd
# 或：powershell -NoProfile -ExecutionPolicy Bypass -File .\Start_GroundStation.ps1 -Port 8830
```

- 默认地址 `http://127.0.0.1:8830/`，3 秒后自动打开默认浏览器；关闭窗口或 Ctrl+C 停止。端口可用环境变量 `LYON_PORT`（cmd）或 `-Port`（ps1）修改；`LYON_NO_BROWSER=1` / `-NoBrowser` 可不弹浏览器。
- 脚本优先使用 `D:\LyonCityTools\venv\Scripts\python.exe`，不存在则回退 `python`（需 `pip install -r requirements.txt`）。若换机器无该 venv，请改脚本第 7 行（cmd）或 `$py`（ps1），或直接手动启动：

```powershell
D:\LyonCityTools\venv\Scripts\python.exe digital_twin\station_server.py --port 8830
```

- 依赖：Python 3.10+（fastapi / uvicorn / websockets / pyproj / numpy / shapely / pillow / matplotlib / requests / scipy / trimesh / pygltflib，版本见 `requirements.txt`）；浏览器只要求支持 ES module + WebGL2（已在 Chrome 159 headless 验证）。建模脚本另需 Blender 4.2+（路径 `D:\LyonCityTools\blender-4.2.3-windows-x64\blender.exe`）。

## 2. 界面能看什么

- 三维城市：36 栋 BD TOPO 建筑（含 14 栋住宅）、道路、地面、绿化、合成住宅燃气管网（黄色）、GRDF 公开参考管线（橙色，贴地参考）。
- 11 个图层开关（含默认关闭、手动开启才请求 `/api/truth` 的离线真值层）、用途筛选（住宅 14/36、其他 22/36）、楼栋搜索/列表/点击拾取与楼栋卡片（缺失字段显示“未知”）、5 个视角（总览/俯视/街区/跟随/燃气立面）。
- 任务 `city_patrol_demo`（`mode=simulated`）：2363 帧 @ 5 Hz、472.4 s；轨迹、增量点云与表面重建面片、示踪浓度光球/折线、已识别合成管道命中、候选 C01–C05、覆盖率；时间轴/速度/事件跳转/导出链接（PLY/GeoJSON/CSV/NAV）。
- 三种数据流：本地回放（浏览器内推进）、WS replay（`after=N` 节拍回放）、WS live（后台线程实时流）；断线 1.2 s 后自动以 `after=lastIdx+1` 续传；`Feed.revision` 变化重发 meta；流内不含真值。
- 界面顶部始终标注 `SIMULATED · 非实飞`；指北针注明局部 +Y 为 Lambert-93 网格北、真北偏西 1.314°。

## 3. 重跑自动化测试（不依赖已启动的服务）

```powershell
Set-Location -LiteralPath 'C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity'
D:\LyonCityTools\venv\Scripts\python.exe tests\run_all.py
# 或 .\Run_Tests.cmd；结果见 reports\test_summary.json、logs\test_*.log
```

- 三套：`test_static_data.py`（83 项：配置/原始数据哈希/处理后数据/合成管网/任务/Gazebo/GLB/隔离副本）、`test_api_ws.py`（45 项：自起临时端口，REST/四类导出/WS replay/live/越权拒绝）、`test_web_ui.py`（41 项：真实 headless Chrome，图层/筛选/选中/回放/视角/WS 断线续传/无 JS 错误，并重写 `reports/screenshots/01…11_*.png`）。
- 需要 Chrome（`C:\Program Files\Google\Chrome\Application\chrome.exe`）；若路径不同，请改 `tests\cdp.py` 的 `find_browser()`。

## 4. 关键文件索引（均在副本根目录下）

| 路径 | 内容 |
|---|---|
| `STATUS.md` | 逐阶段进度、命令、改动、结果、阻塞 |
| `reports/TEST_REPORT.md` | 通过/失败/未测/阻塞逐项证据、历史修复、截图清单 |
| `reports/test_summary.json`、`reports/test_{static_data,api_ws,web_ui}.json` | 机器可读测试结果（169/169） |
| `reports/data_manifest.md` | 数据来源/URL/许可/SHA256/局限 |
| `reports/registration.md` | 原点、各引擎坐标职责、数值校核、BD ORTHO 配准 |
| `reports/synthetic_network.md` | 管网分层、合成规则、校验证据 |
| `reports/simulation_and_ground_station.md` | 任务、后端接口、前端功能、能力边界 |
| `reports/registration_overview.png`、`orthophoto_local.png`、`orthophoto_registration.png` | 配准图与独立底图 |
| `reports/screenshots/01…11_*.png` | 浏览器实测截图（1920×1080） |
| `reports/blender_reopen_check.json` | Blender 后台重开 `City.blend` 结果 |
| `blender/City.blend`、`City.glb`、`previews/*.png` | 城市模型、GLB、4 张渲染预览 |
| `gazebo/city_vaise/`、`GAZEBO_CITY.md` | 离线三档 SDF/world（运行时未测，阻塞） |
| `data/raw/`、`data/processed/`、`data/missions/`、`data/metadata/sources.json` | 缓存原始数据、中间产物、模拟任务、来源元数据 |
| `integration/Sunray-Next/residential`、`CHANGES.md`、`COPY_MANIFEST.json` | 隔离副本（未改算法源码）与清单 |
| `NOTICE.md`、`requirements.txt` | 数据署名/第三方许可；Python 依赖版本 |
| `logs/INDEX.md` | 日志与报告索引 |
| `DELIVERABLES_MANIFEST.json` | 副本全部文件的相对路径/大小/SHA256 |

## 5. 交付副本复验记录

> 2026-12-22 20:00–20:02 (+0800) 在**交付副本路径** `outputs\LyonCity` 实际执行；命令行均为 Git Bash / cmd，从副本根目录发起。

### 5.1 从交付副本一键启动地面站（端口 8830）

```bash
cd outputs/LyonCity
LYON_NO_BROWSER=1 cmd //c Start_GroundStation.cmd      # 等价于双击 Start_GroundStation.cmd（默认 8830）
```

- 启动日志确认：`LyonCity 数字孪生地面站（本地模拟，非实飞）`、`目录: ...\outputs\LyonCity`、`Uvicorn running on http://127.0.0.1:8830`、进程 PID 1272；停止后端口释放（无残留监听）。
- 首次复验发现并修复：原始 `.cmd` 以 UTF-8 无 BOM 保存，中文 Windows 的 cmd.exe 按 CP936 解析导致脚本被拆行报错（`'LYON_PORT"' 不是内部或外部命令`）。已将 `Start_GroundStation.cmd`、`Run_Tests.cmd` 重写为 **GBK + CRLF**（`chcp 936`），`Start_GroundStation.ps1` 重写为 **UTF-8 with BOM + CRLF**，复测启动正常。

| 请求 | 预期 | 实测（交付副本） |
|---|---|---|
| `GET /api/health` | 200，`ok:true`，含 `city_patrol_demo` | **200** `{"ok":true,"time":1797940854.81,"missions":["city_patrol_demo"]}` |
| `GET /` | 200，地面站 HTML | **200**，8,724 B，`text/html; charset=utf-8`，`<title>低空智联 · 里昂 Vaise 城市数字孪生地面站</title>` |
| `GET /assets/City.glb` | 200，glTF，9,816,464 B | **200**，9,816,464 B，魔数 `glTF` |
| `GET /api/missions` | 200，不含 `truth` | **200**，`mode:"simulated"`、`frames:2363`、`seed:20261222`，无 `truth` 字段 |
| `GET /api/truth/city_patrol_demo` | 200，2 个离线源 | **200**，S1 B07 / S2 B03，注明仅离线真值层 |
| `GET /api/city`（stats） | 36/14/127/45/256/14 | **200** `buildings 36, residential 14, roads 127, grdf_segments 45, grdf_length_m 1411.4, synthetic_elements 256, synthetic_served 14` |
| `GET /api/export/ply?...&frame=500` | 200，PLY | **200**，98,405 B，`format ascii 1.0`，`element vertex 2908` |
| 服务端访问日志 | 全部 200，无 traceback | 全部 200 OK，无异常 |

### 5.2 在交付副本内重跑全部测试

```bash
cd outputs/LyonCity
D:/LyonCityTools/venv/Scripts/python.exe tests/run_all.py
```

- 实测（交付副本路径，20:01:03 起，约 46 s）：`static_data 83/83 (0.2 s)`、`api_ws 45/45 (12.2 s)`、`web_ui 41/41 (33.5 s)` → **169/169，ALL SUITES PASSED**；`reports/test_summary.json.ok = true`；11 张截图在副本内重新生成；无 `__pycache__`/`*.pyc` 残留。

### 5.3 清单核对

- 打包 `DELIVERABLES_MANIFEST.json`：**444 个文件**（不含清单自身）；复验测试后仅 18 个预期产物变化（`logs/test_*`、`reports/test_*`、`reports/screenshots/*`），**0 个多余文件**。复验后将副本日志/截图同步回主目录并重新打包，最终清单重新计算，逐项校验 `size` 与 `sha256` 全部一致。

## 6. 已知阻塞与未测（如实说明）

- 本机安全策略将 `wsl.exe`（及 `reg.exe`）列入程序黑名单，无法进入 WSL Ubuntu-20.04 运行 ROS Noetic / Gazebo Classic 11.15.1 / PX4 SITL / 原 `run-*/env` Python / Blender 3.6.23。
- 因此 **Gazebo 仅交付离线 SDF/world/mesh 并通过 XML/URI 校验**（`runtime_tested: false`），运行时加载、物理、实时率、传感器话题未测；**PX4 SITL 飞行、MAVROS、ROS 多传感器时间同步未测**；任务为软件模拟轨迹而非 PX4 飞控输出。
- 示踪羽流为合成高斯模型，非真实气体扩散；候选 C01–C05 为演示代理，真值源 S1 B07 / S2 B03 仅离线，不下发流、不参与控制/定位；GRDF 参考管线埋深/压力/管径/材质/阀门均未知（`null`），合成支管按假设规则生成并显式标注 `synthetic`。
- 解除阻塞：在安全策略放行 `wsl.exe` 后，按 `gazebo/city_vaise/GAZEBO_CITY.md` 的 `GAZEBO_MODEL_PATH` 与 `gzserver` 命令加载 `city_vaise_{lite,standard,showcase}.world`，再记录实时率与传感器话题。

## 7. 重新打包（维护用）

在主工作目录 `city_simulation\`：

```powershell
D:\LyonCityTools\venv\Scripts\python.exe scripts\07_package_outputs.py
# 只刷新副本清单（不复制）：... 07_package_outputs.py --manifest-only
```

打包会清空并重建 `outputs\LyonCity`，排除 `__pycache__`、`*.pyc`、`*.blend1`、`_*.png` 等缓存/临时文件，把 `DELIVERY_README.md` 复制为副本的 `README.md`，并写 `DELIVERABLES_MANIFEST.json`（`path/size/sha256`，附带 `file_count/total_bytes`）。
