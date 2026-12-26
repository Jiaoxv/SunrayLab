# 低空智联 · 里昂 Vaise 城市三维仿真与数字孪生（LyonCity / city_simulation）

里昂 9 区 Vaise 街区（300 m × 300 m，INSEE 69123，EPSG:2154 原点 E 840710 / N 6521090 / 高程 170.34 m NGF-IGN69）的真实公开数据 → 局部 ENU 配准 → Blender 建模/GLB → Gazebo 离线资产 → 模拟巡检 → 自研 FastAPI/WebSocket + Three.js 地面站。**仅软件仿真与本地展示，不接实机；另一条开发线的泄漏搜索算法保持隔离、未改源码。**

- 交付副本（推荐入口）：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity\`
- 唯一主工作目录：`C:\Users\111\Documents\Codex\2026-12-19\new-chat\city_simulation\`

## 1. 当前状态

| 阶段 | 状态 | 摘要 |
|---|---|---|
| 公开数据下载 + 元数据/哈希/许可 | ✅ 通过 | GRDF 18763 行、BD TOPO 3 图层、RGE ALTI 31×31、BD ORTHO 49 瓦片 |
| 坐标/局部 ENU/配准 | ✅ 通过 | 往返 2.79e-9 m；BD TOPO vs RGE ALTI 平均 −0.537 m；独立底图目视对齐 |
| 合成住宅燃气管网 | ✅ 通过 | 14 栋住宅、256 元素、0 断头/0 穿墙/0 悬空/0 窗冲突（最小窗隙 0.285 m） |
| Blender 建模 / GLB / 预览 / 后台重开 | ✅ 通过 | 36 栋楼、4542 玻璃窗面、44 网格对象、27 材质、City.glb 9.82 MB |
| Gazebo SDF/world 离线资产 | ⚠️ 仅离线校验 | 轻量/标准/展示三档 XML 与 URI 通过；**运行时未测（wsl.exe 被本机安全策略阻止）** |
| 模拟巡检任务 | ✅ 通过（模拟） | 2363 帧 / 472.4 s、12733 点、128 面片、覆盖率 24.8%、5 个演示候选、2 个离线真值源 |
| 数字孪生地面站 + 浏览器实测 | ✅ 通过 | FastAPI + WS（live/replay/after 续传）+ Three.js；headless Chrome 41 项通过、11 张截图 |
| 自动化测试 | ✅ 通过 | **169/169**（静态 83、API/WS 45、UI 41），见 `reports/test_summary.json` |
| WSL/Gazebo/PX4 运行时、实飞、实机 | ⛔ 阻塞/未测 | 见 `reports/TEST_REPORT.md` |

## 2. 目录结构

```
city_simulation/
├─ README.md / STATUS.md / NOTICE.md / requirements.txt
├─ DELIVERY_README.md            # 交付副本的启动说明（复制为 outputs/LyonCity/README.md）
├─ Start_GroundStation.cmd|.ps1  # Windows 一键启动地面站
├─ Run_Tests.cmd                 # Windows 一键跑全部测试
├─ configs/                      # origin.json（原点/CRS/各引擎坐标职责）、area.json（街区筛选）
├─ data/
│  ├─ raw/                       # grdf/、bdtopo/、rgealti/、orthophoto/（缓存原始数据）
│  ├─ processed/                 # city_local.json、network_synthetic.json、network_validation.json、preprocess_report.json、gazebo_export_report.json
│  ├─ missions/                  # city_patrol_demo.json（模拟任务，含 offline truth）
│  └─ metadata/sources.json      # 来源/URL/时间/大小/SHA256/许可/限制
├─ scripts/                      # 01_fetch_data.py … 06_export_gazebo.py、07_package_outputs.py、citygeom.py、common.py
├─ blender/                      # build_city.py、verify_city.py、City.blend、City.glb、previews/*.png
├─ gazebo/city_vaise/            # models/city_vaise_{lite,standard,showcase}/、worlds/*.world、GAZEBO_CITY.md
├─ integration/                  # Sunray-Next/residential 隔离副本、COPY_MANIFEST.json、CHANGES.md
├─ digital_twin/                 # city_sim.py（任务模拟）、station_server.py（FastAPI+WS 后端）
├─ web/                          # index.html、css/style.css、js/app.js、assets/City.glb、vendor/（three r160 等）
├─ tests/                        # test_static_data.py、test_api_ws.py、test_web_ui.py、cdp.py、run_all.py
├─ reports/                      # 报告 md/json/png、screenshots/01…11、blender_reopen_check.json、test_*.json
└─ logs/                         # 阶段日志、测试日志、INDEX.md
```

## 3. 快速开始

```powershell
$City = 'C:\Users\111\Documents\Codex\2026-12-19\new-chat\outputs\LyonCity'   # 或 city_simulation
Set-Location -LiteralPath $City
.\Start_GroundStation.cmd          # 启动 http://127.0.0.1:8830/ 并自动打开浏览器（Ctrl+C 停止）
# 或：powershell -NoProfile -ExecutionPolicy Bypass -File .\Start_GroundStation.ps1 -Port 8830
# 或：D:\LyonCityTools\venv\Scripts\python.exe digital_twin\station_server.py --port 8830
```

依赖环境（本机已安装）：Python 3.10.11 虚拟环境 `D:\LyonCityTools\venv`（`requirements.txt`）、Blender 4.2.3 LTS `D:\LyonCityTools\blender-4.2.3-windows-x64\blender.exe`、Chrome 159（headless UI 测试）。若换机器：`python -m pip install -r requirements.txt`，Blender 4.2+ 即可；脚本中的 venv 路径可在 `Start_GroundStation.cmd/.ps1` 修改。

测试（不依赖已启动的服务，测试会自起临时端口与 headless Chrome）：

```powershell
D:\LyonCityTools\venv\Scripts\python.exe tests\run_all.py
# 或双击 Run_Tests.cmd；结果写 reports/test_summary.json + logs/test_*.log
```

## 4. 可重复的下载 / 构建 / 导出命令

所有脚本从项目根运行；原始数据已缓存，重跑会跳过下载（`01_fetch_data.py --refresh` 强制重下）。固定种子：合成管网 `20261222`，模拟任务 `20261222`，Blender `build_city.py` 内部确定性。

```powershell
$py = 'D:\LyonCityTools\venv\Scripts\python.exe'
$bl = 'D:\LyonCityTools\blender-4.2.3-windows-x64\blender.exe'
& $py scripts\01_fetch_data.py          # GRDF/BD TOPO/RGE ALTI → data/raw + sources.json
& $py scripts\02_preprocess.py          # 坐标/裁剪/高程 → city_local.json、preprocess_report.json、registration_overview.png
& $py scripts\03_orthophoto_check.py    # BD ORTHO 49 瓦片 → orthophoto_local.png、orthophoto_registration.png
& $py scripts\04_synthetic_network.py   # 合成支管 256 元素 → network_synthetic.json、network_validation.json
& $bl -b --factory-startup --python blender\build_city.py -- --blend blender\City.blend --glb blender\City.glb --previews blender\previews
Copy-Item blender\City.glb web\assets\City.glb -Force
& $bl -b --factory-startup --python blender\verify_city.py -- --blend blender\City.blend --json reports\blender_reopen_check.json
& $py scripts\06_export_gazebo.py       # 三档 SDF/world/OBJ → gazebo/city_vaise、gazebo_export_report.json
& $py digital_twin\city_sim.py 20261222 # 模拟巡检 → data/missions/city_patrol_demo.json（约 10–20 s）
& $py tests\run_all.py                  # 169 项检查
& $py scripts\07_package_outputs.py     # 重新生成 outputs\LyonCity 交付副本与清单
```

## 5. 数据与坐标（详见 `reports/data_manifest.md`、`reports/registration.md`）

- 真实公开数据（Licence Ouverte）：GRDF 公开参考管网（仅几何+服务状态，无埋深/管径/压力/材质/阀门/接户）、IGN BD TOPO V3 建筑/道路/植被、IGN RGE ALTI 高程、IGN BD ORTHO 配准底图。署名见 `NOTICE.md`。
- 局部 ENU：`x=E−840710, y=N−6521090, z=alt−170.34`（L93 平面米）。Blender Z-up → glTF Y-up；Three.js 直接使用 glTF `(X=东, Y=上, Z=−北)`；Gazebo/ROS `map` 同局部 ENU；PX4 NED→ENU 由 MAVROS 负责，地面站不重复变换。网格北与真北差 1.314°（已在界面与报告注明）。
- 合成与模拟均显式标注：`network_synthetic.json`（`source: synthetic`）、建筑立面细节、任务 `meta.mode=simulated`、页面顶部 `SIMULATED · 非实飞` 与每处说明文案。**GRDF 层不推断真实泄漏，线段相交不作拓扑连通。**

## 6. 任务与地面站（详见 `reports/simulation_and_ground_station.md`）

- 任务 `city_patrol_demo`：16 路点 A*（5 m 栅格、2.6 m 建筑缓冲）1417.6 m，3 m/s，离地 10 m，5 Hz；立面 1.0×1.5 m 栅格 32260 个，覆盖 8001（24.8%）；点云 12733 点；重建面片 128；示踪 0.085 阈值、峰值 1.458@153.8 s；候选 C01–C05（B11/B07/B05/B03/B04，演示代理非搜索算法）；真值源 S1 B07、S2 B03 仅离线。
- 后端：`/api/health|city|missions|mission/{id}|truth/{id}|config/origin|export/{ply,geojson,csv,nav}`、`WS /ws/stream?mode=live|replay&mission&speed&after=N`；Origin 同源校验；`mode=replay` 按 `dt/speed` 节拍；`mode=live` 后台线程 + `Feed.revision` 重发 meta；流内剔除 truth。
- 前端：11 个图层开关（含默认关闭、懒加载的离线真值层）、用途筛选（同步隐藏场景楼栋）、搜索与点击拾取、楼栋卡片（缺失年代显示“未知”）、总览/俯视/街区/跟随（带楼体碰撞规避）/燃气立面 5 视角、时间轴/速度/事件跳转/候选列表/示踪与覆盖率/导出链接、三种数据流与断线 1.2 s 自动 `after=last+1` 续传。

## 7. 验证结果与阻塞

- **通过**：`tests\run_all.py` → 169/169；见 `reports/TEST_REPORT.md`（逐项证据）与 `logs/INDEX.md`（日志索引）。
- **失败**：无（历史修复：GRDF `geo_point_2d` 为 `lat, lon` 顺序；`point_in_ring_dist` 改为到边距离；follow 视角加入楼体避让；示踪光球/候选标记/面片透明度调优；WS 客户端断开异常捕获；交付复验发现 `.cmd` 以 UTF-8 保存被 CP936 cmd 拆行 → 两个 `.cmd` 改为 GBK+CRLF、`.ps1` 改 UTF-8 with BOM，复测一键启动正常）。
- **未测**：Gazebo 运行时加载/物理/实时率/传感器话题、PX4 SITL 起飞-绕楼-降落、ROS 相机/雷达外参/时间同步、真实气体扩散、实机与原生地面站。原因见下。
- **阻塞**：本机安全策略把 `wsl.exe` 列入程序黑名单（`PROGRAM BLOCKED BY SECURITY POLICY … wsl.exe`），无法进入 Ubuntu-20.04 使用 ROS Noetic / Gazebo Classic 11.15.1 / PX4 SITL / 原 `run-*/env` / Blender 3.6.23；替代使用 Windows 本机 Blender 4.2.3、独立 venv、Chrome headless。解除阻塞需在安全策略中放行 `wsl.exe`（或换到可用 WSL 的机器），随后按 `gazebo/city_vaise/GAZEBO_CITY.md` 的 `GAZEBO_MODEL_PATH` 命令加载三档 world。

## 8. 交付副本

`outputs\LyonCity\` 由 `scripts\07_package_outputs.py` 生成：主工作目录全量复制（排除缓存），`DELIVERY_README.md` 作为其 `README.md`，并写 `DELIVERABLES_MANIFEST.json`（相对路径/大小/SHA256）。交付副本自带 `Start_GroundStation.cmd`、全部数据/模型/源码/报告/截图/日志，可独立启动与重跑测试。
