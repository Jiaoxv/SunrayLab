# 数据清单与许可（LyonCity / Vaise 街区）

> 机器可读元数据：`data/metadata/sources.json`（下载时间、URL、尺寸、SHA256、限制）。
> 本地坐标系与原点：`configs/origin.json`；街区筛选理由：`configs/area.json`。
> 所有原始数据均已缓存到 `data/raw/`，重新执行 `scripts/01_fetch_data.py` 会在文件存在时跳过下载（`--refresh` 强制重下）。

## 1. 真实公开数据（可再分发，均附署名）

| 图层 | 提供方 / 数据集 | 许可 | 原始文件（`data/raw/…`） | 大小 (B) | SHA256 | 下载时间 |
|---|---|---|---|---|---|---|
| 燃气管网参考层 | GRDF — *Cartographie du réseau GRDF en service*（opendata.grdf.fr / data.gouv.fr），按 `code_insee_administratif="69123"`（里昂全市）CSV 导出 | Licence Ouverte / Open Licence (Etalab) — `fr-lo` | `grdf/cartographie_du_reseau_grdf_en_service_69123.csv` | 6,738,598 | `068f6587e1c6a1e6d2d4ab273f4806b6ce0b0ce5342c086ae3766e16309a0ee5` | 2026-12-22 19:20:43 +0800 |
| 建筑轮廓/高度 | IGN — BD TOPO® V3 `BDTOPO_V3:batiment`（Géoplateforme WFS `data.geopf.fr/wfs/ows`） | Licence Ouverte 2.0 (Etalab) | `bdtopo/batiment.geojson` | 582,374 | `ce69a08a834f88c17f388471e719c1dcc4b635eb7b6a49f67b130936d390a8c3` | 2026-12-22 19:20:43 +0800 |
| 道路 | IGN — BD TOPO® V3 `BDTOPO_V3:troncon_de_route` | Licence Ouverte 2.0 | `bdtopo/troncon_de_route.geojson` | 832,245 | `13422acab14be097ada9784cf9ec0ac08845a790ee9a3339ce3333ba517cd4cb` | 2026-12-22 19:20:43 +0800 |
| 绿化 | IGN — BD TOPO® V3 `BDTOPO_V3:zone_de_vegetation` | Licence Ouverte 2.0 | `bdtopo/zone_de_vegetation.geojson` | 103,785 | `edacf40e83c5d2ead57bf28c0e2b80dc2322027a1e179a6a83557fbc9376fa8e` | 2026-12-22 19:20:43 +0800 |
| 地形高程 | IGN — RGE ALTI® (`ign_rge_alti_wld`)，altimetry REST API | Licence Ouverte 2.0 | `rgealti/alti_grid_31x31.json` | 12,167 | `0ede21e7835e58c67b4b0ecc2d2f7534b9d8cb9f8c3052125b7088bb6aab9763` | 2026-12-22 19:21:40 +0800 |
| 独立配准底图 | IGN — BD ORTHO® / `ORTHOIMAGERY.ORTHOPHOTOS`（WMTS z19，7×7=49 瓦片） | Licence Ouverte 2.0 | `orthophoto/*.jpg`（49 个瓦片） | 576 KB（目录） | 逐瓦片未单列；仅用于 `reports/orthophoto_*.png` 目视配准，不进入三维几何 | 2026-12-22 19:24:01 +0800 |

署名要求（写入 `NOTICE.md`）：`Données GRDF — Cartographie du réseau GRDF en service (opendata.grdf.fr)`、`IGN — BD TOPO®`、`IGN — RGE ALTI®`、`IGN — BD ORTHO®`，并注明许可版本与修改（裁剪、投影、拉伸、贴图/示意均为本项目修改）。

### GRDF 参考层的数据限制（必须同时转述）

- 仅含管段几何与 `etat_serv`（45 段全部为 `En service`）；**没有**埋深、管径、压力、材质、阀门、接户关系、更新业务属性 → 本地字段全部保持 `null`（未知），界面标注“仅参考，无埋深”。
- **不得把线段相交当作拓扑连通，不得据此推断真实泄漏**；原始行数 18,763 为管段记录数，不是用户数。
- 原始文件是里昂全市 CSV；街区子集在 `scripts/02_preprocess.py` 中按 300 m 窗口 + 15 m 缓冲区裁剪为 45 段（窗口内 38 段）。

## 2. 真实数据的处理结果（`data/processed/`）

| 文件 | 大小 (B) | 内容 | 对应日志 |
|---|---|---|---|
| `city_local.json` | 127,076 | 局部 ENU 米制：36 栋建筑（31 栋在 300 m 窗口内，14 栋 `Résidentiel`）、127 条道路、10 块植被、45 段 GRDF 参考线、31×31 RGE ALTI 地形 | `logs/preprocess.log` |
| `preprocess_report.json` | 3,324 | 建筑高度/用途统计、垂直与平面 QA、配准数值检查 | `logs/preprocess.log` |
| `network_synthetic.json` | 85,566 | 14 栋住宅的合成燃气支管（256 个元素，全部 `source: synthetic`，种子 20261222） | `logs/network.log` |
| `network_validation.json` | 1,281 | 合成管网拓扑/几何校验结果（全部通过） | `logs/network.log` |
| `gazebo_export_report.json` | 1,439 | Gazebo 离线导出校验（XML、URI、三角形数、运行时阻塞） | `logs/gazebo.log` |

街区统计：36 栋与窗口相交（31 栋完全在窗口内、5 栋仅边界切割）；用途计数 `Résidentiel 14`、`Commercial et services 9`、`Indifférencié 10`、`Annexe 2`、`Religieux 1`。住宅高度 19.2–38.6 m（B07=38.6 m，13 层，77 套），住宅套数合计 324。建筑高度来源：`altitude_maximale_toit-altitude_minimale_sol` 30 栋、`hauteur` 4 栋、默认 6 m 2 栋（`height_source` 字段逐栋记录）。

## 3. 合成 / 模拟数据（不是真实设施）

| 内容 | 位置 | 生成方式 | 限制 |
|---|---|---|---|
| 合成住宅燃气支管（引入管、立管、表箱、阀门、绕楼管、支架等 256 元素） | `data/processed/network_synthetic.json` | `scripts/04_synthetic_network.py`，固定种子 20261222，按 BD TOPO 建筑轮廓与最近 GRDF 参考段程序化生成 | 非真实管网；埋深 1.2 m、材质/管径为假定（PE/钢），仅演示 |
| 建筑立面细节（窗/阳台/门/雨棚/空调机/屋顶机房/女儿墙） | `blender/City.blend`、`City.glb` | `blender/build_city.py`，与 `scripts/citygeom.py` 共享开间/层高/窗位规则 | 生成式立面，不是实测立面；仅屋顶/轮廓/高度来自真实数据 |
| 模拟巡检任务（2363 帧，0–472.4 s，5 Hz） | `data/missions/city_patrol_demo.json` | `digital_twin/city_sim.py`（A* 5 m 网格 + 16 路点；射线投射立面栅格；高斯羽流示踪读数；5 个演示候选） | **不是实飞，也不是 Gazebo/PX4 运行结果**；真值源 `meta.truth` 仅离线，不下发流 |
| Gazebo SDF/world 与网格 | `gazebo/city_vaise/` | `scripts/06_export_gazebo.py` 离线导出 + XML/URI 校验 | 未运行 gzserver（见 `reports/TEST_REPORT.md` 阻塞项） |
| 历史结果 | 未使用 | 任务提示中的 96 项回归/567 帧等为其他工程的历史数据，本报告不引用为成绩 | — |

## 4. 许可不允许再分发的资源

无。全部公开数据均为 Licence Ouverte 系许可；第三方 JS 库（Three.js r160、Vue 3.4.38）为 MIT，许可证原文见 `web/vendor/LICENSE` 与 `web/vendor/vue.LICENSE`。`integration/Sunray-Next/residential` 是另一条开发线的基线隔离副本，不对外作为本轮成果发布，仅保留在本工作目录用于对照（见 `integration/CHANGES.md`）。
