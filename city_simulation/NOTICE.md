# NOTICE — 里昂 Vaise 城市三维仿真与数字孪生（LyonCity）

本项目为低空智联·城市仿真与数字孪生演示工程，**仅做软件仿真与本地展示**：不接实机、不操作原生 PrometheusGroundStation、不上传或发布项目数据。

## 真实公开数据与署名（Licence Ouverte）

| 来源 | 数据 | 许可 | 署名 |
|---|---|---|---|
| GRDF（opendata.grdf.fr / data.gouv.fr） | Cartographie du réseau GRDF en service（按 INSEE 69123 导出） | Licence Ouverte / Open Licence (Etalab) | **Données GRDF — Cartographie du réseau GRDF en service (opendata.grdf.fr)** |
| IGN — Géoplateforme（data.geopf.fr） | BD TOPO® V3 `batiment`、`troncon_de_route`、`zone_de_vegetation` | Licence Ouverte 2.0 (Etalab) | **IGN — BD TOPO®** |
| IGN — Géoplateforme | RGE ALTI® (`ign_rge_alti_wld`) 高程网格 | Licence Ouverte 2.0 (Etalab) | **IGN — RGE ALTI®** |
| IGN — Géoplateforme WMTS | BD ORTHO® / `ORTHOIMAGERY.ORTHOPHOTOS`（仅配准底图检查） | Licence Ouverte 2.0 (Etalab) | **IGN — BD ORTHO®** |

修改说明：原始数据经裁剪、投影到局部 Lambert-93 米制、拉伸建模、生成式立面与合成支管管网、仿真巡检等处理，均为本项目修改结果；GRDF 公开层仅作参考展示，不含埋深/管径/压力/材质/阀门/接户属性，不能据此推断真实泄漏或管网拓扑连通。许可全文见 https://www.etalab.gouv.fr/licence-ouverte-open-licence/ 与 https://www.data.gouv.fr/fr/licences 。

## 合成与模拟内容（非真实设施）

- **合成住宅燃气支管**（`scripts/04_synthetic_network.py`，种子 20261222）：三通/引入管/立管/表箱/阀门/绕楼管/支架等 256 个元素均为程序化模拟，埋深 1.2 m、PE/钢材质与管径为假定值，不是真实管网资产。
- **建筑外立面细节**（窗/阳台/门/雨棚/空调机/屋顶机房）：生成式补建，仅建筑轮廓、高度、用途来自 BD TOPO。
- **巡检任务 `city_patrol_demo`**（`digital_twin/city_sim.py`）：点云、立方面片、示踪读数、候选位置均为确定性模拟，**不是实飞、不是 Gazebo/PX4 运行结果**；示踪为无量纲高斯羽流演示，未实现真实气体扩散物理。
- **仿真真值源**（S1 B07、S2 B03）仅保存在任务 `meta.truth` 与 `/api/truth/{id}`，默认关闭，不通过 `/api/mission` 或 WebSocket 下发。

## 第三方软件

- Three.js r160（MIT License，`web/vendor/LICENSE`）及其 `GLTFLoader`、`OrbitControls`、`BufferGeometryUtils` 示例加载器（同 MIT）。
- Vue 3.4.38（MIT License，`web/vendor/vue.LICENSE`）已随仓库缓存，当前地面站未加载使用。
- FastAPI（MIT）、Uvicorn（BSD-3-Clause）、pyproj（MIT）、NumPy（BSD-3-Clause）、Shapely（BSD-3-Clause）、Pillow（HPND）、Matplotlib（PSF-based）、Requests（Apache-2.0）、Websockets（BSD-3-Clause）、trimesh（MIT）、pygltflib（MIT，仅工具校验）。
- Blender 4.2.3 LTS（GPL，未随仓库分发，仅作为本机构建工具调用）。
- `integration/Sunray-Next/residential` 是另一条开发线（泄漏搜索算法）的基线隔离副本，**算法源码未改动**，仅在本机工作目录保留用于对照，不属于本轮新增成果，不对外发布（详见 `integration/CHANGES.md`）。

## 免责声明

本项目成果仅用于科研与演示；任何基于模拟任务、合成管网或公开参考层得出的结论都不代表真实燃气泄漏、真实飞行或真实传感器测量结果。
