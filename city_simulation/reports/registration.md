# 坐标、配准与独立底图校核

> 配置：`configs/origin.json`（机器可读）｜数据：`data/processed/preprocess_report.json`｜脚本：`scripts/02_preprocess.py`、`scripts/03_orthophoto_check.py`｜日志：`logs/preprocess.log`、`logs/orthophoto.log`。

## 1. 原点与局部坐标系

| 项 | 值 |
|---|---|
| 投影 CRS | EPSG:2154 — RGF93 v1 / Lambert-93（米） |
| 地理 CRS | EPSG:4326（WGS84，lon/lat） |
| 原点 EPSG:2154 | E = 840710.0 m，N = 6521090.0 m |
| 原点 WGS84 | lon 4.810876342°，lat 45.774900408° |
| 原点高程 | 170.34 m（NGF-IGN69 正高；IGN RGE ALTI `ign_rge_alti_wld` 在原点取值） |
| 局部坐标 | `x = E − 840710`（东 +），`y = N − 6521090`（北 +），`z = alt_NGF69 − 170.34`（上 +），右手系、米 |
| 研究窗口 | x,y ∈ [−150, +150] m（300 m × 300 m）；地形/底图网格覆盖 ±165 m |

街区 Vaise_Block_W2（Lyon 9e）中心 L93 (840710, 6521090)：按 2 km×2 km 内 186 个 300 m 滑窗筛选（8–15 栋住宅、高度差、GRDF 覆盖、边界切割），最终 14 栋 `Résidentiel`（19.2–38.6 m；13 栋在窗口内，B01 位于西南边界仅相交）+ 22 栋其他建筑，理由与候选数见 `configs/area.json`。

## 2. 各引擎坐标职责（避免重复变换）

```
GIS 预处理 (pyproj)  →  局部 ENU (x=东, y=北, z=上, 米)
Blender              →  Z-up，X=局部东，Y=局部北，Z=上（米）；原点 = 局部 (0,0,0)
glTF 导出            →  Y-up：(x,y,z)_blender → (x, z, -y)_gltf（仅在导出时一次）
Three.js 地面站      →  直接使用 GLB 自带 glTF 坐标；叠加层用辅助函数 P(x,y,z)=(x,z,-y)
Gazebo / ROS map     →  ENU：X=东，Y=北，Z=上；world pose 为 0（不旋转）
PX4 SITL NED         →  N=+Y_gazebo，E=+X_gazebo，D=−Z_gazebo；由 PX4/MAVROS 转成 ENU，地面站不重复变换
```

- 地面站 `web/js/app.js` 顶部注释与 `configs/origin.json.engine_frames.responsibility` 记录同一份职责表。
- 地面站不读取 PX4 原始 NED；若未来接入实机/MAVROS，`/api` 与 WS 均约定局部 ENU 米制（WS `meta.pose_frame` 明确声明）。
- 数据帧 `body` 无任何坐标旋转；建筑与管线叠加层只用 `(x, z, -y)` 一次映射。

## 3. 数值校核（`preprocess_report.json.checks`）

| 检查 | 结果 | 说明 |
|---|---|---|
| WGS84/局部往返（26 个样本：原点、四向偏移、建筑角点等） | 最大误差 **2.79e-9 m** | 只说明数值精度，不代表实地精度 |
| 局部 100 m 平面 vs GRS80 大地线 | 100.000 m ↔ **100.0866 m**（差 0.0866 m） | Lambert-93 在原点尺度因子 k≈0.999135；300 m 内尺度误差 < 0.3 m，本轮全部不做尺度改正 |
| 网格北 vs 真北 | 100 m 真北在局部网格中为 **(−2.2912, 99.8872)**；真东为 (99.8872, 2.2912) | 子午线收敛角 −1.313986°；300 m 范围内端点差约 6.9 m（角度引起），界面指北针注明“局部 +Y 为 Lambert-93 网格北；真北偏西 1.314°” |
| BD TOPO 建筑最低地面 vs RGE ALTI（36 栋） | 平均差 **−0.537 m**，中位 −0.445 m，p95 |差| **1.99 m**，最大 3.46 m | 两套 IGN 产品的正常差异；建模以 BD TOPO 最低点为基、地形用 RGE ALTI，侵入部分保留 |
| GRDF `geo_point_2d` vs `geo_shape` 质心（508 个样本） | 平均 2.77 m，最大 60.03 m | 先发现 CSV 的 `geo_point_2d` 是 `lat, lon` 顺序（非 lon, lat），修正后平均 2.77 m；最大偏差来自长折线多段/跨街区记录，几何统一取 `geo_shape` |
| 原始坐标系确认 | GRDF CSV：WGS84 (EPSG:4326) 经度/纬度内嵌 GeoJSON；BD TOPO WFS：WGS84 / NGF-IGN69；RGE ALTI：WGS84 + NGF-IGN69 | 均在 `sources.json` 记录，投影与高程转换在 `02_preprocess.py` 一次完成 |

## 4. 独立底图配准（BD ORTHO，`scripts/03_orthophoto_check.py`）

- 取 IGN `ORTHOIMAGERY.ORTHOPHOTOS` WMTS z19，7×7=49 瓦片（缓存在 `data/raw/orthophoto/`），重采样到局部 0.25 m/像素网格，覆盖 ±165 m。
- 产物：`reports/orthophoto_local.png`（纯影像底图）与 `reports/orthophoto_registration.png`（航空影像 + BD TOPO 建筑轮廓/道路 + GRDF 管线叠加）。
- 目视结论（人工检查）：BD TOPO 建筑轮廓与影像屋顶边缘、道路中心线/河道岸线对齐；GRDF 公开管线沿影像中的街道下方走向，无整体平移/旋转/缩放错位；桥梁与码头区域在矢量叠加图中位置合理。
- 配准底图仅作独立检查，不进入三维模型或地面站几何。

## 5. 已知限制

- 数值往返与底图目视都不能替代实测控制点；BD TOPO 平面精度约 1–5 m（按来源），高程 p95 差异约 2 m。
- BD TOPO 部分建筑缺失高度属性（2 栋用默认 6 m，`height_source` 标记）；建筑轮廓在窗口边界处被裁切（5 栋）。
- 局部 ENU 的 +Y 是 Lambert-93 网格北而非真北；若接入真实飞控/PX4，使用 MAVROS 默认的 ENU/NED 转换即可，不需额外加子午线收敛改正，但报告中涉及真北的方位需注明 1.314° 差异。
