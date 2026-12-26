# 坐标系统（COORDINATE_SYSTEM）

## 1. 城市局部 ENU —— 全系统统一坐标系（`frame_id = "map"`）

| 项目 | 定义 |
|---|---|
| 原点 | EPSG:2154 (Lambert-93) E = 840710 m, N = 6521090 m；高程 170.34 m（NGF-IGN69，RGE ALTI） |
| X | +东（Lambert-93 E 增大方向） |
| Y | +北（Lambert-93 网格北） |
| Z | +上（正高 − 170.34 m） |
| 单位 | 米；右手系 |
| 换算 | `x = E − 840710`，`y = N − 6521090`，`z = alt_NGF69 − 170.34` |
| 网格收敛 | 原点处真北相对网格北西偏 1.314°；300 m 内端点差异约 6.9 m（见 `reports/registration.md`） |
| 尺度因子 | k ≈ 0.999135，300 m 内尺度误差 < 0.3 m，不做改正 |

## 2. 各引擎坐标架与换算

| 引擎 / 数据 | 坐标架 | 与 `map` 的关系 |
|---|---|---|
| Gazebo world（`gazebo/city_vaise`） | ENU，X 东、Y 北、Z 上，原点 = 城市原点 | **完全一致**，不做变换 |
| PX4 SITL 本地 NED | N=+Y_gazebo，E=+X_gazebo，D=−Z_gazebo | 由 PX4/MAVROS 转换；地面站**不**再旋转 |
| MAVROS `map`（`/mavros/local_position/pose`） | ENU，原点 = PX4 本地原点 | **要求 PX4 起飞点 = world 原点**，则 `map ≡ map(城市)` |
| MAVROS `odom` | ENU，原点 = 里程计起点 | 若使用请设置 `frame_id="odom"`，界面按独立坐标架显示 |
| Blender / `City.blend` | Z 上，X 东，Y 北，米 | 导出 glTF 时 Blender 做 `(x,y,z)→(x,z,−y)` |
| glTF / Three.js（`City.glb`） | Y 上：X 东、Y 上、Z = −北 | 前端显示时局部坐标 `[x,y,z]_enu → [x, z, −y]` |
| Sunray-Next 历史数据（`sunray_house3_local`） | X 右、Y 前（北）、Z 上，米，house_3 西墙局部系 | 到城市坐标的锚点为**假定值**（`configs/v2_frames.json`，B07 质心西侧 45 m），仅用于叠加显示 |
| Sunray 归档 glTF（`Survey.glb`） | Y 上 | 显示时按 Three.js 约定直接加载 |

## 3. 四元数与姿态

- 顺序 `[qx, qy, qz, qw]`，Hamilton 约定，表示**机体系 → frame_id 系**的旋转（与 ROS `geometry_msgs/Quaternion`、MAVROS 一致）。
- 航向 `yaw_deg` = 绕 Z 轴角度，0° = 指向 +Y（北），顺时针为正，范围 0–360；由四元数计算：
  `yaw = atan2(2(wz + xy), 1 − 2(y² + z²))`。
- PX4 内部为 NED / Hamilton `(w,x,y,z)`，由 MAVROS 转换，桥接程序不要自行再转一次。

## 4. 点云与图像

- 激光 / 深度点云必须先通过 TF 转到 `frame_id` 声明的坐标架再发送；payload 为 float32 米。
- RGB-D 的 `pose` 为相机光心在 `map` 中的位姿 `{R:[9 行主序], t:[3]}`（相机 → map）；`intrinsics=[fx,fy,cx,cy]` 像素；深度图行主序、毫米、0 表示无效。
- TSDF 体素原点在服务器端由任务范围自动确定，导出文件附带 `origin`。

## 5. 导出文件元数据

所有 `/api/v1/export` 结果都附带（PLY/PCD 注释、GLB `extras`、JSON `meta`）：坐标原点、坐标轴、单位、时间范围、数据来源（`simulated` / `simulated_history` / `live`）、处理参数（体素、距离/高度裁剪、离群点过滤）。

## 6. 高度

- `altitude_agl`：相对地面（MAVROS `/global_position/rel_alt`）。
- `position[2]`：相对城市原点高程（170.34 m）的高度，Z=0 即原点处地面；建筑 `z_base_local` 为各楼基底相对高程。
