# Gazebo 资产说明（离线生成，运行时未验证）

> 本机安全策略把 `wsl.exe` 列入程序黑名单，Ubuntu-20.04 中的 Gazebo Classic 11、PX4 SITL 和 ROS Noetic 本轮无法启动。
> 下列 SDF/world/网格均为离线生成并通过 XML 与文件存在性校验；**未执行 gzserver/gzclient，实时率、话题频率、传感器观测、起飞/绕楼/降落均未测**。

## 目录
- `models/city_vaise_{lite,standard,showcase}/model.sdf|model.config|meshes/`：静态模型（视觉网格 + 简化碰撞网格分离）。
- `worlds/city_vaise_{lite,standard,showcase}.world`：三档世界。
  - lite：地形（碰撞）、建筑（视觉+简化碰撞棱柱）、合成燃气管网（仅视觉）。
  - standard：+ 道路带 + GRDF 公开参考管线（贴地参考带，不做碰撞）。
  - showcase：同 standard（外立面窗/阳台/雨棚细节在 Blender/GLB 中，Gazebo 网格不含细节以控制体量）。

## 在可用 WSL 环境中的启动命令（未在本机验证）
```bash
export GAZEBO_MODEL_PATH=$CITY/gazebo/city_vaise/models:$GAZEBO_MODEL_PATH
export GAZEBO_RESOURCE_PATH=$CITY/gazebo/city_vaise/worlds:$GAZEBO_RESOURCE_PATH
gzserver --verbose $CITY/gazebo/city_vaise/worlds/city_vaise_lite.world
# 如需接入原 Sunray/PX4 仿真，请用原 residential 的 sunray.world 方式替换 world 并保留 uav1/传感器 include，参见 integration/CHANGES.md 的阻塞记录
```

## 坐标与单位
- 局部 ENU 米制：X=东，Y=北，Z=上，原点 = EPSG:2154 (840710, 6521090)，高程基准 170.34 m NGF-IGN69。
- Gazebo / ROS `map` 帧直接使用该 ENU；PX4 SITL 的 NED→ENU 由 PX4/MAVROS 负责，地面站不重复变换。
- 楼栋碰撞网格为按 BD TOPO 轮廓拉伸的简化棱柱；无阳台/雨棚/管线碰撞（合成管线仅视觉，避免影响飞行）；地下 1.2 m 引入管在网格中位于地形之下。

## 未实现/未测
- 未生成 SDF 传感器插件（雷达、深度相机）与气体示踪仿真插件；这些沿用原 Sunray/PX4 链路，未在本轮验证。
- 未测：资源加载耗时、实时因子、CPU/内存、话题频率、有效点数与深度范围、时间同步。
