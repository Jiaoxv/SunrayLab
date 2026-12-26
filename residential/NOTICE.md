# 资产来源和改动

- [Open Source Robotics Foundation · CitySim](https://github.com/osrf/citysim/tree/3928b08e2598f5ead2e9b24640fe1bde262a136d) 的 simple_city.world 采用 Apache License 2.0。原始世界、说明与许可保留于 assets/citysim-master。选取 apartment_140 及邻近的 10 个实例，平移并旋转到局部坐标系，改用平地，不含原交通插件和车辆逻辑。
- [Gazebo Model Database](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f) 为 Nathan Koenig 和其他贡献者的作品，Copyright 2012 Nathan Koenig，采用 [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)。各模型作者见 assets/gazebo_models-master 下对应 model.config。沿用 apartment、house_2、house_3、oak_tree、lamp_post、telephone_pole、fire_hydrant 和 house_1 贴图依赖。在 Blender 中调整单位、导入材质、按 CitySim 的相对位姿摆放。工程保留原模型、纹理和许可。
- [云纵 Sunray](https://github.com/YunDrone-Team/Sunray) 使用已安装的 Sunray、Simulation 和 PX4 仿真环境。主仓库 c23c2cc5572f5a32dfbfd809621391117c54713a 的许可副本见 assets/Sunray-LICENSE。仿真子仓库 [Simulation](https://gitee.com/yundrone_sunray2023/simulation) 版本 26ed04aa35b47db638f34c60b15c68cc42e1b76d。motion.py 从本机工程读入 Sunray 机体与旋翼 STL，做了减面与着色，传感器外壳用示意几何代替。SDF 仅在临时目录修改，去掉 RGB 通道，加入虚拟深度相机，改变激光传感器俯仰角。厂商编译产物和原始机体库未打包。厂商资源如对外发布需另行确认各子仓库许可。
- 上述公开街区没有燃气设施数据。所有黄色管网、支架、阀门、套管、施工柱、虚拟气源和巡检任务均为本项目的仿真设定。没有使用实际住宅供气图纸或用户地理位置。


