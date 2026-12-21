# pipe_detection2

圆柱（管道）检测 + 多目标跟踪的 ROS1 节点，面向 **Livox Mid-360** 与 **直径 5~10 cm 管道**。

## 与第一版（`pipe_detection`）的区别

| 项目 | 第一版 | 本版 |
| --- | --- | --- |
| 几何模型 | `SACMODEL_LINE` 直线 + 径向距离 90 分位估"直径" | `SACMODEL_CYLINDER` **真圆柱拟合**，得到真实半径 |
| 多帧信息 | 单帧 | **多帧累积**（可配置帧数），解决细管单帧点稀 |
| 校验 | 长度 + 长径比 | 内点率 + **弧长覆盖率** + 长度 + **残差 RMS** + 半径区间 + 轴向先验 |
| 精修 | PCA 定轴 | PCA 定轴 + 投影平面**圆拟合**（Kasa + 高斯牛顿）+ 重算内点，迭代 3 次 |
| 参数 | ROS param | ROS param + **yaml 外置** |
| 跟踪 | 贪心 + 指数平滑（无确认） | 贪心 + 指数平滑 + **连续命中确认**（`min_hits_to_publish`） |

> 无法区分"管子"和"宽度相近的平面窄条"的问题，靠新增的**弧长覆盖率 + 圆拟合残差**两道校验解决：管子能看到成片的圆弧，桌边/栏杆只能看到一条近乎平面的窄带。

## 目录

```
pipe_detection2/
├── CMakeLists.txt
├── package.xml
├── config/pipe_params.yaml          所有可调参数
├── launch/pipe_detection2.launch    一键启动（驱动 + 节点 + rviz）
├── rviz/pipe_detection2.rviz
└── src/pipe_cylinder_node.cpp       全部逻辑
```

## 一、编译

```bash
# 1. 放进工作空间
cp -r pipe_detection2 ~/catkin_ws/src/

# 2. 确认驱动也在同一个工作空间里
ls ~/catkin_ws/src          # 应该同时看到 livox_ros_driver2 和 pipe_detection2

# 3. 编译
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

依赖（Ubuntu 20.04 + ROS Noetic）：

```bash
sudo apt install -y ros-noetic-ros-base ros-noetic-pcl-ros ros-noetic-rviz ros-noetic-pcl-conversions
```

## 二、运行

### 接实时雷达

```bash
roslaunch pipe_detection2 pipe_detection2.launch
```

### 回放录制好的 bag（推荐先用这个验证）

```bash
# 终端 1
roslaunch pipe_detection2 pipe_detection2.launch start_lidar:=false

# 终端 2（-r 0.5 放慢一半，便于观察；用了 /clock 时记得先 set_use_sim_time）
rosbag play -r 0.5 ~/livox-notes/pipe_2m.bag
```

### 只想看数据不跑检测

```bash
roslaunch pipe_detection2 pipe_detection2.launch start_lidar:=true use_rviz:=false
rostopic hz /livox/lidar
```

## 三、输出话题

| Topic | 类型 | 内容 |
| --- | --- | --- |
| `/pipe_detector2/accumulated` | PointCloud2 | 累积后的点云（检测的输入） |
| `/pipe_detector2/no_planes` | PointCloud2 | 去掉水平面后、实际送进聚类的点云 |
| `/pipe_detector2/cylinder_points` | PointCloud2 | 被判定为圆柱面的点（红色） |
| `/pipe_detector2/markers` | MarkerArray | 轴线 + 两端圆环 + 文字标注（`IDn D=xxmm L=x.xxm`） |
| `/pipe_detector2/poses` | PoseArray | 每个目标的中心+朝向 |
| `/pipe_detector2/ids` / `radii` / `lengths` / `status` | 数组 | ID / 半径(m) / 长度(m) / 本帧是否有实测(1/0) |
| `/pipe_detector2/detected` / `count` | Bool / Int32 | 是否检出 / 输出了几个目标 |

`status = 0` 表示该目标本帧只有预测、没有实测（被遮挡），做引导决策时可以过滤掉。

## 四、调参顺序（检不出或误检时按这个顺序动）

1. **`accumulate_frames`**：细管检不出，先加帧数（30 → 60 → 100）。这是最有效的一招。
2. **`voxel_leaf` / `accumulate_voxel`**：管子越细越小（5 mm → 3 mm），别为了提速调大。
3. **`cluster_tolerance`**：出现"内点率过低"说明管子和背景粘在同一簇，调小到 0.02。
4. **`remove_planes` / `max_planes`**：地面、桌面残留干扰时加 1。
5. **`radius_min/radius_max`**：先用卷尺量到的真实外径放宽一点，别卡太死。
6. **`min_coverage_deg`**：误检多（栏杆、桌边）就调到 90；漏检多就降到 45。
7. **`max_rms`**：保温层、软质表面会抬高残差，可放宽到 0.02。
8. **`enforce_horizontal_axis` / `max_axis_tilt_deg`**：管子不水平时关掉或放宽。

日志里每个簇都会打印一行：

```
cluster=412 inliers=386 ratio=0.94 radius=25.4 mm len=1.24 m coverage=178 deg rms=2.9 mm -> ACCEPT
```

`reject` 时对照上面 8 条就能知道是哪个判据卡住了。

## 五、已知限制（下一步要做的）

1. **累积假设场景静止**。传感器一动，累积点云会糊。上移动平台前必须接 FAST-LIO2 之类的里程计，把点云变换到世界坐标系再去畸变。
2. **输出在雷达坐标系**，没有 TF 变换到世界系。
3. **跟踪是贪心匹配**，不是匈牙利算法；管子密集平行排列时可能串 ID。
4. 只输出轴线与半径，**还没有接头/法兰/拓扑**。
5. 单帧点云未做运动去畸变（静态场景下无影响）。
