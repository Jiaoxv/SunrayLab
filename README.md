# Sunray-150 管网巡检仿真工程

实验日期为 2026 年 12 月 19 日。目录名 trial-SJmvN3qj 和 resume-5HTClCTM 分别指向巡检、厂商插件两次不同的运行。使用独立 ROS 主机，不接入真机。

## 从哪里看

1. 在浏览器本地打开工程包根目录的巡检双场景回放.html。选择临时加柱场景，查看仿真第 9 秒发现新柱并重规划，再查看第 18.5 秒进入回访。回放每四个点取一个显示，原始筛选点云在 NPZ 内。
2. 在 SunrayLab 目录使用 Python 3.8 或更高版本运行下面三条命令，无需 ROS 或第三方库。

       python audit_run.py
       python audit_rig.py
       python test_archive.py

3. audit_run.py 从世界模型、50 Hz 轨迹、事件、点云归档、C++ 轨迹记录和估计文件复查两个场景。ROS 时间从 1 秒起算，转换为整数纳秒时允许相差 1 纳秒。第四个柱体只从第 9 秒起计入净距。audit_rig.py 独立核对静态机位输出，并分类第一帧点云。test_archive.py 在临时目录中做 8 项回归检查，包括故意引入碰撞、丢帧、漏规划和额外气源，不改动原始数据。

## 分工和接口

| 文件 | 负责内容 | 数据约定 |
| --- | --- | --- |
| core/sensor.cc | Gazebo 物理、水平和下视射线 | 固定仿真步长 0.004 秒，Unix 域套接字仅在本次运行目录内 |
| core/mission.py | 采样、发布、等待、回访任务 | map 坐标，米和秒，水平 10 Hz，下视 2.5 Hz |
| core/lidar/pipe_detection2 | C++ 点云圆柱拟合、跟踪 | /lab/scans 输入 PointCloud2，/pipe_detector2/count 返回处理回执 |
| core/planner.py | 局部绕障、回访顺序 | 输入水平回波和已知管线顶点，输出仿真期望速度 |
| core/bridge.py | 识别有观测支持的管段 | tracks.csv 的 observed 为 1，半径、高度、方向和位置通过检查 |
| core/gas.py | 模拟响应和原定位算法 | 合成无量纲浓度，沿管线弧长计量，匹配阈值 0.25 米 |
| core/joint_fit.py | 离线联合定位候选算法 | 不改变存档任务的目标和统计结果 |

管道、柱体、风场和合成源参数见 core/config/scene.json。管线已知，点云用于筛选有支持的管段。初巡时不使用泄漏点真值做目标。真值用于模拟传感器和事后评分。两个场景共用初始随机种子。可见图中换目标和发现障碍都会触发规划，不能把总规划数当作避障次数。

## 复跑简化仿真

当前机器已配置 WSL 2 的 Ubuntu-20.04、ROS Noetic、Gazebo 11、PCL、g++ 和 Python 环境。直接运行 Run.cmd。脚本复制源码到 ~/sunray-lab/trial-随机后缀，结果写入 results 下同名目录。查看 status.txt 的两个退出码和 DONE 0。请按次序运行，避免两个任务同时使用相同的 ROS 和 Gazebo 端口。

新电脑需要先阅读同级 Sunray20/README.md，使用 Sunray20/START.cmd 完成基础环境和旧基准测试。Run.cmd 会从 ~/sunray-sim-runs/run-*/env/bin/python 查找含 NumPy、SciPy 的环境。Windows 入口默认 Linux 用户 jiao，换机后按实际用户调整，包内不含密码。安装步骤需要软件源可达，未做另一次全新系统安装。

在 SunrayLab 下将下面命令中的批次名换为所需目录。重建回放需要 NumPy。

    python audit_run.py results/trial-SJmvN3qj
    python replay.py results/trial-SJmvN3qj replay.html

physics.csv 记录位置与速度，measurements.csv 记录采样与阶段，commands.csv 记录每一步目标，events.json 记录观测、规划、到达。rays.csv 和 scan_samples.npz 分别保存射线计数与筛选后的下视云。first_fit.json、final_fit.json 与 summary.json 用于比较两次估计。实际轨迹在 Gazebo 中产生，简化的球形机体不表示旋翼包络。

## 离线对照

在 Windows 的 Python 环境运行，需 NumPy 和 SciPy，实际版本写在每个 gas_replay*.json 中。四条命令覆盖两个数据集和两种算法。会重写对应的统计文件，保留原始 CSV 和物理运行记录。

    python robustness.py
    python robustness.py --joint
    python robustness.py --holdout
    python robustness.py --joint --holdout

每套有 2 条轨迹 × 3 种工况 × 20 个种子。每个输入对两种算法各运行一次。开发组固定两个位置区间，留出组改用全线随机位置和 1 至 3 个源，两组另设无源测试。活动源强在 1.05 到 1.75 之间。只截取 phase=0 的初巡部分，复用同一条轨迹上的传感器位置。两组均未变化管线形状和扩散模型，不能外推至真实泄漏检测。

## 云纵组件

- 主工程 https://github.com/YunDrone-Team/Sunray 与 https://gitee.com/yundrone_sunray2023/Sunray ，提交 c23c2cc5572f5a32dfbfd809621391117c54713a
- 仿真 https://gitee.com/yundrone_sunray2023/simulation ，提交 26ed04aa35b47db638f34c60b15c68cc42e1b76d
- PX4 https://gitee.com/yundrone_sunray2023/sunray_px4 ，提交 3c0f1446ec13fa199dcbfc5cf4bd6c24176806df
- 厂商版本说明 https://wiki.yundrone.cn/docs/PX4-fang-zhen-bian-yi-yu-pei-zhi

厂商仓库位于 WSL 的 ~/sunray-lab 下。包内保留本项目代码、配置哈希、实验结果，不捆绑厂商源码。Prepare.cmd 浅克隆默认分支，后续上游更新可能不同，需核对上述提交。Build.cmd 用于初始化依赖、工作空间和构建环境，全量目标会受无关示例影响。Verify.cmd 先生成 C++ 和 Python 消息再单独构建所需目标。Resume.cmd 用于本批特定的中断检出修复和固定机位验证。各入口的日志写入 inspect 的独立子目录，编译过关与仿真过关分别判断。

固定机位在仿真中保留机体基座和厂商雷达插件，使用已知位姿和 ROS 话题重映射。运行结果在 inspect/resume-5HTClCTM。rig.json 保存每帧有效点数和 B 样条控制点，ray_hits.json 保存首帧经距离筛选并转换到世界坐标后的点。日志中先出现 10 次 plan_success=0，随后 plan_success=1 和 refine_success=1，状态切到 EXEC_TRAJ。测试只检查有无可用输出，未证明每次尝试均成功。控制点不能当作实际飞行轨迹。插件加载时输出过 cannot convert str 提示，之后仍读入 800000 条模式数据并发布点云，提示原因尚未确认。

首帧 103 个点中，81 个靠近第一根柱，22 个靠近第二根柱，均未进入管道筛选高度带。固定机位测试不能证明水平安装的 MID-360 能观测下方管道。下一项验证应统计不同俯角和高度下的多帧管道点数与拟合连续性，并重新标定坐标变换。现有巡检使用独立下视射线。

SITL.cmd 面向上述已初始化的专用 PX4 工作区，使用本地开发标签和原版版本校验，不推送任何 Git 引用。若浅克隆的 NuttX 无标签，只在 POSIX 仿真构建期间省略该系统元数据，正常退出时复原。它启动无相机通道的仿真机体，读取模拟时钟、点云、机体位置与飞控遥测，不发布起飞或解锁指令。PX4_BUILD_OK 仅代表二进制与插件都已生成，SUNRAY_SITL_TELEMETRY_PASS 才代表被动连接检查通过。两者均不能代替飞行任务验证。

## 连接检查与视角试验

批次 sitl-eQ9pCmVP 成功生成飞控和 MAVLink 仿真插件，binaries.txt 记录 SHA-256。该批次成功生成的二进制位于 WSL，工程包不带二进制文件。首次启动的 TCP 本机地址绑定失败，status.txt 记录 SITL_EXIT=3。PX4 的本地开发标签为 v1.15.2-0.0.1-dev，仅表示本工作区的仿真构建。第一次尝试的旧标签 v0.0.0-lab 未推送。未修改厂商远端仓库。

已有构建时使用 Connect.cmd，无需从头编译。它会检查本地编译插件的地址转换代码，对 TCP 绑定参数做相应字节序处理，并检查 /proc/net/tcp 的 127.0.0.1 监听记录。只有确认本机监听后才启动 PX4。独立 Gazebo 实例分别检验机体与固定机位，对机体不发任何控制命令。连接记录写入 inspect/connect-随机后缀。完成后使用 python audit_connection.py 检查。需要同时核查 vehicle.status、tilt.status 以及读数，进程退出不代表巡检完成。

tilt.py 使用相同的插件和相同安装中心，将传感器相对水平依次绕 Y 轴转 0、45、90 度。三组固定测试仅保留传感器，不建模支架遮挡。按已知刚体变换把点投影到世界坐标，保留距离 0.4 至 8 米的点。统计离地 1 至 14 厘米且距理想管体表面小于 6 毫米的点。该统计依赖场景真值和理想外参，不能替代 PCL 识别、连续跟踪或机体运动测试。角度仅用于仿真对照。

## GitHub source snapshot / 仓库说明

这是团队燃气管网巡检项目的源码快照。仿真使用 PX4 SITL；结果不代表真机或真实燃气传感器验证。
- 运行和依赖说明见 SITL_GUIDE.md、residential/README.md 及 docs/Cloud-Guide.md。
- 第三方来源与许可见 residential/NOTICE.md。第三方资产、生成的场景和三维模型、历史日志与飞行数据未随此快照上传。需要这些输入的场景须按照项目文档另外准备原始资源；此仓库不是完整的即开即跑环境。
