# 单架次连续飞行 · Sunray-150 SITL

在已配置的 WSL 仿真环境中，进入 residential/station，执行 bash single.sh 或在 Windows 双击 SingleLoop.cmd。运行时保留原始数据，结束后在新建的 results/fleet-*/loop 内查看 Station.html 和 Report.html。依赖沿用 README.md。仅供本机仿真，不要连接真机。

已验证的记录为 fleet-4hpeMYkE。一次起飞后沿西墙向北，到西北角后右转，沿北侧向东，到东北角后再次右转，沿东墙向南。随后原路返回，全程四次转向，最终落在起飞点附近。低空巡检，未绕南墙。

## 结果与限制

- PX4 记录一次解锁、一次落地解除武装。记录段 370.8 仿真秒，873 个关键帧。Gazebo 参考轨迹采样累加约 142.24 米，含悬停波动与起降修正。
- 在线三维定位 RMSE 26.14 厘米，P95 38.41 厘米，峰值 49.88 厘米。落点水平偏差 6.78 厘米。西墙扫描起点至返航下降点之间最低参考高度约 0.886 米。独立真值只用于飞后核验。
- 首轮北侧返程时高度修正被长距离水平目标压缩，降到近地面后人工终止仿真。第二轮将三个方向的步长分别限幅，增加非降落阶段的低高度中止条件，并调整水平速度上限和到点容差。成功记录为修正后的单次测试，未验证重复成功率。
- loop_task.py 使用预设走廊、航向和转弯点，依据前期场景试验选择。未加载设计管网坐标或仿真真值，也未验证自主寻找转角。该模式不启用 EGO，前向深度保护不覆盖侧向障碍。未进行动态避障或真实安全验证。
- loop_slam.py 通过 IMU、速度预测、激光地面、深度墙面和局部点云配准连续估计位姿，接近起点时再与早期局部地图匹配。依赖近似平地及正交立面。未进行逐点去畸变或全局图优化。
- loop_export.py 以橙黄色外观和多帧深度估计低空管线候选，展示半径为示意值。上层立管、入墙支管、燃气浓度采样和回访尚未纳入本架次。不能沿用上一阶段三架次的覆盖数据。score.json 中传统单墙检测字段只用于内部对照，以 audit-loop.json 的连续性判据和 Report.html 为准。
- 可从 station 目录执行 bash station.sh test，再执行已有虚拟环境的 python -m unittest test_loop。重新导出使用已配置 FastAPI、SciPy 和系统 OpenCV 的 Python 运行 loop_finish.py results/fleet-4hpeMYkE continuous 和 loop_report.py results/fleet-4hpeMYkE continuous。运行 blender -b --python-exit-code 1 -P twin.py -- continuous 可生成 Blender 工程。
