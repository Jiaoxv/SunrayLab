# NEXT — LyonCity_V2 待办（按顺序执行）

每完成一项，在 `STATUS.md` 打勾、在 `CHANGELOG.md` 记一笔。详细背景见 `AI_HANDOVER.md`。

- [ ] 1. 验证报告 PDF：生成 `reports/sample_inspection_report.pdf`，PDF 检查加入 `tests_v2/test_api_ws.py`
- [ ] 2. UI 测试补齐：离线重建 / 生成表面 / 加载表面 / 导出（PLY、PCD、GLB、OBJ、CSV、JSON）/ 测量工具
- [ ] 3. 图层可用性随任务数据动态更新（“实时点云 / 表面重建”复选框不再被禁用）
- [ ] 4. Blender 城市精细化：`blender/build_city_v2.py` → `City_v2.blend`、`City_v2.glb`、`collision_candidates.json`、`geometry_changes.md`，三档模型；后台重开验证并留截图
- [ ] 5. 真值在评估模式下的对比视图（估计泄漏位置 vs 仿真真值），巡检模式下不可见
- [ ] 6. 一键入口（V2）：`Start_GroundStation.cmd`（支持 `--lan`）、`Start_Demo.cmd`、`Start_Replay.cmd`、`Run_Tests.cmd`、`Export_Report.cmd`；CMD = GBK + CRLF，PS1 = UTF-8 BOM
- [ ] 7. `tests_v2/run_all.py` 汇总；重跑旧版 `tests/run_all.py`（应为 169/169）；输出 `TEST_REPORT_V2.md`、`reports/test_summary_v2.json`
- [ ] 8. 报告：`PERFORMANCE_REPORT.md`、`INTEGRATION_REPORT.md`、`RECONSTRUCTION_REPORT.md`、`UI_REVIEW.md`（用实测数据）
- [ ] 9. 打包到 `..\outputs\LyonCity_V2\`（含 `DELIVERABLES_MANIFEST.json` 校验），在交付副本里复跑测试
- [ ] 10. 收尾：更新 `STATUS.md`、`CHANGELOG.md`、`AI_HANDOVER.md`、`README.md`
