# CHANGELOG — LyonCity_V2

格式：时间 (+0800) · 改动 · 文件。只记录 V2 开发（V1 的历史见 `STATUS.md` 阶段 0–9）。

## 2026-12-22 21:40 – 22:10 · UI 实测与修复

- 图层面板误显示为四个空列（`dockTabs` 键被误改名）→ 恢复 · `web_v2/js/app.js`
- `#app` 上的折叠 class 从不生效（Vue 挂载点写法问题）→ 新增 `#root` 作为挂载点 · `web_v2/index.html`、`web_v2/js/app.js`、`web_v2/css/app.css`（左侧导航加宽到 76 px，文字不换行）
- 模板用到的 `pct / srcLabel / durText / levelName / showVal / statusName` 未暴露 → 补上；`layersOf / compareValue` 不能是 computed → 改为普通函数 · `web_v2/js/app.js`
- 构造顺序错误导致 `trajObj` 被置空，回放一启动即抛异常 → 调整 · `web_v2/js/app.js`
- 时间轴拖动：按任务总帧数估算，并通过 `after=` 真正从中间开始回放 · `web_v2/js/app.js`
- 气体切片热力图 2,200 样本时阻塞 10.7 s → 非响应式数组 + 降到 ≤400 点 · `web_v2/js/app.js`
- 渲染改为“有变化才渲染”（跟随 / 第一人称仅在数据流动时连续渲染）；检测到 SwiftShader 时像素比 = 1 · `web_v2/js/app.js`
- 回放历史时把数据重复写回数据库并触发 `database is locked` → 回放状态 `persist=False`，单帧异常不再中断整条流 · `ground_station/hub.py`、`ground_station/server.py`
- SQLite 增加 `busy_timeout=8000` · `ground_station/store.py`
- 回放按时间戳合并气体 / 泄漏 / 缺陷 / 事件记录（`_stored_json_stream`） · `ground_station/server.py`
- 新增 `/docs` 静态挂载 · `ground_station/server.py`
- PDF 接口 500：`report` 模块未 import → 补上 · `ground_station/server.py`
- 新增 UI 测试套件 31 项 · `tests_v2/test_web_ui_v2.py`；`Checks.check` 现在逐条打印 · `tests_v2/common.py`
- `screenshot()` 增加 `timeout` 参数（默认 90 s） · `tests/cdp.py`（V1 文件，行为向后兼容）
- 新增 `AI_HANDOVER.md`、本文件、`NEXT.md`；`STATUS.md` 增加 V2 段

## 2026-12-22 20:10 – 21:40 · P0 / P1 后端与前端初版

- 审计对比报告 · `reports/ground_station_comparison.md`
- 协议 v1 · `ground_station/protocol.py`；文档 · `docs/CODEX_INTEGRATION.md`、`WEBSOCKET_PROTOCOL.md`、`COORDINATE_SYSTEM.md`、`ROS_BRIDGE_CONTRACT.md`、`INTEGRATION_PROTOCOL.md`、`API_REFERENCE.md`
- 重建 · `ground_station/reconstruction.py`；任务库 · `ground_station/store.py`；数据中枢 · `ground_station/hub.py`；服务器 · `ground_station/server.py`；历史导入 · `ground_station/legacy_import.py`；报告 · `ground_station/report.py`
- 示例客户端 · `examples/_client.py`、`send_telemetry.py`、`send_pointcloud.py`、`send_rgbd.py`、`send_gas_data.py`、`replay_mission.py`
- 接口 / WebSocket 测试 48 项 · `tests_v2/test_api_ws.py`、`tests_v2/common.py`、`tests_v2/selfcheck_recon.py`
- V2 前端初版 · `web_v2/index.html`、`web_v2/js/app.js`、`web_v2/css/app.css`
- 历史数据导入 · `data/v2/missions.sqlite3`、`configs/v2_frames.json`
