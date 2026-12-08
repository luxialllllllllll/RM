Thymio Escape Room — 项目文件说明

实车启动（连接机器人，会驱动电机）
  python thymio_game.py

运行必需模块
  robot.py                 电机、传感器、靠墙减速及转向保护
  navigation.py            路径执行、位置和方向估计
  camara.py                摄像头采集、二维码识别
  maze.py / regions.py     地图、二维码坐标和解锁区域
  fog_map.py               已知地图与已走路线
  exploration.py          探索目标选择
  path_planner.py          A* 路径规划
  clues.py / puzzle.py     二维码提示与机关流程
  ui.py / ui_process.py    界面绘制及独立显示进程（两者都需要）

辅助工具
  calibration.py          实车运动参数校准，会驱动电机
  keyboard_control.py     键盘手动驾驶，会驱动电机
  teste_map.py            单独查看完整设计地图，不连接机器人
  generate_qr.py          重新生成当前地图的 13 个简化二维码 PNG
                         不会重新生成打印 PDF

无硬件检查
  python -X utf8 test_motion_control.py
  python -X utf8 test_ui_process.py
  python -X utf8 test_navigation_flow.py
  test_simulation.py      模拟运行工具；其结果不能替代实车校准

二维码与打印
  新布局：机关区向左扩一列；QR13/14/16/17 和箱子定位点左移一格。
  新增 QR19：(16,5)，在 QR16 左侧一格，朝南读取；拿钥匙后读 QR19，再找 QR15。
  qrcodes/print_QR19_3x3cm.html    新 QR19 的 3×3 厘米打印页，按 100% 打印。
  现有 PDF 未包含新增 QR19；旧编号二维码只含 ID，可继续使用，不必重印。
  qrcodes/                当前二维码图片、浏览器打印页及历史文档
  output/pdf/qr_codes_3x3cm.pdf    3×3 厘米打印版（含白边）
  output/pdf/qr_codes_5x5cm.pdf    5×5 厘米打印版（含白边）
  PDF 打印时选择 A4、100%／实际大小。
  qrcodes 中原有 PDF、Word 是历史资料；当前打印优先用 output/pdf。

自动生成的内容
  qr_diagnostics/         实车扫码证据，排查 QR5 等问题时仍有用
  __pycache__/            Python 缓存，可删除，运行时会再生成
  tmp/                    临时预览，可删除
  qrcodes/backup_*/       原始二维码备份，保留以便核对旧贴码

本次清理
  移除未被引用的 legacy_thymio_game.py。
  移除不适配当前地图的 test_core.py（旧 28 行地图及旧模拟器接口）。
  移除当前地图不支持的 QR9、QR10、QR11、QR12 图片。
  移除与 QR13.png 内容完全相同的 QR13_simple.png。
  清理 Python 缓存和 PDF 临时预览。
  保留实车诊断记录、原始备份、已有 PDF/Word 和当前专项检查。
