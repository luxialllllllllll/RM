Versão de integração parcial / 部分整合版本
python -m pip install pygame opencv-python numpy tdmclient qrcode pillow
python test_core.py : 核心算法测试，无需机器人
python test_simulation.py : 原有地图探索模拟（未整合物理谜题）
python teste_map.py : 完整地图
python generate_qr.py : 生成新二维码
python thymio_game.py : 实体诊断，电机保持停止
keyboard_control.py : 原手动控制
地图矩阵及固定二维码坐标不变。停车位置是暂定估计，需实际校准。
线索由本地表解释，二维码也包含文本。推箱子状态机仅逻辑测试；实体绕行、对准、推动验证、通道宽度约束尚未实现。旧主程序仅作参考，不建议运行。
