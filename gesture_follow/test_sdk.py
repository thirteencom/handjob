import time
from aero_open_sdk.aero_hand import AeroHand

hand = AeroHand(port="COM10")     # 用设备管理器里实际的 COM 口

print("当前位置:", hand.get_actuations())

while True:
    hand.set_joint_positions([0.0] * 16)   # 全部关节回起始位置
    time.sleep(2)
    hand.set_joint_positions([1.0] * 16)   # 全部关节到最大位置
    time.sleep(2)