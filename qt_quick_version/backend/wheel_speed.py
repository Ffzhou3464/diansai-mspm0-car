"""将板端的输出轴 RPM 换算为上位机显示的轮缘线速度。"""

import math
from decimal import Decimal, ROUND_HALF_UP

WHEEL_DIAMETER_MM = 65
# 13 PPR 编码器 × 34:1 减速比 × A/B 相四倍频 = 1768 counts/rev
DEFAULT_ENCODER_CPR = 1768
CM_S_PER_RPM = math.pi * WHEEL_DIAMETER_MM / 600
CM_S_PER_CENTI_RPM = Decimal(str(CM_S_PER_RPM)) / 100


def rpm_to_cm_s(rpm: float) -> float:
    return rpm * CM_S_PER_RPM


def cm_s_to_centi_rpm(text: str, minimum: int, maximum: int) -> int:
    """按板端 0.01 RPM 的分辨率取最近值，再检查实际下发值的范围。"""
    speed = Decimal(text)
    if not speed.is_finite():
        raise ValueError("速度必须是有限数值")
    value = (speed / CM_S_PER_CENTI_RPM).to_integral_value(rounding=ROUND_HALF_UP)
    if not minimum <= value <= maximum:
        raise ValueError("速度超出板端范围")
    return int(value)
