"""默认参数值。

界面滑块通过 save() 把值写回本文件，因此这里同时充当「启动默认值」和
「上次调好的值」，不需要额外的 JSON 配置文件。
"""

import re

CMD_VEL_TOPIC = '/cmd_vel'
MCU_STATE_TOPIC = '/mcu_state'
LINEAR_SPEED = 0.3      # 前后最大速度 m/s
LATERAL_SPEED = 1.1     # 左右最大速度 m/s (二轮未使用, 保留与滑块表一致)
ANGULAR_SPEED = 3.0     # 偏航最大角速度 rad/s
LINEAR_ACCEL = 0.7      # 前后加速度 m/s²
LINEAR_DECEL = 1.4      # 前后减速度 m/s²
LATERAL_ACCEL = 1.2     # 左右加速度 m/s²
LATERAL_DECEL = 2.6     # 左右减速度 m/s²
ANGULAR_ACCEL = 5.0     # 偏航角加速度 rad/s²
ANGULAR_DECEL = 10.0    # 偏航角减速度 rad/s²
PUBLISH_RATE = 50.0     # 速度指令频率 Hz

# 界面滑块能调的参数, 顺序与 ui/parameter_sliders.py 的布局一致。
PARAMETER_NAMES = (
    'LINEAR_SPEED',
    'LINEAR_ACCEL',
    'LINEAR_DECEL',
    'LATERAL_SPEED',
    'LATERAL_ACCEL',
    'LATERAL_DECEL',
    'ANGULAR_SPEED',
    'ANGULAR_ACCEL',
    'ANGULAR_DECEL',
)

_CONSTANT_LINE = re.compile(r'^(\s*[A-Z_]+\s*=\s*)(-?\d+(?:\.\d+)?)(.*)$')


def _format(value):
    """输出 0.4 / 1.0 / 0.05 这种带至少一位小数的写法。"""
    text = f'{value:.2f}'.rstrip('0')
    return text + '0' if text.endswith('.') else text


def save(values):
    """把参数写回本文件的常量定义, 并同步当前进程内的值。

    写回后下次启动生效; 当前运行中的遥控参数由调用方另行下发。
    """
    for name, value in values.items():
        globals()[name] = value

    with open(__file__, encoding='utf-8') as file:
        lines = file.readlines()

    def replace(match):
        name = match.group(1).split('=')[0].strip()
        if name not in values:
            return match.group(0)
        return f'{match.group(1)}{_format(values[name])}{match.group(3)}'

    with open(__file__, 'w', encoding='utf-8') as file:
        file.writelines(_CONSTANT_LINE.sub(replace, line) for line in lines)
