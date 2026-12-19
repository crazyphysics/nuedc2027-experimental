"""在线参数滑块 (与 keyboard_teleop 保持一致)。

每个轴 × (最大速度 / 加速度 / 减速度) 各一组, 用 Qt 自带滑块调整。
要显示哪些轴由 axes 决定 (二轮底盘为前后 + 偏航两轴)。
键名与 common.py 里的常量名一致, 每次变化发出 values_changed,
由装配层负责下发给遥控层并写回 common.py。
"""

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QSlider)

_AXES = (
    ('LINEAR', '前后'),
    ('LATERAL', '左右'),
    ('ANGULAR', '偏航'),
)

_PARAMS = (
    ('SPEED', '最大速度'),
    ('ACCEL', '加速度'),
    ('DECEL', '减速度'),
)

# 滑块范围: 线速度 2 m/s、角速度 5 rad/s、加速度/减速度 5~10 单位/s² (0 表示关闭斜坡)。
_RANGES = {
    'LINEAR_SPEED': (0.0, 2.0, 0.1),
    'LATERAL_SPEED': (0.0, 2.0, 0.1),
    'ANGULAR_SPEED': (0.0, 5.0, 0.1),
    'ANGULAR_ACCEL': (0.0, 10.0, 0.1),
    'ANGULAR_DECEL': (0.0, 10.0, 0.1),
}
_DEFAULT_RANGE = (0.0, 5.0, 0.05)


class ParameterSliders(QGroupBox):
    """参数滑块面板。values 为 {常量名: 当前值}。"""

    values_changed = pyqtSignal(dict)

    def __init__(self, values, axes=None, parent=None):
        super().__init__('在线参数（改动写入 common.py）', parent)

        self._axes = _AXES if axes is None else tuple(axes)
        self._values = dict(values)
        self._sliders = {}
        self._value_labels = {}

        grid = QGridLayout(self)
        for column, (_, axis_label) in enumerate(self._axes, start=1):
            grid.addWidget(QLabel(axis_label), 0, column)

        for row, (param, param_label) in enumerate(_PARAMS, start=1):
            grid.addWidget(QLabel(param_label), row, 0)
            for column, (axis, _) in enumerate(self._axes, start=1):
                name = f'{axis}_{param}'
                grid.addLayout(self._build_slider(name), row, column)

    def _build_slider(self, name):
        minimum, maximum, step = _RANGES.get(name, _DEFAULT_RANGE)
        last = int(round((maximum - minimum) / step))

        slider = QSlider(Qt.Horizontal)
        slider.setRange(0, last)
        position = int(round((self._values[name] - minimum) / step))
        slider.setValue(min(max(position, 0), last))
        # 不接受焦点: 调完滑块后键盘仍然归主窗口, 遥控不中断。
        slider.setFocusPolicy(Qt.NoFocus)
        slider.valueChanged.connect(
            lambda position, name=name: self._on_slider_moved(name, position))

        label = QLabel(f'{self._values[name]:.2f}')
        label.setMinimumWidth(42)

        self._sliders[name] = (minimum, step)
        self._value_labels[name] = label

        layout = QHBoxLayout()
        layout.addWidget(slider)
        layout.addWidget(label)
        return layout

    def _on_slider_moved(self, name, position):
        minimum, step = self._sliders[name]
        value = round(minimum + position * step, 3)
        self._values[name] = value
        self._value_labels[name].setText(f'{value:.2f}')
        self.values_changed.emit(dict(self._values))
