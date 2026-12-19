"""下位机状态面板。

展示 McuState 中的全部字段:
- 在线状态
- 运动状态 (MotionSensing): 左右编码器速度、IMU 加速度与角速度
- 运行状态 (OperatingStatus): 电量、循迹、运行状态、外设状态位、目标速度
"""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QProgressBar, QVBoxLayout, QWidget)

from mcu_msgs.msg import OperatingStatus

# 外设状态位常量 -> 显示名称, 顺序与协议位定义一致
_PERIPH_BITS = (
    (OperatingStatus.PERIPH_IMU, 'IMU'),
    (OperatingStatus.PERIPH_COMM0, 'USB串口'),
    (OperatingStatus.PERIPH_COMM1, '右侧串口'),
    (OperatingStatus.PERIPH_COMM_SPP, '左侧串口'),
    (OperatingStatus.PERIPH_MOTOR_LEFT, '左电机'),
    (OperatingStatus.PERIPH_MOTOR_RIGHT, '右电机'),
    (OperatingStatus.PERIPH_EEPROM, 'EEPROM'),
)

_ONLINE_STYLE = 'color: #1b8a1b; font-weight: bold;'
_OFFLINE_STYLE = 'color: #c62828; font-weight: bold;'


class StatusPanel(QWidget):
    """下位机状态展示控件, update_state() 接收最新的 McuState 消息。"""

    def __init__(self, parent=None):
        super().__init__(parent)

        # 在线状态
        self._online_label = QLabel('离线')
        self._online_label.setStyleSheet(_OFFLINE_STYLE)

        # 运动状态字段
        self._motion_labels = {}
        motion_box = QGroupBox('运动状态')
        motion_grid = QGridLayout(motion_box)
        motion_rows = (
            ('encoder_left_velocity', '左轮速度 (m/s)'),
            ('encoder_right_velocity', '右轮速度 (m/s)'),
            ('imu_accel_x', '加速度 X (m/s²)'),
            ('imu_accel_y', '加速度 Y (m/s²)'),
            ('imu_accel_z', '加速度 Z (m/s²)'),
            ('imu_gyro_x', '角速度 X (rad/s)'),
            ('imu_gyro_y', '角速度 Y (rad/s)'),
            ('imu_gyro_z', '角速度 Z (rad/s)'),
        )
        for row, (field, title) in enumerate(motion_rows):
            motion_grid.addWidget(QLabel(title), row, 0)
            value = QLabel('--')
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setMinimumWidth(90)
            motion_grid.addWidget(value, row, 1)
            self._motion_labels[field] = value

        # 运行状态字段
        self._battery_bar = QProgressBar()
        self._battery_bar.setRange(0, 100)
        self._battery_bar.setValue(0)
        self._battery_bar.setTextVisible(True)
        self._battery_bar.setFormat('%v %')

        self._status_labels = {}
        status_box = QGroupBox('运行状态')
        status_grid = QGridLayout(status_box)
        status_rows = (
            ('track_status', '循迹状态'),
            ('running_status', '运行状态'),
            ('target_linear_velocity', '目标线速度 (m/s)'),
            ('target_angular_velocity', '目标角速度 (rad/s)'),
        )
        row = 0
        status_grid.addWidget(QLabel('电池电量'), row, 0)
        status_grid.addWidget(self._battery_bar, row, 1)
        row += 1
        for field, title in status_rows:
            status_grid.addWidget(QLabel(title), row, 0)
            value = QLabel('--')
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            status_grid.addWidget(value, row, 1)
            self._status_labels[field] = value
            row += 1

        # 外设状态位
        status_grid.addWidget(QLabel('外设状态'), row, 0)
        periph_layout = QVBoxLayout()
        self._periph_labels = {}
        for bit, name in _PERIPH_BITS:
            item = QLabel(f'{name}: --')
            periph_layout.addWidget(item)
            self._periph_labels[bit] = (name, item)
        periph_widget = QWidget()
        periph_widget.setLayout(periph_layout)
        status_grid.addWidget(periph_widget, row, 1)

        top_row = QHBoxLayout()
        top_row.addWidget(QLabel('下位机在线状态:'))
        top_row.addWidget(self._online_label)
        top_row.addStretch(1)

        body = QHBoxLayout()
        body.addWidget(motion_box, 1)
        body.addWidget(status_box, 1)

        layout = QVBoxLayout(self)
        layout.addLayout(top_row)
        layout.addLayout(body)

        self._offline()

    def update_state(self, msg):
        """用最新的 McuState 刷新界面。"""
        if not msg.online:
            self._offline()
            return

        self._online_label.setText('在线')
        self._online_label.setStyleSheet(_ONLINE_STYLE)

        motion = msg.motion
        for field, label in self._motion_labels.items():
            label.setText(f'{getattr(motion, field):+.4f}')

        status = msg.status
        self._battery_bar.setValue(int(round(status.battery_level)))
        for field, label in self._status_labels.items():
            value = getattr(status, field)
            if isinstance(value, float):
                label.setText(f'{value:+.4f}')
            else:
                label.setText(str(value))

        for bit, (name, label) in self._periph_labels.items():
            ok = (status.periph_status & bit) != 0
            label.setText(f'{name}: {"正常" if ok else "异常"}')
            label.setStyleSheet('color: #1b8a1b;' if ok
                                else 'color: #c62828;')

    def _offline(self):
        """离线时所有字段显示 --。"""
        self._online_label.setText('离线')
        self._online_label.setStyleSheet(_OFFLINE_STYLE)
        for label in self._motion_labels.values():
            label.setText('--')
        for label in self._status_labels.values():
            label.setText('--')
        self._battery_bar.setValue(0)
        for name, label in self._periph_labels.values():
            label.setText(f'{name}: --')
            label.setStyleSheet('')
