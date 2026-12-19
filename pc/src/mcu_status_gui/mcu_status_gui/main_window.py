"""主窗口 / 装配层。

上半部分展示下位机状态, 下半部分为与 keyboard_teleop 一致的运动参数滑块,
中间提供「启用速度控制」开关: 仅启用时键盘按键才发布 /cmd_vel。
"""

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtWidgets import (QHBoxLayout, QLabel, QMainWindow,
                             QVBoxLayout, QWidget)

from . import common
from .ui.parameter_sliders import ParameterSliders
from .ui.status_panel import StatusPanel
from .ui.toggle_switch import ToggleSwitch

# 轴名 -> (滑块常量前缀, 界面标签, 速度显示字段)
_AXIS_SPECS = {
    'linear_x': ('LINEAR', '前后', 'vx'),
    'angular_z': ('ANGULAR', '偏航', 'wz'),
}

HELP_TEXT_TWO_WHEEL = ('W/S 前后   A/Q 左转   D/E 右转   '
                       '空格 停前后   Shift 加速')

# 界面刷新周期 (ms), 20 Hz 足够观察状态
_STATUS_REFRESH_MS = 50


class MainWindow(QMainWindow):
    """下位机状态显示 + 速度控制主窗口。"""

    def __init__(self, node, teleop, axes=('linear_x', 'angular_z')):
        super().__init__()

        self._node = node
        self._teleop = teleop
        self._axes = tuple(axes)
        self._enabled = False

        self.setWindowTitle(f'mcu_status_gui   |   {HELP_TEXT_TWO_WHEEL}')

        # 上半部分: 下位机状态面板
        self._status_panel = StatusPanel()

        # 启用速度控制开关: 拨动样式, 不接受焦点, 点击后键盘仍归主窗口
        self._enable_checkbox = ToggleSwitch('启用速度控制 (tab)')
        self._enable_checkbox.toggled.connect(self._on_enable_toggled)
        enable_row = QHBoxLayout()
        enable_row.addWidget(self._enable_checkbox)
        enable_row.addStretch(1)

        # 下半部分: 在线参数滑块 (轴与 two_wheel 一致)
        axis_columns = [(_AXIS_SPECS[axis][0], _AXIS_SPECS[axis][1])
                        for axis in self._axes]
        self._parameter_sliders = ParameterSliders(
            {name: getattr(common, name) for name in common.PARAMETER_NAMES},
            axis_columns)
        self._parameter_sliders.values_changed.connect(
            self._on_parameters_changed)

        # 拖动滑块会连续触发, 写文件延迟到停下来再做。
        self._pending_values = None
        self._save_timer = QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.setInterval(200)
        self._save_timer.timeout.connect(self._save_parameters)

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._status_panel, 1)
        layout.addLayout(enable_row)
        layout.addWidget(self._parameter_sliders)
        self.setCentralWidget(central)

        self.resize(800, 760)

        # 主动拿一次焦点, 启动后即可直接用键盘操作。
        self.setFocusPolicy(Qt.StrongFocus)
        self.setFocus()

        # 状态栏: 话题信息 + 当前发出的速度指令
        self._velocity_label = QLabel(
            self._velocity_text(dict.fromkeys(self._axes, 0.0)))
        self.statusBar().addPermanentWidget(self._velocity_label)
        self.statusBar().showMessage(
            f'状态: {node.mcu_state_topic}   速度: {node.cmd_vel_topic}')

        # 周期刷新下位机状态 (从节点缓存读取最新消息, 不跨线程操作 ROS)
        self._status_timer = QTimer(self)
        self._status_timer.setInterval(_STATUS_REFRESH_MS)
        self._status_timer.timeout.connect(self._refresh_status)
        self._status_timer.start()

    def control_enabled(self):
        """是否启用速度控制。"""
        return self._enabled

    def show_velocity(self, linear_x, linear_y, angular_z):
        """更新状态栏显示的速度指令。"""
        self._velocity_label.setText(self._velocity_text({
            'linear_x': linear_x,
            'linear_y': linear_y,
            'angular_z': angular_z,
        }))

    def _velocity_text(self, command):
        return '  '.join(f'{_AXIS_SPECS[axis][2]} {command[axis]:+.2f}'
                         for axis in self._axes)

    def _refresh_status(self):
        state = self._node.latest_state()
        if state is not None:
            self._status_panel.update_state(state)

    def _on_enable_toggled(self, checked):
        """切换速度控制: 启用才运行按键定时器并发布 /cmd_vel。"""
        self._enabled = checked
        if checked:
            # 重新启用前清零斜坡内部速度, 避免残留速度导致跳变
            self._teleop.reset_slopes()
            self._teleop.start()
            self.setFocus()
        else:
            # stop 内部会 clear 并按斜坡回零, 但发布回调在未启用时会丢弃
            self._teleop.stop()
            # 关闭速度控制时立即补发一帧零速, 之后不再发布
            self._node.publish_twist(0.0, 0.0, 0.0)
            self.show_velocity(0.0, 0.0, 0.0)

    def _on_parameters_changed(self, values):
        """滑块变化: 立即下发给运行中的遥控层, 稍后再写回 common.py。"""
        limits = {}
        for axis in self._axes:
            prefix = _AXIS_SPECS[axis][0]
            limits[axis] = (values[f'{prefix}_SPEED'],
                            values[f'{prefix}_ACCEL'],
                            values[f'{prefix}_DECEL'])
        self._teleop.set_axis_limits(limits)
        self._pending_values = values
        self._save_timer.start()

    def _save_parameters(self):
        common.save(self._pending_values)

    def keyPressEvent(self, event):
        # 长按会触发自动重复, 这里只关心「状态变化」这一次。
        if event.isAutoRepeat():
            return
        # Tab: 切换是否启用速度控制
        if event.key() == Qt.Key_Tab:
            self._enable_checkbox.toggle()
            return
        # 未启用速度控制时按键不产生任何发布
        if not self._enabled or not self._teleop.on_key_press(event.key()):
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if not self._enabled or not self._teleop.on_key_release(event.key()):
            super().keyReleaseEvent(event)

    def event(self, event):
        # Alt+Tab 切到别的窗口时不会再收到 keyRelease, 主动清空按键状态;
        # 定时器保持运行, 由斜坡按减速度回零。
        if event.type() == QEvent.WindowDeactivate and self._enabled:
            self._teleop.clear()
        return super().event(event)

    def closeEvent(self, event):
        if self._save_timer.isActive():
            self._save_timer.stop()
            self._save_parameters()
        self._status_timer.stop()
        self._teleop.stop()
        super().closeEvent(event)
