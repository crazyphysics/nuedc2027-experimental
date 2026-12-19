"""按键检测层 (二轮底盘键位与斜坡规划, 与 keyboard_teleop 一致)。

维护「当前按下的键」集合, 再由固定频率的定时器把集合翻译成速度指令发出去。
每个轴的目标速度先经过斜坡规划 (Slope), 按设定的加速度 / 减速度逐拍逼近,
所以按键和松键都不会让底盘速度突变。

本层不认识 ROS, 只调用上层注入的 publish 回调。
"""

import time

from PyQt5.QtCore import QObject, Qt, QTimer

from .slope import Slope

# 二轮非全向底盘: W/S 前后, A/D 与 Q/E 都是左右转。
AXES_TWO_WHEEL = ('linear_x', 'angular_z')

KEY_BINDINGS_TWO_WHEEL = {
    Qt.Key_W: ('linear_x', +1.0),
    Qt.Key_S: ('linear_x', -1.0),
    Qt.Key_A: ('angular_z', +1.0),
    Qt.Key_D: ('angular_z', -1.0),
    Qt.Key_Q: ('angular_z', +1.0),
    Qt.Key_E: ('angular_z', -1.0),
}

# 按住即把指定轴输出置 0 (跳过减速斜坡), 松手恢复原目标。
STOP_KEYS_TWO_WHEEL = {Qt.Key_Space: ('linear_x',)}

# 按住时把指定轴的最终目标乘以倍率, 仍按斜坡规划。
BOOST_KEYS_TWO_WHEEL = {Qt.Key_Shift: {'linear_x': 2.0}}


class KeyTeleop(QObject):
    """把键盘状态翻译成速度指令。

    publish 回调签名为 publish(linear_x, linear_y, angular_z), 由上层注入;
    未被使用的轴传 0。

    axis_limits 为每个轴的 (最大速度, 加速度, 减速度):
        {'linear_x': (...), 'angular_z': (...)}
    """

    def __init__(self, publish, axis_limits, rate_hz, bindings=None, axes=None,
                 stop_keys=None, boost_keys=None, parent=None):
        super().__init__(parent)

        self._publish = publish
        self._bindings = dict(KEY_BINDINGS_TWO_WHEEL) if bindings is None \
            else dict(bindings)
        self._axes = (tuple(axis_limits) if axes is None
                      else tuple(axes))
        self._stop_keys = {} if stop_keys is None else dict(stop_keys)
        self._boost_keys = ({} if boost_keys is None
                            else {key: dict(factors)
                                  for key, factors in boost_keys.items()})
        self._pressed = set()
        self._limits = dict(axis_limits)
        self._slopes = {
            axis: Slope(accel, decel)
            for axis, (_, accel, decel) in self._limits.items()
        }
        self._last_step = time.monotonic()

        self._timer = QTimer(self)
        self._timer.setInterval(max(1, int(1000.0 / rate_hz)))
        self._timer.timeout.connect(self._step_and_publish)

    def start(self):
        self._last_step = time.monotonic()
        self._timer.start()

    def set_axis_limits(self, axis_limits):
        """在线更新各轴 (最大速度, 加速度, 减速度), 当前速度保持不变。"""
        self._limits = dict(axis_limits)
        for axis, (_, accel, decel) in self._limits.items():
            self._slopes[axis].set_rates(accel, decel)

    def clear(self):
        """清空按键状态 (窗口失焦 / 关闭速度控制时调用)。

        清掉的是「记忆」而不是真实按键: 切走窗口时收不到 keyRelease。
        清空后交给斜坡按减速度回零, 避免速度突变。
        """
        self._pressed.clear()
        self._step_and_publish()

    def stop(self):
        """停掉定时器并清空按键。"""
        self.clear()
        self._timer.stop()

    def reset_slopes(self):
        """立即清零斜坡内部速度 (重新启用控制前调用, 避免残留速度)。"""
        for slope in self._slopes.values():
            slope.reset()

    def _handles(self, key):
        """本层是否关心这个键: 键位键、停止键或加速键。"""
        return (key in self._bindings or key in self._stop_keys
                or key in self._boost_keys)

    def on_key_press(self, key):
        """处理按下。返回 True 表示这个键由本层消费掉了。"""
        if not self._handles(key) or key in self._pressed:
            return False
        self._pressed.add(key)
        # 立刻推一拍: 一次短于一个周期的快速点按也能被斜坡记录下来。
        self._step_and_publish()
        return True

    def on_key_release(self, key):
        if not self._handles(key):
            return False
        self._pressed.discard(key)
        self._step_and_publish()
        return True

    def _step_and_publish(self):
        # 每个轴独立累加, 于是同轴的正反键同时按下会自然抵消为 0。
        max_speed = {axis: self._limits[axis][0] for axis in self._axes}
        target = dict.fromkeys(self._axes, 0.0)
        stop_axes = set()
        boost = {}
        for key in self._pressed:
            # 停止键与加速键不在键位表里, 这里只收集它们作用的轴。
            if key in self._bindings:
                axis, sign = self._bindings[key]
                target[axis] += sign * max_speed[axis]
            stop_axes.update(self._stop_keys.get(key, ()))
            for axis, factor in self._boost_keys.get(key, {}).items():
                boost[axis] = boost.get(axis, 1.0) * factor
        # 同一方向有等效键 (A/Q、D/E) 时只算一次, 避免叠加超过最大速度。
        for axis in self._axes:
            target[axis] = max(-max_speed[axis],
                               min(max_speed[axis], target[axis]))
            target[axis] *= boost.get(axis, 1.0)

        # 停止键优先: 目标和输出都直接归零, 跳过斜坡。
        stop_axes.intersection_update(self._axes)
        for axis in stop_axes:
            target[axis] = 0.0

        # 用真实经过的时间推进斜坡, 按键事件和定时器共用同一条时间轴。
        now = time.monotonic()
        dt = now - self._last_step
        self._last_step = now

        # 加速键同时放大目标与加速段的加速度; 减速段不受影响。
        command = {axis: self._slopes[axis].step(target[axis], dt,
                                                 boost.get(axis, 1.0))
                   for axis in self._axes}
        for axis in stop_axes:
            self._slopes[axis].reset()
            command[axis] = 0.0
        self._publish(command.get('linear_x', 0.0),
                      command.get('linear_y', 0.0),
                      command.get('angular_z', 0.0))
