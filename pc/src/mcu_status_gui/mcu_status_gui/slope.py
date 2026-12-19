"""斜坡规划。

把阶跃的目标速度变成按恒定加速度 / 减速度变化的指令, 避免底盘速度突变。
算法本身不依赖 ROS 和 Qt, 可以单独测试。
"""


class Slope:
    """单轴斜坡规划。

    每个轴独立维护一个当前速度: 同向且还没到目标时按加速度逼近,
    其余情况 (松开回零、降速、反向) 一律按减速度处理。反向时会先减速
    过零, 再按加速度朝新方向加速。

    速度参数为 0 是哨兵值, 表示该方向不用斜坡、直接到目标:
    加速度为 0 -> 该轴整体不做斜坡; 减速度为 0 -> 松开/降速/反向时立即跟到目标。
    """

    def __init__(self, accel, decel):
        self._accel = accel
        self._decel = decel
        self._velocity = 0.0

    @property
    def velocity(self):
        return self._velocity

    def reset(self):
        self._velocity = 0.0

    def set_rates(self, accel, decel):
        """在线更新加/减速度, 当前速度保持不变。"""
        self._accel = accel
        self._decel = decel

    def step(self, target, dt, accel_scale=1.0):
        """推进 dt 秒, 返回新的速度指令。

        加速度为 0 表示不做斜坡规划, 直接跳到目标速度。
        accel_scale 只放大加速段的加速度, 减速段仍用原本的减速度。
        """
        if self._accel == 0.0:
            self._velocity = target
            return self._velocity

        delta = target - self._velocity
        if delta == 0.0 or dt <= 0.0:
            return self._velocity

        # 同向且离目标更远 -> 加速; 回零、降速、反向 -> 减速。
        if target * self._velocity >= 0.0 and abs(target) > abs(self._velocity):
            rate = self._accel * accel_scale
        elif self._decel == 0.0:
            # 减速度为 0 同样是「不做斜坡」, 不能拿来当 0 减速度用。
            self._velocity = target
            return self._velocity
        else:
            rate = self._decel

        step = rate * dt
        if abs(delta) <= step:
            self._velocity = target
        else:
            self._velocity += step if delta > 0.0 else -step
        return self._velocity
