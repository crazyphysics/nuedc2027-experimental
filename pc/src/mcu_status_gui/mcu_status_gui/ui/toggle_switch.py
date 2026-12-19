"""二值拨动开关控件 (类似 GNOME 设置 / 手机设置里的开关)。

继承 QCheckBox, 保留 toggled 信号与 isChecked() 接口, 仅用 QPainter
重绘为「圆角轨道 + 圆形滑块」的样式。
"""

from PyQt5.QtCore import QRectF, QSize, Qt
from PyQt5.QtGui import QColor, QPainter
from PyQt5.QtWidgets import QCheckBox

_TRACK_ON_COLOR = QColor('#2d7ff9')     # 开启: 主题蓝
_TRACK_OFF_COLOR = QColor('#c9cdd4')    # 关闭: 中性灰
_TRACK_DISABLED_COLOR = QColor('#e6e8eb')
_KNOB_COLOR = QColor('#ffffff')


class ToggleSwitch(QCheckBox):
    """带文字标签的拨动开关。"""

    def __init__(self, text='', parent=None):
        super().__init__(text, parent)
        # 不接受焦点, 点击后键盘仍归主窗口
        self.setFocusPolicy(Qt.NoFocus)
        self.setCursor(Qt.PointingHandCursor)

        # 轨道尺寸与滑块边距 (px)
        self._track_width = 52
        self._track_height = 28
        self._knob_margin = 3
        # 轨道与文字间距 (px)
        self._label_spacing = 10

    def _text_width(self):
        """文字标签占用宽度, 无文字时为 0。"""
        if not self.text():
            return 0
        return self.fontMetrics().horizontalAdvance(self.text()) + \
            self._label_spacing

    def sizeHint(self):
        """建议尺寸: 轨道 + 文字宽度, 高度取轨道与文字高度较大者。"""
        height = max(self._track_height, self.fontMetrics().height()) + 4
        return QSize(self._track_width + self._text_width(), height)

    def paintEvent(self, event):
        """绘制文字标签、轨道和滑块 (文字在左, 开关在右)。"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)

        track_width = self._track_width
        track_height = self._track_height
        track_top = (self.height() - track_height) / 2.0
        # 轨道靠右放置, 左侧留给文字标签
        track_left = self.width() - track_width
        track_rect = QRectF(track_left, track_top, track_width, track_height)

        # 轨道: 开启蓝色, 关闭灰色, 禁用时浅灰
        if not self.isEnabled():
            track_color = _TRACK_DISABLED_COLOR
        elif self.isChecked():
            track_color = _TRACK_ON_COLOR
        else:
            track_color = _TRACK_OFF_COLOR
        painter.setPen(Qt.NoPen)
        painter.setBrush(track_color)
        painter.drawRoundedRect(track_rect, track_height / 2.0,
                                track_height / 2.0)

        # 滑块: 开启靠右, 关闭靠左
        knob_diameter = track_height - 2 * self._knob_margin
        if self.isChecked():
            knob_x = track_left + track_width - self._knob_margin - \
                knob_diameter
        else:
            knob_x = track_left + self._knob_margin
        knob_rect = QRectF(knob_x, track_top + self._knob_margin,
                           knob_diameter, knob_diameter)
        painter.setBrush(_KNOB_COLOR)
        painter.drawEllipse(knob_rect)

        # 文字标签: 位于开关左侧
        if self.text():
            painter.setPen(self.palette().color(self.foregroundRole()))
            text_rect = QRectF(
                0, 0, max(0, track_left - self._label_spacing),
                self.height())
            painter.drawText(text_rect, Qt.AlignVCenter | Qt.AlignLeft,
                             self.text())
