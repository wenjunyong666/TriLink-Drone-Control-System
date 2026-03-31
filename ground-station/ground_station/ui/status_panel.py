# -*- coding: utf-8 -*-
"""
飞控状态面板
"""

from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
                             QLabel, QGridLayout)
from PyQt5.QtCore import Qt
from ui.model_3d import Model3DWidget


class StatusPanel(QWidget):
    """飞控状态面板"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()

    def init_ui(self):
        """初始化界面"""
        layout = QHBoxLayout(self)

        # 左侧：3D模型显示
        left_layout = QVBoxLayout()
        model_group = QGroupBox("飞机姿态")
        model_layout = QVBoxLayout()
        self.model_3d = Model3DWidget()
        self.model_3d.setMinimumSize(400, 400)
        model_layout.addWidget(self.model_3d)
        model_group.setLayout(model_layout)
        left_layout.addWidget(model_group)

        # 右侧：数据显示
        right_layout = QVBoxLayout()

        # 姿态数据
        attitude_group = QGroupBox("姿态数据")
        attitude_layout = QGridLayout()
        self.roll_label = QLabel("0.0°")
        self.pitch_label = QLabel("0.0°")
        self.yaw_label = QLabel("0.0°")
        self.altitude_label = QLabel("0.0 cm")
        attitude_layout.addWidget(QLabel("横滚(Roll):"), 0, 0)
        attitude_layout.addWidget(self.roll_label, 0, 1)
        attitude_layout.addWidget(QLabel("俯仰(Pitch):"), 1, 0)
        attitude_layout.addWidget(self.pitch_label, 1, 1)
        attitude_layout.addWidget(QLabel("偏航(Yaw):"), 2, 0)
        attitude_layout.addWidget(self.yaw_label, 2, 1)
        attitude_layout.addWidget(QLabel("高度:"), 3, 0)
        attitude_layout.addWidget(self.altitude_label, 3, 1)
        attitude_group.setLayout(attitude_layout)
        right_layout.addWidget(attitude_group)

        # 传感器数据
        sensor_group = QGroupBox("传感器数据")
        sensor_layout = QGridLayout()
        self.acc_label = QLabel("0.0, 0.0, 0.0")
        self.gyro_label = QLabel("0.0, 0.0, 0.0")
        sensor_layout.addWidget(QLabel("加速度(m/s²):"), 0, 0)
        sensor_layout.addWidget(self.acc_label, 0, 1)
        sensor_layout.addWidget(QLabel("角速度(°/s):"), 1, 0)
        sensor_layout.addWidget(self.gyro_label, 1, 1)
        sensor_group.setLayout(sensor_layout)
        right_layout.addWidget(sensor_group)

        # 电源数据
        power_group = QGroupBox("电源信息")
        power_layout = QGridLayout()
        self.voltage_label = QLabel("0.0 V")
        self.current_label = QLabel("0.0 A")
        power_layout.addWidget(QLabel("电压:"), 0, 0)
        power_layout.addWidget(self.voltage_label, 0, 1)
        power_layout.addWidget(QLabel("电流:"), 1, 0)
        power_layout.addWidget(self.current_label, 1, 1)
        power_group.setLayout(power_layout)
        right_layout.addWidget(power_group)

        right_layout.addStretch()

        layout.addLayout(left_layout, 2)
        layout.addLayout(right_layout, 1)

    def update_attitude(self, data: dict):
        """更新姿态数据"""
        roll = data.get('roll', 0.0)
        pitch = data.get('pitch', 0.0)
        yaw = data.get('yaw', 0.0)
        altitude = data.get('altitude', 0.0)

        self.roll_label.setText(f"{roll:.2f}°")
        self.pitch_label.setText(f"{pitch:.2f}°")
        self.yaw_label.setText(f"{yaw:.2f}°")
        self.altitude_label.setText(f"{altitude:.2f} cm")

        self.model_3d.update_attitude(roll, pitch, yaw)

    def update_sensor(self, data: dict):
        """更新传感器数据"""
        acc_x = data.get('acc_x', 0.0)
        acc_y = data.get('acc_y', 0.0)
        acc_z = data.get('acc_z', 0.0)
        gyro_x = data.get('gyro_x', 0.0)
        gyro_y = data.get('gyro_y', 0.0)
        gyro_z = data.get('gyro_z', 0.0)

        self.acc_label.setText(f"{acc_x:.2f}, {acc_y:.2f}, {acc_z:.2f}")
        self.gyro_label.setText(f"{gyro_x:.2f}, {gyro_y:.2f}, {gyro_z:.2f}")

    def update_power(self, data: dict):
        """更新电源数据"""
        voltage = data.get('voltage', 0.0)
        current = data.get('current', 0.0)

        self.voltage_label.setText(f"{voltage:.2f} V")
        self.current_label.setText(f"{current:.2f} A")
