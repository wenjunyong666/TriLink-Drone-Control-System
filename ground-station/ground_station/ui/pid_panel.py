# -*- coding: utf-8 -*-
"""
PID参数设置面板
"""

from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
                             QLabel, QLineEdit, QPushButton, QGridLayout,
                             QComboBox, QMessageBox)
from PyQt5.QtCore import pyqtSignal


class PIDPanel(QWidget):
    """PID参数设置面板"""

    # 信号定义
    read_pid_signal = pyqtSignal(int)      # 读取PID
    write_pid_signal = pyqtSignal(int, dict)  # 写入PID
    reset_pid_signal = pyqtSignal()        # 重置PID
    save_pid_signal = pyqtSignal()         # 保存PID

    def __init__(self, parent=None):
        super().__init__(parent)
        self.pid_inputs = {}
        self.init_ui()

    def init_ui(self):
        """初始化界面"""
        layout = QVBoxLayout(self)

        # PID组选择
        select_layout = QHBoxLayout()
        select_layout.addWidget(QLabel("PID组:"))
        self.pid_group_combo = QComboBox()
        self.pid_group_combo.addItems([
            "PID1 - Roll/Pitch/Yaw",
            "PID2 - 辅助参数1",
            "PID3 - 辅助参数2",
            "PID4 - 辅助参数3",
            "PID5 - 辅助参数4",
            "PID6 - 辅助参数5"
        ])
        select_layout.addWidget(self.pid_group_combo)
        select_layout.addStretch()
        layout.addLayout(select_layout)

        # PID参数输入区域
        pid_group = QGroupBox("PID参数")
        pid_layout = QGridLayout()

        # 表头
        pid_layout.addWidget(QLabel(""), 0, 0)
        pid_layout.addWidget(QLabel("P (比例)"), 0, 1)
        pid_layout.addWidget(QLabel("I (积分)"), 0, 2)
        pid_layout.addWidget(QLabel("D (微分)"), 0, 3)

        # 三组PID参数
        pid_names = ["PID1", "PID2", "PID3"]
        for i, name in enumerate(pid_names, 1):
            pid_layout.addWidget(QLabel(f"{name}:"), i, 0)

            p_input = QLineEdit("0.000")
            i_input = QLineEdit("0.000")
            d_input = QLineEdit("0.000")

            pid_layout.addWidget(p_input, i, 1)
            pid_layout.addWidget(i_input, i, 2)
            pid_layout.addWidget(d_input, i, 3)

            self.pid_inputs[name.lower()] = {
                'p': p_input,
                'i': i_input,
                'd': d_input
            }

        pid_group.setLayout(pid_layout)
        layout.addWidget(pid_group)

        # 按钮区域
        button_layout = QHBoxLayout()

        self.read_btn = QPushButton("姿 PID")
        self.read_btn.setToolTip("从飞控读取当前PID参数")
        self.read_btn.clicked.connect(self.on_read_pid)

        self.write_btn = QPushButton("写 PID")
        self.write_btn.setToolTip("将界面参数写入飞控（临时，断电丢失）")
        self.write_btn.clicked.connect(self.on_write_pid)

        self.reset_btn = QPushButton("重置 PID")
        self.reset_btn.setToolTip("让飞控从FLASH重新加载PID参数")
        self.reset_btn.clicked.connect(self.on_reset_pid)

        self.clear_btn = QPushButton("清零")
        self.clear_btn.setToolTip("清空界面所有PID参数（不影响飞控）")
        self.clear_btn.clicked.connect(self.on_clear_pid)

        self.save_btn = QPushButton("校存")
        self.save_btn.setToolTip("将飞控当前PID参数保存到FLASH（断电不丢失）")
        self.save_btn.clicked.connect(self.on_save_pid)

        button_layout.addWidget(self.read_btn)
        button_layout.addWidget(self.write_btn)
        button_layout.addWidget(self.reset_btn)
        button_layout.addWidget(self.clear_btn)
        button_layout.addWidget(self.save_btn)

        layout.addLayout(button_layout)
        layout.addStretch()

    def on_read_pid(self):
        """读取PID参数"""
        group = self.pid_group_combo.currentIndex()
        self.read_pid_signal.emit(group)

    def on_write_pid(self):
        """写入PID参数"""
        group = self.pid_group_combo.currentIndex()
        pid_data = self.get_pid_data()
        self.write_pid_signal.emit(group, pid_data)

    def on_reset_pid(self):
        """重置PID参数"""
        reply = QMessageBox.question(
            self, '确认',
            '确定要让飞控从FLASH重新加载PID参数吗？',
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.reset_pid_signal.emit()

    def on_clear_pid(self):
        """清空界面PID参数"""
        for pid_name in self.pid_inputs:
            self.pid_inputs[pid_name]['p'].setText("0.000")
            self.pid_inputs[pid_name]['i'].setText("0.000")
            self.pid_inputs[pid_name]['d'].setText("0.000")

    def on_save_pid(self):
        """保存PID到FLASH"""
        reply = QMessageBox.question(
            self, '确认',
            '确定要将飞控当前PID参数保存到FLASH吗？\n（会覆盖之前保存的参数）',
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.save_pid_signal.emit()

    def get_pid_data(self) -> dict:
        """获取界面PID数据"""
        pid_data = {}
        for pid_name, inputs in self.pid_inputs.items():
            try:
                p = float(inputs['p'].text())
                i = float(inputs['i'].text())
                d = float(inputs['d'].text())
                pid_data[pid_name] = {'p': p, 'i': i, 'd': d}
            except ValueError:
                pid_data[pid_name] = {'p': 0.0, 'i': 0.0, 'd': 0.0}
        return pid_data

    def update_pid_display(self, pid_data: dict):
        """更新PID显示"""
        for pid_name, pid_values in pid_data.items():
            if pid_name in self.pid_inputs:
                self.pid_inputs[pid_name]['p'].setText(f"{pid_values['p']:.3f}")
                self.pid_inputs[pid_name]['i'].setText(f"{pid_values['i']:.3f}")
                self.pid_inputs[pid_name]['d'].setText(f"{pid_values['d']:.3f}")
