# 无人机地面站系统

基于匿名科创地面站V4.5通信协议的Python实现

## 功能特性

### 1. 飞控状态界面
- 3D模型显示飞机姿态（Roll, Pitch, Yaw）
- 实时显示传感器数据
- 电源信息监控
- 遥控数据显示

### 2. 飞控设置界面
- **姿 PID**：读取飞控当前PID参数并显示
- **写 PID**：将界面参数发送到飞控
- **重置 PID**：让飞控从FLASH重新加载PID参数
- **清零**：清空界面所有PID参数（不影响飞控）
- **校存**：将飞控当前PID参数保存到FLASH

### 3. 双通信模式
- **串口通信 (UART)** - 支持COM口连接
- **USB HID通信** - 支持USB直连（即插即用）
- 自动设备识别
- 容错处理

## 技术栈

- Python 3.8+
- PyQt5 - GUI框架
- PyOpenGL - 3D渲染
- pyserial - 串口通信
- hidapi - USB HID通信
- numpy - 数值计算

## 项目结构

```
ground_station/
├── main.py              # 程序入口（支持串口+USB HID）
├── main_simulator.py    # 带内置模拟器版本（无需硬件）
├── ui/                  # 界面模块
│   ├── main_window.py   # 主窗口
│   ├── status_panel.py  # 飞控状态面板
│   ├── pid_panel.py     # PID设置面板
│   └── model_3d.py      # 3D模型显示
├── protocol/            # 通信协议
│   ├── ano_protocol.py  # 匿名协议实现
│   ├── serial_comm.py   # 串口通信
│   └── usb_hid_comm.py  # USB HID通信
├── models/              # 数据模型
│   └── flight_data.py   # 飞行数据结构
└── resources/           # 资源文件
```

## 安装依赖

```bash
pip install -r requirements.txt
```

## 使用方法

### 方式1: 连接真实飞控硬件

```bash
cd ground_station
python main.py
```

**串口连接：**
1. 选择"串口 (UART)"
2. 选择对应的COM口
3. 设置波特率（默认115200）
4. 点击"连接"

**USB HID连接：**
1. 选择"USB HID"
2. 从列表选择飞控设备
3. 点击"连接"

### 方式2: 使用内置模拟器（推荐测试）

```bash
cd ground_station
python main_simulator.py
```

1. 打开程序后点击"启动模拟器"按钮
2. 立即看到3D模型动画和实时数据
3. 无需任何硬件即可测试所有功能

### 方式3: 使用串口模拟器

如果有真实串口或虚拟串口对：

```bash
# 终端1: 运行模拟器
python simulator.py COM5

# 终端2: 运行地面站
cd ground_station
python main.py
# 然后在界面中连接COM5
```

## 设备识别问题

### 如果无法识别USB HID设备：

1. **扫描USB设备：**
```bash
python scan_usb_devices.py
```

2. **查看飞控的VID和PID**，然后修改 `ground_station/protocol/usb_hid_comm.py`：
```python
VENDOR_ID = 0x0483   # 改为你的VID
PRODUCT_ID = 0x5750  # 改为你的PID
```

3. **常见飞控VID/PID：**
   - STM32默认: VID=0x0483
   - 匿名科创: 查看设备名称包含"ANO"的设备

### 如果没有飞控硬件：

**使用内置模拟器版本**（推荐）：
```bash
python ground_station/main_simulator.py
```
点击"启动模拟器"即可测试所有功能！

## 3D模型特点

- 精细的四轴无人机模型
- X型机臂布局
- 前红后白电机（识别机头方向）
- 包含螺旋桨、LED灯、摄像头、起落架
- 浅色背景，清晰美观
- 实时跟随姿态数据旋转

## 通信协议

完整实现匿名科创V4.5协议：
- 姿态数据 (0x01)
- 传感器数据 (0x02)
- 遥控数据 (0x03)
- 电源数据 (0x05)
- 电机PWM (0x06)
- PID参数 (0x10-0x15)

## 开发说明

### 添加新功能
1. 在 `protocol/ano_protocol.py` 添加协议解析
2. 在 `ui/` 目录添加界面组件
3. 在 `main_window.py` 集成新功能

### 调试
- 查看控制台输出的通信日志
- 使用 `scan_usb_devices.py` 诊断USB设备
- 使用 `main_simulator.py` 测试界面功能

## 常见问题

**Q: 串口被占用？**
A: 关闭其他串口工具，或使用不同的COM口

**Q: USB HID不可用？**
A: 确保已安装 `pip install hidapi`

**Q: 没有飞控硬件怎么测试？**
A: 运行 `python ground_station/main_simulator.py` 使用内置模拟器

**Q: 3D模型不显示？**
A: 确保已安装 `pip install PyOpenGL`

## 项目特色

✅ 双通信模式（串口 + USB HID）
✅ 精美3D无人机模型
✅ 完整的匿名V4.5协议
✅ 内置模拟器（无需硬件）
✅ 现代化界面设计
✅ 容错和自动重连
✅ 跨平台支持

## 参考

- 匿名科创地面站: https://www.anotc.com
- 通信协议: 见 `匿名科创地面站/` 目录下的文档
