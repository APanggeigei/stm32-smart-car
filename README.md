# STM32 三轮差速小车

STM32F103RCT6 固件与 Python 地面站。双轮编码器和 MPU6050 提供室内相对里程与航向，支持手动调速、选点导航、5 米直行和 CSV 遥测。里程计会累积误差，室内轨迹不代表 GPS 绝对位置。

## 版本与接线

本版本使用一块 L298N，左右动力输出已交换。接线不匹配时请勿启动。方向、轮径和减速比须与实际底盘核对。

| 功能 | 接线 |
| --- | --- |
| 左轮 | OUT3/4，ENB 接 PB3，IN3/4 接 PB14/15 |
| 右轮 | OUT1/2，ENA 接 PA15，IN1/2 接 PB12/13 |
| 左、右编码器 | PA6/PA7、PB6/PB7 |
| MPU6050 | PB10 SCL、PB11 SDA |
| 地面站 | USART2，PA2 TX、PA3 RX，115200 8N1 |
| GPS | USART1，PA10 RX，9600 |

轮径按 65 mm、每圈 1320 计数换算。TIM2 全重映射，PWM 2.5 kHz，保留 SWD。取下 ENA、ENB 跳帽，控制侧共地。使用外接 5 V 逻辑电源时取下板载稳压使能帽。

## 构建与启动

1. 在 Keil µVision 5 中打开 car.uvprojx，重建 Target 1。开发环境为 Arm Compiler 6.16、STM32F1xx_DFP 2.4.1 和 CMSIS 5.8.0。
2. 输出为 Objects/car.hex。随附 [已编译固件](firmware/car_2500Hz_cross95.hex)，SHA-256 为 5C42F0590FDF93D1C7DB200B01FDFD0BADAFBC811627BAA5E4D23A15FF7A1042。
3. 烧录前断开动力、外部 5 V，断电拔掉占用 PA10 的 GPS TXD。串口下载仅接板载 USB，端口以系统枚举为准。
4. 安装带 Tk 的 Python 3.13，执行下列命令。第二行可独立运行模拟界面，第三行启动实车地面站，按实际端口替换 COM18。

~~~powershell
python -m pip install -r requirements.txt
python tools/ground_station_gui.py --demo
.\car_v6.cmd COM18
~~~

## 实车操作

固定车体并让两驱动轮悬空，使用限流电源，准备独立断电开关。软件不测电流。静置约 5 秒，待航向就绪后点击台架标定。前四步依次进行左右轮正反转，单次约 300 ms，随后验证双轮闭环。全部通过后仍需手动解锁。标定参数保存在 RAM，复位后重做。

台架上限 70%，行驶 PWM 上限 95%，轮速指令上限 1 m/s。实车最高速度和制动距离尚未验证。默认 0.2 m/s，首次运行可手动调低。轮速无法跟随时应停车检查。松开手动按钮或按 Esc 停车，撤销使能后车轮可能滑行。解锁后点击地图会直接发车。

## 离线验证

在本目录完成 Keil 重建，确保生成 Listings/car.map 和 Objects/car.hex，再执行以下命令。测试使用 Unicorn 和模拟外设，GUI 测试需可用的桌面环境。

~~~powershell
python -m pip install -r requirements-test.txt
python tests/car_v6_verify.py
python tests/car_v6_gui_verify.py
~~~
