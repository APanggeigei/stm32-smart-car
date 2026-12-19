# STM32 智能小车工程交接

修改本工程前先读本文件，再检查磁盘上已保存的 `car.uvprojx`、源码和上一次构建日志。每次修改后同步更新进度、验证结果及新增的硬件约束。最近更新于 2026-12-19。

## 2026-12-19 V6 正式工程 · L298N 三轮差速

- 发布目录 stm32-smart-car 单独初始化 Git main，提交 484c5b2。使用 cross95 的 Target 1 工程、配套 HEX、地面站、README 和便携测试，排除遥测、历史备份、个人 IDE 设置。用 cross95 同版 map 和 HEX 在发布目录离线回归，V6 PASS、GUI PASS 332 行 173 指令。未改接线或运行参数。远程推送待确认。

- 最新独立版 work/cross95/Objects/car_2500Hz_cross95.hex，SHA256 5C42F0590FDF93D1C7DB200B01FDFD0BADAFBC811627BAA5E4D23A15FF7A1042。交叉动力线左 OUT3/4、右 OUT1/2，编码器不换。沿用 cross70all 六步台架 70% 上限，全部通过才提交手动和导航目标上限 1 m/s、PWM 上限 95%。LOC 表示指令上限，不能证明实际速度。原有两倍速度上限停车阈值随之变为 2 m/s。地面站须重启，标定后默认手动和导航均不高于 0.2 m/s。台架固定悬空、硬件限流、独立断电。先低速核对跟踪，饱和不提速则停车。副本 Listings/cross95.log 0 错误 32 警告，实际 HEX 模拟 V6 通过，GUI 332 行 173 指令通过，SPEED、GOTO 请求 1 时双侧峰值 95%，STOP 通过，手动 1.0001 被拒。未烧录，实车速度、制动、负载未验证。旧固件保留。

- 最新独立版 work/cross70all/Objects/car_2500Hz_cross70all.hex，SHA256 EA80E447279B150B49CDE287AA5CBB13D2EA36C8E889FBCB5BCD3ED6DD315DB2。沿用交叉动力线左 OUT3/4、右 OUT1/2，编码器不换。前四步单轮固定 70%，闭环核验、手动与导航上限统一 70%，目标速度上限随之恢复为最慢阶跃速度的 75%。保护不变。台架固定悬空、硬件限流、独立断电。副本 Listings/cross70all.log 0 错误 32 警告，实际 HEX 离线 V6 通过，GUI 332 行 129 指令通过。模拟闭环台架、SPEED 与 GOTO 双侧峰值约 65.6% 和 66.9%，STOP 通过。未烧录，实车跟踪与供电待验。旧版保留。

- 最新独立台架版 work/cross70hold/Objects/car_2500Hz_cross70hold.hex，SHA256 9BB69908DED882C1BC32B393F576564AF56A3EED2286CB0827ADCDDDD80F1DCF。旧 cross70 末次左轮 -23 右轮 0，阶段 16。新版保持交叉动力线左 OUT3/4、右 OUT1/2，编码器不换。前四步每步单轮恒定 70% 约 300 ms，100 ms 无进展提前停。闭环仍限 30%，目标上限按最慢阶跃速度 × 0.75 × 300/700 向下取四位小数，线性估算待实测。需固定悬空、硬件限流、独立断电。副本 Listings/cross70hold.log 0 错误 32 警告，实际 HEX 离线模拟四步各 30 个周期 70%、STOP、无反馈停车等通过，GUI 模拟 332 行 193 指令通过。未烧录或驱动实车。正式工程和旧版保留。

- 最新独立台架版 work/cross70/Objects/car_2500Hz_cross70.hex，SHA256 1852E72AD42E5C3A62A498FA20C942E7AA29368DB8175746B3587587F903A7DF。替代 cross45，正式 Objects/car.hex 未变。沿用 cross35 交叉动力线，左 OUT3/4，右 OUT1/2，编码器不换。2.5 kHz 前四步各首个控制周期 70%（通常 10 ms），随后 35%，滞后估计补偿额外起步输入。PULSE 报起始值，引脚采样在切回 35% 时进行。闭环仍限 30%，无进展 100 ms 停止。固定悬空、硬件限流、独立断电。work/cross70/Listings/cross70.log 0 错误 32 警告，副本 car_v6_verify.py 实际 HEX 模拟通过，car_v6_gui_verify.py 332 行 184 指令通过。未烧录，实车起动待验。

- 独立台架版 work/cross35/car.uvprojx，烧录副本 work/cross35/Objects/car_2500Hz_cross35.hex，SHA256 AA6C9EED95DC23A2672E366F7E1B06257D4303E883E01F5FF144012BE8D7391C。仅适用于用户已互换动力线、未互换编码器的状态。左轮 OUT3/4、右轮 OUT1/2，左右编码器仍为 PA6/7、PB6/7。2.5 kHz，前四次台架脉冲 350‰，闭环核验及行驶限幅仍为 300‰，反馈停车等保护不变。地面站需重启以识别 PULSE 尾部 X，原始位序不变。台架需固定悬空、硬件限流、独立断电。Keil 副本 Listings/cross35.log 0 错误 32 警告。副本 work/car_v6_verify.py 与 car_v6_gui_verify.py 模拟通过，另验证四步 CCR 和方向引脚、逐步 STOP。未烧录、未驱动实车，原正式 HEX 未改。恢复原线序须同步恢复匹配固件。

- 独立对照工程 work/freq2500/car.uvprojx，非正式版。TIM2 2500 Hz，保留 5% 最低门槛、30% 上限、100 ms 无反馈停车。引脚采样预算 500 µs，最多 4096 次。Listings/freq.log（副本内）0 错误 32 警告，副本 work/car_v6_verify.py 核对 72 MHz 下 ARR=28799、PSC=0 和标定及运行 PWM 上限，work/car_v6_gui_verify.py 332 行 210 指令通过。模拟车不含电机电感。副本 HEX SHA256 7B8434211713F24BB27E8A346427FACA717E603815B5135E2494E4B6C4F4ACAD。未烧录，正式 HEX 不变。实机已回传新版扩展 PULSE，左轮启动 100ms 内无采样变化。降频可能增加峰值电流，尚未确认实机启动效果与采样时序，动力台架要求不变。

- 最新版 Objects/car.hex SHA256 15C20ED0D1D31C02CA0B5DCECE9723AE81A64B35D8DEFDB7E39AEEBC4C0F60EC。旧版备份 work/before_motion_diag。PULSE 末尾新增当前轮每个控制周期计数变化绝对值之和、首次和末次变化的相对毫秒。地面站兼容旧帧，可区分无采样变化、计数往返、先动后停与进展不足；同一采样周期内抵消的变化仍无法发现。使用新版固件需重开新版地面站。未改控制输出或保护。Listings/car_motion_diag.log 0 错误 32 警告，work/car_v6_verify.py 实际 HEX 模拟零变化、往返、停滞均按原保护停止，work/car_v6_gui_verify.py 332 行 210 指令通过。未烧录或实车启动，仍未确认换线后动力表现。

- 地面站底栏修复。仅在串口提示状态下按 fresh 同步首帧、超时与恢复，保留操作和故障消息。work/car_v6_gui_verify.py 通过 332 行、210 条模拟指令。锁定待机下正常重启 COM18，records/car_20261219_174436_535816.csv 车载时间 144602 到 145602 持续更新，armed=0、mode=0。未改固件、未标定或驱动电机。用户报告原装线测得 9.2Ω、8.3Ω，已更换动力延长线，手转记录左右计数变化 -1611/+1479。带载情况仍未验证。

- 地面站 phase 14 顶栏按 PULSE 区分 EN 单电平、另一通道使能、方向电平不符、主控有脉冲但净计数不足；进入故障清旧快照。回放无动力实机 PULSE,1,300,23,0,0,100，左轮主控有脉冲且方向相符，不能证明带载输出。用户报告固定使能空载 OUT1/2 9.8 V、OUT3/4 10.02 V，原装红白线曾两侧超量程，单线导通，电机回路未确认。用户要求停止测量。work/car_v6_gui_verify.py 332 行 210 指令模拟通过，work/car_v6_verify.py 通过。未改 HEX，未操作实车，动力仍断开。

- 最新启动诊断版优先。P4 实机 COM17 连续三组 LEFT P0 STOP 00 RIGHT 0P STOP 00。旧正式程序实车仍第一步 phase 14，左轮未动。新增 PULSE,阶段,起始有符号PWM千分比,引脚掩码,左原始增量,右原始增量,步内毫秒。每步首次控制采样读取 MCU 端 IN1..4（位4..7），约250微秒预算且最多2048次读取 ENA、ENB（位0/1、2/3 为见低/高），未采为0。保留最后一步到重新标定或复位，随非 GPSD 周期遥测发送。地面站显示并存入 last_pulse，表示最近一次快照。无法测量驱动输出、实际占空比或电流。启动和保护参数未改。尚无限流，动力保持断开。
- 备份 work/before_start_diag。Listings/car_start_diag.log 0 错误 32 警告。Objects/car.hex SHA256 D32E20FF717B5CFACCFEA2361783B06C6BCB60D882F06AF4AEC2BCDB9BC1F823。work/car_v6_verify.py 和 work/car_v6_gui_verify.py 离线通过，含无反馈100ms停车、诊断保留、界面解析和CSV。未烧录，实机采样和时序未验证。

- 最新优先。实机 COM17 P3 FULL 和 PART 均为 CH1 00 CH2 00 FORCE 11 PWM PP OFF 00。BSP/bsp_motor_ibt2.c 固定 PWM1，停车清活动和预装载 CCR，不再切强制低模式。旧版备份 work/before_fixed_pwm。正式 Objects/car.hex SHA256 5634325970C24AC7DFF495C1C6FD6537529605F43122D5665FF994F9EEFBCB37，重建 0 错误 32 警告。独立 pwm_check.uvprojx 生成 Objects/P4/pwm_check.hex，0 错误 2 警告。work/car_v5_verify.py 更新停止模式断言，car_v6_verify.py、car_v6_gui_verify.py、pwm_check_verify.py 离线通过。P4 循环调用正式驱动，包括方向脚，仅 USB，必须断开电池、外部电源、驱动全部连线和 GPS TXD。COM17 115200 预期 P4 LEFT P0 STOP 00 RIGHT 0P STOP 00。未烧录，实物输出和根因待确认。以下早期 HEX 哈希和 P2/P3 构建描述仅适用历史版本。

- COM17 只读收到 DONE P2 TIM=1 PWM=00 GPIO=11 LOW=00。两脚普通输出读回正常，PWM 满占空比各自引脚均低，未确定原因。独立 pwm_cross.uvprojx 生成 Objects/P3/pwm_cross.hex，0 错误 2 警告，192 条 HEX 校验通过，未烧录。仅 USB、断电拔 GPS TXD、断开电池外部供电及驱动全部连线。P3 循环激励，PA9 115200 回报 FULL、PART 两组，按 PA15、PB3 顺序，预期 CH1 10 CH2 01 FORCE 11 PWM PP OFF 00，P 仅表示采到两种电平。恢复正式固件前禁止接驱动。

- PWM Probe P2 更新。用户报告初版两路均测 0 V，烧录成功。新版 Objects/PWM/pwm_probe.hex 同版副本 pwm_p2.hex，沿用下述断电隔离要求，PA9 板载串口 115200 输出 LIVE 和 DONE。50 秒后附加双脚 GPIO 短暂置高再拉低，循环报告 TIM 计数变化、满占空比引脚读回、GPIO 高低读回，双位顺序 PA15、PB3。Keil 0 错误 2 警告，原 HEX 校验、重映射与 PWM 阶段模拟通过，新增串口和 GPIO 回读未实测。正式 HEX 未变。

- 接线更正以本目录为准，旧包标注勿用。正式 HEX 当前 SHA256 0BA9B7B3F371F2B37B7D2492264EB95853625CD13933E7E3FA0BB7386CC8E4AC。本次仅改正式驱动注释及说明，未改控制逻辑。独立 pwm_probe.uvprojx 生成 Objects/PWM/pwm_probe.hex，0 错误 2 警告。python work/pwm_probe_verify.py 离线验证 HEX、重映射、比较寄存器与停止通过，未烧录或实测。仅 USB，断开电池、外部 5 V、L298N 全部控制及电源和 GPS TXD。复位 5–15、15–25 秒 PA15 输出 30%、100%，30–40、40–50 秒 PB3 同序，其余低。恢复正式 car.hex 后才可接驱动。

- 当前以本节和 [V6 验收指南](V6验收指南.md) 为准。下方 7 A 隔离板、IBT-2、双轮平衡、禁用 IMU 等为历史状态。用户已改用前万向轮、双驱动轮、一块 L298N。现用 TIM2 全重映射，ENA=PA15、ENB=PB3，PB12 至 PB15 依次为 IN1 至 IN4，逻辑共地。PB0/PB1 不能使用，因为 TIM3 已分给左编码器正交计数。固件关闭 JTAG、保留 SWD 下载。低 EN 禁能后可能滑行。MPU6050 芯片朝下，开启 IMU，顺时针为正。按用户指定沿用先前轮径 65 mm、333 rpm 规格 11×30×4=1320 计数/圈，左负右正。之前左右编码器曾有接触不良，用户报告已修复，不拿异常的单轮推行记录重算轮径。
- 关闭动力和外部 5 V 后再接下载 USB，断电拔掉 GPS TXD 到 PA10。板载口上次 COM17，HC-05 上次 COM18，按枚举核对。EN 跳帽取下，复位和失电须核实 EN 低电平。外部 5 V 逻辑供电时拔板载 5 V 使能帽。用户电机表 12 V 堵转 2.4 A，L298 每通道直流绝对最大值 2 A，需硬件限流和独立断开动力，软件没有电流测量。此前受损电池和冒烟驱动继续停用。
- Target 1 的 APP/app_tune.c 在用户确认固定悬空、线路、限流及急停后才经 TUNE,STAND 和 TICK 运行。上电零输出，静止约 5 秒取得相对航向。前四次为单轮正反向 300‰ 阶跃，后两次用候选前馈 + PI 检验轮速，每次 300 ms。依据实测响应估算方向、增益和滞后，速度上限取较慢阶跃幅值的 75% 并向下取四位小数，PWM 上限 300‰。仅全部通过才提交 RAM 参数，仍需 ARM。重新标定先清放行，取消、失败、复位后不放行。该过程不能实测轮胎有效周长、绝对前进方向或电气安全。原 V5 备份 work/before-v6-9b636299。
- APP/app_navigation.c 每 10 ms 融合两轮增量与陀螺相对航向。ORIGIN 在未解锁且停稳时重设起点。GOTO,epoch,x,y,speed 走本地单点，LINE5 同字段，要求选点与当前前方 5 m 一致。X 右、Y 前，坐标与速度单位 m 和 m/s。普通到点半径 5 cm，直线按前向投影 5 m 停止。保留 GPS TARGET 入口。LOC 为 epoch,x,y,yaw,limit,phase，模式 4 标定。标定心跳 400 ms、行驶心跳 1 s、控制周期上限 20 ms，运动时反馈不足 100 ms、换向被禁止或失去航向均停止双轮。到达后迟来的 KEEP 不再清掉到达状态。
- car_v6.cmd 以 --local --record 启动 tools/ground_station_gui.py，默认 COM18 115200。启动器自动记 records/*.csv。锁定时点图预选，解锁待机时点图即发车。选前方 5 m 为预选，另点发送航点。Esc 停车，松开手动按钮停车，掉线停心跳。--indoor 保留只读，--demo 保留 GPS 模拟。
- Keil 重建 Listings/car_v6.log 为 0 错误 32 警告，涉及结构体填充、浮点相等比较和 RTE 声明。Objects/car.hex 的 SHA-256 为 4D1A809D2A70761FF4948BD7DC550E573664D5EF0F743C49305DB99BB35A34D6。work/car_v6_verify.py 及 work/car_v6_gui_verify.py 以 Unicorn 运行实际 HEX，模拟时钟、IMU、轮速、串口，覆盖启动锁定、标定、拒绝旧目标、转向、5 m 扰动、到达、断反馈、坏帧、链路超时、时间戳回绕、航向失效、换向联锁、隐藏 Tk 界面与 CSV。模拟和只读界面回归通过。没有烧录、连接实车、上传或发邮件。实车时间裕量、标定可用性、负载、轨迹、5 m 偏差和定位精度仍未验证。

## L298N 无动力联合调试（V5 及更早历史）

2026-12-19 V5 正式工程。Target 1 沿用 BSP/bsp_motor_ibt2.c 中 EN PWM + 两路方向输入的共用实现。L298N 的 PA0/PA1 为 ENA/ENB，PB12–15 为 IN1–4。STOP 撤掉使能，车轮可能滑行。开机、关机时 EN 应为低。ST L298 数据手册表 1、表 5 及 5.2 节 https://www.st.com/resource/en/datasheet/l298.pdf 。单通道直流绝对最大值 2 A，电机规格 12 V 堵转 2.4 A。软件保护不能限流，动力保持断开。驱动、编码器和 PID 标志仍为 false，未填电机方向、PID、速度或 PWM 上限。继续沿用 65 mm、1320 计数/圈及原符号，不复测实物。

APP/app_control.c 统一核对手动与导航目标速度。PID 不输出与目标方向相反的力矩。每侧从发出非零 PWM 起监视按目标方向的净计数。持续同向请求时，累计 100 ms 未取得至少 2 个净计数则停止两轮并退出解锁，短暂滑行不清计时。以上为试验性软件阈值，低速、起动和滑行可能误触发，不能检测所有漏计或替代电气保护。APP/app_communication.c 处理校验失败、残帧超时 100 ms、接收错误及指令拒绝时停车。每秒增加独立 DRV,配置掩码,反馈故障掩码，TEL 未变。配置位 1/2/4/8 分别为驱动与方向、编码器、PID、输出与速度上限。反馈位 1/2 为左/右，保留到下次成功 ARM 或复位。tools/ground_station_gui.py 顶栏显示原因，诊断 3 秒过期。

Listings/car_v5.log 重建 0 错误 25 警告，Objects/car.hex 未烧录。V4 备份 work/before-v5-ace6f37a。python work/car_v5_verify.py 检查 HEX 校验、向量、默认拒绝解锁、DRV,15,0。仅在 Unicorn 内存中使用合成参数、模拟计数器和串口，跳过 IMU 总线，验证正反转、单侧和双侧反馈不足、噪声、停止、坏帧、截断、UART 错误、超速指令、调度超时、心跳及回绕。work/hb5_verify.py 通过。Tk 离线检查诊断解析、过期与错误数据、最小窗口、旧遥测、室内只读及手动操作通过。未打开实车串口，未执行硬件测试。

2026-12-19 用户要求停止编码器复测，沿用 333 RPM 规格，65 mm、1320 计数/圈、前进左负右正。用户反馈已处理编码器灯不亮，未确认修复后的双轮里程。本次仅更新 tools/ground_station_gui.py 与 tools/ground_station_demo.py。未连接实车、未改固件、未放行驱动、编码器或 PID。

地面站同时显示两轮速度和原始计数。运行 D:\gpt\car_demo.cmd 使用纯模拟模式。解锁后按住方向键按钮发送 SPEED，前后直行或内轮半速前进转弯，松开鼠标、移出按钮、窗口失焦或最小化时发送 STOP 并取消解锁。手动行驶时不允许下发航点，导航时禁止手动起步。实车手动轮速默认留空，只有 ready=1 且收到已解锁遥测才允许手动行驶。室内模式保持只读。模拟轮距 0.24 m、手动默认 0.4 m/s 仅用于演示。

Tk 离线验证四个方向、轮速与转向符号、无效输入、立即松手、失焦、移出、隐藏、关窗、ERR、坏帧、超时、心跳、航点到达、未就绪禁用和室内时间戳回绕重建起点。回放 car_v4_roll_20261219_000946.txt，室内约前向 0.439 m，未写串口。检查 1180×760、920×650 布局。尚未验证实车运动、制动或 5 米直线偏移。

2026-12-19 处理接触不良后，COM18 只读复测 D:\gpt\car_v4_retest_20261219_001925.txt，231 帧左通道始终 21，右通道 355 到 7131，IMU 有效，未解锁。随后 D:\gpt\car_v4_wheels_20261219_002116.txt 共 410 帧，左通道仍为 21，右通道范围 5671 至 7131。左通道为 TIM3 PA6/PA7，右通道 TIM4 PB6/PB7，需与实物接线核对。双轮里程尚未通过，不改轮径、标定或解锁设置。

2026-12-19 一米手推往返未通过双轮里程验证。D:\gpt\car_v4_1m_20261219_001216.txt 去程左 -5665、右 +2692，前约 7 秒左变化 3136 时右累计不变。D:\gpt\car_v4_back_20261219_001346.txt 回程左 +6459（标称 0.9992 m）、右 -7，右计数仅在 5593–5601 之间变化。两段遥测间隔 200 ms，IMU 有效，未解锁。需分辨右轮打滑、轮毂与轴相对滑动及右编码器信号问题。未改标定，勿按双轮均值调整轮径。保持动力断开。

2026-12-19 用户反馈已烧录 V4，COM18 115200 只读。D:\gpt\car_v4_rest_20261219_000821.txt 静置 130 帧，YAW 显示 0.00°。D:\gpt\car_v4_roll_20261219_000946.txt 手推 304 帧，间隔 200 ms，左轮变化 -2832、右轮 +2840，IMU 有效，ready=armed=0。末次轮动计数变化后 26.4 秒航向 -1.59° 到 -1.58°，5 秒后范围 -1.58° 至 -1.57°，无 CAL。未直接观测零偏恢复分支。Tk 室内回放估算前向 0.439 m、右向 -0.009 m，显示归零未改变坐标及原始角度。未实测地面距离，不能据此校准或判定直线精度。动力保持断开。

V4 正式程序 APP/app_navigation.c 在运动后连续稳定 5 秒尝试恢复一次零偏，两半均值差上限 0.06 °/s、偏差上限 0.32 °/s 为试验值，不回退已累积角度。无轮动反馈的匀速慢转仍可能被误判。地面站“航向显示归零”仅改相对角度显示，重连、重校准或数据过期后清除。Listings/car_v4.log 为 0 错误 25 警告。Unicorn 模拟正式 HEX 转动 90°、停车偏差 -0.206 °/s（恢复后 20 秒无新增漂移）、有轮动慢转、超时和读取失败通过。Tk 模拟归零和过期通过。未烧录，实车待验。动力保持断开，外部 5V 与 USB 分开使用。

地面站 --indoor 为只读手推估算模式，入口 D:\gpt\car_indoor.cmd。基于 TEL 左负右正累计计数差、65 mm、1320 计数/圈及 YAW 中点航向，右向和前向为正。断线、重校准或重设起点后重新建系。模拟两段一圈直角轨迹、超时、禁止发指令及 55 帧静止实车记录回放通过。两个地面站窗口并存时 COM18 拒绝访问，实时手推距离待核。无室内自动导航，动力保持断开。

上版已烧录。三轮自然停放两次各 100 帧，补偿后横滚均值 -0.2815°、-0.2726°，俯仰 -2.3981°、-2.3835°。合并修正零点至 -178.81675°、2.1924°。Listings/car_rest.log 0 错误 25 警告，Unicorn 回放两组均值残差均小于 0.01°，横滚跨界连续。新版 Objects/car.hex 待烧录实测。动力保持断开。

V3 已实车运行。换短前万向轮后静止 100 帧均值 Roll -178.5397°、Pitch 4.5832°，仅在 Car_GetStatus 补偿有效姿态，横滚跨界用 remainderf。后续回转静止 Pitch 约 2.07°，需复核停放重复性。整圈复测顺 363.40°、逆 361.76°，保留原比例。Listings/car_caster.log 0 错误 25 警告，HEX 2155 条记录校验和与 EOF 通过，Unicorn 执行 Car_GetStatus 验证零点、跨界和回转样例。补偿版待烧录，动力保持断开。

GPS 诊断版实车 COM18 收到有效报文累计 110 到 130，GGA 参与定位 0，尚无定位。之后正式版与独立 Yaw Probe 共用 APP/yaw_filter.h。正式版 IMU 10 ms，静止 5 秒自动标定，编码器变化或已解锁禁止学习，读失败、间隔超过 30 ms 或 GZ 超限后重新校准。YAW,CAL 或 YAW,相对度数 独立帧，顺时针为正，真北仍需手动输入，60 秒失效。保留运动锁定。换前万向轮铜柱后复核安装倾角，极慢转和倾斜仍有误差。

Listings/car_yaw.log 0 错误 25 警告，Listings/YAW/shared.log 0 错误 2 警告。正式 HEX Unicorn 模拟轮动中断校准、90° 转动、真北跨界与超时、采样超时及读失败通过。独立 work/yaw_verify.py 与 Tk 模拟相对航向显示通过。新版 Objects/car.hex 待烧录实测，动力电池断开，ISP 前断电拔 GPS TXD，烧录后断电接回 PA10。

GPS 诊断版已生成，待烧录。因车头万向轮过高，已停用下述临时姿态补偿，换柱后重新测量。USART1 PA10 9600 接收，每秒独立 GPSD 帧回传累计读取字节、通过校验的 G 系列 NMEA 报文数、GGA 参与定位卫星数（超过 2500 ms 或未知为 -1）。TEL 仍按 RMC 判定定位。地面站底栏显示诊断，3 秒过期清空。Listings/car_gps.log 0 错误 28 警告，HEX 2065 条记录校验及 EOF 通过，Tk 模拟旧版、未知、0、8 颗、坏帧和超时通过。实车 GPS 数据待核。烧录前断电拔 GPS TXD，烧录后断电接回 PA10。

标称参数版已烧录。COM18 三轮水平静止 100 帧，Roll 圆均值 -178.6388°，Pitch 5.9115°。抬车头 20 帧 Pitch 约 45.55°，确认抬头为正，未用量角器校准比例。APP/app_car.c 正式版对有效样本减去零点，横滚用 remainderf 处理跨界，左右倾斜符号待核。Listings/car_level.log 0 错误 28 警告，Objects/car.hex 2049 条记录及 EOF 校验通过，离线核算水平、跨界及抬头样例。补偿版待烧录实测，动力电池保持断开。

此前联合版已通过 COM18 收到姿态和计数。用户指定按 333 RPM 规格采用 11 PPR × 30 × 4 = 1320 计数/圈，按标称 65 mm 轮径、实测左负右正换算遥测轮速。原始计数保留。近期手转约 1610–1620 计数/圈，实际精度待核。Control_Ready 仍要求编码器、驱动、PID 放行，三项均 false。新版本尚待烧录。Listings/car_nominal.log 0 错误 28 警告，Objects/car.hex 2043 条记录校验及 EOF 通过，已核对两轮配置字节。

用户换至 L298N，PA0/PA1 对应 ENA/ENB，PB12–15 对应 IN1–4。动力断开时 COM18 已收到 IBT2 点动固件左右 RUN/DONE 和 STOP，未验证实际输出。单电机堵转 2.4 A，暂无可限流电源，保持动力断开。COM17 为板载下载口，ISP 前断电拔 GPS TXD。

正式版启用 MPU6050 采样，航向、驱动、编码器及 PID 标定仍未放行。地面站 ready=0 显示左右累计计数。Keil Target 1 生成 Objects/car.hex，Listings/car_joint.log 为 0 错误 28 警告，2044 条 HEX 校验和及 EOF 通过。Tk 模拟回传显示左右计数及姿态，默认 Python 缺 pyserial，实车可用 PowerShell 读 COM18。尚待烧录及实测。

## 2026-12-16 相对航向测试

- 初版 IMU Probe 已由用户烧录，0x68 可读。芯片朝下，实测从车顶看顺时针转动时 GZ 为正，车头轴向未知。COM12 静止采集 30 秒共 59 组，三轴角速度均值为 -0.2993、1.5737、0.5715 °/s，Y 轴有波动。记录在 D:\gpt\MPU6050_static_30s_20261216.csv，未写入正式标定。
- 独立工程 yaw_probe.uvprojx，目标 Yaw Probe，入口 APP/yaw_probe.c，产物 Objects/YAW/yaw_probe.hex。Keil 重建 0 错误 2 警告，见 Listings/YAW/build.log。尚未烧录验证。保持动力断开，PWM 为零。水平静止采 500 次，输出三轴零偏，减去 Z 零偏后按时间积分，顺时针为正。YAW 是从本次校准起的相对转角，不代表真北。读失败、间隔过长或超量程后重新校准，慢速匀转可能误作零偏。抬车头保持静止读取 dAX、dAY 可判断前向轴。

## 2026-12-16 MPU6050 独立测试

- `imu_probe.uvprojx` 目标 `IMU Probe`，入口 `APP/imu_probe.c`，输出 `Objects/IMU/imu_probe.hex`。复用 MPU6050 驱动，增加只读地址查询 Mpu6050_Address。正式版 imu_enabled 仍为 false。上电保持 PWM=0，无电机动作指令。测试时断开电池和动力电源，ISP 下载前断电暂时拔掉 GPS TXD 到 PA10。
- PB10=SCL、PB11=SDA，模块 3.3 V，上拉电平须匹配。自动探测 0x68/0x69，WHO_AM_I 必须为 0x68。USART2 PA2 经外接 TTL 以 115200 8N1 约每半秒发一行 IMU OK，A、G 分别为传感器 XYZ 加速度和角速度，ROLL/PITCH 为加速度估角。初始化或读取失败每秒重试。最新端口为 CH340K COM17 下载、CH340 COM12 监视，重新插拔后核对。
- 本次 Keil 重建 0 错误 2 警告（Motor_State 对齐和 RTE 声明），见 `Listings/IMU/build.log`。尚未烧录、实测或标定。此前 HB5 已收到用户反馈 PONG、左右 RUN/DONE，待机信号电压正常，动力断开，未验证真实 PWM 或带电动作。

## 2026-12-16 双 H 桥版本

- 原来回传 `BENCH READY PWM=0` 和 `DONE L=0 R=0` 的是工程外的旧双轮测试程序。新程序入口 `APP/bench_main.c`，独立工程 `hbridge_bench.uvprojx`，目标 `HBridge Bench`，烧录文件 `Objects/HB5/hbridge_bench.hex`。与正式工程共用 BSP 和 RTE，分开编译。见 [烧录和指令表](HB5使用说明.md)。
- 新台架程序 115200 8N1，空闲每 2 秒回传 `HB5 READY PWM=0 5000Hz`。PING 查状态，双轮计数持续静止 120 ms 后 BARM 授权单次动作，10 秒后失效。JOGL 或 JOGR 一次只驱动一侧正向 200‰、300 ms，输出前重置双侧计数。STOP 随时刹车并解除授权。旧 JOG2 无效。没有闭环、导航或连续驱动。20% 和 300 ms 是本次台架限制，未实测起动阈值。
- 两个工程共享 5 kHz PWM 和 00 刹车。5% 以下停止，95% 以上限幅。换向记忆跨 STOP 保留，上一段驱动期间需要有编码器计数变化。刹车 120 ms 且该侧连续 120 ms 采样无变化后才允许反向。采样中断超过 20 ms 会清除静止时间。每轮独立，等待时清除对应 PID 状态。静止判定是计数推断，不能排除机械滑动或编码器中途掉线。正式工程未修改放行标志。
- Keil 5.36 / AC6.16 最终重建成功。台架 0 错误 4 警告（结构体对齐、RTE 声明），见 `Listings/HB5/build.log`。正式 Target 1 为 0 错误 28 警告（另有浮点数比较），见 `Listings/car_rebuild.log`。旧 `Listings/build.log` 是历史记录。本机隔离环境启动 ARMASM 可能有 0x26F，使用本机 Keil 正常环境完成汇编和链接。
- 两份 HEX 已核对记录校验、Flash 区间、栈、复位、SysTick 和 USART2 向量。Unicorn 离线执行 HEX 中的台架主循环和正式版电机函数，模拟 72 MHz、时基、串口缓冲区和编码器寄存器。覆盖 PING、未授权、旧命令拒绝、坏帧、两侧点动、STOP、超时、UART 错误、调度延迟、时间戳回绕、占空比边界、换向、无反馈和独立通道。检查脚本为 `work/hb5_verify.py`，依赖本次构建的 map 和 Unicorn 2.1.4。原工程涉及的源码和旧正式产物备份在 `work/before-hbridge-20261216`。
- 尚未烧录，未验证真实 PWM、复位电平、轮向、刹车效果或动力供电。板载 CH340K 与 GPS 共用 PA10，ISP 前断电拔掉 GPS TXD。使用外接 TTL 时断开 HC-05 串口线。最近板载下载口 COM16、外接 TTL COM11，端口以实机为准。

## 硬件清单

| 硬件 | 当前信息 | 待核实 |
| --- | --- | --- |
| 主控 | STM32F103RCT6，LQFP64，Cortex-M3，256 KiB Flash，48 KiB SRAM | 实板晶振频率、引脚引出、复位时电平和 SWD |
| 电机与编码器 | 两只 JGB37-520BTC，圆形输出轴，带霍尔编码器 | 额定电压、减速比、启动及堵转电流、各线功能、编码器供电和输出类型、输出轮每圈有效计数 |
| 双路驱动 | 已替换为 7 A 双 H 桥光耦输入板，按 E:\双H桥电机驱动模块7A160W 说明书适配 | 需核对实板版本及丝印、复位/断电电平、限流保护和安装绝缘 |
| GPS | u-blox NEO-7M，固件使用 RMC 和原厂 UART 起始配置 9600 8N1 | 模块板版本、板级供电和信号电平、实际波特率、报文及定位精度 |
| 姿态 | MPU6050，7 位 I²C 地址由 AD0 决定，固件探测 0x68/0x69 和 WHO_AM_I | 模块板、上拉电源、电平、安装方向、陀螺零偏和航向符号 |
| 无线 | 预留透明串口链路，具体无线模块待选定 | 型号、供电、电平、地面端串口及波特率。115200 8N1 是本工程台架协议配置 |
| 电源 | 电池标签 11.1 V 2000 mAh，调试时主控用 USB，动力端断开 | 持续和瞬态能力、BMS、保险、降压及隔离 |
| 底盘 | 已组装亚克力上板，轮径报告 66 mm，手转前进五圈右 +6562、左 -6575 | 有效轮周、轮距、轮向、安装和负载待复核，未写入标定 |

## STM32 引脚和资源

| 功能 | 引脚或资源 | 当前用途 |
| --- | --- | --- |
| 左、右 PWM | PA0/TIM2_CH1、PA1/TIM2_CH2 | 默认映射，5 kHz，ENA1、ENA2 |
| 左电机方向 | PB12、PB13 | GPIO 输出 |
| 右电机方向 | PB14、PB15 | GPIO 输出 |
| 左编码器 A/B | PA6、PA7 / TIM3_CH1/CH2 | 16 位编码器模式 3 |
| 右编码器 A/B | PB6、PB7 / TIM4_CH1/CH2 | 16 位编码器模式 3 |
| GPS | PA9/USART1_TX、PA10/USART1_RX | 默认映射。固件接收 RMC，PA9 预留 |
| 地面站／无线 | PA2/USART2_TX、PA3/USART2_RX | 默认映射，仅用 TX/RX |
| MPU6050 | PB10/SCL、PB11/SDA | 开漏 GPIO 实现软件 I²C，现配置默认禁用 |
| 调度及微秒延时 | SysTick、DWT CYCCNT | 1 ms 时基，10 ms 控制，20 ms IMU，200 ms 遥测 |
| 下载调试 | PA13/SWDIO、PA14/SWCLK、NRST | 保留 |

此方案沿用 TIM2/3/4 和 USART1/2 的默认映射。PB6/PB7 已被 TIM4 占用，与默认 I²C1 及重映射 USART1 冲突。PA2/PA3 已分给 USART2，TIM2_CH3/4 禁用。PB10/PB11 也可复用 I²C2 或 USART3，本版只分配给软件 I²C。PB12–PB15 已分配给电机方向，PA6/PA7 已分配给编码器，预留这些外设时须重新检查 SPI2 和默认 SPI1 的复用冲突。硬件 I²C1 如需启用，可评估 PB8/PB9 重映射和板级连通性。

参考资料包括 [STM32F103RC 数据手册](https://www.st.com/resource/en/datasheet/stm32f103rc.pdf)、[RM0008](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)、[NEO-7 数据手册](https://content.u-blox.com/sites/default/files/products/documents/NEO-7_DataSheet_%28UBX-13003830%29.pdf)和 [MPU6050 寄存器手册](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)。

## Keil 环境

- 工程入口 `D:\c51project\car\car.uvprojx`，目标 `Target 1`，设备 `STM32F103RC`。
- ARM IDE 为 `D:\stm32\core\UV4\UV4.exe`，本机版本 5.36.0.0，目标使用 Arm Compiler 6.16。C51 安装与本工程无关。
- `D:\stm32\core\TOOLS.INI` 中 `RTEPATH = D:\stm32\packs`。STM32F1xx_DFP 2.2.0 和 2.4.1 均已安装，工程绑定 2.4.1 和 ARM CMSIS 5.8.0。
- Flash 区从 `0x08000000` 起，长度 `0x40000`；SRAM 从 `0x20000000` 起，长度 `0xC000`。启动文件栈预留 4 KiB。运行时以 CMSIS 的 `SystemCoreClockUpdate()` 为准，实际 HSE 仍需实板测量。
- 从项目根目录可用 `D:\stm32\core\UV4\UV4.exe -r car.uvprojx -t "Target 1" -o Listings\build.log` 重建。可执行文件拟输出到 `Objects\car.axf`。本轮没有烧录。

## 架构、文件和进度

| 位置 | 职责与状态 |
| --- | --- |
| `main.c`、`USER/car_config.h` | 保留 `Car_Init/Car_Task` 入口，集中定义硬件配置类型 |
| `BSP/bsp_motor.c/.h` | TIM2 独立通道和方向 GPIO，零输出刹车，换向有 120 ms 和编码器静止保护 |
| `BSP/bsp_encoder.c/.h` | 保留双 16 位正交计数与回绕差分，累计值改为饱和。原二进制误命名文件保存在 `BSP/bsp_encoder.h.original` |
| `BSP/bsp_timer.c/.h`、`BSP/bsp_uart.c/.h`、`BSP/bsp_frame.c/.h` | 时基、UART IRQ 收发缓冲、带 XOR 校验的文本帧与字段解析 |
| `BSP/bsp_gps.c/.h`、`BSP/bsp_mpu6050.c/.h` | RMC 定位和失效时效，MPU6050 识别和采样。横滚、俯仰为加速度估计，运动中会受线加速度影响 |
| `APP/app_car.c/.h`、`APP/app_control.c/.h` | 状态机和调度、轮速换算、双轮速度 PID、控制间隔和链路失效处理。实车参数集中在 `app_car.c` 的 `car_config` |
| `APP/app_navigation.c/.h`、`APP/app_communication.c/.h` | 单航点差速导航、串口指令与回传。航向需由地面站输入真北参考初始角，校准后的 Z 轴陀螺推算，60 秒过期；GPS 位置 2.5 秒无新有效 RMC 即过期 |
| `tools/ground_station.py` | 命令行地面站，提供手动轮速和航点指令、遥测、CSV，并复用同一套串口帧解析 |
| `tools/ground_station_gui.py`、`tools/ground_station_demo.py` | 图形地面站与模拟串口。实时显示 GPS 位置与轨迹、车身航向、横滚和俯仰、左右轮速。图面选点可下发经纬度航点 |
| `car.uvprojx`、`car.uvoptx`、`car.uvguix.*`、`DebugConfig/`、`RTE/` | 原 Keil 工程、选项、界面配置和 CMSIS/Device 组件，APP/BSP/USER 已加入构建 |
| `Listings/`、`Objects/` | 本机日志及构建产物 |

RTE 包含 `_Target_1/RTE_Components.h`、`Device/STM32F103RC/RTE_Device.h`、`Device/STM32F103RC/startup_stm32f10x_hd.s`、`Device/STM32F103RC/system_stm32f10x.c`。调试寄存器配置见 `DebugConfig/Target_1_STM32F103RC_1.0.0.dbgconf`。

2026-12-06 已完成工程审计、固件模块和地面站初版。µVision 配合 ARMCLANG 将 12 个项目 C 文件及 1 个 RTE C 文件编译成 ARM 目标文件，项目源码也通过独立的 `-Wall -Wextra -Werror` 检查。Keil 重建记录 1 个错误和 27 个警告，警告涉及结构体填充、零速度比较及 RTE 的全局变量声明。Windows 启动 ARMASM 时报告 0x26F（无效的系统 DLL 重定位），单独启动 ARMLINK 也复现，未生成 AXF。见 `Listings/build.log`。

电脑端用模拟串口字节流验证了帧校验、坏包丢弃、分片接收和 GPS 轨迹去重。实际串口、无线链路和实车运行待验证。MSVC 主机端固件逻辑测试因本机缺少 Windows SDK 的 UCRT 头文件未执行。

2026-12-06 图形地面站已接入现有协议。用 Tk 窗口和模拟串口验证了两种窗口尺寸的控件可见性、图面坐标转换、解锁、点击下发 `TARGET`、模拟到达、遥测超时停车和轨迹 CSV。

待完成 Keil 汇编和链接、模块实际接入、驱动和电池选型、编码器实测与调参、无线联调、逐项台架与实车验收。编码器测量尚无轮周和有效计数时，遥测只可用原始计数，速度字段为零；`ready=0` 表示运动配置尚未放行。

## 硬件安全限制

1. 复位后目标速度为零，必须先完成编码器、驱动和 PID 标定，固件才接受显式 `ARM`。默认配置这三项均未放行。外部驱动 EN 必须在 MCU 复位、高阻、失电、调试暂停等工况有经过验证的安全状态，并保留独立断开电机电源的手段。
2. 编码器线序、供电和输出电平均确认后才安排接线通电。区分编码器转轴与减速箱输出轴，手转输出轮整圈测量实际四倍频计数与方向。采样间隔内计数绝对变化应小于 32768，测试最高转速和调度延时余量。
3. 新驱动板说明书要求信号侧接 3.3 V 参考，信号地与 PGND 隔离。DC-120533A 输入外圈和输出地实测导通，禁止借此把信号地与动力地接通。厂家标注输入悬空为高、方向 00 刹车、11 悬空，PWM 上限 10 kHz、最小脉宽 10 µs，反向前刹车至少 100 ms 且实际停稳。检查实板上电、掉电、复位和线缆断开时的电平，未确认前断开动力。不可仅靠双面胶固定后带电跑车，驱动掉电时勿高速拖动电机。
4. `STOP`、控制周期超过 20 ms、接收错误、心跳超时 1 秒、导航定位或航向失效均退出相应运动，重新运行需明确解锁。软件停机依赖 MCU 运行，不替代台架物理急停。
5. GPS 厂设和 MPU6050 芯片地址已查资料，实际载板供电、逻辑电平、拉电阻和无线配置须单独确认。目标点导航为人工监护下的单点控制，测试场地应空旷且有隔离。

## 调试与开发规范

1. 先恢复本机 ARM 汇编和链接工具，确认 `Target 1` 完整重建，再在电机动力电源隔离的条件下检查复位 EN、电机 PWM/方向、串口、原始编码器计数和调度时序。核实调试器和下载配置后才执行下载。
2. 根据电机铭牌、供应商资料和测量结果确定驱动及电源。编码器电气核对后测每轮有效计数、轮周、轮距及方向；选定驱动后，在可限流并有物理急停的台架上采集每轮阶跃响应，记录增益、占空比和轮速限值。按实测值填写配置并从低速逐项验收，逐个检查正反转、停机和失联。
3. 独立核验 GPS 实际 NMEA、电平，核验 MPU 载板和安装后开启 `imu_enabled`。静止记录陀螺零偏并核实 Z 轴与车身转向符号。先验证遥测和轨迹，再在已知真北初始方向、有效定位及人工监护下验证航点导航。
4. 保留当前工程和 RTE 结构。新增源文件应在正确分组登记并更新包含路径；在 BSP 维护资源和寄存器职责，在 APP 维护状态、调度与控制。记录硬件假设、校准来源和实际验证范围。
5. PID 参数以轮速 m/s 为输入、PWM 千分比为输出。不要填入未经测量的电机、编码器、PID 或电源参数。改通信或控制时同时检查停机、超时、时间戳回绕和包损坏。

### 电脑地面站协议

使用 Python 和 `pyserial`。例如 `python tools/ground_station.py --port COM5 --track track.csv`，端口按实际系统选择。有线和无线透明串口使用相同协议。命令是 `arm`、`stop`、`heading <真北顺时针度>`、`speed <左 m/s> <右 m/s>`、`target <纬度> <经度> <m/s>`。先在未解锁时设置航向，然后解锁和下发航点。截止时间内地面站每 250 ms 发送 `KEEP`，退出时发送 `STOP`。

帧为 `$PAYLOAD*HH\r\n`，`HH` 是载荷字节 XOR 的两位十六进制。串口载荷为大写命令和逗号分隔参数。命令回送 `ACK` 或 `ERR`，成功的 `KEEP` 无回复。遥测 `TEL` 字段顺序见地面站的 `TEL_FIELDS`，包括准备状态、运动状态、原始计数、轮速、定位有效性、经纬度、姿态、航向和 fix 时间戳。遥测模式 0 待机、1 手动、2 导航、3 已到达。

### 图形地面站

- 模拟演示运行 `python tools/ground_station_gui.py --demo`。模拟模式使用 Python 自带 Tkinter，在窗口内解锁后点击图面即可查看轨迹更新与到达状态。
- 实车使用 `python tools/ground_station_gui.py --port COM5 --track track.csv`，串口按实际设备修改，`--track` 可省略。图面以首个有效 GPS 定位为原点并按米显示。点选时转换回经纬度下发。鼠标滚轮用于缩放，“回到车辆”用于重定位视图。
- 在未解锁时输入并设置已知的真北航向，填写标定范围内的导航速度。取得有效定位、有效航向并解锁后点击图面可下发航点。提前选定目标时，可在解锁后使用“发送航点”。到达状态以固件遥测为准。
- “停止”按钮和 Esc 发送 `STOP`。遥测超时、断开连接和关闭窗口时停止心跳，并尝试发送 `STOP`。当前使用 GPS 航点，几米级场地的本地里程计定位待实现，实车到达精度待验证。

## 2026-12-17 HC-05 航向监视
tools/yaw_monitor.cmd 启动独立只读航向仪，默认 COM18 115200，可传端口参数。解析测试通过，窗口实测两秒内从 -0.87° 刷新到 -0.83°。运行时独占串口。Yaw Probe 已实测，正式固件未改。旧电池疑似受损，勿使用或充电。驱动反接冒烟，保持动力及控制线断开，待专业检测。

## 2026-12-17 航向测试 V2
APP/yaw_probe.c 独立 Yaw Probe 重建 0 错误 2 原有警告，Objects/YAW/yaw_probe.hex 同版副本 yaw_v2.hex。旧版保存在 work/yaw_v1_1217。正式控制不变。校准 5 秒，编码器任一变化重试，运行时轮动禁止零偏学习。250 ms 窗口均值 0.08 °/s、瞬时 0.65 °/s 为试验值，静止 1 秒后暂停累计并按 2.5% 跟踪偏差。无轮动时极慢旋转可能漏计。未融合轮距。work/yaw_verify.py 在 HEX 上模拟 600 秒静止、正反转、0.2 °/s 慢转、轮动通过。未烧录，10 分钟实测待完成。电池与驱动板保持断开，ISP 前断电拔 GPS TXD，校准时水平静置。

## 2026-12-17 航向测试 V3
V2 实车经 HC-05 窗口记录，初始静置 10 分钟首尾 -0.01°，手转回位后另测 60 秒 +0.79°，未确认原因。旧版备份 work/yaw_v2_1217。APP/yaw_probe.c 仍开机水平静置校准，运行时将固定倾角和加速度变化分开，保留大倾斜和轮动保护。V3 另发状态、BZ 及最近半秒最后一次中断原因。tools/yaw_monitor.ps1 重开后显示，兼容 V2。无电机平衡控制，固定倾角仍有投影误差，极慢转可能被误判。Keil Yaw Probe 0 错误 2 原有警告，Objects/YAW/yaw_v3.hex；work/yaw_verify.py 验证 HEX 静置、转动、轮动、倾斜和诊断，窗口解析自测通过。尚未烧录或实测 V3。旧电池停用，冒烟驱动动力和控制均断开，车架需稳定支撑。

## 2026-12-17 纯双轮自平衡方向
用户确认无第三支撑，车头或尾触地，目标纯两轮自平衡。独立 tilt_probe.uvprojx / Tilt Probe，APP/tilt_probe.c，Objects/TILT/tilt_probe.hex。Keil 重建 0 错误 2 警告。work/tilt_verify.py 使用 Unicorn 模拟时钟、外设、串口和格式化，检查 HEX 入口仅调用电机初始化和停止、Y 轴正负10度以及读取失败后重新校准。尚未烧录，未验证车体轴向。仅 USB，断开电池和驱动全部接线，ISP 前拔 GPS TXD；关航向窗口释放 COM18。临时支撑水平静止 5 秒，抬车头确定 X/Y 与符号，零位非重心平衡点。现驱动说明要求换向前制动至少 100ms 且停稳，原固件保护保留，不可直接用于主动平衡；需重新评估驱动、供电、机械、防跌与急停后开发闭环。

## IBT-2 三轮差速台架
用户改用双驱动轮加万向轮，计划两块 IBT-2。独立 ibt2_bench.uvprojx 使用 APP/ibt2_bench_main.c 和 BSP/bsp_motor_ibt2.c，参见 IBT2使用说明.md。PA0/PA1 使用 PWM 控制各板双 EN，PB12–15 控制 RPWM/LPWM。禁能时可能滑行。驱动侧应有外部 EN 下拉，复位、掉电和断线电平须实测。沿用点动帧、单轮限时及编码器静止保护。旧驱动和可疑电池保持断开。正式控制暂未迁移。尚未烧录及验证实物。
IBT2 Bench 已用本机 Keil 完整重建，0 错误 4 警告，产物 Objects/IBT2/ibt2_bench.hex。HEX 逐行校验及结束记录通过。构建日志 Listings/IBT2/build.log。

## 正式工程迁移至 IBT-2
car.uvprojx 的 Target 1 改用 BSP/bsp_motor_ibt2.c，与独立点动工程共享。按三轮差速布置，现有左右 PWM 接各板双 EN，方向 GPIO 接 RPWM/LPWM。停车为禁能，实车可能滑行。保留静止换向保护和原有运动解锁门槛，驱动、编码器、PID 放行仍为 false。未填写新标定参数。Keil 完整重建 0 错误 28 警告，见 Listings/car_ibt2_rebuild.log。Objects/car.hex 记录校验及 EOF 通过。旧工程和产物备份于 work/before-ibt2-formal。尚未烧录或实测。接线和复位检查见 IBT2使用说明.md。
