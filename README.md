# 扳手腕对抗装置（STM32F405）

一台用于腕力对抗训练/竞赛的机电装置：测量施加在手柄上的力矩和转角，用磁粉制动器提供可编程的阻力，通过串口接受上位机的目标力矩并回传状态。

当前处于**未标定**状态。固件启动后将 PA6 置高，向板上的反相转换电路请求 0 V。可在台架上通过 Keil Watch 手动设置输出。闭环需要填入实测标定值后才能启用。

## 硬件构成

| 部件 | 型号/接口 | 固件位置 |
|---|---|---|
| 主控 | STM32F405RGTx，168 MHz | `Core/` |
| 力矩采集 | 应变桥 + AD8221 仪表放大，PC4 / ADC2_IN14 | `Myproject/torque.c` |
| 角度编码 | TLE5012B 磁编码器，SPI2（PB12–PB15） | `Myproject/angle.c` |
| 阻力输出 | 磁粉制动器，TIM3_CH1 / PA6，10 kHz 低电平有效 PWM | `Myproject/pwm_control.c` |
| 上位机链路 | USART3（PB10/PB11），115200 8N1，CRC-16 校验帧 | `Myproject/link.c` |
| 力矩和角度遥测 | USART1（PB6/TX），460800 8N1，可通过蓝牙透传 | `Myproject/sensor_stream.c` |

力矩通道的电路与标定方法见 [torque_circuit_calibration.md](haptic_minimal/torque_circuit_calibration.md)。

蓝牙示波器支持经典蓝牙 COM 和 BLE 通知。接线、依赖和启动方法见 [USART1 遥测与蓝牙示波器](haptic_minimal/闭环联调.md#usart1-遥测与蓝牙示波器)。

## 控制逻辑

`Myproject/controller.c` 是一个不依赖 HAL 的状态机，便于离线仿真：

- **状态**：STOPPED / RUNNING / FAULT；**模式**：OFF / INITIAL / FEEDBACK / LOCKED
- **前馈**：按有效目标力矩查实测的「力矩 → 占空比」表得到基础电流
- **反馈**：比例 + 积分（`kp_a_per_nm`、`feedback_a_per_nm_s`），带静态闸门和抗饱和
- **锁定**：玩家被按住且不再移动时冻结电流上限、把有效目标收到「实测力矩 + 余量」；玩家突破后重新接管，缓慢蠕变时按步长补力矩

联调流程和参数含义见 [闭环联调.md](haptic_minimal/闭环联调.md)。

## 目录结构

```
haptic_minimal/
├── Core/                  HAL 工程骨架（时钟、中断、main）
├── Drivers/               ST 官方 HAL 与 CMSIS
├── Myproject/             应用层：力矩、角度、PWM、控制器、串口协议
├── MDK-ARM/               Keil 工程（构建产物不入库）
├── sim/                   控制律离线孪生与被控对象模型
├── tools/                 命令行构建脚本、报文工具
├── 闭环联调.md
└── torque_circuit_calibration.md
```

## 构建

**Keil**：打开 `haptic_minimal/MDK-ARM/haptic_minimal.uvprojx`，使用 ARM Compiler 6，按 F7 编译。

**命令行**（需要 Keil 的 ARMCC，默认路径 `D:\Keil_v5`，可用 `KEIL_ROOT` 覆盖）：

```bash
bash haptic_minimal/tools/build_armcc.sh          # 增量编译 + 链接 + 生成 hex
bash haptic_minimal/tools/build_armcc.sh --clean  # 全量重建
```

命令行脚本使用 ARM Compiler 5，默认把产物写在临时目录。

## 离线仿真

`controller.c` 是纯逻辑、无 HAL 依赖，`sim/` 目录里有一份按行转写的 Python 孪生加上磁粉制动器/玩家的被控对象模型，可以在上机之前比较控制律：

```bash
cd haptic_minimal/sim
python run.py                    # 当前固件的控制律
python run.py --variant integral # 改造前的纯积分律，做对照
python run.py --sweep            # kp/ki 网格搜索
```

细节见 [sim/README.md](haptic_minimal/sim/README.md)。

## 当前进度

- [x] 力矩、角度、PWM、串口驱动与状态机
- [x] 故障位、超时、目标失联、输出校验等安全保护
- [x] 控制律离线仿真与增益整定
- [ ] 力矩零点与斜率实测标定
- [ ] 制动器「力矩-电流」曲线实测（`brake_curve`）
- [ ] 角度基准、行程与速度上限标定
- [ ] 串口链路启用（`HAPTIC_ENABLE_USART3`）
- [ ] 台架急停、断线响应验证后启用闭环（`HAPTIC_COMMISSIONED`）

## 安全提示

磁粉制动器在闭环下会按目标力矩持续加阻。启用 `HAPTIC_COMMISSIONED` 或台架 PWM 之前，必须确认独立急停有效、机械行程限位可靠、断线时制动器行为已知。
