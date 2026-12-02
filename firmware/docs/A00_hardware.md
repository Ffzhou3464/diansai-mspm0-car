# A00 硬件资源分配

主控为嘉立创地猛星 MSPM0G3507，LQFP-48。下表按核心板两排引出的实际 IO 丝印记录当前固件驱动占用。排针位次从 Type-C 端起算，电源脚不计入 IO 数量。

## 当前驱动 IO

| 模块 | 核心板丝印 | MCU 引脚 | 外设/方向 | 备注 |
|---|---|---|---|---|
| 无线串口 UART1 | A08 | PA8 | UART1 TX | 460800 baud，8N1 |
| 无线串口 UART1 | A09 | PA9 | UART1 RX | 460800 baud，8N1 |
| 八路灰度 | A13 | PA13 | AD0 GPIO 输出 | |
| 八路灰度 | A15 | PA15 | AD1 GPIO 输出 | |
| 八路灰度 | A16 | PA16 | AD2 GPIO 输出 | |
| 八路灰度 | A17 | PA17 | OUT GPIO 输入 | |
| IMU660RB | B09 | PB9 | SPI1 SCK | 4 MHz，Mode 3 |
| IMU660RB | B08 | PB8 | SPI1 PICO / MOSI | |
| IMU660RB | B07 | PB7 | SPI1 POCI / MISO | |
| IMU660RB | A12 | PA12 | GPIO CS | |
| 电机 A | A22 | PA22 | TIMG6 CCP1 / PWMA | 20 kHz |
| 电机 A | B20 | PB20 | GPIO AIN1 | |
| 电机 A | B24 | PB24 | GPIO AIN2 | |
| 电机 B | B19 | PB19 | TIMG7 CCP1 / PWMB | 20 kHz |
| 电机 B | A23 | PA23 | GPIO BIN1 | |
| 电机 B | A02 | PA2 | GPIO BIN2 | 板上 ROSC 网络引脚 |
| 电机驱动 | A27 | PA27 | GPIO STBY | |
| 编码器 1 | B18 | PB18 | GPIO 输入 E1A | 上拉，中断计数 |
| 编码器 1 | B06 | PB6 | GPIO 输入 E1B | 上拉，中断计数 |
| 编码器 2 | B02 | PB2 | GPIO 输入 E2A | 上拉，中断计数 |
| 编码器 2 | B03 | PB3 | GPIO 输入 E2B | 上拉，中断计数 |

当前共分配 21 根引出 IO。按核心板排针映射，排针共引出 32 根 GPIO，未分配的 11 根为 PA0、PA1、PA7、PA14、PA18、PA21、PA24、PA25、PA26、PA28、PA31。PA0/PA1 为开漏 IO，PA14 接板载用户灯，PA18 接板载 BSL 按键。

## 拓展板接口分配

下表为拓展板连接器的实际焊盘顺序；针脚序号按 PCB 丝印/封装编号，不代表核心板排针位次。

| 接口 | 针脚顺序 | 信号与核心板连接 | 备注 |
|---|---|---|---|
| H3 无线串口 | 1–4 | GND、PA9（模块 TX）、PA8（模块 RX）、3V3 | UART1；模块 TX 接 MCU RX，模块 RX 接 MCU TX |
| H2 八路灰度 | 1–6 | GND、PA17（OUT）、PA13（AD0）、PA15（AD1）、PA16（AD2）、+5V | AD0/AD1/AD2 为 MCU 输出，OUT 为 MCU 输入 |
| H1 IMU660RB | 1–8 | 3V3、GND、PB9（SCK）、PB8（MOSI/SDI）、PB7（MISO/SDO）、PA12（CS）、NC（INT1）、NC（INT2） | SPI1，4 MHz，Mode 3；INT1/INT2 预留焊盘但当前未接 MCU |
| J_CTRL 电机驱动控制 | 1–7 | PB19（PWMB）、PA2（BIN2）、PA23（BIN1）、PA27（STBY）、PB20（AIN1）、PB24（AIN2）、PA22（PWMA） | 按当前 PCB 与固件映射；接驱动板时逐项按信号名核对 |
| J_ENC 编码器/驱动电源 | 1–7 | PB2（E2A）、PB3（E2B）、PB18（E1A）、PB6（E1B）、ADC（NC）、GND、5V（NC） | ADC 与 5V 焊盘当前不接拓展板电源或 MCU；编码器四路接固件对应 IO |
| J5 电源输入 | 1–2 | BAT_12V、GND | 外接电池输入 |
| SW1 电源开关 | — | BAT_12V 经开关后成为 VIN_12V | 电池正极先经过开关，再到 MP1584 降压模块输入 |
| MP1584 降压模块焊盘 | P1、P2、P3、P4 | P1=VIN_12V，P2=+5V，P3=GND，P4=GND | 外接固定 5V 模块；公共地。核心板 3V3 由核心板供给 |

### 编码器接口顺序

J_ENC 按当前 PCB 定义为 E2A、E2B、E1A、E1B、ADC、GND、5V；固件编码器 IO 映射与此前四个信号一致。轮趣随附的 D153C 资料顺序为 E2B、E2A、E1B、E1A、ADC、GND、5V，与 PCB 前四脚次序不同。因此 PCB 顺序保持不变；连接该驱动板时按信号名逐线对应，不能直接按针脚序号对插。J_ENC 的 ADC 和 5V 仍为 NC。

## 排针丝印索引

| 从 Type-C 端计数 | 一排 | 另一排 |
|---:|---|---|
| 1–3 | GND、3V3、+5V | GND、3V3、+5V |
| 4 | B07 · IMU MISO | A12 · IMU CS |
| 5 | B06 · 编码器 1 B 相 | A13 · 灰度 AD0 |
| 6 | A09 · UART1 RX | A14 · 空闲 / 板载用户灯 |
| 7 | A08 · UART1 TX | A15 · 灰度 AD1 |
| 8 | B03 · 编码器 2 B 相 | A16 · 灰度 AD2 |
| 9 | B02 · 编码器 2 A 相 | A17 · 灰度 OUT |
| 10 | A07 · 未分配 | A18 · BSL 按键 |
| 11 | B18 · 编码器 1 A 相 | B08 · IMU MOSI |
| 12 | B19 · 电机 PWMB | B09 · IMU SCK |
| 13 | B20 · 电机 AIN1 | A21 · 未分配 |
| 14 | B24 · 电机 AIN2 | A22 · 电机 PWMA |
| 15 | A02 · 电机 BIN2 | A23 · 电机 BIN1 |
| 16 | RST | A24 · 未分配 |
| 17 | A31 · 未分配 | A25 · 未分配 |
| 18 | A28 · 未分配 | A26 · 未分配 |
| 19 | A01 · 未分配 | A27 · 电机 STBY |
| 20 | A00 · 未分配 | GND |

## 资源备注

- 灰度 AD0 使用 PA13；PA14 释放为固件空闲引脚，核心板仍将其连接到板载用户灯。
- PA2 用作电机 BIN2，同时是芯片 ROSC 引脚，需结合核心板电路确认对 GPIO 输出的影响。
- SPI1 物理引脚 PB7、PB8、PB9 未与核心板板载 W25Q32 所用的 PB14–PB17 重叠，但共享 SPI1 外设控制器。若固件启用板载 Flash 驱动，需协调 SPI1 初始化和事务访问。
- PA10 未作为本固件外设 IO 使用，核心板 USB-UART/BSL 通道仍连接该脚。
- TIMG12 由主程序用作内部微秒时基，无外部引脚分配。

## 代码依据

- SysConfig 分配：`empty.syscfg` 及生成文件 `Debug/ti_msp_dl_config.h`。
- 电机与编码器映射：`hardware/motor.c`、`hardware/encoder.c`。
- IMU SPI 与 CS：`hardware/IMU660RB/imu660rb.c`。
- 初始化与运行调用：`empty.c`。
