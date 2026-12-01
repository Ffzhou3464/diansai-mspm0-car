# MSPM0G3507 固件工程

本目录是嘉立创地猛星 MSPM0G3507（LQFP-48）CCS 工程，应用入口为 `empty.c`，SysConfig 配置为 `empty.syscfg`。

## 模块结构

- `hardware/IMU660RB/`：SPI1 陀螺仪驱动、姿态解算、校准协议、错误码和 UART 发送队列。
- `hardware/motor.c`、`motor_test_protocol.c`、`hardware/encoder.c`：双路电机、测试协议和四倍频编码器反馈。
- `hardware/grayscale/`：8 路灰度采集。
- `hardware/tests/`、`hardware/IMU660RB/tests/`：电机与 IMU 的离线主机测试。
- [硬件资源分配](docs/A00_hardware.md)：引脚和外设唯一事实表。
- [IMU 校准协议](hardware/IMU660RB/docs/校准协议与接入说明.md) 与 [错误码表](hardware/IMU660RB/docs/错误码登记表.md)：串口协议与诊断说明。

## 测试和构建

从仓库根目录运行以下 PowerShell 命令。离线测试需要 `gcc` 在 `PATH` 中；目标构建还需按根目录 `README.md` 设置 TI SDK、编译器和 SysConfig CLI 环境变量。

```powershell
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1
```

目标构建输出写入本地 `firmware/Debug/`，该目录由根 `.gitignore` 排除。
