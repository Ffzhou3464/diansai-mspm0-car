# MSPM0G3507 电赛小车

仓库包含 MSPM0G3507 固件与 PySide6 / Qt Quick 上位机，作为后续开发和代码审阅的统一入口。

## 项目结构

- [`firmware/`](firmware/)：CCS 固件工程、MSPM0G3507 应用源码、IMU660RB / 电机 / 编码器 / 灰度模块、主机单元测试与工程文档。
- [`qt_quick_version/`](qt_quick_version/)：新版 PySide6 + Qt Quick/QML 上位机源码、模型、串口协议、离线测试和运行说明。旧版 Tkinter 上位机不在本仓库中。

## 文档导航

- [硬件资源分配](firmware/docs/A00_hardware.md)
- [IMU 校准协议与接入说明](firmware/hardware/IMU660RB/docs/校准协议与接入说明.md)
- [IMU 错误码登记表](firmware/hardware/IMU660RB/docs/错误码登记表.md)
- [新版上位机完整说明](qt_quick_version/docs/上位机完整说明.md)

## 硬件与串口速查

- 主控：嘉立创地猛星 MSPM0G3507，LQFP-48。
- UART1：PA8 TX、PA9 RX，460800 baud、8N1。
- IMU660RB：SPI1，PB9 SCK、PB8 MOSI、PB7 MISO、PA12 CS，4 MHz、Mode 3。
- 底盘：双路电机驱动，两路四倍频编码器反馈。
- 循迹：8 路灰度模块。

详细引脚和接口以 [A00 硬件资源分配](firmware/docs/A00_hardware.md) 为准。

## 一键运行离线测试

在 Windows PowerShell 仓库根目录运行。上位机环境先按 `qt_quick_version/README.md` 安装依赖；固件主机测试要求 `gcc` 在 `PATH` 中。

```powershell
python -m pytest .\qt_quick_version\tests -q
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1
```

固件脚本会运行校准协议、UART TX 队列、电机存储和电机输入协议共 4 项主机测试。

## 固件目标构建

`firmware/hardware/IMU660RB/tools/build_firmware.ps1` 使用仓库相对路径定位工程源文件。TI 工具安装目录通过环境变量提供：`MSPM0_SDK_ROOT`（SDK 根目录）、`TI_ARMCLANG_ROOT`（含 `bin/tiarmclang.exe` 与 `lib/` 的编译器目录）、`SYSCONFIG_CLI`（SysConfig CLI 完整路径）。
