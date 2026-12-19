# 嘉立创·地猛星（MSPM0G3507 LQFP-48）电赛小车

本仓库为 **嘉立创·地猛星（MSPM0G3507 LQFP-48）版本** 归档与维护入口（后续天猛星 LQFP-64 将在独立仓库开发），包含固件源码与「TraceLine · 迹线」PySide6/Qt Quick 上位机。

## 项目结构

- `firmware/`：CCS 工程、MSPM0G3507 主程序、IMU660RB、双路电机/编码器、`motion.h/.c` 运动任务与序列、`line_track.h/.c` 八路灰度循迹，以及主机测试和硬件文档。
- `qt_quick_version/`：「TraceLine · 迹线」上位机，包含串口后端、状态模型、QML 与离线测试。主界面共 5 个工作区：**电机调参（电机与标定）**、**运动与循迹**、**IMU 监控（姿态与校准）**、**串口与灰度（串口与传感）**、**26电赛H题**。
- 旧版 `上位机/串口监测助手/` 不属于新版运行入口。

## 文档导航

- [硬件资源分配](firmware/docs/A00_hardware.md)
- [协议与控制架构](firmware/docs/A01_protocol_and_control.md)
- [IMU 校准协议与接入说明](firmware/hardware/IMU660RB/docs/校准协议与接入说明.md)
- [IMU 错误码登记表](firmware/hardware/IMU660RB/docs/错误码登记表.md)
- [上位机完整说明](qt_quick_version/docs/上位机完整说明.md)
- [上位机启动与测试](qt_quick_version/README.md)

## 硬件与串口速查

- 主控：MSPM0G3507；UART1 PA8/PA9，460800 baud、8N1。
- IMU660RB：SPI1；引脚、时钟和复用以 [A00 硬件表](firmware/docs/A00_hardware.md) 与 SysConfig 为准。
- 底盘：双路电机、双路四倍频编码器；循迹传感器 8 路灰度。
- 控制命令及遥测字段详见 [A01 协议与控制架构](firmware/docs/A01_protocol_and_control.md)。

## 一键运行离线测试

以下命令在 Windows PowerShell、仓库根目录执行。固件主机测试需 `gcc` 在 PATH；目标构建还需设置 `MSPM0_SDK_ROOT`、`TI_ARMCLANG_ROOT` 和 `SYSCONFIG_CLI`。

```powershell
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1
.\qt_quick_version\.venv\Scripts\python.exe -m pytest .\qt_quick_version\tests -q
$files = Get-ChildItem .\qt_quick_version\qml -Recurse -Filter *.qml | ForEach-Object FullName
.\qt_quick_version\.venv\Scripts\pyside6-qmllint.exe @files
```

固件脚本当前包含 10 组主机测试：calibration、queue、motor-store、motor-protocol-input、motor-heading、motor-dz-probe、motor-step-id、motor-turn-probe、line-track、motion。每组使用 `-Wall -Wextra -Wshadow -Werror` 编译后运行。

固件 TI ARM Clang 构建：

```powershell
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1
```

## 实车标定与竞赛联调速查

1. 在 CCS 中确认目标板和工程配置；擦除设置只选择升级所需扇区，保留其他 Flash 数据。烧录后先确认串口启动信息与传感器就绪状态。
2. 将车辆架空或放在测量区域，执行编码器实测距离校准：记录里程计读数和卷尺实际距离，按提示校准脉冲/圈并核对回读结果。
3. 在真实比赛地面低速检查四向死区；再完成转向方向/角度校准，最后整定速度 PID。每步确认写入状态与回读参数。
4. 先用低速 MOVE、TURN、TRACK 验证方向、急停、丢线和路口停车；再运行综合任务序列，检查每一步进度及错误原因。离线测试通过不等于实车动作已经验收。

## 运行与打包「TraceLine · 迹线」上位机

详见 [`qt_quick_version/README.md`](qt_quick_version/README.md)。独立无黑框桌面端 `TraceLine.exe` 可通过 `.\qt_quick_version\tools\build_desktop.ps1` 构建（输出至 `dist\TraceLine\TraceLine.exe`）。参数记忆保存在本机 `.user_profile.json`，不作为设备状态或仓库配置。

## 保留里程碑标签

- `基础循迹`：MG370 1768CPR、Flash v2/GETFF/SETFF、一键电机标定、IMU660RB 稳态与基础灰度循迹跑通基线。
- `ui-v1-linear-ash`：Linear Ash UI 全站重排完成基线。
- `dimengxing-v1`：嘉立创·地猛星（MSPM0G3507 LQFP-48）最终归档与 26 电赛 H 题专用工作区完成基线。
