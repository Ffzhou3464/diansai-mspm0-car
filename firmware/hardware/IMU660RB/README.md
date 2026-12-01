# IMU660RB 陀螺仪模块

从本页了解目录和操作；协议看docs，编译/测试用tools。每项功能只有一个实现，测试直接调用生产驱动，不再维护替代校准函数。

## 文件职责

| 文件 | 唯一职责 |
|---|---|
| imu660rb.h / imu660rb.c | 传感器SPI驱动、采样、60秒静止零偏校准、参数加载/保存、姿态解算与IMU遥测格式化 |
| imu660rb_calibration_protocol.h / .c | 校准串口命令解析、请求去重、开始/取消、进度/结果及IERR诊断格式化 |
| imu660rb_error_codes.h | 对外数字错误码的唯一代码定义；不包含另一套驱动错误码或校准实现 |
| imu660rb_uart_tx_queue.h / .c | 高低优先级串口发送队列、完整数据包不交错、丢弃计数 |
| docs/校准协议与接入说明.md | 命令、字段、接入和构建注意事项 |
| docs/错误码登记表.md | 错误码唯一文档表、回包示例和扩展规则 |
| tools/build_firmware.ps1 | 显式编译并链接实际板端固件 |
| tools/run_offline_tests.ps1 | 编译运行全部离线测试 |
| tests/test_calibration.c | 真实驱动配合模拟SPI/存储：校准、保存/重载、命令、错误码和异常；不重新实现驱动接口 |
| tests/test_uart_tx_queue.c | 发送优先级、整包边界、满队列和计数 |

实际应用入口在工程根目录empty.c，负责初始化、微秒时钟、UART收发和调度；UART中断只将收到的字节写入缓冲区，命令解析仍在前台执行。模块不另设main或另一份应用入口。tests中的main仅在IMU_CAL_PROTOCOL_TEST定义时启用；不参与目标固件链接。

## 构建与测试

Windows PowerShell，从仓库根目录运行：

```powershell
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1
```

固件产物位于 `firmware/Debug/test.out`（本地构建目录，不入库）。构建脚本先从 `empty.syscfg` 重新生成配置，再使用 TI ARM Clang 编译；离线测试需要 `gcc` 在 `PATH` 中。目标构建还需设置 `MSPM0_SDK_ROOT`、`TI_ARMCLANG_ROOT` 和 `SYSCONFIG_CLI`，详见仓库根目录 `README.md`。不要用未刷新的旧 CCS makefile 覆盖构建产物。
## 阅读顺序

1. [校准协议与接入说明](docs/校准协议与接入说明.md)：上位机对接先看这里。
2. [错误码登记表](docs/错误码登记表.md)：查询错误码与扩展方式。
3. 驱动头文件imu660rb.h：应用调用接口及硬件资源约束。

本次仅整理目录、命名和测试复用，协议与校准功能不变。目标编译及离线测试已在开发机验证；实物校准和50ms端到端时限仍需板端/上位机验证。

最新主程序审查：[主程序检查记录](docs/主程序检查记录.md)。
