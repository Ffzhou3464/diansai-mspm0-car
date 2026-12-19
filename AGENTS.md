# diansai-mspm0-car 项目规则

本仓为嘉立创·地猛星（MSPM0G3507 LQFP-48）归档基线与「TraceLine · 迹线」PySide6/Qt Quick 上位机主仓。

## 边界与保护红线
- 双仓边界：共享核心固件按需保持一致；天猛星专属外设严格隔离在 `diansai-mspm0-tmx-car`，严禁为天猛星功能改动本仓 `firmware/`。
- 历史 tag 保护：严禁移动、删除或重写 `dimengxing-v1`、`ui-v1-linear-ash`、`基础循迹`。
- Flash 保护：CCS 擦除仅选所需扇区；`calibration_flash`（`0x1F800`, `0x800`）与 14-word Flash v2 格式未经明确要求禁改。
- 实时性边界：ISR 不解析命令、不操作 Flash；引脚与协议分别以 `firmware/docs/A00_hardware.md`、`empty.syscfg`、`firmware/docs/A01_protocol_and_control.md` 为准。
- 禁用词：代码、UI 与文档严禁出现「机器人」「智能车」「ROVER」「AI」以及任何 emoji。
- 验收口径：离线测试通过不等同于实车动作验收，汇报时必须区分两者。

## 校验命令（仓库根目录，PowerShell）
- 离线 C 测试（10 组）：`powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1`
- 上位机 pytest：`.\qt_quick_version\.venv\Scripts\python.exe -m pytest .\qt_quick_version\tests -q`
- QML 静态检查：`$f = Get-ChildItem .\qt_quick_version\qml -Recurse -Filter *.qml | ForEach-Object FullName; .\qt_quick_version\.venv\Scripts\pyside6-qmllint.exe @f`
- 固件构建（需 TI 工具链 env）：`powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1`
