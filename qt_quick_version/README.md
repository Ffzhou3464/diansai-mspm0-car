# 电赛检测 UI · 当前 Qt Quick 新版

本目录是当前 PySide6 + Qt Quick/QML 上位机。程序包含串口调试、IMU 实时监控、电机 PID/编码器控制和八路灰度显示页面；串口默认 460800 baud、8N1。详细协议、页面交互、线程与日志行为见 [`docs/上位机完整说明.md`](docs/上位机完整说明.md)。

## 启动

Windows PowerShell，在本目录执行：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r .\requirements.txt
.\.venv\Scripts\python.exe .\main.py
```

环境安装完成后也可双击 `启动新版.bat`。

## 离线预览与验证

```powershell
.\.venv\Scripts\python.exe .\main.py --preview --page imu
.\.venv\Scripts\python.exe -m pytest .\tests -q
```

`--page` 可选 `serial`、`imu`、`motor`、`gray`，也可加 `--screenshot <路径>` 保存预览截图。预览使用模拟数据，不会连接串口或驱动电机。

2026-11-26 离线验证：pytest **59 passed**；`pyside6-qmllint.exe` 检查全部 QML 文件退出码为 0、无诊断。IMU 与电机页均在 1180×760 最小窗口完成离线模拟预览；该验证未打开串口，不代表实机通信、电机动作、参数写入或 Flash 保存已验收。

串口读取、解析和原始记录由后台线程负责，界面批量更新与图表刷新独立调度。绘图目标周期约 16 ms，不等于设备采样率或实际屏幕 FPS。新版日志和 CSV 的字段及单位保持现有接口定义。
