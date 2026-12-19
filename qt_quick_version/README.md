# TraceLine · 迹线 控制台

PySide6 + Qt Quick/QML 上位机，连接 MSPM0G3507 电赛车。默认串口 460800 baud、8N1。主界面包含 5 个工作区：**电机调参（电机与标定）**、**运动与循迹**、**IMU 监控（姿态与校准）**、**串口与灰度（串口与传感）**、**26电赛H题**。

## 启动

Windows PowerShell，在本目录执行：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r .\requirements.txt
.\.venv\Scripts\python.exe .\main.py
```

依赖已安装后也可双击 `启动新版.bat`、运行 `.\tools\build_desktop.ps1` 构建独立 `dist\TraceLine\TraceLine.exe`，或使用桌面「TraceLine 迹线」快捷方式。

## 操作速查

- `Ctrl+1..5`：依次切换串口、IMU、电机、灰度、综合测试页。
- `Ctrl+D`：连接/断开当前选中串口。
- 连接串口后，在任意工作页按 `F12` 或点击左侧「电机急停」可请求停止。电机页和综合测试页仍支持 `Space`，编辑输入框时请用 `F12`。
- 本机启动的运动收到运行确认后，若连续 500 ms 没有新的有效 `MPID` 帧，上位机会取消保活并请求一次停止。反馈恢复后需手动重新启动。过期的轮速和里程不再显示为实时读数。
- 综合测试页包含 MOVE、TURN、TRACK 和组合任务，提供发车前状态检查、里程计与 2D 轨迹显示。
- 控制输入偏好保存在本机 `.user_profile.json`，包括上次串口及运动/灰度设置；不代表板端参数，也不自动写入 Flash。

## 离线预览、测试与 QML 检查

```powershell
.\.venv\Scripts\python.exe .\main.py --preview --page motion
.\.venv\Scripts\python.exe -m pytest .\tests -q
$files = Get-ChildItem .\qml -Recurse -Filter *.qml | ForEach-Object FullName
.\.venv\Scripts\pyside6-qmllint.exe @files
```

预览数据是模拟数据，不会连接串口或驱动电机。`--page` 支持 `serial`、`imu`、`motor`、`gray`、`motion`。

完整线程、协议、日志、页面和参数说明见 [`docs/上位机完整说明.md`](docs/上位机完整说明.md)。
