# Tkinter 旧版迁移前审计

审计日期：2026-11-18。仅以当前 `串口监测助手/serial_ui.py`、`imu_monitor.py`、启动脚本和当前 `logs/*.jsonl` 样例为依据；历史备份文件未用于归因。

## 当前结构与职责

- `serial_ui.py`：Tkinter/ttk 主窗、左侧模式切换、端口选择、pyserial 连接、读取线程、队列、收发、JSONL/RX 二进制记录、文本终端和退出清理。
- `imu_monitor.py`：文本帧 parser、IMU history、统计、yaw 解绕、曲线断线/抽稀、20 Hz redraw、CSV、Tkinter 页面。
- `启动串口监测助手.bat`：启动用户级 Python 3.13 环境中的 pythonw 和旧版脚本；该脚本包含当前机器的绝对路径，不适合作为可迁移部署脚本。
- `logs/`：保留有多份 JSONL 与 RX-only 二进制记录；样例 JSONL 符合 time/direction/bytes_base64，open 事件额外有 port/baud。
- `tomato.png` 当前仅约 1.1 KB，旧 UI 使用 Tk PhotoImage 的 `subsample(5,5)`。

## 已确认功能

- 默认 460800 baud、8N1；端口扫描 pyserial；波特率列表 9600/57600/115200/230400/460800。
- UTF-8/HEX 发送、无/LF/CRLF；串口 timeout 0.1 秒、write timeout 1 秒，关闭所有流控。
- reader thread 先同步 flush JSONL RX 与 RX binary，再用容量 1500 队列交给 UI；UI 每 40 ms 最多处理 200 个 queue item。队列满时原始数据仍已保存，但波形/文本显示会丢块并重置 parser。
- JSONL 每条记录时间是本地时区 ISO 8601 毫秒时间；字段为 time/direction/bytes_base64。TX 写真实成功字节片段，RX 二进制不含 TX。
- IMU 帧格式、单位、uint32时间回绕、lost/duplicate/out-of-order/restart、50ms断点、yaw连续值、invalid拒绝和CSV表头细节见 `competition-monitor` Skill。
- 当前旧版只有遥测状态。虽可显示 cal=1/valid=1，不存在经当前源码确认的串口校准请求/Flash ACK 帧。

## 画面发虚：源码事实与仍需验证

**源码事实：**旧 UI 所有文字都使用 KaiTi；数字和英文没有单独的等宽字体；窗口几何用固定逻辑像素；Windows 仅调用 `SetProcessDpiAwareness(1)`（System-DPI aware），未用 Per-Monitor V2；小图标用 `subsample(5,5)`；Tk Canvas 只画线宽 1.7，没有显式抗锯齿策略；IMU 画布约 20 Hz 更新。

**合理推断：**KaiTi 对高频数值和轴标签的形状/字重不利于精读；低分辨率 PNG 缩小、DPI 跨屏位图缩放可能降低图标/控件观感；无显式抗锯齿会让曲线渲染质量受 Tk/Windows 后端默认值限制。这些因素能解释部分主观差异。

**未确认：**用户当前显示器的 Windows 缩放、窗口是否跨显示器、屏幕截图是否被聊天/远程桌面缩放、显卡驱动与 Qt 渲染后端。不能仅凭源码断言这些因素已造成实际模糊，也不能说“不用 GPU 就会模糊”。

## 迁移风险

1. Qt 页面刷新若直接为每个串口块发 Qt queued signal，会形成无界 GUI 事件积压；接收使用有界队列和定时批处理。
2. 重写 IMU history 易损失 32-bit wrap/restart 与 gap 规则；用离线回归测试对当前实际实现。
3. 日志路径会在旧版目录中已有积累；新版默认沿用已有日志目录并维持 JSONL/RX binary 字节语义。
4. Qt Graphs 必须在 Python wheel 和 QML runtime 两处实测可用；不可仅据 Qt C++ 文档假设绑定存在。
5. Windows 高 DPI 100–200% 与跨屏需要实机缩放设置验证；本地离屏检查不能代替此项。
6. 当前板端遥测只提供 cal/valid 两个状态位，没有公开 command/ACK 线协议；校准 UI只能如实展示，不得假造已保存状态。

## 迁移策略

新版放置在独立的 `qt_quick_version/`，旧项目不覆盖。先为 parser/history/CSV/logging建立回归测试，再实现后台 serial worker、有界 queue 与批处理模型，最后接入 QML。当前不连接真实串口、不发送设备命令；模拟数据仅用于明确标注的离线预览和压测。
