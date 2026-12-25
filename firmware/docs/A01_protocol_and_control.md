# 固件协议与控制架构

本文按当前 `firmware/` 源码记录。UART1 为 PA8 TX / PA9 RX，460800 baud、8N1；命令以 LF 结束，数值字段使用十进制 ASCII。板端执行范围校验，不能仅依赖上位机输入限制。`MCTL,1,<id>,<action>,...` 的普通响应以请求 ID 关联；`PING` 是无应答保活，`STOP` 具有最高优先级并可打断运动任务。

## 1. MCTL v1 命令

常规形态为 `MCTL,1,<id>,<action>`；参数命令在 action 后追加字段。成功响应为 `MCTL,1,<id>,<action>,OK,...`，失败为 `MCTL,1,<id>,<action>,ERR,<code>`。`STATUS` 回报运行状态，`PING` 刷新主机保活但不产生响应。`STOP` 停止电机并中止运动/序列。

| 命令 | 参数 / 用途 | 范围与互斥 |
|---|---|---|
| `STATUS` | 读取状态 | 查询 |
| `GETPID` / `SETPID` | SETPID: `AB,kp_m,ki_m,kd_m,duty_limit,rpm_limit_crpm` | 待机设置；kp/ki/kd 分别除以 1000，范围 0..20000 / 0..50000 / 0..1000，kp 与 ki 不可同时为零；duty 1..1000，RPM 限值 100..65535 cRPM |
| `TARGET` | `target_a_crpm,target_b_crpm` | 待机设定两轮目标；目标限幅受配置约束 |
| `START` / `STOP` / `PING` | 启动、停止、保活 | START 要求反馈就绪且非零目标；保活超时会停机 |
| `GETENC` / `SETENC` | SETENC: `cpr_a,cpr_b,invert_a,invert_b` | CPR 100..10000；反相标志 0/1；待机修改 |
| `GETDZ` / `SETDZ` | SETDZ: `a_fwd,a_rev,b_fwd,b_rev` | 各死区必须低于 PWM duty limit；待机修改 |
| `GETFF` / `SETFF` | SETFF: `kv_a_m,kv_b_m` | 前馈速度常数（定点 ×1000，范围 300..8000）；待机修改 |
| `SAVE` / `GETSTORE` | 写入 / 查询电机参数 Flash 状态 | SAVE 在运动中拒绝；保持现有 14-word Flash v2 格式 |
| `GETSPEED` | 读取速度快照 | 返回设备时间、采样间隔、编码器状态及两轮目标/原始/滤波速度 |
| `PROBEDZ` | 自动四向死区探测 | IMU 未忙、速度环停机且反馈就绪；探测期间禁止调参/启动，STOP 可中止 |
| `STEPID` | `base_delta,step_delta` | 阶跃辨识；无符号 16 位范围，需待机和反馈就绪 |
| `PROBETURN` | 无附加字段 | 探测转向方向；要求 IMU/编码器与待机条件满足 |
| `ODOMRESET` | 里程计归零 | 仅非电机/运动任务运行时接受 |
| `MOVE` | `distance_mm,speed_cms[,target_yaw_cdeg]` | 距离 -5000..5000 且非零；速度 5..120 cm/s；可选第 7 字段绝对航向 `-36000..36000` cdeg（需有效 IMU） |
| `TURN` | `delta_cdeg,max_rpm` | 角度 ±36000 cdeg、绝对值至少 100 cdeg；10..150 RPM；需有效 IMU |
| `ARC` | `radius_mm,delta_cdeg,speed_cms` | 闭环圆弧（`mode=5`）：半径 `150..5000 mm`，转角 `-36000..36000 cdeg`（绝对值至少 100），速度 `5..100 cm/s`；需有效 IMU |
| `TRACK` | `speed_cms,kp_c,kd_c,flags,lost_ms,stop_junctions[,corner_advance_mm]` | 3..100、0..5000、0..2000、`flags` 0..31（拒绝 24）、100..3000 ms、0..20；可选第 11 字段直角前移 `0..200` mm（默认 70）；编码器与灰度新鲜度须就绪，和 IMU 校准互斥 |
| `SEQCLEAR` | 清空待执行序列 | 序列/运动运行中拒绝 |
| `SEQADD` | `type,...`，MOVE/TURN/ARC/TRACK/WAIT 参数同各自步骤 | 静态队列最多 16 步；复用原语范围校验；WAIT 50..3000 ms |
| `SEQSTART` | 启动已配置序列 | 空队列、IMU 忙或编码器未就绪时拒绝；成功后进入运行态并需持续保活 |
| `GETTRKGYRO` / `SETTRKGYRO` | SETTRKGYRO: `kd_m` | 读写循迹陀螺仪阻尼系数（定点 ×1000，范围 `0..1000` 对应 `0.000..1.000` RPM/(°/s)，待机修改） |

TRACK 的 flags：bit0 为高电平有效，bit1 为转向反相，bit2 为自适应 PID，bit3（8）为正方形直角 90° 转向模式，bit4（16）为操场跑道无直道模式（bit3 与 bit4 互斥，同时置位即 `flags & 24 == 24` 时拒绝）。SEQADD 字段分别为 `MOVE,distance_mm,speed_cms`、`TURN,delta_cdeg,max_rpm`、`ARC,radius_mm,delta_cdeg,speed_cms`、`TRACK,speed_cms,kp_c,kd_c,flags,lost_ms,stop_junctions[,corner_advance_mm]`、`WAIT,duration_ms`。

MCTL 错误码：1 格式错误；2 协议版本不支持；3 请求 ID 过期/冲突；4 动作不支持；5 资源未就绪；6 参数范围错误；7 正在运行；8 IMU 校准占用；9 反馈未就绪；10 目标速度为零；11 Flash 擦除失败；12 Flash 编程失败；13 Flash 读取/ECC 错误；14 写后校验失败；15 未知 Flash 版本拒绝覆盖。

互斥原则：参数写入和任务启动不能与电机/运动任务并行；IMU 校准与需要运动的操作互斥；组合序列内由固件顺序执行原语，任一步错误/超时/失联都会终止整个序列。保活由上位机周期发送 `PING`，板端超时保护仍有效。

## 2. 遥测帧

| 帧 | 字段（省略换行符） | 含义 |
|---|---|---|
| `IMU` | `IMU,seq,t_us,roll,pitch,yaw,gx,gy,gz,temp,cal,valid` | 角度°、角速度°/s、温度°C；序号和时间为 uint32 |
| `MPID` | `MPID,1,seq,t_us,dt_us,run,enc,fault,targetA,rawA,filteredA,dutyA,targetB,rawB,filteredB,dutyB` | 双轮速度环样本；速度 RPM、占空比 ‰，定点小数格式由固件 formatter 定义 |
| `MHD` | `MHD,1,seq,time_us,heading_sample_us,mode,error_cdeg,trim_crpm` | 航向保持状态；mode 0关闭、1保持、2 IMU不可用、3失锁停机 |
| `MDZ` | `MDZ,1,state,stage,fail,aFwd,aRev,bFwd,bRev,breakawayAFwd,breakawayARev,breakawayBFwd,breakawayBRev,flippedMask` | 死区探测结果与反向检测标记 |
| `MSID` | `MSID,1,state,phase,fail,lowA,highA,lowB,highB,step_t_us` | 电机阶跃辨识状态及各轮响应 |
| `MHT` | `MHT,1,state,fail,heading_invert,delta_yaw_cdeg` | 转向方向探测状态、方向标志和测得角度 |
| `MODOM` | `MODOM,1,time_us,x_mm,y_mm,dist_mm,dist_a_mm,dist_b_mm,yaw_cdeg,heading_valid` | 平面里程计和航向有效性 |
| `MMOT` | `MMOT,1,mode,state,reason,target,progress,error` | 当前运动原语状态、目标、进度和误差 |
| `MTRK` | `MTRK,1,active_mask,active_count,position_centi,diff_centi_rpm,lost_ms,junction_count[,segment]` | 灰度循迹诊断（`segment`: `0` 直线 / `1` 左弯 / `2` 右弯） |
| `MSEQ` | `MSEQ,1,state,reason,current_step,total_steps,step_mode` | 组合任务状态及当前零基步骤索引 |
| `GRAY` | `GRAY X1..X8=<8 bits> LOG seq=<n> uptime_ms=<n>` | 8 路数字灰度与扫描时间 |
| `IRX` / `ITX` | `IRX,1,0,hw_errors,rx_full` / `ITX,1,0,high_dropped,low_dropped` | UART 接收错误/溢出与发送队列丢弃计数 |
| `IERR` | `IERR,1,rid,code,detail` | IMU/串口诊断错误；错误码见 IMU 错误码登记表 |
| `MPIDSTAT` | `MPIDSTAT,1,time_us,sequence,queued,dropped` | 一秒周期的电机遥测序号、入队数和丢弃数累计快照 |
| `LOG` | 可读启动/参数信息 | 诊断文本，不作为状态协议替代 |

固件对关键状态跃迁遥测使用优先级队列；周期遥测可能因链路负载被丢弃，接收端仍须按序号/时间戳处理缺口。

## 3. 控制算法速览

- **速度环与电机输出**：A/B 轮分别维护 PID 状态；四向死区分别补偿正反转，目标变化经过斜率限制；零速制动使用驱动器短接制动接口。运行、反馈、故障与保活状态通过 MPID/MCTL 对齐。
- **直线航向保持**：有效 IMU 航向锁定后以偏航误差产生差速修正；航向模式与误差通过 MHD 报告。IMU 失锁会进入明确的停机状态。
- **MOVE/TURN**：`MOVE` 支持 6 字段（沿当前航向）与 7 字段（指定绝对航向 `target_yaw_cdeg`），具备软起加速度斜坡（8 cm/s 起步、35 cm/s²）、沿目标航向投影进度与 Stanley 横向侧偏（CTE，纠偏限幅 ±15°）闭环、`±240 RPM/s` 差速限斜率；`TURN` 接近目标使用平方根减速并叠加 `±240 RPM/s` 限斜率及迟滞静止确认；失败路径统一停机并恢复航向保持许可。
- **TRACK**：八路传感器加权线位，路口进入/退出带时间迟滞，丢线有定时寻线及超时停车；具备 `6 cm/s` 软起步与在线 `±240 RPM/s` / 丢线 `±480 RPM/s` 差速限斜率；支持 `TRACK_FLAG_RUNWAY_GAP`（跑道无直道 IMU 航向桥接）与 `TRACK_FLAG_CORNER_90`（L 形直角检测 + 可配 `corner_advance_mm` 前移 + 90° 平滑转向）。
- **IMU 姿态**：加速度计 ±4 g、陀螺仪 ±500 °/s 量程，开启硬件 LPF2 与 24-bit 硬件时间戳；静止提示和低角速率触发 ZUPT 零速锁定。接近重力模长且角速度较小时使用完整互补反馈和水平误差积分，动态时降低加速度反馈权重、暂停积分，减轻线加速度污染。

## 4. 参考源码

协议入口：`firmware/motor_test_protocol.c`；遥测调度：`firmware/empty.c`；速度环：`firmware/hardware/motor.c`；运动任务/队列：`firmware/hardware/motion.c`；灰度循迹：`firmware/hardware/line_track.c`；IMU：`firmware/hardware/IMU660RB/imu660rb.c`。
