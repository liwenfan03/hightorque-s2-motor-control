# hightorque_s2 — 高擎 S2 电机（4530 / 5036）的 C++ host 驱动

> **HighTorque S2 motors only: 4530_02 + 5036_02 (firmware 0.6.0, vendor SDK 4.1.0 protocol).**
> C++17 host driver over a mjbots fdcanusb (CAN-FD, 1 Mbps / 5 Mbps BRS), macOS / Linux: 1 kHz pipelined control of two motors, safety checks every tick, per-run plots and link reports.
>
> **只适用于高擎 S2 新电机：4530_02 + 5036_02。** 旧电机 4438 / 5047（旧协议 v3.1.2）请用另一个 repo [hightorque-motor-control](https://github.com/liwenfan03/hightorque-motor-control)。两套协议不兼容，不要混用。

这是新协议（厂家 SDK 4.1.0 /《高擎S2电机 FDCAN 通信协议解析手册》）的驱动，在 Mac 或 Linux 上通过 USB CAN-FD adapter（fdcanusb）控制电机。

旧电机（4438 / 5047，旧协议 v3.1.2）的驱动在另一个项目 [hightorque-motor-control](https://github.com/liwenfan03/hightorque-motor-control)（本地 `~/Documents/research/motor_control`）里。**两套协议不兼容**：旧工具发出的帧，新电机会当成运动指令执行，详见 [docs/protocol_notes.md](docs/protocol_notes.md) 的事故记录，反过来也一样。

## 当前状态（2026-12-01）

| 阶段 | 内容 | 状态 |
|---|---|---|
| 0 | 项目骨架；adapter 通信层（从旧项目复制并改写） | ✅ 完成 |
| 1 | 协议层，加 golden 测试（实测帧、PDF 例子、厂家代码的字节数组、假 adapter） | ✅ 离线测试通过 |
| 2 | 只读工具 `s2_tool`：scan / version / query / query-all，stop / brake（带身份检查） | ✅ 硬件验证通过（2026-11-30）：两个电机都找到，身份 OK，所有回复格式和代码一致，stop 正常；0x0F 不支持 |
| 3 | 采样点和带宽测试（`bus_test`，只发查询帧） | ✅ 2026-11-30：20 组采样点全部 0 丢包 → 默认 80.0% / 76.5% + BRS（启动时写 RAM）；**1 kHz 流水线 60 s 两个电机 0 丢包**，延迟 p50 1.1 / 1.8 ms |
| 4 | 逐个测厂家的 case：`s2_tool case`（1 kHz 流水线，每个 tick 都做安全检查，结束时先 brake 再 stop，并打印运动报告和通信报告） | ✅ 2026-12-01：**所有 case 都在两个电机上一起跑通**（结果见 [docs/protocol_notes.md](docs/protocol_notes.md)）。换成 mjbots fdcanusb 后，**两个电机 × MIT float 1 kHz 30 s：0 丢包**，延迟 p50 0.65 / 0.62 ms，age 1 = 100%（见下面的 adapter 一节）。set-zero / go-zero 还没在硬件上测 |
| 5 | 控制循环和 1 kHz 流水线（position / velocity / torque / impedance），零点，限位 | 进行中（2026-12-01）：`s2_tool control` 和 `run_control()` 已写好，离线测试通过，等待硬件验证。2026-12-09：kp / kd 上限放开到 350 / 12，加了主机端力矩保护 `guard-tqe`，加了 `s2_tool kp-sweep`（模拟电机上离线测试通过，等待硬件） |
| 6 | 一拖多、周期返回 | — |

## adapter

**用 mjbots fdcanusb，固件 2025-09 以后的版本**（VID:PID 1209:2323）。`s2_tool adapter` 能看到 `can.cancel_all_ms`，说明固件够新。

高擎 "CANFD调试器 V1.5.1022" 跑的是 fdcanusb 固件 2022 年以前的旧 fork，两个电机 × 大于 8 字节的帧在 1 kHz 下约 60 ms 就溢出：adapter 报 ERR、延迟升到 19 ms、stop 帧丢失。上游 2025-09 的几处修复（e68e922：去掉 sprintf 并打包 USB 包；2dbb31a：32 格发送队列）解决了这个问题。**不要再用高擎板子跑多电机 1 kHz。**

换到 mjbots 后发现两件事（2026-12-01）：
1. **电机会漏收紧跟在另一帧后面到达的请求。** 两条请求放在一次 USB write 里，在总线上就是背靠背发出。开 BRS 时一帧只有约 35 µs，第二个电机偶尔收不到：2 字节查询帧下丢 1.1%，顺序反过来丢 5.6%；每个电机单独跑都是 0。CAN 错误计数为 0，问题在电机固件。解决办法：`config/motors.conf` 里设 `[bus] stagger_us = 200`，每个电机单独一次 write，电机 i 在 tick + i × 200 µs 发出。实测 ≥ 100 µs 就是 0 丢包。高擎板子发得慢，两帧之间天然有间隔，所以以前没暴露出来。
2. 同理，**两条请求不能连着发给同一个电机**。runner 以前在 run 阶段最后一条命令之后立刻发 brake，每次都丢 1 帧。现在退出阶段从下一拍开始。

配置文件里还有 `retransmit = 0`：启动时在 RAM 里关掉 adapter 的自动重传（mjbots 新固件默认开），这样每一帧丢包都会出现在报告里。

**通信报告怎么读**：回复不带序号，配对在 run 结束后离线完成（`include/hts2/pairing.hpp`）。丢包数 = 请求数 − 回复数，是准的；确定丢的是哪一帧，靠"回复不可能早于请求 200 µs 以内"这个约束。旧的在线 FIFO 配对在丢 1 帧后会整体错位，延迟和 age 都多算一拍，现在不会了。丢包分 run 阶段和退出阶段（brake / stop）两栏，报告会列出每一帧丢失请求的发送时间。

## 电机

| ID | 型号（电机自己报的） | 外壳型号 | 减速比 | 关节 | 限位（2026-12-01 起暂时去掉） |
|---|---|---|---|---|---|
| 1 | 4530_02 | HTDW-4530-02-DNE | 30 | 末端关节（原来的 4438） | 原为 ±170° |
| 2 | 5036_02 | HTDW-5036-02-DNE | 36 | 皮带关节 1:1（原来的 5047） | 原为 ±90° |

两个都是固件 0.6.0、硬件 1.0.0；输入端和输出端编码器都是 14 bit。

## 编译和测试

```
cmake -S . -B build
cmake --build build -j
./build/protocol_test
./build/sweep_test
```

## s2_tool（阶段 2）

```
./build/s2_tool adapter                    # adapter 设置（不发 CAN 帧）
./build/s2_tool scan                       # 对 ID 1..126 发查询 00 0B，找到的再读版本和型号
./build/s2_tool version                    # 固件、硬件、型号，以及和 config 的身份核对
./build/s2_tool query --q temp             # 状态，q = state | temp | nomode | power
./build/s2_tool query-all --id 1           # 所有查询码 × 所有数据类型，原始字节加解码结果
./build/s2_tool stop --id 1                # 先核对型号，对上了才发 stop
```
每个命令都可以加 `--dry-run`：只打印要发的帧，不打开串口。默认 ID 取 config 里的全部电机。

## s2_tool case（阶段 4，会让电机动）

```
./build/s2_tool case brake --id 1
./build/s2_tool case torque --id 1 --tqe 0.1
./build/s2_tool case velocity --id 1 --vel 0.05 --duration 0.5 --silence 1   # watchdog 测试
./build/s2_tool case mit --id 1,2 --kp 15 --kd 1 --delta-deg 6        # kp: Nm/圈，kd: Nm·s/圈
./build/s2_tool case sine --id 1,2 --amp-deg 8 --freq 0.5 --duration 30  # 0x20 正弦往复，适合长时间测通信
# 轨迹跟踪对比（同一条正弦参考，打印跟踪误差 RMS / 最大 / 平均滞后）
./build/s2_tool case track --id 1,2 --amp-deg 15 --freq 0.5 --method pva --duration 10                          # 0x20：电机自己规划，会滞后
./build/s2_tool case track --id 1,2 --amp-deg 15 --freq 0.5 --method mit --kp 20 --kd 1 --ff-tqe 0.07,0.14 --duration 10  # 0x21：p_ref + v_ref + 摩擦前馈
```
0x20 会落后轨迹：电机把每个目标都当成要停下来的终点，始终留出一段刹车距离 v²/(2a)。go-zero 实测中途落后 12.8° / 6.2°，但终点精度不受影响。
要精确跟踪就用 `track --method mit`：每一拍发参考位置、参考速度（前馈）和摩擦前馈力矩，参考整体提前 `--lead-ms 0.5` 以补偿总线延迟。

2026-12-01 实测（两个电机一起，1 kHz，0 丢包）：推荐 `--kp 50 --kd 1 --ff-tqe 0.09,0.18`（转动时的摩擦，比静止测出的大约 30%）。

| 参考轨迹（峰值速度） | ID 1 RMS / 最大 | ID 2 RMS / 最大 |
|---|---|---|
| 0x20 pva，±15° 0.5 Hz（对照） | 3.20° / 4.51° | 1.83° / 2.77° |
| ±20° 0.25 Hz（0.09 r/s） | 0.067° / 0.205° | 0.124° / 0.327° |
| ±5° 1 Hz（0.09 r/s） | 0.126° / 0.293° | 0.355° / 0.681° |
| ±15° 0.5 Hz（0.13 r/s），30 s | 0.119° / 0.304° | 0.263° / 0.486° |
| ±12° 1 Hz（0.21 r/s） | 0.313° / 0.539° | 0.860° / 1.372° |

速度越高误差越大，并且平均滞后为正，说明还有一部分和速度有关的摩擦没有补上；下一步加粘滞摩擦前馈和惯量前馈。kd 在 0.5 到 1.5 之间对结果影响很小。
目标位置都相对起始位置（新电机还没设零点）。每个 tick 都检查安全：速度 `--max-vel 0.3`、fault、`--max-stale 20` 个 tick 没收到回复，任何一个电机触发，所有电机一起停。**没有位置限制**（2026-12-01 按用户要求去掉）：默认不检查离起点多远；需要时可以手动加 `--max-travel-deg D`。
参数有硬上限（`tools/s2_tool.cpp` 里的 `kCap...`），超过直接拒绝。最后打印运动报告和通信报告（丢包率、延迟、age）。

## 每次运行自动出图

`case`、`control`、`go-zero` 每次运行后，自动在 `logs/<命令>_<日期>_<时间>/` 下保存：

| 文件 | 内容 | 大小（10 s 运行） |
|---|---|---|
| `plot.html` | 用浏览器打开：角度、位置 − 指令、速度、加速度（由实测速度估算）、力矩、回复延迟和丢帧标记；实测是实线，指令是同色虚线；鼠标悬停显示数值；退出阶段有灰色底 | 约 100 到 170 KB，和运行时长无关 |
| `data.csv` | 每个电机最多 1000 行抽样数据，带当时的指令值 | 约 60 到 120 KB |
| `report.txt` | 终端里打印的那份报告 | 约 1 到 2 KB |

- 角度：所有电机都存过零位时相对零位，否则相对起始位置。
- MIT 模式下，力矩图的虚线是按 MIT 公式 kp·(p_ref − p) + kd·(v_ref − v) + 前馈 算出来的指令力矩。
- `--no-plot` 不保存；`--log FILE` 仍然会额外保存每一条回复的完整 CSV。
- `test` 套件：每一项在结果目录里保存 `<测试名>.html`、`.csv`、`.txt`。

## live 窗口：运行时实时显示（Tkinter）

`case`、`control`、`go-zero`、`test` 开始运行时会自动弹出一个窗口（`tools/live_viewer.py`，Python 自带的 Tkinter，不用装任何包），每 100 ms 更新一次。**这个窗口只负责显示**，控制循环仍然全部是 C++：`s2_tool` 在本机 `127.0.0.1:8765` 提供数据（`include/hts2/live.hpp`），窗口去读。

| 区域 | 内容 |
|---|---|
| 标题 | 命令名、角度相对零位还是起点 |
| 三个大块 | **STATUS**：WAITING → RUNNING（运行时间）→ STOPPING（brake → stop）→ FINISHED（绿）/ STOPPED EARLY（红，写原因）/ CONNECTION LOST（s2_tool 在最终结果送到前就退出了，看终端）。**LOOP FREQUENCY**：运行中是最近 1 s 实测的发送频率（和回复频率），结束后是整次运行的平均值、late sends、最大发送延迟；≥ 99% 设定值为绿，95% 到 99% 黄，更低红。**LINK (loss)**：运行中是 sent − replies 的实时估计（"no loss so far"），结束后是精确配对的 PASS / WARN / FAIL 和每个电机的丢包数、丢包率、退出阶段丢包、latency p99 |
| 参数行 | 这次运行的参数（模式、振幅、频率、kp / kd、前馈 ……） |
| sent to the motor | 每个电机最新的一条命令：模式码和名字，pos / vel / acc / torque / kp / kd / 电流或电压（"≤" 表示这是上限，不是目标值；MIT 的 torque 是前馈 ff），**实测发送频率和回复频率（Hz，最近 1 s）**，sent − replies（1 到 2 正常，表示还在路上），最长回复间隔 |
| measured | 实测的角度、角度 − 指令、速度、加速度、力矩、指令力矩；鼠标放在图上时显示那个时刻的值 |
| 图（2 × 2） | 左上 angle、**右上 torque**、左下 velocity、右下 acceleration（由实测速度估算：前后各 5 个点，约 ±10 ms）；窗口大小按屏幕自动设，四个图不用滚动都能看到；实线是实测，同色虚线是指令；灰色底是退出阶段（brake / stop）；可选显示全部 / 最近 10 s / 2 s，可以 pause |
| 底部 | 运行结束后显示停止原因和完整的运动报告、链路报告（丢包、延迟、age），以及 `plot.html` 保存的位置 |

- 窗口留着就行：下一次运行会自动显示在同一个窗口里，并把窗口提到最前面；`test all` 的 15 项依次显示。关掉窗口后，下次运行会再弹出来。
- 实时性：1 kHz 循环只把每个请求和回复复制进一个 lock-free 队列（不加锁、不分配内存、不做系统调用），`late sends` 和丢包统计不受影响。窗口里每个电机保留 500 Hz 的数据。
- 参数：`--no-live` 关掉；`--live browser` 改用浏览器页面；`--no-open` 不自动打开，只打印怎么打开（以后 SSH 到 Ubuntu 时用）；`--live-port N` 换端口。
- 用哪个 Python：默认用 PATH 里的 `python3`（这台 Mac 是 3.13，Tk 8.6），可以用环境变量 `S2_PYTHON=/path/to/python3` 指定。窗口的报错写在 `logs/live_viewer.log`。
- 手动打开窗口：`python3 tools/live_viewer.py --port 8765`。
- 不连电机预览：`./build/s2_tool live-demo --duration 10`（合成数据）。
- 运行结束后照样保存 `plot.html` / `data.csv` / `report.txt`（上一节）。

## s2_tool control：四种控制（第 5 阶段）

```
./build/s2_tool control --mode position  --id 1,2 --profile sine --amp 15 --freq 0.5 --duration 10
./build/s2_tool control --mode velocity  --id 1,2 --profile sine --amp 30 --freq 0.25 --duration 8
./build/s2_tool control --mode torque    --id 1,2 --profile square --amp 0.12,0.22 --freq 1 --damping 1 --duration 4
./build/s2_tool control --mode impedance --id 1,2 --profile hold --kp 10 --kd 0.5 --duration 10
```

| 控制 | 电机模式 | 主机端 |
|---|---|---|
| position | MIT 0x21 | 按 vel-max / acc 整形出参考位置和参考速度（速度前馈），加摩擦前馈，参考提前 0.5 ms |
| velocity | 0x1E | 主机端加速度斜坡；在限位前 1° 刹停 |
| torque | 0x1B | 限幅 max-tqe，可选阻尼 damping，在限位前 limit-zone 度内逐渐取消朝外的力矩 |
| impedance | MIT 0x21 | kp / kd 围绕参考点，在 gain-ramp 秒内从 0 加到设定值；MIT 帧没有力矩上限，输出力矩 = kp × 误差（主机端由 `guard-tqe` 把关，见下） |

- 角度都是相对存好的零位（度），速度 deg/s，力矩 Nm；kp 单位 Nm/圈，kd 单位 Nm·s/圈。
- 轨迹：`hold`（position / impedance 保持在 center；velocity / torque 保持 amp 不变）、`step`（0.5 s 时跳变 amp）、`sine`（振幅在 ramp 秒内逐渐加上）、`square`。
- `file`（2026-12-09，position / impedance）：`--profile file --file X.csv` 回放一条轨迹。CSV 每行是 `t_s` 加上每个电机一对 `pos_deg, vel_dps`（按 `--id` 的顺序，角度相对零位），线性插值；`--duration` 默认取最后的 t + 0.5 s。**任何一个关节离第一行超过 3° 就拒绝启动**：impedance 只靠 gain ramp 把关节拉过去，2026-12-09 起点差 50° 时 0.1 s 内就到了 360 deg/s 的速度上限。先 `go-zero`（或者先把关节移到起点）。
- `--center` 默认取关节当前的位置。关节离第一个参考点多远都可以启动（`max-start-deg` 已去掉，2026-12-01）：position 的参考点从关节当前位置按 vel-max / acc 平滑过去；impedance 的 kp / kd 在 `gain-ramp` 秒内从 0 加上去，所以离得远时不要把 `gain-ramp` 设成 0。
- 默认参数在 `config/control.conf`。查找顺序：命令行 > `[mode.id]` > `[mode]` > `[common.id]` > `[common]` > 内置默认值；命令行里给一个值表示所有电机都用它，给逗号分隔的多个值表示按 `--id` 的顺序分别使用。
- 必须先存过零位。**关节限位目前已经去掉**（2026-12-01，按用户要求，以后写 controller 时再加回来）：`config/motors.conf` 的 `[limits]` 没有条目时，不截取目标值，不在限位前刹车，也不减小朝外的力矩。如果某个 ID 配置了限位：启动时关节在限位外就拒绝，运行中超出限位 3° 立即停止。
- 一直保留的保护：超速（`safe-vel`，现在是 360 deg/s，也是允许的最大值）、fault、长时间没有回复、adapter 报错，都会触发 brake → stop，Ctrl-C 也一样。
- 力矩保护 `guard-tqe`（2026-12-09，position / impedance，默认 2 Nm，范围 0.05 到 5）：每一拍发送之前，用最新的状态算出这条 MIT 帧会产生的力矩 kp·(p_ref − p) + kd·(v_ref − v) + 前馈，超过就**不发这条帧**，直接 brake → stop；电机回报的力矩超过也一样。
- gain 上限（2026-12-09）：kp ≤ 350 Nm/圈，kd ≤ 12 Nm·s/圈（以前是 50 / 2）。kp 能用到多大，用下面的 `kp-sweep` 在真机上测。
- 输出：运动报告 + 控制误差（position / impedance 是位置跟踪误差，velocity 是速度误差，torque 是力矩误差）+ 通信报告。
- 库接口 `run_control()`（`include/hts2/control.hpp`）：每一拍调用一次 setpoint 函数，以后整合 9-DOF 时直接接自己的轨迹。

## s2_tool kp-sweep：测 kp 能用到多大（2026-12-09）

```
./build/s2_tool kp-sweep --id 2 --kp 50,100,150,200,250,300 --dry-run
./build/s2_tool kp-sweep --id 2 --kp 50,100,150,200,250,300
```

一次只测一个电机。按给出的顺序逐级加 kp，每一级跑一次 impedance（MIT 0x21），中心是关节开始时的位置：

`gain-ramp + 保持 | 阶跃 | 保持 | 阶跃回来 | 保持 | 正弦（振幅渐入渐出）| 保持`

- 阶跃大小：每一级都让弹簧力矩 kp × 阶跃 = `--step-tqe`（默认 0.6 Nm，大约是 5036 静摩擦的 4 倍），所以 kp 越大阶跃越小（kp 50 时 4.3°，kp 300 时 0.7°），限制在 0.2° 到 5° 之间。也可以用 `--step-deg` 给所有级固定一个值。
- kd：`--kd auto`（默认）按 `--zeta`（默认 0.7）和 `--inertia` 算。默认惯量是 arm_ctrl 模型里**空载末端**的值（ID 2：0.0304，ID 1：0.0101 kg·m²）。装上工具后惯量会变，第一次扫完以后，用报告里拟合出来的惯量再扫一遍。
- 每一级算的东西：阶跃的超调、10% 调节时间、稳态误差；用二阶模型加库仑摩擦拟合两次阶跃，得到**惯量 I、摩擦 f、延迟**和实际阻尼比；每段保持末尾的速度 RMS 和高频力矩 RMS（看有没有嗡嗡振）；正弦跟踪误差；峰值力矩；跑完后的温度（查询 0x0C）。
- 判定：
  - STOPPED：被安全检查停下（力矩保护、超速、fault 等）。
  - NOISY：保持段噪声超过第一级的 3 倍，并且超过绝对下限（2 deg/s，0.03 Nm）。第一级只作为基准，不判 NOISY。
  - OVERSHOOT：超调超过 40%。
  - HOT：温度超过 60 °C。
  - OK：以上都没有。

  默认遇到第一个不是 OK 的级就停（`--keep-going` 继续）。级与级之间电机 stop 休息 `--rest` 秒。
- kp 最大可以给到 1000 Nm/圈（`control` 仍然是 350），用来找真正的上限。力矩保护默认 1.5 Nm（`--guard-tqe`）。`--dry-run` 打印每一级的 kp（Nm/圈 和 Nm/rad）、kd、阻尼比、固有频率、阶跃大小和力矩；如果阶跃本身就超过保护值，会给出警告。
- 结果保存在 `logs/kp-sweep_<日期>_<时间>/`：summary.txt（表格、最高的 OK 级、拟合惯量、按这个惯量算出的 kd 和 arm_ctrl 用的 wrist gain）、summary.csv、每一级一张图（kpNNN）。
- 离线测试：`build/sweep_test` 在 pty 上模拟一个电机（I 0.03，f 0.15 Nm，1 kHz 流水线），跑完整的两级扫描，拟合误差在 1% 以内；另外测了力矩保护（超过保护值的帧不会发出）、NOISY 判定，以及没有零位时只发查询帧。

## s2_tool test：固定测试，输出 PASS / WARN / FAIL

```
./build/s2_tool test list        # 列出所有测试项
./build/s2_tool test mit-track   # 只跑一项
./build/s2_tool test all         # 全部按顺序跑，最后打印汇总表
```
- 两个电机一起跑，1 kHz，参数固定。每一项都是去程加回程，结束时关节回到起点附近。
- 不检查开始位置（2026-12-01 起去掉了零位 ±30° 的检查）：每项测试都相对关节当时的位置最多动 ±20°。
- 结果（CSV、报告、summary.txt）保存在 `logs/test_<日期>_<时间>/`，可以用 `--out` 指定目录。
- 结论取三个维度里最差的：通信、安全、运动。安全类 FAIL 会让 `test all` 立即停止；运动精度类 FAIL 只记录，继续跑下一项。
- 稳态丢包：0 帧是 PASS；不超过 max(1 帧, 0.01%) 是 WARN；更多是 FAIL。阈值见 `tools/test_suite.cpp`。

## 零点：set-zero / zero / go-zero

```
./build/s2_tool set-zero --id 1,2     # 先用手把关节转到零位，再运行：发 stop，存下当前位置（不写电机）
./build/s2_tool zero                  # 只查询：存的零点、现在离零点多少度、在不在限位内
./build/s2_tool go-zero --id 1,2      # 会动：打印计划后立即开始，两个电机同步回零，再 brake → stop（Ctrl-C 随时停）
```
逻辑和旧项目一样（`include/hts2/zero.hpp`）：
- 零点文件是 `~/.hightorque_s2/zero_positions.txt`。旧电机用的是 `~/.hightorque/`，因为两边 ID 都是 1 和 2，所以必须分开。每条记录**还存了型号**，型号对不上 go-zero 就拒绝。
- 角度 = `wrap(raw − zero)`，折算到 ±180°。读数多出整圈（比如断电后多圈计数丢了）也不影响。
- 限位取 `config/motors.conf` 的 `[limits]`，必须严格在 ±180° 以内。电机在限位外时拒绝运动，运动中离开限位立刻停。`--force` 可以跳过限位检查。**目前 `[limits]` 没有条目**（2026-12-01 起暂时去掉，原来是 ID 1 ±170°、ID 2 ±90°），所以 go-zero 不做限位检查，总是走最短的那条路回零（转过 ±180° 的关节会从另一侧绕回去）。
- 回零用一条最小加加速度（min-jerk）轨迹，所有电机同时出发、同时到达。默认 `--vel 0.2 --acc 0.5`。到位后有一个慢积分补偿静摩擦造成的误差（`--corr-rate 0.5 --corr-max-deg 10.8`），误差在 `--tol-deg 0.72` 以内并停稳 `--settle 0.3` 秒才算到达。
- 每个 tick 发 0x20（位置 + 速度 + 加速度）帧，以 1 kHz 流水线运行，安全检查和通信报告和 `case` 一样。

## bus_test（阶段 3）

```
./build/bus_test --duration 10                 # 当前时序（自动），不开 BRS
./build/bus_test --duration 10 --brs           # 当前时序，开 BRS
./build/bus_test --sweep --duration 10         # 5 × 4 组采样点，开 BRS，约 3.5 分钟
./build/bus_test --sp 0.80,0.765 --brs --rate 1000 --duration 60 --rt   # 指定一组，1 kHz（同步方式）
./build/bus_test --pipeline --rate 1000 --sp 0.80,0.765 --brs --duration 60 --rt   # 流水线：按固定节拍发，不等回复
./build/bus_test --pipeline --rate 1000 --brs --duration 30 --rt --stagger-us 0     # 不错开（默认取 config 的 stagger_us）
```
同步方式（发 → 等回复 → 再发）每个周期至少要一次往返，RTT 约 1 ms，所以 1 kHz 必须用流水线。
流水线模式的 age = 回复晚了几个节拍：1 表示在下一个节拍之前就到了。
只发 `00 0B` 查询帧；开始前先核对型号；结束、出错或按 Ctrl-C 时都会恢复 adapter 原来的时序（只写 RAM）。
PASS = 0 丢包、0 迟到、adapter 无错误；WARN = 不丢包但有回复迟到；FAIL = 有丢包或者 adapter 报错。

## 安全规则

1. 新电机上**不要用旧项目的 `motor_tool`**，包括 `stop`。
2. 本库只能通过类型化的函数构造帧。`Adapter::command()` 会拒绝 `can send`，也永远不发数据类型 0。
3. 模式码 0x00 的查询帧不会让电机动（已实测）。其他所有帧都算"运动或系统"命令（`is_motion_or_system()`）。
4. adapter 的时序只写 RAM，不写 flash。
5. BRS（5 Mbps 数据段）和采样点按 `config/motors.conf` 设置（阶段 3 已验证）。
6. 多电机的流水线一定要错开（`stagger_us`），同一个电机的两条请求之间至少隔一拍。
