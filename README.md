# hightorque_s2 — 高擎 S2 电机（4530 / 5036）的 C++ host 驱动

这是新协议（厂家 SDK 4.1.0 /《高擎S2电机 FDCAN 通信协议解析手册》）的驱动，在 Mac 或 Linux 上通过 USB CAN-FD adapter（fdcanusb）控制电机。

旧电机（4438 / 5047，旧协议 v3.1.2）的驱动在另一个项目 `~/Documents/research/motor_control` 里。**两套协议不兼容**：旧工具发出的帧，新电机会当成运动指令执行，详见 [docs/protocol_notes.md](docs/protocol_notes.md) 的事故记录，反过来也一样。

## 当前状态（2026-11-30）

| 阶段 | 内容 | 状态 |
|---|---|---|
| 0 | 项目骨架；adapter 通信层（从旧项目复制并改写） | ✅ 完成 |
| 1 | 协议层，加 golden 测试（实测帧、PDF 例子、厂家代码的字节数组、假 adapter） | ✅ 离线测试通过 |
| 2 | 只读工具 `s2_tool`：scan / version / query / query-all，stop / brake（带身份检查） | ✅ 硬件验证通过（2026-11-30）：两个电机都找到，身份 OK，所有回复格式和代码一致，stop 正常；0x0F 不支持 |
| 3 | 采样点和带宽测试（`bus_test`，只发查询帧） | ✅ 2026-11-30：20 组采样点全部 0 丢包 → 默认 80.0% / 76.5% + BRS（启动时写 RAM）；**1 kHz 流水线 60 s 两个电机 0 丢包**，延迟 p50 1.1 / 1.8 ms |
| 4 | 逐个测厂家的 case（每个都先给方案再跑） | 下一步 |
| 5 | 控制循环和 1 kHz 流水线（position / velocity / torque / impedance），零点，限位 | — |
| 6 | 一拖多、周期返回 | — |

## 电机

| ID | 型号（电机自己报的） | 外壳型号 | 减速比 | 关节 | 限位 |
|---|---|---|---|---|---|
| 1 | 4530_02 | HTDW-4530-02-DNE | 30 | 末端关节（原来的 4438） | ±170° |
| 2 | 5036_02 | HTDW-5036-02-DNE | 36 | 皮带关节 1:1（原来的 5047） | ±90° |

两个都是固件 0.6.0、硬件 1.0.0；输入端和输出端编码器都是 14 bit。

## 编译和测试

```
cmake -S . -B build
cmake --build build -j
./build/protocol_test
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

## bus_test（阶段 3）

```
./build/bus_test --duration 10                 # 当前时序（自动），不开 BRS
./build/bus_test --duration 10 --brs           # 当前时序，开 BRS
./build/bus_test --sweep --duration 10         # 5 × 4 组采样点，开 BRS，约 3.5 分钟
./build/bus_test --sp 0.80,0.765 --brs --rate 1000 --duration 60 --rt   # 指定一组，1 kHz（同步方式）
./build/bus_test --pipeline --rate 1000 --sp 0.80,0.765 --brs --duration 60 --rt   # 流水线：按固定节拍发，不等回复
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
5. BRS（5 Mbps 数据段）默认关闭，等阶段 3 测出不丢包的时序再打开。
