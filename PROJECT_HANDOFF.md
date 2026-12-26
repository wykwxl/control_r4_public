# control_r4 开发交接

<a id="now"></a>

## 当前状态

**板端 Final（B4 + Logic3r1）已安装，下一步是承托台架实机验收。** G20 沿用上次确认的 0.3.17，本轮只更新板端。用户计划升级 USB 转 485 模块及遥控通信设备，暂缓接线干扰、实体掉线与局域网质量排查。保留故障保持、失联终止及全部硬件保护。日常操作见 [README](README.md)，旧记录见[历史交接](archive/PROJECT_HANDOFF_HISTORY.md)。

### Final 执行层回执

- 板端回传 `FINAL_INSTALL_OK 11 files, 4 configurations unchanged /root/before-stick-final.mtozvdc3`。正式目录重建后通过原生 6+3、监控 66、摇杆 20、自由控制 18、意图 14、原参考 9/9 和多周期 40 组核验。监控恢复到 `8765 STREAM 1 IDLE`，R5 伺服和吸盘服务 inactive，R4 伺服未安装。未启动实机动作。
- [发布入口](scripts/deployment/stick_final.py)对应 `R5-Stick-Final.zip`（SHA-256 `4688e4c041974a307bfbafc18ef6d60d716818838ab4f08268847f2bddf09813`）。安装前已返回 `FINAL_PTY_OK 26+14 /root/stick-final.yt4r8i78`，该目录 `batch-ok.json` 的 SHA-256 为 `e064b09ed5933614a0a1c0b2714aec03be2dc4235b21cc8b3005b53ccda4ba6e`。安装时包与回执摘要均核对通过。
- [负载诊断](scripts/deployment/stick_load_trace.py)先在临时副本通过 test_stream_single、test_single、test_cruise_pair，未再捕获串口超时，随后自动启动上述原版核验。单足 V4 30° 优化档、双足 V3 提前换向比回中后再请求分别节省 3981、1659 ms。单足另测中途撤销，确认 48 帧。650 ms 左右的停发及模拟断开为预设测试。此前偶发超时根因未定，本轮不涉及实体电机、FTDI 或现场 WiFi。

### 首轮失败记录与定位

- 首轮目录 `/root/stick-final.k3rnmzou` 仅供排查。软件清单核对通过，运行代码与整合包一致，仅更新[虚拟串口测试](embedded_sim/r5/R5_1/tests/stick_pty_test.py)。摇杆 PTY 17/26 通过，该目录不可用于安装。
- 九项失败中 7 项直接调用执行器，2 项走本机长连接。4 项发生在 gate 0。九条首报均为 CH1、`rx_bytes=0 crc_bad=0 pending=4`。按[传输实现](controllers/r4/transport.hpp)的通道遍历顺序，CH1 首报不能定位到单一路。54～123 µs 是检查结束相对 6 ms 截止点的迟延，未测得虚拟应答实际到达时刻。没有使用实体串口或现场 WiFi。新增中途撤销用例未列入失败，但因整组失败，脚本没有执行最后的撤销帧号、命中及提前量检查。

- Final 日志补充显示，单足 30° 优化档撤销预演的回执为 gate 2、48 帧，WS 请求至放行 1236 ms，回中对照 4665 ms，相差 3429 ms。单足 early 样本缺失，withdraw 不能替代 early。双足 early 573 ms，回中 2121 ms。以上均为虚拟串口单次样本。
- 9 个失败用例各自结束时四路收帧数一致，单路处理峰值最大 121.621 µs。[虚拟电机](controllers/r4/tests/pty_motors.cpp)在读齐 20 字节后才进入 accept，计时止于应答写入返回，未覆盖两端排队、唤醒和控制器读回。8 次首报 J1，另一次 test_single 首报 J3。仅凭这些数据无法确定超时发生在哪一段。
- [Trace 短测](scripts/deployment/stick_trace.py)收到 `PRIOR_REPORTS 9 / 9` 和 `TRACE_DONE NO_MISS`。旧故障 8 次为 J1/5/9/13，1 次为 J3/7/11/15，同一槽四路均未读到字节。仅发送 STOP 的 9000 周期共 36000 个窗口无缺失。最慢一槽为周期 4048、槽 1，1540 µs，其中控制端写完第 4 路至模拟端 poll 返回相隔 1479 µs，整槽仍提前 4468 µs 完成。该间隔含内核传递和唤醒，无法判定原超时原因。无规划器、实际步态负载或安装回执。

### 最新整合回执

- 板端返回 `INTEGRATION_OK /root/stick-report.pu94jygf software only, no PTY or installation`。保留该目录的 `software-ok.json` 和分组日志。核验包 `R5-Stick-Integration.zip`（SHA-256 `d6a92ed5976986873b06babb49453a87d40a0032c82b85c77fbdfe541346044f`）。[整合入口](scripts/deployment/stick_integration_check.py)在 B3 临时副本上核对 34 条前置条件和 11 个候选文件，重新构建 R5 和 R5_free，结束时复核正式目录清单。运行前后 R5 伺服和吸盘均停服，R4 服务未安装。
- 原生 6+3、单测 18+20+14、监控 66、旧参考 9+40、三组换向的 12+4 个出口、规划接口 3/3、恢复与比对 11/11、模型 145/145 全部通过。双足四组偏移对照与 B3 一致，连续后退八步的模型偏航仍为 −2.672°、横移 20.179 mm。
- [五档连续会话](scripts/deployment/stick_integration_session.py)共加载 29 段（含五段起始姿态），与同版独立直接规划的轨迹逐字节一致。V4 两个 15° 档均测 `ws`，30° 标准 `wwwwssssa` 在第 1、4 步各撤销一次预演，30° 优化 `wwdddd` 在第 2 步撤销。共 5 次撤销，含落脚后才返回撤销回执的情形，回中未误加载。双足 V3 的 `wwsad` 验证已完成的前进预演可换为后退。使用真实规划器与模拟执行器，未连接 G20 或真实电机。

### 摇杆纯软件验收

- 已收到 `R5-Stick-Logic.zip`（SHA-256 `f532ba9935950281b052eac1f83d29179b77540d97a5394dd4191fc6ef8f30bc`）的 `LOGIC_ONLY_OK`。原 20 项和新增 6 项单测、五档真实规划器搭配模拟执行器全部通过。起始姿态之后，回中未加载，W、S 各计算一次，短暂 A 未计算或放行。没有验证实际电机、串口和 G20。单足 W/S 计算用时 4168～5196 ms，双足 1594～1678 ms。脚本在发出预规划请求后立即模拟落脚，`overlap_ms 0` 不代表实机没有重叠。`90000` 来自单测模拟保持 90 秒。
- Logic2（`8d71aab32409dd32947104b0a8f72e2ebd5ee04e868f243e7d5d44add52ac7e4`）已收到 `LOGIC_COMPARE_OK`。20+10 单测通过，五档加载的起始、前进、后退轨迹分别与 Logic 一致。模拟首步标称时长的 1/3 时从 W 改 S，双足从落脚至加载 1774→403 ms，提前 1191 ms 开始算 S。单足 15 标准、15 优化、30 标准、30 优化的耗时变化分别为 5485→5568、5123→5075、5564→5563、5081→5037 ms。单次样本无稳定提速，四档均到落脚后 845～1248 ms 才开始算 S。原因是 Logic2 仅替换已算完的候选，单工作线程仍在计算续步 W。
- Logic3 候选仅对 V4 正在执行 W 时预演的下一步 W 增加中途撤销。连续两个 S 采样触发请求，导出器每 8 帧在仿真帧间核对序号、方向和帧数。撤销时丢弃私有模型的未导出行，恢复落脚快照并确认没有 step.part。恢复失败或未知错误继续拦截，已受理的摆腿不变。最多替换一次，落脚确认、最新采样及加载放行条件不变。双足沿用 Logic2。
- **Logic3r1 已收到 `LOGIC3_OK`。** 核验包 `R5-Stick-Logic3r1.zip`（SHA-256 `1b57ab12a65e67d64725ad0c285930e21327d671dae0200211d866c58ac8e065`）仅修正 Logic3 测试替身漏接 withdraw 的问题。板端 20+14 项单测、私有规划器编译、五档回中和换向均通过。起始、W、S 的加载内容与 Logic2 逐字节一致。四档单足均成功撤销下一步 W，另测不换向时 WW 的第二步也与 Logic2 一致。

首步按导出行数模拟 100 Hz 播放，约在 1/3 处由 W 推到 S。下表单位为 ms，等待时间从模拟落脚算到模拟执行器收到后退轨迹。每档各测一次，未覆盖真实电机、G20、网络、串口或加载后的放行耗时。

| 档位 | Logic2 等待 | Logic3r1 等待 | 节省 | 落脚前多久开始算 S | 撤销时预演帧数 |
|---|---:|---:|---:|---:|---:|
| 单足 V4 15° 标准 | 5563 | 1736 | 3827 | 2573 | 144 |
| 单足 V4 15° 优化 | 5040 | 2214 | 2826 | 2065 | 120 |
| 单足 V4 30° 标准 | 5562 | 1732 | 3830 | 2574 | 144 |
| 单足 V4 30° 优化 | 5041 | 2216 | 2825 | 2065 | 120 |
| 双足 V3 | 403 | 524 | −121 | 1089 | 不适用 |

四档单足平均从 5301.5 降至 1974.5 ms。收益来自将后退计算前移，回中停稳后才换向时不能套用。双足沿用原预判逻辑，单轮多等 121 ms 的原因待确认。若需判断是否稳定变慢，按同一换向时刻交替运行两版，对比多轮耗时和开始预演时刻。

### 12 月 24 日实测与候选变更

- 桌面两份 `run_1798075738605847`、`run_1798076673058341` CSV、同名会话摘要和 `R5_1224_diagnosis.log` 对齐后，单足 V4 30° 标准档 8 轮共 36 次起摆，35 次收敛。09:43:40 四路 USB 写入 −71，FT4232H 在 4-1.2 断开两次并重新枚举。10:06:40 在 WAIT 的 CH1 单路超时另查。G20 一轮断开、一轮采样超时，未确认 WiFi 根因。
- 三段已放行历史 `wwwwssss`、`ddddaaaa`、`sssswwwwaaa` 的下一候选分别报三足支撑、左前触地超时、三足支撑。候选方向未知。另有一次就绪后支撑条件变化和一次疑似同类的放行拒绝。原控制及保护以 B3 为准。
- [B4 首轮核验](scripts/deployment/stick_b4_check.py) 在板端 `/root/stick-b4.b1yggnxx` 完成部分检查，请保留目录。20 项单测、66 项监控、9+40 组参考通过。[历史回放](scripts/deployment/stick_b4_replay.py) 的三段历史接 A 均复现原故障，拒绝后分别改走 W、W、D 与 B3 逐字节一致。第三段接 W 的落脚加速度为 4.677 m/s²，超过 3，接 S 触发重采样限速。第一段接 A 的摆动时长乘 1.1、预瞄不变时最小裕量 56.56 mm，仅为仿真候选。
- [B4 Follow](scripts/deployment/stick_b4_follow.py) 的[五分支仿真](scripts/deployment/stick_b4_search.py) 在 `/root/stick-b4.b1yggnxx/follow-nhw95zsz` 完成 99 次试验。仅 `wwwwssss+a` 的上述候选可接四方向。`ddddaaaa+a` 将周期乘 1.2、预瞄乘 0.75 后只接得上 W，不能采用。`sssswwwwaaa` 后 A、W、S 三个分支均未解决。S 触发 J9 参考速度 88.1937°/s 超过 88°/s，且加速度峰值已达 4.954 m/s²。三个前缀与试验后 D 分支都与原 B4 导出一致。
- 首轮虚拟串口 2/4 通过，Follow 为 1/4。两轮五条失败记录均为四路待回，首条 CH1 的 `rx_bytes=0 crc_bad=0 pending=4`。应答器已有耗时从处理完整帧开始计，无法定位等待。未用实体 FTDI 或 G20，不能以此判断实机掉线原因。
- [Arc 转向试验](scripts/deployment/stick_b4_arc_search.py) 见 `/root/stick-b4.b1yggnxx/arc-f2q5zk1o`。`sssswwww` 后的前三次左转选 RR、FR、RL，预瞄乘 0.65，再接 A/W/S/D 均通过，最小支撑裕量 11.49 mm，失载 0 ms。`ddddaaaa` 后再左转改由 RL 起摆，接 A/W/D 成功，接 S 时原 RR 仍失败。Arc 的 trace 和 shared 两组 PTY 各过 3/4。[时间戳](scripts/deployment/stick_b4_window.py) 显示 trace 的右转用例四路虚拟电机在截止后 886～907 µs 才开始处理请求，不能由此判定是调度、内核队列或实体 USB 故障。
- [Transfer](scripts/deployment/stick_b4_transfer.py) 在 `/root/stick-transfer.5ce48amd` 完成原生 3、单测 18+20、旧参考 9+40、同核虚拟串口 4/4。原 12 个出口仅单足 V4 30° 标准档右转四次、左转五次后接后退（`ddddaaaaas`）失败。虚拟串口通过不能排除现场 USB 问题。
- [Return](scripts/deployment/stick_b4_return.py) 在该目录的 `return-6bwcprl4` 得到 `B4_RETURN_OK`。首次后退 FL 步幅乘 0.85、时长乘 1.1，保持高度优先，沿机身后退 17.80 mm，最小支撑裕量从 −41.14 变为 +42.49 mm，失载从 1 变为 0 ms。立即左转再用 FL，沿用 0.9 预瞄和原节拍，裕量 +61.74 mm。固定参数版前九步与 Transfer 相同，原 12 个出口及新增 4 个出口通过，撤销重放一致。已将参数写入工作区候选，沿用现有落脚快照，更新源码登记并保留 B3 缓存身份。以上均为模型结果。
- **B4 完整回归**保留 `/root/stick-b4-final.syc7drhv` 及其 `core-ok.json`、构建和日志。原生 6+3、单测 18+20、监控 66、旧参考 9+40、[换向 12+4](embedded_sim/r5/free_planner/tests/stick_transfer_test.py)、[规划接口 3/3、双足偏移、撤销 11/11、仿真 145/145](scripts/deployment/stick_b4_suite.py) 均通过。同核 PTY 16/25，旧版 14 项尚未执行。多项出现 `rx_bytes=0 crc_bad=0 pending=4`，其中后退再左转用例仅见 FAULT_HOLD，须查原日志。不能由此判断真实串口或 G20 状态。
- B4r1 在同目录确认 `CORE_OK`。旧同核失败 9 项保存在 `prior-tqf0hsjw/pty-pinned.log`。本次虚拟电机、执行器、规划器分别绑定 CPU 7、6、5，14/25 通过，10 项失败、1 项错误。11 项首条故障均为 CH1、`rx_bytes=0 crc_bad=0 pending=4`，其中 3 项在 STICK 前，后退再左转用例仅到 gate 0。未运行旧版 14 项，未生成完整回执。保持 B3，禁止安装。
- [Timing 短测](scripts/deployment/stick_b4_timing.py) 见 `/root/stick-b4-final.syc7drhv/timing-pv5fp1fh`。四路 PTY 只发[停止帧](controllers/r4/tests/pty_timing.cpp)，A1、B1 各过 12000 个窗口。B2（模拟端空闲 poll 1 ms）和 A2（原版）四路首次处理分别晚于截止 824～848 µs、2514～2535 µs。两次均在第一组请求，控制端观察超时的迟延约 54、124 µs。未定位到调度或内核队列，不能推断现场 FTDI 故障。
- B4r2 已确认 `CORE_OK`，诊断目录 `/root/stick-b4-final.syc7drhv/queue-r6xlittq`。A1/C1/A2 各过 12000 个窗口。C2 第 31 周期第 0 槽，截止后 190～195 µs 四路 PTY 主端各有 20 字节未读，首次处理晚 512～555 µs。模拟进程从周期前到超时、到事后复读的累计排队增量分别为 0 和 6396 µs（[schedstat 字段](https://docs.kernel.org/scheduler/sched-stats.html)）。事后读数覆盖更长时间，支持调度延迟假设，不能当作单帧精确等待时间。CPU 分组未解决，未启动 25+14 项。
- B4r3 在 `/root/stick-b4-final.syc7drhv/queue-a03oext_` 复核，核心回执一致，7/6 分核，仅虚拟电机 RR 1。D1 过 12000 窗口，D2 在周期 2333 的第 0 槽四路超时。截止后 59～62 µs 主端未读均为 0，排队计数两次增量均为 0，模拟端完整帧记录时间晚于截止 4160～4177 µs。该时间戳位于读取并校验之后，不能断言帧何时变为可读。与 C2 证据不同，单独提升模拟端优先级未消除超时。25+14 项未启动，现场仍为 B3。
- **软件优先。** 暂停 PTY 分核与优先级试验。保留核心目录和诊断结果。真实 USB 重新枚举、单路反馈超时和 G20 失联须分开判断。保持 6 ms 反馈期限、30 ms 周期间隔保护和故障保持策略。原 B4 的 25+14 项已由 Final 26+14 项取代，旧回执不能用于安装新版。
- [摇杆会话](coordination/stick.py) 增加实际计算方向与当前请求方向的区分。非起始动作在规划完成时收到中位，轨迹保留在规划器私有目录。预判偏离后又回到原方向，复用同一落脚点的结果，等待新采样再加载。已受理动作、初始姿态、落脚门控与执行端校验不变。测试见[14 项意图回归](coordination/tests/test_stick_intent.py)和[纯软件检查](scripts/deployment/stick_logic_check.py)。
- B4 的拒绝处理限定 V4。仅明确恢复快照的两类模型拒绝可保留会话，任何已受理动作仍需独立确认落脚。仅已核准后速度波动导致的稳定计时清零允许限时复核。撤销候选后要求重新回中、新方向和完整放行。未知拒绝、互锁、失联、反馈故障依旧终止。G20 0.3.17 沿用回中提示，具体拒绝原因查 `STICK_STREAM reject` 或 `STICK_STREAM stability`。现场参数与保护阈值未改。

| 事项 | 已确认 | 交接时仍待确认 |
|---|---|---|
| 板端部署 | Final 已安装到 `/root/control_r4`，安装结束监控空闲，硬件停服。 | 下次接入按现场最新状态判断，无需重装。 |
| 离线核验 | 预演与轨迹 11/11、模型 145/145、虚拟串口 26+14 通过。 | 失联保护、计划耗时和步态偏移仍需实机对照。 |
| G20 | 0.3.17，versionCode 23。连续摇杆走板端 `8765`，`8766` 为独立模型。 | Final 的回零、静态反馈、单步与换向回执。 |
| 现场状态 | Final 安装后只读检查显示软件急停 `latched=false`、联合任务 `IDLE` 且 `active=false`。FTDI `FTBWMGXF` 的 if00～if03 依次指向 ttyUSB0～3。 | 仅确认接口枚举。硬件急停、16 轴反馈、回零及带载通信稳定性仍待现场验证。 |
| 板端清理 | 已按截图给出临时目录与 ZIP 清单，最新备份须保留。 | 尚无清理结果。先核对目录现状再判断。 |

<a id="pending"></a>

## 下次从哪里继续

1. **安装后只读检查已完成。** 下一项是承托台架回零与静态反馈验收，首次停在 `WAIT` 核对状态，暂不进入摇杆起始姿态。如果重启、重插或状态发生变化，重新核对急停锁、任务状态及 FTDI 四个接口。异常时保留输出并查因，不自动解锁或启动。
2. **验收从健康回零开始。** 按 [G20 现场操作](README.md#stick-live) 核对独立承托、四脚脱附、回零净空、泵阀 OFF、人员离开及独立停止或断动力手段。此前现场曾缺独立硬件急停，接手时须按现状确认。G20 软件急停依赖通信。获得健康 `WAIT`、`home_verified`、16/16 FOC 和稳定反馈后，再从单足 V4 30° 标准档一摆回中开始。先收集单步和停稳结果，再推进连续前进、暂停续走、换向与双足 V3。
3. **收到数据后先定位，再改动。** 记录档位、实际输入序列、步骤或落脚序号、异常时间、电机会话及服务版本。重点看右前 J5～J8 跟踪，双足后退的横移与偏航、转弯退出表现，及计划完成到下一步受理的时间。台架验收范围为承托状态下的无吸盘控制。
4. **后续开发顺序。** 先完成控制和通信验收，再做用户已提出的 G20 操控界面整理。G20 接收器是后续备选方向，目前仍用现有连接。PID 采集、P003 对照与历史联合故障按对应数据单独接续，细节见[历史记录](archive/PROJECT_HANDOFF_HISTORY.md#analysis)。

<a id="g20-console"></a>
<a id="delivery"></a>
<a id="current-tasks"></a>

## G20 与任务边界

- 正常验收可在 G20 操作。连接 `http://192.168.1.12:8765`，载入现场密钥，进「控制 → 独立操作」。启动吸盘监测，确认四杯反馈与八路 OFF。点「启动电机并回零」会使能及产生动作。健康 `WAIT` 后，进入「连续摇杆 · 无吸盘实机」，左杆回中并确认起始姿态。该确认也会产生实际动作。等「停稳保持，可继续推杆」再开始。板端终端用于部署、清理、状态与日志检查。
- 连续模式使用 **单足 V4、双足 V3**。左杆上下前后、左右转向。回中取消下一步，已受理的摆动可继续落脚并保持。会话结束或切档后按流程重回 `WAIT`。当前 G20 直接建会话，`motor-stick` 为旧终端入口。G20 要求吸盘监测在线及八路新鲜 OFF 读回。
- 保留独立周期模式 **单足 V3、双足 V2**，以及原吸附联合入口 `combined`、`combined-biped`、`combined-free`。P003 随腿推进和 PID 采集各有自己的任务身份。按 [README 任务表](README.md#tasks) 选择，避免用连续步态替换原周期轨迹或联合气路流程。
- G20 0.3.17 在连续控制期间降低历史曲线请求频率、暂停隐藏图表重画。实时状态、摇杆采样和 650 ms 输入保护沿用 0.3.16。退后台、断链、回执异常均结束会话，下一次需重新进入。
- 正常结束遥控进入 `STICK_PARK`，电机仍在输出。确认承托后按现场流程停服、核实卸力并隔离动力。电机停服仅尝试全轴 STOP。吸盘服务停服保留继电器输出。解除软件急停锁只解除锁定。

<a id="architecture"></a>
<a id="control"></a>

## 代码位置与关键约束

| 查什么 | 入口 |
|---|---|
| G20 界面和左杆输入 | 独立工程 `Teleoperation/G20Control` 的 `src/main/assets/stick-live.js`、`console.js`、`index.html`，及原生连接层 |
| 板端会话、准入和预演 | [monitoring/server.py](monitoring/server.py) 的 `/api/stick-stream`，[coordination/stick.py](coordination/stick.py)、[motor_only.py](coordination/motor_only.py)、[ownership.py](coordination/ownership.py) |
| 执行器、串口、启动保护 | [controllers/r4/main.cpp](controllers/r4/main.cpp)、[stick_step.hpp](controllers/r4/stick_step.hpp)、[transport.hpp](controllers/r4/transport.hpp)、[cycle_timing.hpp](controllers/r4/cycle_timing.hpp)、[startup_j6.hpp](controllers/r4/startup_j6.hpp)。R5 共用这些核心源码，服务入口在 [controllers/r5/service.py](controllers/r5/service.py)。 |
| 局部规划、模拟与缓存 | [free_planner](embedded_sim/r5/free_planner/)，重点是 `src/main.cpp`、`src/stick_model.cpp`、`src/pair_v3.hpp` 与 [free_plan.py](coordination/free_plan.py)。`build/R5_free` 放规划目标，`build/R5` 放 R5 执行器。 |
| B3 离线和发布 | [stick_b3_release.py](scripts/deployment/stick_b3_release.py)、[stick_b3_suite.py](scripts/deployment/stick_b3_suite.py)。原生与虚拟串口检查可从 [R5_1/tests](embedded_sim/r5/R5_1/tests/) 找到。 |
| 原联合控制、气路和诊断 | [coordination](coordination/)、[suction](suction/)、[diagnostics](diagnostics/)，分发入口为 [sim.sh](sim.sh)。 |

- **B1 通信和控制周期。** R5 100 Hz 执行，30 ms 控制间隔保护保留。`stick-status` 用于会话中轻量检查，初始准入走全量状态。`cycle_totals` 统计完成周期和超过 10 ms 的工作耗时，`cycle_timing` 记录异常窗口。只降低单步规划进程调度优先级，分核仅用于虚拟测试。
- **B2 预演与换向。** 运动中连续两帧同向输入可提前计算一项候选。落脚、停稳并收到新输入后校验和选用，再等新采样放行。改向从模型快照重新计算，已执行历史和执行器状态不回退。真实放行依赖本轮电机反馈和互锁。模型快照不采集实机机身姿态或足端接触。
- **B3 已采用的参数改动。** 单足右前出弯步幅 85%，本摆不压缩时间。再次右转时前 3 摆落脚预瞄 0.75，第 4 摆航向修正增益 2.05，左后 J9 预留 5°/s。双足仅后退同向连续第 3 步起修正。仿真 S8 横移 29.325→20.179 mm、偏航 −3.836→−2.672°，三条转弯退出样本横移绝对值增加 0.083～0.215 mm。分核虚拟串口提前给反向的两档节省 1548 ms（双足）和 3981 ms（单足 30° 优化）。生产参数以正式源码和回执对应段为准。
- **参考兼容。** 自由参考按当前、B2、stick016、FR4 等登记核对身份。缓存优先级与损坏拦截有回归。更改规划、冻结上游、模型或导出器时，同步核对 `SOURCE_PROVENANCE.json`、缓存身份和旧参考 9+40。双足规划与执行同用 `pair_v3.hpp`，改它时核对两套构建。

<a id="parameter-history"></a>
<a id="protection"></a>

## 配置与保护

板端 R5 保护配置为 `/var/lib/im6014-r5/hardware.conf`，以现场 SHA 和 systemd 实际加载路径为准。Final 安装前后校验的四项另含 `runtime/R5/hardware.conf`、`runtime/suction/hardware.json` 和 `suction/config/stage_control.json`。保留现场零位、方向、限位、预算和原始标定历史。参数组规范及标定公式见[配置身份与标定历史](archive/PROJECT_HANDOFF_HISTORY.md#parameter-history)。

| 腿 | 全局关节 | 通道 / ID | FTDI 接口 | 原生腿号 | 杯 ID / 泵 / 阀 |
|---|---|---|---|---|---|
| 左前 | J1–J4 | CH1 / 1–4 | if00 | 0 | 4 / 1 / 5 |
| 右前 | J5–J8 | CH2 / 1–4 | if01 | 1 | 12 / 3 / 7 |
| 左后 | J9–J12 | CH3 / 5–8 | if02 | 2 | 16 / 4 / 8 |
| 右后 | J13–J16 | CH4 / 5–8 | if03 | 3 | 8 / 2 / 6 |

- 保留 FTDI 的 `/dev/serial/by-id/…FTBWMGXF-ifXX-port0` 绑定。`ttyUSB0`～`ttyUSB3` 可随枚举变化，后腿 ID 相同，诊断时必须带通道。
- R5 启动保护 revision 3 覆盖 16 轴。保留启动选圈、回零包络、力矩预算和软急停锁。此前有回零碰撞记录，复盘用 `R5_STARTUP`、`R5_STARTUP_REJECTED` 及会话摘要。`R5 hw check` 会发 STOP，`R5 hw zero` 会写零位，`R5 hw validate` 只核对配置。设备或调度故障先按[恢复流程](README.md#recovery)查明原因，避免自动重试、放宽阈值或手动删锁。

<a id="analysis"></a>

## 取证与故障定位

| 数据 | 用来定位什么 |
|---|---|
| `im6014-monitor.service` 日志 | `STICK_STREAM` 的阶段、采样序号、落脚序号、采样间隔和处理耗时。区分断链、采样超时与电机故障。 |
| `im6014-r5-servo.service`、内核日志 | `STICK run=`、`FAULT_HOLD:`、CH/ID、串口超时或 CRC、USB 重枚举及调度异常。`rx_bytes=0` 仅表示本次接收未读到字节。`crc_bad` 统计有帧头但 CRC 失败的候选，`pending` 是该槽仍在等待的通道数，`late_us` 是结束检查时相对接收截止点的延迟。 |
| `STICK_PLAN` | `plan_ms`、`overlap_ms`、`land_to_load_ms`，最后一项可包含主动回中等待。对比延迟需对齐实际输入和落脚事件。 |
| `logs/hardware/R5_2-1/run_*.csv` 及同名 `.session.txt` | 关节级原始记录、选圈、周期与退出。用 `stage_session`、`stage_run`、`stage_gate`、`source_index`、时间与相位对齐。第 0 段为起始姿态，`STICK_MOVE`、`STICK_SETTLE`、`STICK_PARK` 分开统计。 |

按完整的 16 轴反馈帧分析，明确过滤缺帧、陈旧反馈与故障保持。区分参考与实测、给定力矩与驱动反馈。精确复核 PD 优先用同帧 `control_sample`。PID、P003 与其他联合日志位置见[历史交接的数据索引](archive/PROJECT_HANDOFF_HISTORY.md#analysis)。

<a id="inventory"></a>
<a id="workflow"></a>
<a id="evidence"></a>

## 工作区、交付和回滚

- Windows 工作区只做文本、标准库静态检查和有界日志读取。机器人构建、仿真、PTY 和硬件验证在 TQ3588 Linux 进行。G20 是独立 Android 工程，沿用原签名和校准数据，按需单独构建。密钥由现场保管。
- [Git 协作范围](README.md#git)包括共享 R4/R5 源码、测试、固定参考、模型和上游库。交付前看 `git status --short --branch` 和 `git diff --cached --stat`。不要把现场配置、生成缓存、原始日志或部署包加入提交。旧版工作副本合并前先备份运行数据。
- Final 的 `batch.json` 登记 34 个源文件，核对时同路径以 `after` 覆盖 `before`。这可以复核本次交付范围，不能证明板端其他文件都与仓库一致。历次维护脚本集中在 [scripts/deployment/](scripts/deployment/)，保留包内模块名。
- 当前发布包 `Teleoperation/deployment/R5-Stick-Final.zip`，摘要见上文。G20 交付 `R5-G20-0.3.17-stick-debug.apk`，此前已核对 SHA-256 `bdc86dd6627f045375492b0e62be21d1b2387a1f25b54d8ea854ca80681eaeb9`。
- **完整保留最新回滚目录 `/root/before-stick-final.mtozvdc3`。** 恢复 B3 涉及 `old.tar` 中的旧源码、独立存放的 `build/R5` 和 `build/R5_free`、新增文件清单 `added.json`。同时保留 `cal.json`、`batch-ok.json` 和安装日志。实机验收前保留旧备份链。清理临时构建前先留存诊断日志。
- 归档是历史快照。早期版本号、待安装步骤和调参候选按各自试验日期解读。新一轮只更新本页的事实、决策、验证边界与下一步。操作流程有变化再更新 README。
