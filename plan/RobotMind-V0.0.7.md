# RobotMind V0.0.7｜执行、安全与恢复系统

**详细设计 · M4 执行闭环 · C++20 单进程仿真** · [仿真验收记录](RobotMind-V0.0.7-acceptance.md)

[总体架构 §4、§8、§10–13](RobotMind-V1.0.md) · [V0.0.6 技能与策略](RobotMind-V0.0.6.md) · [V0.0.5 世界与证据](RobotMind-V0.0.5.md) · [验收夹具](RobotMind-scenarios.json)

**目标**　让一个技能步骤从只读绑定走到可验证的结果。每次派发都能追溯到当前实例、有效授权、完整租约和阶段条件。失败时能回答动作是否可能发生、资源为何继续隔离、下一步允许做什么。

**贯穿场景**　身体 C 搬运两用盒。第一次派发前夹爪下线，可以放弃原提案，重新选择吸盘。若已抬升后失联，即使吸盘仍健康，也必须先确认停止并复核持物。两种情况下都不能把旧命令转发给另一实例。

[TOC]

## 1. 交付范围与接入点

### 1.1 版本边界

固定工作台、一个活动身体、一个执行任务、一个物体、顺序阶段。支持单独提交 LocateObject、PickUp、PlaceObject。验收程序可在同一会话和任务内显式串联步骤，逐步提交，成功后才读取下一步。保留跨步骤持物状态及任务截止。没有后继步骤时，持物仍受监管。

| 本版交付 | 后续边界 |
|---|---|
| 单写事件循环、步骤执行器、阶段模板、异步仿真命令与回读 | M5 负责外部任务协议、目标分解、规划与重规划 |
| 原子租约、保留资源、隔离、安全门、受控停止与授权复位 | 无真机接入、驱动控制、自动安全放置或硬件安全认证 |
| 观测刷新、动作失效、窗口验证、取消与有界恢复 | M6 汇总全系统 16 格与 24 项专项测试并冻结基线 |
| 仿真故障注入、JSONL 审计、确定性回放 | 不从日志恢复旧命令，不把仿真时限用于真机 |

**退出依据**　单步抓取成功必须证明 Holding、离开原支撑、非空闲并保有原臂与工具。放置成功必须证明目标区、目标支撑、稳定、脱离与空闲并结束持物。请求取消、命令超时、租约到期均不能单独作为已停或已释放的依据。

### 1.2 与现有实现对接

| 当前入口 | V0.0.7 接法 |
|---|---|
| [StrategyResolver 与 BoundStep](../include/robotmind/strategy/resolver.h) | 复用 bind、revalidate 和原始角色句柄。m_acquire 为本步新增，m_reuse 为已持有，m_retain 为下一步保留。m_witness 只证明后续释放可行 |
| [策略配置](../configs/strategies.json) 与 [技能配置](../configs/skills.json) | 从绑定保留的目录取精确版本、阶段、超时、失败分支与 post。按模板取参数，禁止遍历 m_inputs 自动派发，里面可能含未来放置的参数 |
| [CapabilityRuntime](../include/robotmind/capability/runtime.h) 与 [能力定义](../src/capability/catalog.cpp) | 每轮冻结当前实例和健康度。以 required 指定原句柄，检查实际输入、版本和有效限制。完成事件按同一契约验证输出 |
| [IProvider](../include/robotmind/provider/provider.h) | 现有接口负责装配、状态与导出。新增独立的命令端口，由装配层把实例代次映射到仿真执行端点，保留原有只读 Provider 测试 |
| [WorldModel](../include/robotmind/world/model.h) 与 [条件端口](../include/robotmind/ports/world.h) | 用受限适配器调用 invalidate、beginVerification、verify。观测仍由 connect 绑定的来源提交并 sealFrame。执行器无任意事实写权限 |
| [绑定档案](../configs/binding-profiles.json) 与 [世界配置](../configs/world.json) | 复用工具别名、TCP、基座、标定、几何限制和证据有效期。沿用同一作用域和虚拟时钟 |

本版新增类型、端口、路径与命令行均为设计约定。现有 C++ 类型在适配层转换。execution 和 safety 只依赖领域值与抽象端口，不直接包含仿真器、具体 Provider、设备驱动或验收数据。

## 2. 运行时与消息契约

### 2.1 单写控制路径

```text
StepRunner → Runtime → Executor → BindingPort / ResourcePort / WorldPort
                          │
                          └→ Dispatcher → SafetyGate → CommandProvider
                                  │                        │
                                  └→ ImpactPort             └→ EventSink → Runtime
传感器 → ObservationPort → WorldModel → 变化通知 → Runtime
控制入口 → StopCoordinator → 独立停止端口 → 停止回读 → Runtime
```

Runtime 持有时钟、事件队列及唯一的执行写权限。Provider 的 start 和 cancel 均立即返回句柄或结构化拒绝，回调只投递事件。禁止在回调内推进阶段、修改租约或直接完成步骤。每次派发后让出控制权，即使仿真同步产生回执，也在下一轮消费。

| 记录 | 必填字段与约束 |
|---|---|
| ExecutionRequest | trace_id、原 StepRequest、受信任的授权引用、任务绝对截止、可选只读目标条件。调用者不能提交实例、租约、命令或允许结论 |
| ExecutionState | session、epoch、task、step、attempt、phase、stage_id、当前命令、各截止点、绑定、租约集合、影响令牌、补证和重试计数 |
| Command | session、epoch、task、step、attempt、stage、command_id、instance（含 Provider 代次）、operation 与版本、实际参数、deadline、租约引用及 token、授权版本 |
| CommandEvent | 完整关联标识、端点代次、command_seq、sample_ms、状态、输出或错误、impact、是否确认静止。接收时另记 received_ms 和全局 seq |
| StepResult | 状态、技能与策略、尝试链、最近有效验证报告、综合影响、风险、持物引用、资源处置、结构化错误和恢复建议 |
| Error | code、module、reason、字段路径、关联 ID、details、impact、recovery_hint。保留根因及处置失败链 |

所有 ID 区分大小写。attempt_id 每次新尝试分配，command_id 每次实际调用分配，重传沿用原 ID。作用域、代次和计数器禁止回绕。时间为同一会话的无符号单调毫秒，时间加法检查溢出。距离 m、质量 kg、速度 m/s、角度 rad。位姿携带坐标系、采样时间和标定版本。

### 2.2 端口

以下为语言无关签名。除事件投递外，可能失败的操作统一返回 Result。普通调用方无法取得执行端点或构造已授权命令。

```text
ExecutionPort.submit(request)                 → StepHandle
ExecutionPort.cancel(step_id, reason)         → CancelReceipt
ExecutionPort.get(step_id)                    → StepView
Runtime.tick(now_ms)                          → EventBatch
ResourcePort.acquire_all(owner, claims, ttl)   → Lease
ResourcePort.renew(lease, ttl)                 → Lease
ResourcePort.transfer(lease, subset, owner)   → LeaseSplit
ResourcePort.release(lease)                   → Receipt
SafetyPort.evaluate(command, view, leases)    → Decision
Dispatcher.start(command, leases)             → CommandHandle
Dispatcher.cancel(command_id)                 → CancelReceipt
CommandProvider.start(validated, sink)        → ProviderHandle
CommandProvider.cancel(provider_handle)       → CancelReceipt
StopPort.request(scope, targets, reason)      → StopHandle
StopPort.reset(stop_id, authority, evidence)   → ResetReceipt
RecoveryPort.review(case_id, proof, authority) → ReviewResult
```

同一 session 内以 (task_id, step_id) 去重，规范化请求相同则返回原句柄或结果，内容不同返回 IDEMPOTENCY_CONFLICT。不同任务在执行、持物或受阻期间返回 TASK_BUSY。仅允许持物所有任务继续提交匹配的放置或受控处置。M5 再处理面向用户的任务幂等键。

### 2.3 事件顺序与时间边界

同一虚拟时刻先按下列优先级，再按 Runtime 分配的递增 seq 排序。每个时间点先接收已到期的定时器及输入，禁止跳过途中截止点。新到的高优先级事件在下一条普通派发前处理。

1. 停止请求、硬故障、权限撤销、取消、关机。先锁存禁止推进，再处置当前命令。
2. 更新设备和 Provider 状态、观测、封帧与过期事实。处理租约到期和续租。相等时先到期，过期后禁止续活。
3. 检查截止点，处理停止确认、命令事件与验证结果。完成事件即使 sample_ms 较早，只要到达已越界就不能改判本次成功。
4. 复查在途动作的 hold、绑定身份、期限和资源，推进一次状态转移。最终安全检查前再读取停止锁存与最新版本。无可运行项时跳到下一事件或最近截止点。

普通命令只允许 now < deadline。若同刻收到取消与成功，以取消阻止后继阶段，成功回执仍作为影响审计线索。若停止确认到达时已超时，保持隔离，交受权复核处理。控制队列预留停止通道，普通队列溢出禁止新发令，记录 QUEUE_OVERFLOW 并按在途风险停止。不能因日志拥塞丢弃关键处置记录。

### 2.4 仿真默认配置

建议新增 configs/execution.json。以下数值中等待、补证、验证、停止、任务及额外尝试沿用总体架构。租约与刷新节奏为本版仿真建议值，均应可配置。

```json
{
  "schema_version": 1,
  "revision": 1,
  "task_timeout_ms": 30000,
  "resource_wait_ms": 2000,
  "observation_ttl_ms": 1000,
  "verification_ms": 1500,
  "stop_ack_ms": 1000,
  "lease_ttl_ms": 1200,
  "renew_every_ms": 400,
  "refresh_every_ms": 250,
  "extra_observations": 2,
  "extra_attempts": 1
}
```

有效 TTL 取配置、来源上限和样本声明的最小值，现有 sensor 与 body 上限为 600 ms。周期刷新必须采新样本。拒绝未知字段、重复键、非法范围、续租周期不小于租期、无法满足双帧间隔的采样配置及超出架构上限的重试次数。失败保留原配置。运行中的步骤固定策略版本，策略或标定替换使其重新接受有效性检查。

## 3. 步骤执行器

### 3.1 状态机

| 状态 | 进入动作 | 出口 |
|---|---|---|
| RECEIVED | 校验请求、授权、截止和任务占用，分配步骤句柄 | BINDING 或 REJECTED |
| BINDING | 冻结同一时刻的世界、能力、资源与持物视图，调用 bind | 有提案进 ACQUIRING，缺证进 OBSERVING，冲突进 WAIT_RESOURCE，确定无解进失败处置 |
| OBSERVING | 通过获准的只读观测路径补证，绝不猜测属性 | 新快照重新绑定或回到原验证阶段，耗尽按风险处置 |
| WAIT_RESOURCE | 订阅相关资源变化，保留原等待截止 | 变化后重新绑定，超时 RESOURCE_BUSY |
| ACQUIRING | 原子申请新增项并核验复用项 | 成功进 RECHECKING，冲突无部分占用 |
| RECHECKING | 原绑定、当前租约、授权及条件一起复查 | 有效进 STAGING，失效时先处理已持资源 |
| STAGING | 校验阶段入口、物化参数、建立必要的持物记录 | 本地检查、DISPATCHED 或 VERIFYING |
| DISPATCHED | 等回执并持续监控，不阻塞事件循环 | 完成后复查阶段出口，失败进 RECOVERING，取消或危险进 STOPPING |
| VERIFYING | 在一致快照上检查完整 post 与最新风险 | 通过进 FINALIZING，缺证补采，反证或截止进 RECOVERING |
| FINALIZING | 确认无在途动作，提交持物变更、资源处置和证据记录 | SUCCEEDED 或 BLOCKED |
| CANCELING / STOPPING | 关闭普通派发，发取消或优先停止，等待确认 | RECOVERING 或 BLOCKED |
| RECOVERING | 核对停止、物体、工具、资源和剩余预算 | 允许时新尝试，否则 FAILED、CANCELED 或 BLOCKED |
| BLOCKED | 保持隔离，允许查询、停止、受控复核和接管 | 仅受权处置后进 FAILED 或 CANCELED |
| SUCCEEDED / FAILED / CANCELED / REJECTED | 保存不可变结果 | 无出边，迟到事件只审计 |

表中“失败处置”统一经 RECOVERING，已有持物时不能仅因新步骤失败清空上下文。步骤成功不代表整个目标达成。若请求附带完整目标，另在最新真实快照求值并报告 goal_truth，交给上层决定后续步骤。

### 3.2 从提案到执行

1. 固定任务截止与本次技能截止，取二者最早值。技能从首次进入 BINDING 开始计时，重绑、重试、补观测均不重置。资源首次冲突时再取 now + resource_wait_ms 的较早值。
2. 读取技能 pre 和 hold 解释。缺少可观测项时，只读采集也要走独立角色校验、租约和安全门。没有观测能力时返回 MISSING_EVIDENCE。禁止递归发起另一个抓取技能。
3. 对 BoundStep 的新增项申请整组租约，同一事务校验原持物租约。申请成功后按 §4.2 构造复查视图，调用 revalidate。首次发令前若事实、实例或资源变化，释放本步尚未使用的新增项，再从当前快照解析。
4. 第一次普通发令必须早于提案 m_until。首次发令后固定实例、角色、TCP、标定、策略和授权范围。每阶段重新核验当前所需证据与租约，不用旧提案期限代替阶段时限，也不继续强求已被动作改变的 pre。禁止延长原提案或修改旧报告。
5. 进入新阶段时，stage_deadline = min(技能截止，阶段进入时刻 + 模板超时)。各子命令截止不得越过阶段截止。安全停止和处置有独立时钟，任务超时不能中断它们。
6. 一次只推进一个普通物理命令。观测与状态刷新可在等待期间进行，必须使用已批准的只读能力及独立关联 ID。任何状态变化都先进入事件循环。

阶段输入来自绑定角色和已验证的前序输出。DeferredInput 的 frame 必须来自本轮 capture，核对 source、epoch、frame_id、format、内参和时效后才交给 observe。禁止伪造延迟输入。运动前重算当前 TCP 目标并核对原计划的几何、载荷与限制。目标实质变化时中止原阶段，禁止无记录地修正轨迹。

## 4. 资源、租约与持物移交

### 4.1 所有权与原子性

资源键沿用 body_id/epoch/路径，另以 session 隔离。模式为 Read 和 Exclusive，读读兼容。装配时展开冲突组并去重，相同键合并为最强模式。不同键若同属互斥组，统一声明该组的独占项。缺记录、过期视图和未登记路径不能视为空闲。

Lease 包含 lease_id、scope、owner_kind、owner_id、task_id、claims、每项递增 token、issued_at、expires_at 和 revision。ResourceManager 维护资源占用表、隔离表及变更序号。token 随重新授予或移交递增，续租更新期限与版本，保持当前所有权 token。到期使用半开区间。旧 token、旧租约版本、跨 owner 的释放请求不能清除新占用。

- acquire_all 按键排序，在一个不可交错的事务内先核所有项再全部写入。冲突返回逐项占用和最早复查点。失败前后新增占用为零。
- renew 只接受仍有效且归属完整的租约，整组成功或整组失败。失败立即关停新派发。动作在途、可能持物或无法确认静止时，隔离涉及的设备、工作空间和冲突组。
- transfer 将指定独占子集从步骤所有者原子转给任务下的 CarryContext。子集获取新 token，余项生成更新后的步骤租约，旧整组凭证失效。移交或释放只在没有使用旧凭证的在途命令时进行。
- release 要求设备动作已结束、无未决影响且无持物依赖。保留释放收据用于幂等查询。隔离独立于租约，不因时钟推进、释放请求或任务结束自动消失。

### 4.2 申请后复查

V0.0.6 的 ResourceView 会把新增的独占占用判为忙。ResourceManager 提供内部只读投影，由当前步骤的完整租约凭证生成，供 revalidate 使用。

1. 先在权威表核对 scope、owner、lease_id、token、版本、期限、资源全集和隔离标志。任何差异返回 STALE_LEASE，禁止生成投影。
2. 仅从副本中扣除刚申请且完全匹配 m_acquire 的本步占用，保留资源键、异主占用、未知项、冲突组及原持物记录。不能按任务 ID 批量豁免。
3. 放置时 m_reuse 所指的原臂与工具继续以 CarryView 的 context_id 和 lease_id 显示。重新核对原句柄、TCP 与 HELD。若续租改变了 CarryView 版本，首次发令前重新生成放置提案。
4. 复查成功后 Dispatcher 仍以权威表做最终校验。复查失败不得释放别人的锁，也不得释放原持物资源。

### 4.3 CarryContext

任务拥有跨步骤记录，Runtime 为唯一写者。存储 context_id、task_id、object_id、scope、revision、原 move、close 或 on、配套 open 或 off 的完整句柄、工具设备与别名、TCP、标定、保留租约、最近证明和未决命令。向 Resolver 展示兼容的只读 CarryView。

| 转移 | 原子条件与动作 |
|---|---|
| 无 → PENDING | 在可能接合前、前一动作已结束时，复核释放见证和到达目标的约束，将臂与工具转移给新上下文。未成功不得闭合或吸附 |
| PENDING → HELD | 抬升后的完整 PickUp.post 验证通过，静止、租约与身份有效。保留两项独占，释放可安全结束的临时项 |
| PENDING → CLEARED | 有明确未接合或空抓证据，确认停止、全部工具脱离且身体空闲。记录失败，不报告抓取成功 |
| HELD → RELEASING | 原绑定放置已到达，释放前持物证明仍真，目标允许且最终门通过。登记释放命令后才允许启动 |
| RELEASING → CLEARED | 完整放置证明成立且已停，释放原保留项。若放错位置但明确已脱离且无风险，可经失败复核清除，步骤仍失败 |
| 任一未清除状态 → UNCERTAIN | 接触或释放影响不明、随动丢失、设备失联、关键证明矛盾。记录最后可信状态并隔离，禁止新抓取和普通放置 |

持物期间即使当前没有步骤也要续租、刷新证明、监控停止和任务截止。PlaceObject 必须重新 bind，复用原持物上下文并另申请工作空间与观测资源。取消、超时、换体申请均不能直接触发 jaw.open 或 vacuum.off。已确认持物但无可执行处置路径时保持 HELD 并进入 BLOCKED，不能把“已知仍持有”和“持物情况未知”混为同一状态。

## 5. 安全门、命令与回执

### 5.1 最终授权

每个普通命令，包括捕获和识别，都只能经 Dispatcher.start。SafetyGate 在该入口内部执行最后检查。一次性授权绑定精确命令内容、阶段、实例、资源 token、授权版本及本次串行调用，不能由调用方传入缓存的 ALLOW。

| 检查组 | 放行要求 | 拒绝示例 |
|---|---|---|
| 控制状态 | 无停止锁存、取消、关机、隔离或越期，当前阶段允许该操作 | STOP_LATCHED、CANCEL_REQUESTED、DEADLINE_EXCEEDED |
| 身份与权限 | session、epoch、任务、步骤、尝试、角色、作用域一致，可信授权允许该对象、操作和区域 | STALE_BINDING、PERMISSION_DENIED |
| 能力与设备 | 原实例仍在，代次和契约兼容，设备、服务、标定正常，输入输出类型有效 | REQUIRED_BINDING_LOST、DEVICE_LOST、INVALID_ARGUMENT |
| 资源 | 权威表覆盖操作的全部声明，包含冲突组、原持物租约和步骤租约，模式充分、凭证有效 | STALE_LEASE、RESOURCE_ISOLATED |
| 场景与证据 | 当前阶段的 hold、身份、支撑、接触、允许区域、观测时效和工具连续性满足 | HOLD_LOST、STALE_FACT、MISSING_EVIDENCE |
| 物理限制 | 复算有效载荷、开度、速度、目标与路径端点、原 TCP，抓取前仍有可用的释放方法 | OUT_OF_RANGE、UNREACHABLE、NO_RELEASE_PATH |

决策只有 ALLOW、DENY、STOP。检查失败或未知默认拒绝。无在途风险时 DENY 并报告具体原因。危险正在持续、停止已锁存或风险不可排除时 STOP，转独立停止路径。正常只读补证可以缺少它将补充的事实，但不得绕过自身身份、资源、设备和授权要求。停止期间如需获取状态，使用受限复核端口，禁止借普通观测命令绕过锁存。

### 5.2 安全检查与副作用顺序

```text
核对命令身份及去重记录 → 校验输入与角色 → 读取当前状态
→ SafetyGate → 预留命令记录 → 登记影响并失效相关证据
→ Provider 本地复查与 start → 回执入队 → Runtime 串行消费
```

在同一串行路径内完成最终检查、影响登记和启动，不让普通事件插队。先用派发前快照检查前提，再使可能受影响的事实失效。若失效失败则不调用 Provider。停止锁存在实际启动前变化时中止启动。Provider 复查本地代次、停止状态及截止，只有明确保证未启动才可报告 NONE。失效后即使未启动，也须重新采证，禁止直接还原旧世界。

### 5.3 命令幂等与结果

命令表以 (session, command_id) 唯一，记录规范化内容、原句柄、最新序号、终态、影响与回执。先校验会话、身份和访问权，再查询去重表。相同内容在途返回同一句柄，完成后返回缓存结果，内容不同返回 IDEMPOTENCY_CONFLICT。已回收的 ID 保留拒绝重放的记录至会话结束。容量耗尽时停止接收新命令，不能通过淘汰在途记录释放容量。

| 事件 | Runtime 行为 |
|---|---|
| ACCEPTED / RUNNING | 仅更新进度，不能通过阶段 |
| SUCCEEDED | 校验实际输出、完成语义、物理影响及必要的静止回读，再检查阶段出口 |
| FAILED / CANCELED | 保留影响、已知停止状态和错误，进入处置。取消回执只证明请求已收 |
| 序号倒退、重复、旧 epoch、非当前尝试、错误端点 | 只审计，不改变步骤、证据窗口或绑定。相同序号内容冲突触发协议故障复核 |
| 超时后成功、终态后事件 | 不能翻转结果、重发或继续下一阶段。风险判断只接受新的独立状态复核 |

影响枚举为 NONE、APPLIED、PARTIAL、UNKNOWN。普通超时默认 UNKNOWN。每条命令独立保留影响，步骤汇总先看未决 UNKNOWN，再看 PARTIAL、APPLIED、NONE。已安全结束的历史动作仍留在记录中。受控停止只说明运动是否停止，不能推导工具已断开或物体已稳定。

## 6. 阶段执行与世界验证

### 6.1 五个策略的阶段映射

顺序和毫秒预算来自 [strategies.json](../configs/strategies.json)。括号内为每阶段上限，外层技能总预算仍生效。contact、pressure、to_world 是本地检查或转换。verify 与 submit_verify 使用已授权观测链，不直接写事实。

| 策略 | 阶段顺序及预算 | 关键出口 |
|---|---|---|
| VisualLocate | capture(500) → observe(800) → to_world(400) → submit_verify(1300) | 帧与识别结果关联，身份唯一、变换有效、Located 真，返回本轮位姿与时间 |
| JawPick | pre_grasp(1200) → open(600) → approach(1200) → close(800) → contact(400) → lift(1200) → verify(2600) | 预张开到位，闭合回读 contact 真且停止原因为 CONTACT，才允许抬升 |
| VacuumPick | pre_grasp(1200) → approach(1200) → on(800) → pressure(600) → lift(1200) → verify(3000) | enabled 真、pressure_status 为 STABLE，才允许抬升 |
| JawPlace | transfer(2000) → lower(1200) → open(800) → retreat(1200) → verify(2800) | 释放前重新确认原工具 Holding，张开到位且有脱离依据后才撤离 |
| VacuumPlace | transfer(2000) → lower(1200) → off(800) → retreat(1200) → verify(2800) | 原吸盘释放，enabled 假且压力 RELEASED，有脱离依据后才撤离 |

运动阶段调用 arm.move，要求 reached、actual_pose 与目标按仿真容差一致，控制端已结束本次动作。开度、位姿容差须由仿真档案显式声明，首版可用精确匹配的虚拟回读。arm.hold 若作为普通能力使用，必须明确绑定并授权，不能假定所有身体支持，也不能替代独立停止入口。

### 6.2 条件检查与主动失效

- 技能进入时检查全部 pre 和 hold。PickUp 全程检查 Ready 和 IdentityConsistent。预抓取、接近之后在接触前重新取得位姿、原支撑与空闲证据。接触改变 CarryFree，抬升改变 SupportedBy，不再沿用旧前提。
- PlaceObject 全程检查 Ready 与 PlacementAllowed。每段带物运动前及释放前要求指定工具 Holding 真。释放后改为验证脱离。把 Holding 当作全程 hold 会错误拒绝正常释放。
- 带物运动使两帧随动暂时不可判定。仅在本次已登记的 Move 影响范围内允许等待新帧。运动期间持续要求原工具有效接合、占用、身份跟踪、设备健康和控制端在途反馈。若这些独立监控缺失、冲突或过期，立即停止并复核。在重新证明 Holding 前不得开始下一段带物运动或释放。不能将任意 UNKNOWN 解释为预期失效。

| 命令或事件 | 影响类别 | 新证据要求 |
|---|---|---|
| capture、observe、本地条件计算 | 无物理影响 | 保留真实采样时刻，拒绝跨会话、错代次与无权来源 |
| 预张开、close、on | Grip | 失效 occupied、engaged 及依赖事实，清空连续帧，重新取得工具回读和观测 |
| pre_grasp、approach、lift、transfer、lower、retreat | Move | 失效 pose、support、toolPose 及依赖事实，重新采集相关通道 |
| 放置时 open、off | Release | 同时失效 Grip 与 Move 范围，重新证明目标位置、支撑与脱离 |
| 命令失联、影响范围无法缩小 | 保留未决影响，必要时扩大到 Release | 先停止与复核，不能假设 NONE 或提前开启成功验证 |

### 6.3 窗口与封帧

1. 每条可能产生影响的命令先调用 invalidate，保存 ImpactToken。世界屏障未开放时，相关样本只供审计。健康、身份等未受影响通道应分批提交，避免整批被拒。首版共用连续帧流，补采不能在两帧之间插入另一路不完整场景帧。
2. 确认本次物理影响结束后立即调用 beginVerification。after 取可信完成边界，事件时钟不可靠时取确认收到的当前时刻。影响不明则等待独立停止确认，再以确认时刻为保守下界。每条影响都要处理，尤其 close 后须开放 Grip 通道，后续 Move 不会替它解除屏障。
3. 验证截止取 after + 1500 ms、技能和任务截止的最小值，实际验收还受当前阶段截止限制。窗口固定后不能换边界重开。同一令牌只对应一份固定的完整 post。中间阶段用 evaluate 检查局部退出条件，避免 verify 缓存局部结论。新影响覆盖旧令牌后，旧结果不得作为当前证明。
4. 抓取用 lift 的最终 Move 窗口。放置先在 Release 后确认脱离，再撤离。retreat 产生新 Move 并清空连续帧，最终验收用撤离后的最新窗口，同时要求接合、占用等所有动态叶证据也晚于撤离边界。不能再拿已覆盖的 Release 窗口确认成功。
5. 每轮采集提交同一 track、stream、frame 的身份、位姿、支撑、占用、全工具接合与必要工具位姿，完成后 sealFrame。严格满足 after < sample_ms 且 now < deadline。Stable 使用连续两帧，间隔至少 200 ms、至多 400 ms，位移不超过 0.005 m。Holding 按现有相对位姿规则判定。禁止跳过反证或用回执拼出第二帧。
6. 将技能 post 列表构造成单一合取表达式，一次 verify 全部求值。VERIFIED 后还需核对本次命令成功、静止与当前无风险。CONTRADICTED 转 POST_FAILED。WAITING 最多追加两轮观测，耗尽或 VERIFICATION_UNCERTAIN 转证据不足处置。无动作令牌的 LocateObject 用 evaluate 加本轮起点与身份限制，不伪造物理影响。

### 6.4 成功轨迹示例

以下为 C 搬运 box 的虚拟时间片段，省略各阶段的授权、续租和周期健康刷新。使用同一任务、不同步骤，全部数值为设计预期。

| ms | 输入 | 必须观察到的状态 |
|---:|---|---|
| 0 | 当前证据满足 PickUp，JawPick 成本 10，VacuumPick 成本 15 | 绑定夹爪，核验 JawPlace 见证，申请资源 |
| 50–400 | 预抓、张开、接近，各自完成并开放屏障，重新采证 | 接触前原支撑、定位、空闲均为真，创建 PENDING |
| 500 | 闭合确认接触，开放 Grip 屏障 | 暂不能宣布 Holding |
| 600 | 抬升结束，开放 Move 窗口 | 抓取验证截止 2100 |
| 650、900 | 两帧同一工具随动、明确离面、占用 | PickUp 验证通过，HELD，保留原臂与夹爪 |
| 950 | 同任务提交 PlaceObject | 复用两项，另取临时资源，不能切换吸盘 |
| 1100、1150、1400 | 搬运结束、两帧补证 | 重新证明 Holding 后才允许下降 |
| 1550、1600、1850 | 下降结束、两帧补证 | 目标有效且仍持物，允许释放 |
| 1950、2000 | 张开完成、观测脱离并有目标面支撑 | RELEASING，允许撤离，尚未证明稳定 |
| 2100、2150 | 撤离结束，随后第一帧 | 新窗口截止 3600，Stable 未知 |
| 2400 | 第二帧位置一致且全工具脱离、身体空闲 | 五项 post 同时成立，CLEARED，结束占用并报告步骤成功 |

## 7. 停止、取消与恢复

### 7.1 三个独立控制事件

**停止请求**　StopCoordinator 先锁存当前作用域，生成 stop_id，冻结普通派发。以当前在途动作、未决端点、持物链和风险资源生成目标集，通过独立高优先级端口请求停止，不依赖普通租约、任务期限或原授权仍有效。重复请求合并目标且不延长首次确认截止。停止过程不得自行解除吸附或打开夹爪。

**停止确认**　按 stop_id、scope、端点代次和目标逐项接收静止回读。已接收请求、取消成功、心跳消失、租约到期均不足以证明停止。全部确认后保留锁存并复核持物与物体位置。超过 1000 ms 仍缺任一确认，记录 STOP_UNCONFIRMED，进入 BLOCKED 并隔离运动链、工具、工作空间及冲突组。

**授权复位**　须有独立授权、匹配的 stop_id、当前作用域、全部静止证明、风险消除或已登记接管证明以及恢复后的设备状态。处置记录和隔离按资源逐项核销。证据陈旧、目标缺失或权限不足均拒绝。复位只允许以后接受新请求，不恢复旧命令、旧阶段或已终止任务。

### 7.2 取消与受阻处置

| 取消时点 | 处理 | 结果 |
|---|---|---|
| 未发令或纯等待 | 取消定时器，归还未使用的新增项 | 没有持物或在途影响才 CANCELED |
| 只读命令在途 | 取消或撤销接收资格，等待端点不再占用资源 | 已安全结束才归还资源，迟到结果只审计 |
| 物理动作在途 | 锁存、请求取消及受控停止，逐项确认并重新观测 | 已停、无持物且无未决影响才 CANCELED |
| 已持物、接合可能发生或释放不明 | 保留上下文及隔离，禁止自动松开、换体、换工具 | BLOCKED，等待授权复核或接管 |

复核记录包含 case_id、触发根因、受影响资源、原命令、独立停止证据、新观测版本、接管主体及授权引用。普通步骤请求无权提交处置证明。复核确认已停且全部工具脱离、空闲，或已完成明确的仿真接管后，才能终结受阻步骤。取消引起的受阻进入 CANCELED，其他进入 FAILED。接管仍占用的资源保持外部隔离，不能重新分配。

换体只允许无活动步骤、无在途命令、无未决影响、未锁存、无隔离、已确认静止且无持物。无工具身体用装配与静止证明判断，不人为补造 CarryFree。关闭按拒绝新请求、处置在途动作、确认停止、释放安全项、关闭观察来源、逆序停用 Provider 执行。缺确认时输出未决清单并拒绝正常关机结论。新会话初始状态未知时限制普通操作，须重新采证。

### 7.3 故障决策表

| 根因 | 立即处理 | 允许继续的条件 |
|---|---|---|
| NO_CAPABILITY、NO_COMPATIBLE_BINDING、OUT_OF_RANGE、UNREACHABLE | 保存候选与限制，无普通物理动作 | 当前请求确定失败，配置或目标变化由上层另行提交 |
| STALE_FACT、MISSING_EVIDENCE | 冻结阶段，检查能否只读补证 | 无持续风险、预算内获得完整新证据，重新校验 |
| RESOURCE_BUSY | 释放未使用新增项，等待变化 | 等待窗口内重新绑定，超时且无遗留风险则失败 |
| STALE_BINDING、REQUIRED_BINDING_LOST | 禁用旧句柄 | 首次发令前且无持物可重新解析。接触后禁止换实现 |
| SAFETY_DENIED、HOLD_LOST | 未发拒绝，已发且有风险则停止 | 锁存时必须受权复位，不自动续跑 |
| STALE_LEASE、续租失败 | 禁止新动作，风险资源隔离 | 完成停止与所有权复核，旧凭证永久失效 |
| COMMAND_TIMEOUT、DEVICE_LOST、非法输出 | 记录未知影响，查询、停止、重新观测 | 无独立证明时 BLOCKED，禁止重发旧动作 |
| POST_FAILED | 保存反证与实际位置 | 明确静止、无持物、无未决影响、前提重新成立才可申请新尝试 |
| OUTCOME_UNKNOWN、停止未确认 | 保留锁存、隔离与错误链 | 只接受授权处置 |
| CANCEL_REQUESTED | 优先关闭阶段推进 | 依 §7.2 终结，不重试 |

**重试预算**　同一任务、步骤、操作语义最多一次额外物理尝试。切换策略、重建上下文或新 command_id 不重置计数。只读补证按同一次证据需求计数，首次采集外最多再采两轮。补采、阶段监控和命令重传分别记账。已执行的前序运动不可通过从头重播步骤来隐式重复。若当前物体位置、持物、授权或已执行前缀无法与新入口一致，返回 NEED_REPLAN，交由后续任务层处理。任何未决风险优先进入 BLOCKED。

## 8. 仿真、诊断与回放

### 8.1 仿真装配

沿用 A 至 D 身体、Provider 配置、技能目录、绑定档案和世界规则。先校验配置并建立虚拟时钟与队列，再装配设备、Provider 和能力快照，激活世界及观测源，取得初始证据后开放内部步骤入口。控制端点的作用域与注册表实例共用一套代次。

仿真命令端点按受控输入改变 SimWorld 中的虚拟状态，再异步投递操作回执。独立采样器按来源权限产生观测，经过 ObservationPort 进入世界。仿真器可注入空抓、压力不足、卡滞、迟到或失联，禁止读取 expected 来决定执行结果。执行器、授权与恢复模块不能访问模拟真值。接收不到回执并不阻止仿真物理影响实际发生。

建议新增 ExecutionInspector。以下输入描述测试脚本，不属于外部 Task API。正常脚本与故障脚本共用相同的步骤、配置及仿真初态。事件触发器由测试适配器按阶段和发生次数匹配，未命中预期注入点时验收失败。

```json
{
  "schema_version": 1,
  "scenario_id": "carry-loss",
  "body": "robot_c",
  "object": "box",
  "task_id": "t1",
  "deadline_ms": 30000,
  "steps": [
    {"step_id": "s1", "skill": "PickUp", "source": "source", "destination": "delivery"},
    {"step_id": "s2", "skill": "PlaceObject", "zone": "delivery"}
  ],
  "faults": [
    {"step_id": "s1", "stage": "lift", "when": "after_effect", "occurrence": 1,
     "kind": "disconnect", "role": "close"}
  ]
}
```

装配器将简写展开为类型化 StepRequest，并由受信任测试环境授予最小权限。上述场景应观察到已抬升、原夹爪失联、受控停止与隔离、BLOCKED，第二步未启动，吸盘动作数为零。故障脚本仅能选封闭的仿真注入类型，不能传入驱动命令。

### 8.2 事件记录

每行 UTF-8 JSONL 至少记录 session_id、epoch、seq、time_ms、event_type、trace_id、相关 task、step、attempt、stage、command_id 与 payload。以下关联链必须可查询。

| 事件组 | 诊断内容 |
|---|---|
| 输入与绑定 | 配置版本、初始快照、虚拟时钟、种子、候选拒绝原因、选中句柄、依赖版本 |
| 资源与授权 | 申请全集、复用与保留、租约版本、token 序号、到期、转移、门决策与失败项 |
| 派发与回执 | 参数摘要、角色与版本、派发计数、回执序号、影响、重复及迟到原因 |
| 证据与验证 | 影响令牌、下界、帧号、来源代次、事实变化、条件解释、缺失项和最终证明 |
| 处置与结果 | 持物转换、停止目标和回读、隔离、复核、预算消耗、终态及根因链 |

只记录非敏感关联号和帧引用，不输出凭据或可直接复用的授权材料。相同输入回放两次，按稳定键序列化，归一化新会话标识及其引用后比较步骤转换、实例、决策、错误、影响、事实版本、命令次数和资源结余。禁止忽略 Provider 代次、时间边界或因果顺序来掩盖差异。

### 8.3 可机器检查的不变量

- 每次普通 Provider.start 恰有同一 command_id 的有效绑定、覆盖租约和 ALLOW。DENY 或 STOP 对应的启动次数为零。相同 ID 最多产生一次实际调用。
- 每次接合前已登记 PENDING。HELD 到释放期间原臂和工具没有可被其他 owner 获取的空隙。隔离资源的再授予次数为零。
- 成功步骤都可沿验证记录找到符合时序的完整证据。验证失败、超时或未确认停止的尝试不能产生成功事件。
- BLOCKED 后只有处置、复核、审计与受限状态读取。终态后普通派发次数为零。正常结束无泄漏，持物与受阻例外必须逐项列出保留原因。
- 分别统计只读调用、运动、工具状态改变、取消、受控停止和去重命中。以端点实际接受的启动记录统计，不用计划阶段数替代。

## 9. 验收设计

### 9.1 正常路径与主矩阵

使用 [RobotMind-scenarios.json](RobotMind-scenarios.json) 独立断言方法和拒绝原因。16 格先复核解析结果。7 个可行格在同一 Runtime 中实际运行仿真 PickUp → PlaceObject，禁止复用 V0.0.6 独立构造的 HELD 夹具代替交接。9 个拒绝格允许运行必要的只读观测，运动与工具命令数均为零。

| 身体 | bottle | plate | box | heavy |
|---|---|---|---|---|
| A | jaw | UNSUITABLE | jaw | OUT_OF_RANGE |
| B | UNSUITABLE | cup | cup | OUT_OF_RANGE |
| C | jaw | cup | jaw | OUT_OF_RANGE |
| D | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY |

jaw 表示 JawPick → JawPlace，正常路径共 6 次 arm.move、2 次 jaw.open、1 次 jaw.close。cup 表示 VacuumPick → VacuumPlace，正常路径共 6 次 arm.move、1 次 vacuum.on、1 次 vacuum.off。以未触发故障、重试和恢复的基准脚本计数。单独验证 D 只定位成功。此矩阵检查显式步骤执行，完整自主规划留到 M5。

### 9.2 专项测试

| 编号 | 输入或注入 | 必须断言 |
|---|---|---|
| E01 | D 初始缺位姿，执行 VisualLocate（T02） | 真实本轮帧经转换与观测提交，Located 真，仅只读调用 |
| E02 | 延迟帧错 epoch、过期、格式或相机身份不匹配 | 拒绝 observe，无伪造输入，无定位成功 |
| E03 | A 抓取水瓶并放置 | 先 PENDING 后 HELD，同一臂与夹爪跨步骤保留，最终 CLEARED，计数符合 §9.1 |
| E04 | B 吸附光滑板并放置 | 同一吸盘，稳定压力才抬升，确认 RELEASED 才撤离 |
| E05 | C 搬运两用盒，检查所有阶段 | 低成本方案胜出，抓取不派发未来放置参数，放置重新绑定并复用原工具 |
| E06 | 夹爪闭合到目标开度但未接触，或物体仍由源面支撑（T09） | 无接触不得抬升，支撑反证不得报抓取成功，均不进入正常放置 |
| E07 | 压力 UNSTABLE 或释放后 RESIDUAL | 分别阻止抬升或撤离，持物风险未决则隔离 |
| E08 | 只到一帧、旧帧、同毫秒帧、第二帧超期（T10） | 不确认 Stable，额外观测不超过两轮，不能延长窗口 |
| E09 | 交付区内仍接合，或处于上方且无支撑（T22） | At 即使为真也不能完成放置 |
| E10 | 异主占用臂、读读共享、冲突组冲突（T14） | 原子申请，无部分锁，读可共享，等待到 2000 ms 报 RESOURCE_BUSY |
| E11 | 申请后复查本步独占，另注入同任务异主租约 | 本步不误判忙，不能豁免其他 owner |
| E12 | 持物移交前后尝试抢占、使用旧 token 释放 | 无空隙，旧 token 失效，原租约不能清除新占用 |
| E13 | 续租失败、到期同刻续租、在途租约到期 | 禁止后继命令，未确认停止前不可再分配 |
| E14 | C 首次发令前夹爪下线（T15） | 放弃原提案，重新选择吸盘，旧夹爪命令数为零 |
| E15 | C 抬升后原工具失联（T16） | UNCERTAIN、BLOCKED、持续隔离，无自动重抓 |
| E16 | 发令后超时，再注入迟到成功（T17） | 实际执行至多一次，迟到只审计，独立复核风险 |
| E17 | 取消发生在等待、已派发、已持物三处（T18） | 分别清理、等待确认、受阻，不能把取消回执当作停止 |
| E18 | 持物时换体，空闲切换后提交旧命令和旧观测（T18、T19） | 前者拒绝，后者不启动、不污染新作用域 |
| E19 | Ready 假、失跟、关键证据过期（T20） | 禁止推进，按风险停止，不能把危险未知当成预期失效 |
| E20 | 预期 Move 清空 Holding，随后两帧重建或监控丢失 | 未重建不得下降或释放，丢失独立监控立即停止 |
| E21 | 停止与成功同刻、普通租约已失效、停机确认缺一项 | 停止优先，独立入口可用，超时保持锁存和隔离 |
| E22 | 未授权复位、旧 stop_id、成功复位 | 前两者拒绝，成功后也不续跑旧命令 |
| E23 | 重复步骤、重复命令、同 ID 不同参数（T21） | 同内容返回原句柄或缓存，冲突拒绝，端点不二次执行 |
| E24 | 输入越界、权限撤销、工作空间不允许、Provider 最后一刻拒绝 | 无违规动作，分别记录门决策或本地拒绝，旧证据不回填 |
| E25 | 回执乱序、重复、错误代次、输出字段非法 | 不倒退、不误报成功，非法输出按风险复核 |
| E26 | Grip 后 Move、Release 后 retreat，旧令牌再验证 | 各屏障正确打开，旧窗口不能代替新证据 |
| E27 | 额外物理尝试一次后仍失败、补采两轮仍缺证 | 有界结束，更换策略不重置计数，风险不明不得重试 |
| E28 | 执行耗时超过 600 ms，分别开启和关闭刷新 | 新采样可延续有效证明，旧证据不续命 |
| E29 | 取消进入 BLOCKED 后授权复核、接管 | 只按原原因进入 CANCELED 或 FAILED，交接资源不误释放 |
| E30 | 队列溢出、关机确认缺失、重启注入旧事件 | 停止接收普通动作，输出未决清单，新会话不恢复旧动作 |
| E31 | 相同配置和故障输入回放两次（T23） | 归一化后事件、证据与动作计数一致 |
| E32 | 模块依赖与命令审计检查 | 核心不读真值或 expected，无旁路派发，§8.3 不变量全部成立 |

### 9.3 实施顺序与交付物

| 顺序 | 建议位置 | 可独立验收的产物 |
|---|---|---|
| 1 | include/robotmind/domain、ports，src/runtime | 消息、虚拟时钟、事件优先级、步骤去重、替身端口 |
| 2 | src/safety | ResourceManager、SafetyGate、StopCoordinator，覆盖原子申请、隔离、复位 |
| 3 | src/capability、src/adapters/sim | Dispatcher、命令记录、异步仿真端点与故障注入 |
| 4 | src/execution、src/runtime | 阶段执行、影响登记、持物移交、验证、取消与恢复 |
| 5 | examples/execution_inspector、configs | ExecutionInspector、正常与故障脚本、JSONL 输出 |
| 6 | tests/ExecutionTests.cpp、tests/executionAcceptance.cmake、CMake、README | E01–E32、矩阵、跨构建对照、依赖检查与运行说明 |

**交付门槛**　Debug 与 Release 均构建成功，保持 V0.0.6 的 67 项既有测试通过。运行本版主矩阵和专项测试，留存 execution-matrix.jsonl、execution-faults.jsonl 及测试日志。对照正常与故障场景的实际命令数、最终证据、残留持物和隔离清单。任何未说明的资源残留、旁路命令或无证明成功均阻断验收。本文记录设计与预期，实际运行结果在实现阶段另行归档。
