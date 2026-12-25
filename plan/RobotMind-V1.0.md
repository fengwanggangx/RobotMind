# RobotMind 通用机器人大脑总体架构与模块设计说明书

**V1.0　｜　架构基线　｜　首期实现目标 V0.1**

适用对象为架构、核心框架、硬件接入、算法与测试开发人员。本文定义模块责任、依赖方向、运行时契约和验收标准。V1.0 是文档版本，V0.1 是待开发的软件版本。所有示例均为设计输入，未进行真机验证。

[TOC]

## 1. 目标与关键决策

首期用同一份程序、同一组技能和同一个任务，在夹爪、吸盘、双工具和仅有相机的四种虚拟身体上运行。成功时能说明选用了哪种方法、哪套资源、哪条证据。失败时能说明缺少什么、动作是否已发生、能否重试。

| 决策 | 采用的方案 | 对开发的约束 |
|---|---|---|
| 跨身体复用 | Skill 定义结果，Strategy 描述方法，Provider 实现操作 | 更换同类设备只新增适配和配置。新增抓取方式可以新增策略。只有任务语义变化才修改技能 |
| 身体差异 | 显式建模工具、安装关系、坐标系、资源和联合限制 | 禁止依据机器人型号在核心里分支。拥有某个设备不足以证明能执行某项任务 |
| 规划 | 由目标向前置条件回溯，执行前只绑定当前步骤 | 允许未来步骤依赖尚未取得的观测，未知条件不得直接放行动作 |
| 事实来源 | 预测状态、观测事实、仿真真值分离 | 技能和规划器无事实写权限。动作返回成功仍需验证 |
| 运行方式 | C++20、单进程、确定性事件循环、虚拟时钟、JSON 配置 | 核心不依赖 ROS、硬件 SDK、云服务、大模型或数据库。扩展通过端口接入 |
| 控制边界 | 大脑负责离散任务编排，底层负责设备闭环 | V0.1 仅运行仿真。电机驱动、控制板、固件、AI 模型可沿接口独立研发 |
| 换身体 | 首期只允许静止、空闲、无持物的受控切换 | 禁止在动作进行中替换执行对象。所有旧绑定随代次失效 |

**首期边界**　固定工作台、一个活动身体、一个执行任务、单个物体、已知目标区域、顺序执行。任务“取一瓶水”在首期具体化为“把指定水瓶从工作台搬到交付区”。不含寻找任意品牌、移动底盘、递给人、在线学习、多机协同或带电热插拔。5 万至 10 万元的创业预算下，首个决策点是验证跨身体复用，再决定购买哪套硬件。

本文中“必须、禁止”是验收项，“建议”允许等价实现，“后续”不计入首期交付。数值上限均为仿真测试参数。

## 2. 总体架构与依赖

```text
用户 / API ────────────┐
自然语言 → 意图候选 ───┴→ Task → Goal
                              ↓
                 Planner ← SkillCatalog
                     ↓        语义条件与预期效果
                 SkillStep → StrategyResolver ← StrategyCatalog
                              ↓                 方法与资源角色
                           BoundStep ← CapabilityRegistry ← BodySnapshot
                              ↓
                 Executor → SafetyGate → Dispatcher → Provider
                              ↑              ↑           ↓
                        WorldModel       ResourceManager  Device / 算法
                              ↑                          ↓
                              └── 归一化观测 ← ObservationPort
```

图中箭头表示信息流或调用。编译依赖统一朝向领域类型和抽象端口。装配入口负责创建对象并注入依赖。WorldModel、Safety、Runtime 是跨层服务。

| 层 | 模块 | 对外产物 | 禁止事项 |
|---|---|---|---|
| 应用 | API、任务查询、事件订阅 | TaskRequest、TaskView | 构造设备命令 |
| 智能 | IntentAdapter、可选模型 | GoalCandidate、ObservationCandidate | 绕过校验、授权或执行门 |
| 任务与规划 | TaskManager、Planner | Task、Plan、失败解释 | 直接访问设备或把预测写入真实状态 |
| 技能 | SkillCatalog、条件求值 | SkillSpec、SkillStep | 引用设备 ID、驱动、厂商和具体工具 |
| 策略 | StrategyCatalog、Resolver | 候选方案、BoundStep | 直接发命令、偷偷更换资源 |
| 能力 | CapabilityRegistry、Dispatcher、Provider 接口 | 可用操作与异步调用 | 用字符串匹配代替参数、范围及资源校验 |
| 身体与硬件 | BodyManager、Device、适配器、SimWorld | 身体快照、遥测、执行结果 | 直接判定业务任务成功 |

**实现依赖规则**　domain 只包含值类型和条件表达式。planning、resolution、execution 只依赖 domain 与 ports。adapters 实现 ports。app 负责装配。禁止在 domain 中引入具体 Provider 头文件。单元测试通过替身端口验证各模块。CI 应检查 include 依赖方向和核心目录中的型号常量。

## 3. 核心对象与生命周期

| 对象 | 定义与标识 | 所有者和有效期 |
|---|---|---|
| BodySpec | 装配清单、拓扑、标定版本、资源、限制、Provider 配置 | 配置仓库，按 body_id 与 revision 不可变存档 |
| BodySnapshot | 激活后的拓扑、设备状态和当前代次 epoch | BodyManager 发布只读快照，切换或重新装配递增 epoch |
| Device | 带 device_id 的硬件或虚拟设备端点 | DeviceManager 持有，随身体启停 |
| CapabilitySpec | 操作名称、主版本、参数、结果、单位和副作用 | 全局契约库，跨身体共享 |
| Provider | 实现一种或多种能力的软件，依赖零到多个设备或算法 | 装配入口管理，按配置启动和停用 |
| CapabilityInstance | 某实现对当前身体暴露的具体操作，含资源、范围、健康度 | Registry 管理，绑定 epoch 和 provider_id |
| SkillSpec | 参数、开始条件、维持条件、预期效果、验收条件 | 版本化技能目录，跨身体共享 |
| StrategySpec | 实现某技能的一种方法，含适用条件、资源角色和步骤 | 策略目录，多种方法可实现同一技能 |
| Task / Goal | 一次请求及其期望成立的世界条件 | TaskManager 管理，终态不可更改 |
| Plan / BoundStep | 技能序列 / 当前步骤的实例绑定、资源集合及依赖版本 | Planner / Resolver 生成，状态变化时重新校验 |
| Observation / Fact | 带来源的证据 / 按规则计算的当前事实 | WorldModel 独占写入，按时间与版本读取 |

一个 Body 可挂载多个 Device。一个 Device 可被多个 Provider 依赖。一个 Provider 可发布多个 CapabilityInstance，同一种能力也可以有多个实例。一个 Strategy 可要求多个能力角色。**Skill 与 Capability 的耦合放在 Strategy 中显式表达**。例如 PickUp 只承诺持有目标，平行夹爪策略需要闭合操作，真空策略需要吸附操作。若某种身体只能推物体，就应设计达到“物体位于目标区”的推送技能，不能将推送声明为持有。

同一个词可以处于不同抽象层。举例来说，NavigateTo 技能可以由外部导航栈提供的 nav.goto 操作完成，也可由另一套策略分步完成。首期禁止将技能反向注册为能力，禁止策略递归调用自身。组合任务经 Planner 展开为技能序列。

## 4. 公共数据契约

### 4.1 标识、单位和版本

- 配置 ID 在各自命名空间唯一，区分大小写。运行期生成 task_id、plan_id、step_id、attempt_id、command_id、event_id。每次物理尝试使用新 command_id，网络重发沿用原 ID。
- 距离 m、质量 kg、时间间隔 ms、角度 rad、力 N。Pose 包含 frame_id、位置 xyz、四元数 xyzw、采样时间和标定版本。拒绝非有限数、无效四元数、越界参数、未知单位及缺失的坐标变换。
- 时间比较使用同一单调时钟。外部时间必须归一化，无法对齐的观测标记不可用于动作。日志可附 UTC。程序重启开启新 session_id，禁止跨会话比较单调时间。
- 能力按 name 与 major 匹配，minor 必须达到策略要求且兼容。破坏参数语义、单位、错误含义或副作用的更改必须升主版本。配置含 schema_version，未知主版本或未知控制字段在加载期拒绝。
- 配置先解析，再校验引用与拓扑，最后一次性发布。失败返回文件、字段路径和原因，保留已激活的有效快照。禁止半加载。

### 4.2 端口约定

以下为语言无关签名。Result 携带值或结构化错误，异步端口返回句柄，完成事件由 Runtime 投递。禁止在主循环阻塞等待设备。

```text
TaskPort.submit(request, idempotency_key)      -> Result<TaskId>
TaskPort.cancel(task_id)                      -> Result<CancelReceipt>
TaskPort.get(task_id)                         -> Result<TaskView>
BodyPort.activate(spec, expected_epoch)       -> Result<BodySnapshot>
BodyPort.snapshot()                           -> BodySnapshot
WorldPort.snapshot(now)                       -> WorldSnapshot
ObservationPort.ingest(observation)           -> Result<WorldRevision>
SkillPort.by_effect(predicate)                -> List<SkillSpec>
Planner.plan(goal, world, body, budget)       -> Result<Plan>
Resolver.probe(step, context)                 -> List<CandidateReport>
Resolver.bind(step, context)                  -> Result<BoundStep>
CapabilityPort.find(requirement, epoch)       -> List<CapabilityInstance>
ResourcePort.acquire_all(owner, claims, ttl)  -> Result<Lease>
ResourcePort.renew(lease)                     -> Result<Lease>
ResourcePort.release(lease)                   -> Result<Unit>
SafetyPort.evaluate(command, context, lease)  -> Decision
Dispatcher.start(command, lease)              -> Result<CommandHandle>
Dispatcher.cancel(command_id)                 -> Result<CancelReceipt>
Provider.start(validated_command, sink)       -> Result<CommandHandle>
Provider.cancel(command_id)                   -> Result<CancelReceipt>
DevicePort.read_state(device_id)              -> Result<DeviceState>
EventPort.publish(event)                      -> Result<Unit>
```

外部仅开放 TaskPort 和经授权的只读查询。BodyPort.activate 属管理操作。Dispatcher 对调用者隐藏 Provider。通过进程内权限边界限制命令入口，Provider 只持有获准的设备句柄。

### 4.3 命令、结果与错误

| 消息 | 必填内容 |
|---|---|
| TaskRequest | 请求来源、goal、参数、截止时间、幂等键、允许范围 |
| BoundStep | skill 与 strategy 版本、参数、角色到实例映射、资源声明、epoch、依赖事实版本、有效期 |
| Command | session、task、step、attempt、command、epoch、instance、操作版本、参数、deadline、lease_id |
| CommandEvent | command_id、epoch、序号、状态、时间、输出或错误、物理影响状态 |
| Error | code、module、reason、关联 ID、details、impact、recovery_hint |
| Observation | subject、predicate、value、source、sample_time、ttl、epoch、序号、可选置信度与 frame_id |

物理影响取 NONE、APPLIED、PARTIAL、UNKNOWN。超时不能自动归类为 NONE。相同幂等键和相同规范化请求返回原任务，相同键不同内容返回 IDEMPOTENCY_CONFLICT。首期去重范围为同一进程会话。重复命令不得触发二次动作，已完成命令返回缓存状态。迟到结果只记审计事件。

## 5. 身体模型与设备管理

### 5.1 BodyManager

BodySpec 必须描述根坐标系、设备列表、父子安装关系、工具与机械臂的归属、标定版本、资源冲突组、联合限制和 Provider 引用。设备树必须单根、无环、父节点存在。算法依赖单列，禁止把软件算法伪装成物理设备。共享总线、公共工作空间等跨树冲突用资源组表达。

```text
body.C / base
├── camera                  → camera.capture、scene.observe
└── arm                     → arm.move、arm.hold
    └── fixed_dual_tool     → 同一时刻仅允许一个工具接触目标
        ├── jaw             → jaw.close、jaw.open
        └── cup             → vacuum.on、vacuum.off
```

C 是固定双工具仿真体，各工具有独立 TCP（工具中心点）和标定。选择策略时同时绑定机械臂、工具、TCP 与观测来源。两件工具争用同一机械臂及工作空间，不能并发。首期不模拟换刀动作。

**激活流程**　校验静态配置 → 确认空闲、无持物、已停止 → 构建候选设备与 Provider → 自检和能力登记 → 原子发布新身体与能力快照 → 旧绑定作废 → 清除旧身体相关事实 → 重新观测。构建失败时隔离候选实例。若旧身体已断开，进入 INACTIVE，禁止沿用旧快照发令。跨身体保留对象身份和静态区域定义，动态位置、持有关系、可达性必须重新确认。

### 5.2 DeviceManager 与适配器

| 状态 | 进入条件 | 允许操作 |
|---|---|---|
| OFFLINE | 未连接或心跳丢失 | 连接、诊断 |
| INITIALIZING | 已连接，参数或标定未确认 | 自检、读取状态 |
| READY | 校验、自检、状态有效 | 接受绑定到本设备的命令 |
| BUSY | 已接受动作 | 查询、取消、停止及所属动作的内部操作 |
| FAULT | 故障或结果无法确认 | 诊断、受控停止、受控复位 |
| DISABLED | 管理停用 | 管理启用 |

驱动负责协议、设备单位转换、时间戳、状态回读、故障码映射和停止反馈。掉线时必须撤销依赖它的可用能力，通知执行器并保留受影响资源的隔离状态。恢复后须重新自检和登记。禁止简单把心跳恢复当成动作完成。

### 5.3 能力、Provider 与注册表

能力定义包含操作语义、输入输出类型、版本、前置限制、完成含义、错误集合、副作用、取消方式和幂等性。实例另含 provider_id、device_refs、资源声明、支持范围、健康状态和 epoch。Provider 必须声明需要的设备与服务，启动时检查全部依赖。实例能力不得超过配置与设备限制的交集。

| 首期操作 | 输入 | 成功返回的含义 | 资源与限制 |
|---|---|---|---|
| camera.capture | 相机角色、采样期限 | 带时标和内参版本的帧句柄 | 相机读资源 |
| scene.observe | 帧、对象、请求的谓词 | 观测候选或无法判定的原因 | 算法实例，不能直接写事实 |
| arm.move | 目标 TCP 位姿、运动限制 | 控制器报告到位及实际位姿 | 机械臂与工作空间独占，校验可达与载荷 |
| arm.hold | 当前控制上下文 | 控制器确认保持状态 | 仅适用于支持保持的实例 |
| jaw.close / jaw.open | 开度、闭合限制或释放目标 | 工具回读、接触信息 | 夹爪独占，校验尺寸与操作范围 |
| vacuum.on / vacuum.off | 工具、吸附或释放配置 | 压力状态与反馈 | 吸盘独占，校验表面与载荷 |

Provider 可以组合设备和算法。例中 scene.observe 使用帧句柄，不直接访问相机。能力完成仅代表相应操作满足自身契约。夹爪到达闭合位置可能是空抓。若设备只能确认命令接收，应报告 ACCEPTED，不能报告 SUCCEEDED。

注册表按能力名、主版本和 epoch 索引。设备状态变化更新受影响实例并递增 registry_revision。查询无副作用。返回的实例列表需稳定排序。已绑定实例失效时执行器必须中止该绑定，禁止注册表自动转发给另一实例。

## 6. 世界模型与条件系统

### 6.1 数据与所有权

WorldModel 存储实体、属性和关系。SimWorld 单独维护仿真真值，只有模拟设备可读写。仿真动作改变真值，模拟传感器产生证据，WorldModel 经校验后接收。测试可单独读取真值作断言，业务模块不得读取。

| 谓词 | 语义 | 合法证据示例 |
|---|---|---|
| Located(o) | 目标身份明确且位姿有效 | 最近一次有效定位 |
| SupportedBy(o,s) | 物体受指定表面支撑 | 表面关系观测 |
| Holding(r,o) | 当前身体稳定持有目标 | 工具接触与目标随动的联合观测 |
| CarryFree(r) | 首期单一搬运位置可用 | 工具与占用观测 |
| At(o,z) | 物体在指定区域内 | 位姿和区域几何关系 |
| Stable(o,z) | 物体在目标区域内保持稳定 | 连续观测满足稳定时间 |
| Ready(r) | 身体具备运行条件 | BodyManager 与设备健康事件 |

条件表达式支持有类型的变量、谓词、比较、all、any、not。禁止执行配置内任意脚本。对象绑定必须明确，多个匹配对象且目标未给选择规则时返回 AMBIGUOUS_TARGET。动态谓词采用 TRUE、FALSE、UNKNOWN。缺失、过期、冲突或无法对齐均为 UNKNOWN。not(UNKNOWN) 仍为 UNKNOWN。all 中任一假则假，全部真才真，其余未知。any 中任一真则真，全部假才假，其余未知。

### 6.2 更新、预测与验证

1. 入口校验来源、会话、epoch、时间、类型、坐标系及序号。相同来源乱序样本不回滚事实。过期条件为 now ≥ sample_time + ttl。静态配置事实按配置版本失效。
2. 同一谓词的权威来源在配置中声明。有效证据相互矛盾时标记 UNKNOWN 并触发复核。禁止由缺乏 Holding 的记录推断 CarryFree。一次关联更新必须原子提交。
3. 发布递增 world_revision 及变更键。绑定仅跟踪依赖的事实版本。无关事件无需重规划。执行前重新检查时效，即使版本未改变。
4. Planner 在私有副本应用 expected_effects。动作一旦可能改变物体状态，相关旧事实失效或进入待验证状态。执行器须用动作生效后采集的新证据验证结果。
5. post 为 TRUE 才成功。FALSE 进入失败诊断，UNKNOWN 在验证时限内补观测，超时进入结果不确定流程。动作返回错误但目标已达成时，仍需确认控制器已停止且没有未处理风险，再依据完整目标结案。

**仿真假设**　夹爪接触或吸盘压力有效，且目标相对工具位姿在抬升后连续两帧稳定，才确认 Holding。放置后连续两帧间隔至少 200 ms，物体仍在目标区、受目标面支撑、位移不超过 0.005 m 且工具已脱离，才确认 Stable。观测缺失应返回 UNKNOWN。以上只定义仿真验收规则。

## 7. 技能契约

SkillSpec 必须声明 id、version、类型参数、pre、hold、expected_effects、post、可验证证据需求和超时。pre 在进入时成立，hold 在执行期间持续检查，post 在退出时检验。pre 可被动作本身改变，不应一律放进 hold。效果必须能由 post 或其已声明的推导规则证明。条件引用未声明变量、矛盾效果或缺少验证来源的技能拒绝加载或标为不可执行。

| 技能 | pre | hold | expected_effects 与 post |
|---|---|---|---|
| LocateObject(o) | 目标身份可解析 | Ready(r) | Located(o)，返回带时间的位姿 |
| PickUp(r,o,s) | Located(o)、SupportedBy(o,s)、CarryFree(r) | Ready(r)、目标身份不变 | Holding(r,o)、非 SupportedBy(o,s)、非 CarryFree(r) |
| PlaceObject(r,o,z) | Holding(r,o)、目标区允许放置 | Ready(r)、目标区域仍有效 | At(o,z)、SupportedBy(o,z)、Stable(o,z)、非 Holding(r,o)、CarryFree(r) |

表内每项效果都必须验证。PickUp 成功时原位置和稳定关系失效，PlaceObject 成功时更新实际位姿。策略的阶段条件另行约束，例如 PlaceObject 在释放前持续要求 Holding，释放后转为验证脱离。若把 Holding 作为全程 hold，正常释放会被误报为故障。

```yaml
id: PickUp
version: 1
params: {r: Body, o: Object, s: Surface}
pre: [Located(o), "SupportedBy(o,s)", CarryFree(r)]
hold: [Ready(r), IdentityConsistent(o)]
expected_effects: ["Holding(r,o)", "not SupportedBy(o,s)", "not CarryFree(r)"]
post: ["Holding(r,o)", "not SupportedBy(o,s)", "not CarryFree(r)"]
evidence: [tool_feedback, object_tracking, support_observation]
timeout_ms: 8000
```

此处 YAML 仅展示语义，正式配置采用类型化 JSON 表达式。IdentityConsistent 由目标跟踪器判定。证据按语义角色声明，实现可以不同。禁止在技能中出现 jaw、vacuum、相机型号、设备序列号或直接调用具体控制接口。

## 8. 策略解析与资源绑定

### 8.1 策略定义

StrategySpec 声明实现的 skill_id 与版本、能力角色、角色间约束、适用条件、阶段序列、阶段超时、失败分支、验证方式、资源保留及成本。Strategy 只引用能力契约与角色。具体实例 ID 只出现在运行期 BoundStep。

| 策略 | 角色与适用条件 | 正常阶段 |
|---|---|---|
| VisualLocate | 相机、识别算法，帧与标定兼容 | 采集 → 识别 → 坐标转换 → 提交观测 |
| JawPick | 运动、夹持、观测，目标允许夹持且宽度在范围内 | 预抓取 → 张开 → 接近 → 闭合 → 检查接触 → 抬升 → 验证 |
| VacuumPick | 运动、吸附、观测，吸附面适用 | 预抓取 → 接近 → 启动吸附 → 检查压力 → 抬升 → 验证 |
| JawPlace | 原持物机械臂与夹爪，目标可达 | 移至目标 → 降至支撑面 → 张开 → 撤离 → 验证 |
| VacuumPlace | 原持物机械臂与吸盘，目标可达 | 移至目标 → 降至支撑面 → 解除吸附 → 撤离 → 验证 |

尝试抓取前必须证明存在对应的释放策略且目的地可达。验证阶段调用观测能力，不允许用写入成功事实的方式实现。动作过程中每个阶段都具有进入条件、完成事件和超时处理。禁止无上限重试。

### 8.2 Resolver 算法

1. 按技能版本查策略，按能力角色枚举候选实例。先检查是否具备所需操作及兼容版本，再检查健康度、约束与资源。输出逐候选拒绝原因。
2. 建立联合绑定。运动与工具必须同属可用运动链，开闭或吸放必须来自同一工具，TCP 与标定匹配。检查源位姿、目标位姿、联合载荷、观测覆盖和释放路径。逐项存在不等于组合成立。
3. 任一硬约束为假则淘汰。未知则列为 NEED_OBSERVATION，附待补事实。资源暂时被占用返回 WAIT_RESOURCE。仅满足全部硬约束的候选可参与执行排序。
4. 首期按配置的 cost 升序，再按 strategy_id 和实例 ID 字典序稳定排序。成本仅比较合格方案，不能抵消安全或物理限制。记录候选成本与淘汰依据。
5. probe 只读且不抢占。bind 生成当前步骤的不可变提案。Executor 原子申请资源后复查 epoch、实例、依赖事实、权限及截止时间。条件变化则释放未使用资源并重新解析。

仿真中 arm_net_kg 表示扣除安装工具后的净载荷。允许物体质量上限取机械臂净载荷、工具额定载荷、组合标定上限三者最小值。缺任一值不得放行。真实硬件接入需另建随姿态、速度和工具变化的限制模型。

### 8.3 跨步骤持物

抓取接触前创建 CarryContext，记录任务、对象、epoch、机械臂、工具、TCP、资源租约和状态。状态从 PENDING 到 HELD，再到 RELEASING、CLEARED。接触后结果不明时进入 UNCERTAIN，禁止释放相关资源或派发新抓取。状态独立于单个步骤的生命周期。

PickUp → PlaceObject 之间保留机械臂与工具的独占权，放置必须复用同一绑定。释放确认且资源处于可用状态后结束持有。任务被取消不等于物体已释放。取消时若已持有，进入受控处置，禁止默认张开夹爪或关闭吸附。首期无自动安全放置策略时进入 BLOCKED 并保留隔离，等待仿真复核或人工接管。

## 9. 任务管理与规划

### 9.1 任务协议

Goal 使用可判定条件表达式。示例任务的目标是 At(bottle,delivery)、SupportedBy(bottle,delivery)、Stable(bottle,delivery)、非 Holding(robot,bottle) 及 CarryFree(robot) 同时成立。若仅指定 At，规划器可能在机械臂把瓶子悬停到区域上方时误判成功。

| 状态 | 触发与转移 |
|---|---|
| RECEIVED | 校验通过进入 PLANNING，参数错误进入 REJECTED |
| PLANNING | 已满足目标且无遗留动作则 SUCCEEDED。有方案进入 RUNNING。确定无解则 FAILED |
| RUNNING | 步骤验证通过继续下一步。需补观测或等待资源进入 WAITING。计划失效进入 REPLANNING |
| WAITING | 条件恢复后重新校验。等待超时按物理影响进入 FAILED 或 BLOCKED |
| REPLANNING | 保留已验证事实和持续资源，按剩余目标重算。预算耗尽后停止尝试 |
| CANCELING | 发送取消并等待停止确认。无未决影响则 CANCELED，否则 BLOCKED |
| BLOCKED | 可能仍在运动、持物或状态未知。只允许处置与复核，禁止自动恢复普通任务 |
| SUCCEEDED、FAILED、CANCELED、REJECTED | 终态，禁止再次派发。保留结果、证据和错误链 |

取消接口只确认收到请求。BLOCKED 经授权复核、确认停止、解除持物或完成接管后，按原原因进入 CANCELED 或 FAILED。任务截止时间限制正常动作，禁止以超时为由跳过停止和处置流程。首期有未结束任务时拒绝另一执行任务并返回 TASK_BUSY。

### 9.2 首期规划算法

采用有限目标回溯。技能目录提供效果反向索引。输入为目标、当前事实、活动身体、技能策略目录和搜索预算。输出为有序 SkillStep 列表、变量绑定、待验证假设及候选解释。

1. 校验目标，读取同一会话下的一致快照。目标全部已满足则直接返回空计划。未知目标先尝试补观测，避免重复搬运。
2. 对未满足条件按效果索引匹配技能并统一变量。例如 Stable(o,z) 匹配 PlaceObject，其 Holding(r,o) 前提匹配 PickUp，再由 Located(o) 引出 LocateObject。
3. 查询 Resolver.probe。确定缺失能力的分支剪枝。未知物体信息可插入观测步骤。观测只能承诺补充信息，不能预设结果一定符合抓取条件。
4. 递归满足前置条件，按技能声明应用正负效果与失效规则。对完整目标再求值，避免后续动作破坏先前结果。对同一子目标、变量和预测状态去重，阻断循环。
5. 按总成本和稳定 ID 选计划。执行时每一步重新绑定。观测与假设不一致时丢弃未执行部分，从最新事实重算。没有可获取证据的途径时返回 MISSING_EVIDENCE。
6. 首期默认深度 8、最多扩展 128 个节点、每任务最多重规划 2 次。达到预算返回 SEARCH_LIMIT，禁止把搜索截断报告成物理不可行。

**边界约束**　首期仅支持已登记实体、有限参数域和顺序计划。可用内置策略表实现，暂不引入通用求解器。任务层不硬编码“先定位再抓取再放置”。测试应证明已定位时可跳过定位、已经持有时可从放置开始，后者必须具备有效 CarryContext。

## 10. 执行、安全与恢复

### 10.1 每步执行协议

```text
读取快照 → 校验 pre → 解析角色 → 原子申请资源 → 复核绑定
  → 每个阶段检查 hold 与阶段条件 → Dispatcher 内部做最终安全检查
  → Provider 接受 → 进度与观测 → 状态回读 → 验证 post
  → 保留持物资源或释放已安全结束的资源 → 检查完整目标
```

Runtime 通过单写事件循环推进。Provider 异步回调只入队，禁止直接修改任务。每次 tick 先处理停止、故障与取消，再更新观测和租约，再推进阶段。相同时刻用事件序号打破平局。动作等待期间持续检查 hold、实例存活、租约及超时。关键条件 UNKNOWN 时禁止继续动作，按当前风险触发停止或保持并复核。

### 10.2 ResourceManager

资源标识包含身体代次和资源路径。声明共享读、独占写或冲突组。一次排序并原子申请全部资源，失败不留部分锁。租约绑定 owner 和递增 token，过期 token 不得再下发。持物资源由任务持有，临时观测资源由步骤持有。续租失败立即禁止新命令，并启动受控处置。**租约过期不能证明设备已停止**，未确认停止前将资源隔离，不能分给其他任务。

### 10.3 SafetyGate 与 Dispatcher

- 每条普通命令都要检查会话及 epoch、能力版本、权限、设备状态、参数范围、资源 token、动作区域、有效观测、截止时间及停止锁存状态。任一检查失败默认拒绝并记录原因。
- 决策仅为 ALLOW、DENY、STOP。最终检查与派发在同一串行控制路径内执行。最后一刻状态变化由 Provider 再校验本地状态。禁止绕开 Dispatcher 直调驱动。
- 受控停止使用独立高优先级入口，不依赖普通任务租约。停止请求、停止确认和复位是三个独立事件。复位需显式授权和状态复核，禁止自动续跑旧命令。
- V0.1 只模拟上述语义。应用层检查不提供真机安全保证。接入真机前需要独立完成风险评估、底层保护、失联行为、停止路径、持物处置及测试评审。本文不提供真机控制参数。

### 10.4 故障矩阵

| 错误 | 判定 | 处理与可重试条件 |
|---|---|---|
| NO_CAPABILITY / NO_COMPATIBLE_BINDING | 缺契约或无法联合绑定 | 返回缺失角色或冲突资源，无普通动作 |
| OUT_OF_RANGE / UNREACHABLE | 载荷、尺寸或位置不满足 | 淘汰候选，全部失败则说明限制值 |
| STALE_FACT / MISSING_EVIDENCE | 证据过期或不可得 | 先补观测，仍未知则停止推进 |
| RESOURCE_BUSY | 租约冲突 | 限时等待，重新绑定，禁止占着部分资源等待 |
| STALE_BINDING | 代次或实例已变化 | 拒绝旧命令，核对已发动作后再规划 |
| SAFETY_DENIED / HOLD_LOST | 禁止执行或维持条件失效 | 未发则拒绝，已发则停止或保持并复核 |
| COMMAND_TIMEOUT / DEVICE_LOST | 执行结果可能未知 | 查询、停止、观测。未确认不得重发 |
| POST_FAILED | 证据明确不满足效果 | 确认设备已停、无持物且状态可恢复后才尝试另一方案 |
| OUTCOME_UNKNOWN | 可能已持物或仍在运动 | BLOCKED，隔离资源并请求复核 |
| CANCEL_REQUESTED | 用户取消 | 停止派发，等待确认，完成处置后再进入终态 |

仿真默认观测有效期 1000 ms、补观测最多 2 次、资源等待 2000 ms、动作验证窗口 1500 ms、停止确认窗口 1000 ms、任务截止 30000 ms。针对同一操作最多额外尝试一次，且必须满足上表恢复条件。时间均由虚拟时钟推进。动作持续时间超过观测有效期时持续刷新，禁止延长旧证据寿命。

## 11. Runtime、智能接入与可观测性

### 11.1 装配与运行

启动次序为配置校验 → 时钟与事件队列 → 契约目录 → Body 与 Provider → 能力快照 → 初始观测 → 规划和执行服务 → 开放 API。关闭时先拒绝新任务，再取消或处置在途动作，确认停止后释放资源，按依赖逆序停用 Provider。若无法确认停止，记录未决状态，不返回正常关机结论。

事件包含 session_id、seq、time_ms、event_type、trace_id、epoch、适用的任务与命令 ID、payload。单个任务至少记录请求摘要、规划结果、候选淘汰、绑定、租约、授权决策、命令收发、事实变化、验证、重规划及终态。首期输出 JSONL。帧数据只保留受控引用，日志禁止包含凭据。关键控制事件不得静默丢弃，队列溢出时停止接收新动作并上报。

重放以固定配置、初始世界、输入事件、随机种子和虚拟时钟驱动。不重放真实设备输出。对比计划、策略、错误码、事实变化和命令计数，忽略新生成的会话 ID。重启后不能自动恢复旧动作，需重新采集状态，未知持物时保持受限。

### 11.2 智能接入边界

首期使用结构化 Goal。后续自然语言模块只产出目标候选及未解决参数。例如“拿瓶水”缺少交付位置时，使用已授权的默认交付区或要求澄清。识别模型可作为 Provider 输出候选观测，必须经 WorldModel 的来源与时效检查。学习策略可提出候选动作参数，仍受同一能力约束和安全门控制。模型不可写入任意事实、注册运行时代码、授予权限或操作设备句柄。

### 11.3 建议代码布局与模块验收

| 目录 | 首批类型 | 独立验收 |
|---|---|---|
| domain/ | Id、Pose、Predicate、Truth、Error、Snapshot | 单位、三值逻辑、版本兼容 |
| ports/ | IClock、IProvider、IWorldReader、IObservationSink | 可用测试替身实现，无驱动依赖 |
| body/ | BodyManager、DeviceManager、Topology | 拓扑校验、换体、失联 |
| capability/ | CapabilitySpec、Registry、Dispatcher | 联合依赖失效、去重、拒绝过时代次 |
| world/ | FactStore、ConditionEvaluator、EvidencePolicy | 过期、乱序、冲突、预测隔离 |
| skill/ | SkillCatalog、EffectIndex | 参数类型检查、按效果索引 |
| strategy/ | StrategyCatalog、Resolver、BoundStep | 多候选筛选、稳定排序、工具一致性 |
| planning/ | Planner、Plan、SearchBudget | 跳过已满足条件、循环剪枝 |
| runtime/ | EventLoop、TaskManager、Executor、CarryContext | 取消、超时、重放、资源移交 |
| safety/ | SafetyGate、ResourceManager、StopCoordinator | 拒绝旁路、锁冲突、隔离与复位 |
| adapters/sim/ | SimWorld、SimDevice、FaultInjector | 真值隔离、可控故障、固定时序 |
| app/、tests/ | CompositionRoot、ScenarioRunner | 一个程序切换配置运行全部场景 |

## 12. 完整场景与验收矩阵

### 12.1 数据说明

随附 [RobotMind-scenarios.json](RobotMind-scenarios.json) 为验收数据，使用简化的测试夹具结构。测试装配器把 camera 展开为采集和观测能力，把 arm 展开为运动与保持，把 jaw 和 cup 分别展开为一对抓放操作。它不是生产 BodySpec，也不是已实现的测试程序。

默认起点为 source，交付区为 delivery，两处均可达。初始真实物体在 source，目标区为空，机器人空手。对象属性由观测获得。UNSUITABLE 表示工具与物体不适配，属于 NO_COMPATIBLE_BINDING 的细分原因。主矩阵检验 PickUp 和配套 PlaceObject 的方法选择。额外故障用例按下表注入。无可行方法时要求运动和工具命令计数为零，允许必要的只读观测。

| 身体 | 设备组合 | 水瓶 0.55 kg | 光滑板 0.80 kg | 两用盒 0.40 kg | 重箱 30 kg |
|---|---|---|---|---|---|
| A | 相机、臂、夹爪 | 夹持 | 不适合夹持 | 夹持 | 超载 |
| B | 相机、臂、吸盘 | 不适合吸附 | 吸附 | 吸附 | 超载 |
| C | 相机、臂、双工具 | 夹持 | 吸附 | 夹持，成本较低 | 超载 |
| D | 仅相机 | 缺能力 | 缺能力 | 缺能力 | 缺能力 |

### 12.2 示例跟踪

以 C 搬运两用盒为例。初次观测确认目标未达成且来源已知，精确位姿仍需定位。Planner 生成 LocateObject → PickUp → PlaceObject。定位后两套工具都满足要求，JawPick 成本 10，VacuumPick 成本 15。选择夹爪并锁定对应 TCP。闭合回读后验证随动与离面，持物上下文转为 HELD。放置沿用夹爪。两次稳定观测和工具脱离确认后清除持物上下文，验证完整目标，任务成功。

若夹爪在首次动作前失效，余下能力满足要求时可重新绑定到吸盘。若夹爪在抬升后失联，禁止直接换吸盘重抓。此时需确认停止与物体状态，无法确认则隔离并进入 BLOCKED。这两个场景是区分“可以换实现”与“必须保留上下文”的关键验收点。

### 12.3 专项测试

| 编号 | 输入或注入点 | 必须观察到的结果 |
|---|---|---|
| T01 | 重复设备 ID、环形拓扑、缺失 Provider 依赖 | 各自拒绝加载，指出字段，不发布半成品 |
| T02 | 仅有定位目标，身体 D | LocateObject 成功，无运动命令 |
| T03 | 同名能力主版本不兼容 | 不绑定，报告版本差异 |
| T04 | 闭合与张开分别来自不同夹爪 | NO_COMPATIBLE_BINDING |
| T05 | 物体质量恰等于净上限，再增加 0.001 kg | 其他条件合格时前者通过，后者拒绝 |
| T06 | 位姿刚好到期或缺 TCP 变换 | 补观测或拒绝，不使用失效位姿 |
| T07 | 乱序、相同序号、来源互相矛盾 | 不回滚、不重复提交、冲突为 UNKNOWN |
| T08 | 在规划副本应用 Holding | 实际世界无变化，不触发成功 |
| T09 | 闭合成功但物体仍在桌上 | PickUp 不成功，不进入正常放置 |
| T10 | 仅有旧帧或释放后缺第二帧 | 不确认 Stable，限时补观测 |
| T11 | 已满足全部目标 | 空计划，无动作 |
| T12 | 已持有且持物上下文有效 | 直接规划匹配工具的放置 |
| T13 | 循环依赖、搜索预算耗尽 | 有界结束，返回诊断 |
| T14 | 另一占用者锁定机械臂 | 不留下部分锁，超时后返回 RESOURCE_BUSY |
| T15 | 首次派发前夹爪失效，C 搬两用盒 | 重解析选择吸盘，旧命令不发出 |
| T16 | 抬升后工具失联、持物不明 | 保留隔离并进入 BLOCKED，无自动重抓 |
| T17 | 发令后超时，随后迟到成功事件 | 不重复动作，迟到事件仅审计，重新观测 |
| T18 | 持物时取消或申请换身体 | 不自动松开，拒绝切换 |
| T19 | 空闲切换后注入旧 epoch 命令和观测 | 拒绝命令，旧证据不污染新身体 |
| T20 | 维持条件失效或停止锁存 | 停止推进，复位前无普通命令 |
| T21 | 重复提交、重复命令、相同键不同请求 | 单次执行，冲突请求被拒绝 |
| T22 | 目标在区域上方但仍被夹持 | 任务不得成功 |
| T23 | 相同配置与事件重放两次 | 计划、选择、错误和动作次数一致 |
| T24 | 恶意或错误的意图候选含驱动指令 | 拒绝未定义字段，无设备调用 |

## 13. 编码顺序与交付门槛

| 里程碑 | 实现范围 | 退出条件 |
|---|---|---|
| M1 身体与能力 | domain、ports、虚拟设备、Body、Registry | 加载 A 至 D，列出可用实例、资源和限制，解释缺失能力 |
| M2 世界与证据 | SimWorld、观测、事实、条件求值 | 过期、未知、冲突、真假隔离通过测试 |
| M3 技能与策略 | 三个技能、五个策略、Resolver | 只做候选解析，16 组主矩阵的策略或拒绝原因符合预期 |
| M4 执行闭环 | Dispatcher、安全门、租约、状态机、验证 | 单步抓取和放置可验证，取消、停止、持物移交受控 |
| M5 任务规划 | Planner、Goal、Task、重规划 | 同一任务跨身体执行，已满足条件可跳过 |
| M6 回归与冻结 | 故障注入、事件重放、依赖检查 | 16 组主矩阵与 24 项专项测试全部通过，保留可复现实验记录 |

**首个开发任务**　只实现 M1 的只读能力查询。输入身体清单，输出每项能力的实例、依赖设备、健康状态、限制和不可用原因。先验证“换配置即可改变可用能力”，再增加抓取策略。不要在 M1 引入自然语言、真实电机控制或复杂规划器。

**版本验收**　相同可执行文件和相同技能定义完成全部身体测试。新增同契约虚拟夹爪只改适配或配置。新增抓取方式允许增加契约、Provider 和策略，但不修改 PickUp 的业务语义。每条普通命令可追溯至绑定、资源和授权记录。每次任务成功可追溯至有效证据。每次失败明确是不可行、等待、证据不足还是执行结果不确定。

后续接入移动底盘时扩展位置关系、可达性、导航技能和相应能力。接入真机时优先替换一个 Provider，并使用同一契约测试对照仿真与实机。多任务并行、分布式部署、持续学习和动态工具更换均需另行评审资源与失败语义。
