# RobotMind V0.0.8｜任务规划与重规划系统

**详细设计 · M5 任务规划 · C++20 单进程仿真** · [仿真验收记录](RobotMind-V0.0.8-acceptance.md)

[总体架构 §4、§6–13](RobotMind-V1.0.md) · [世界与证据](RobotMind-V0.0.5.md) · [技能与策略](RobotMind-V0.0.6.md) · [执行与处置](RobotMind-V0.0.7.md) · [M4 验收基线](RobotMind-V0.0.7-acceptance.md) · [场景夹具](RobotMind-scenarios.json)

**目标**　调用者提交“把指定物体送到交付区”，无需指定技能或工具。系统能解释哪些目标已经成立、下一步为何必要、哪些条件仍待验证，以及失败后能否继续。只有当前观测证明完整目标成立、控制链确认安全结束，任务才成功。

**贯穿场景**　身体 C 搬运两用盒。位姿缺失时先定位。若定位发现盒子已在交付区，优先补齐稳定证据，避免再抓一次。若盒子在源面，按当前条件选择抓放方法。若抓取后原工具失联，任务进入受控处置，不能把一条新计划当成解决持物风险的手段。

[TOC]

## 1. 范围与依赖

### 1.1 交付边界

首期限定一个进程会话、一个已激活身体、一个未结束任务、一个已登记物体、固定工作台、有限实体集合、顺序步骤。复用同一份三技能、五策略目录。任务目标支持定位和交付，可附加可判定条件。允许在同一任务中从已验证的中间状态继续。

| M5 交付 | 仍由其他层负责 |
|---|---|
| TaskPort、目标编译、权限收窄、会话幂等、状态查询与取消 | 装配层提供身份、授权和时钟。无网络服务、自然语言解释或凭据存储 |
| 效果索引回溯、变量统一、预测副本、候选解释、确定性排序 | M3 负责联合约束与策略选择。M4 负责实际绑定、租约、安全门和命令 |
| 等待、剩余目标重算、跨计划预算、终态证据 | M2 负责观测时效和三值求值。M4 负责持物、受控停止、隔离和复核 |
| 同一任务跨 A–D 的仿真、故障脚本和计划回放 | M6 汇总 T01–T24 与全系统基线。多任务、跨进程续跑、自动安全放置和真机控制留待后续 |

**退出条件**　更换身体只更换装配配置。主矩阵由目标驱动，不传步骤表。已满足全部目标返回空计划。已定位可跳过定位。真实持物上下文有效时可只放置。无法完成的任务区分确定无解、证据缺失、搜索受限和风险未清。

### 1.2 控制路径与写权限

```text
应用 → TaskPort → TaskManager ──→ GoalEvaluator ──→ WorldSnapshot
                     │
                     ├──→ Planner → EffectIndex / Prediction / ProbePort
                     │        └──→ Plan + SearchReport
                     └──→ StepPort → M4 Runtime → Resolver / Safety / Dispatcher
                              ↑          │
单写事件循环 ← 控制事件、定时器、事实与能力变化、步骤进展、处置结果
```

TaskManager 独占任务记录、幂等表和计划游标。Planner 接受不可变输入，只返回值对象。预测副本随搜索分支销毁。执行层独占实际命令、影响令牌、租约和持物状态。事实仍由获准来源提交。上层无权构造执行凭证、写世界、解除隔离或根据模拟真值判断结果。

### 1.3 当前接口与本版增量

| 现有入口 | 接入要求 |
|---|---|
| [world::compile](../src/adapters/json/condition.cpp)、[evaluate](../src/condition/evaluate.cpp) | 复用签名、参数类型、单位、三值和解释树。按每个条件根节点声明构造精确变量表，禁止把任务所有参数原样传给每个技能 |
| [CatalogSnapshot](../include/robotmind/strategy/resolver.h)、[效果索引](../src/adapters/json/strategy.cpp) | 复用 byEffect 和 forSkill。EffectKey 含符号、极性、有序参数类型。SkillMatch 只返回匹配变量，还要补齐其余参数 |
| [StrategyResolver](../src/strategy/resolver.cpp) | 对当前真实入口调用 probe。未来步骤依靠目录、静态约束和有条件的释放见证评估。禁止给 Resolver 伪造 HELD、观测、资源记录或有效期 |
| [执行接口](../include/robotmind/execution/runtime.h)、[运行时](../src/execution/runtime.cpp) | 复用 submit、get、cancel、tick、carry、latched 等。新增只读一致视图、进展通知、任务级停止与处置通知，补足无活动步骤时的监管。busy 为假不能推导安全空闲 |
| [阶段执行](../src/execution/stages.cpp) | M4 已有补观测、等待和验证。增加跨步骤预算接口及只读补证请求。StepResult 的可选目标求值使用步骤参数，任务必须用独立 GoalBindings 复评 |
| [仿真装配](../examples/execution_inspector/station.cpp) | 分离装配与测试断言。沿用真实 capture、observe、封帧和故障投递，新增任务授权映射、目标初态和事件触发器。保留原 ExecutionInspector 单步模式 |

下文新增的消息、接口、文件和命令均为实现约定。现有单步接口保留，独立运行时可使用本地预算。接入 TaskManager 后由同一任务账本约束所有步骤。

## 2. 任务协议与目标

### 2.1 外部入口

```text
TaskPort.submit(request, idempotency_key) → Result<TaskId>
TaskPort.get(task_id)                     → Result<TaskView>
TaskPort.cancel(task_id)                  → Result<CancelReceipt>
TaskEvents.subscribe(task_id, after_seq)  → Result<Subscription>
```

受信调用上下文另带 principal、会话和授权引用。订阅仅输出获准查看的不可变快照或增量。缺失事件返回 RESYNC_REQUIRED，调用方重新 get。取消回执表明已登记意图，最终状态从查询或事件取得。外部不开放重规划按钮、技能调用、复位或处置证明入口。

建议新增 configs/task-deliver.json。下例的幂等键由 submit 第二参数提供，使用同一份输入切换身体时不修改请求。

```json
{
  "schema_version": 1,
  "source": "operator_console",
  "goal": {
    "kind": "deliver",
    "parameters": {"object": "box", "zone": "delivery"}
  },
  "limits": {
    "source_surfaces": ["source"],
    "destination_zones": ["delivery"],
    "allow_motion": true
  },
  "timeout_ms": 30000
}
```

定位任务只需物体。缺少相机或观测链时返回可解释的能力结果。若已定位，目标可直接成立。

```json
{
  "schema_version": 1,
  "source": "operator_console",
  "goal": {"kind": "locate", "parameters": {"object": "bottle"}},
  "limits": {"allow_motion": false},
  "timeout_ms": 5000
}
```

| 字段 | 规则 |
|---|---|
| schema_version、source | 版本为 1，来源为非空登记标识。source 仅用于审计，权限取自调用上下文 |
| goal.kind、parameters | locate 要求 object，deliver 要求 object 和 zone。均为区分大小写的实体 ID。身体从激活作用域读取，不能由请求指定 |
| goal.constraint | 可选附加布尔表达式，采用 M2 的 condition 节点语法。只引用本目标已声明的变量或范围内登记实体。禁止自定义参数声明、脚本、动作和任意效果 |
| limits | allow_motion 必填。deliver 还需两个非空、无重复的范围数组。locate 不接收这两个数组且要求禁止运动。目标区域必须在有效范围内 |
| timeout_ms | 正整数，首期上限取执行配置与 30000 ms 的较小值。首次接受时检查加法溢出并固定绝对 deadline。等待、补证、重试与重规划共用这个值 |
| idempotency_key | 非空、长度受限的调用方标识。脚本封装层提供，禁止请求体重复声明。键与授权引用不写入普通日志 |

逐层拒绝未知字段、重复键、非法编码、类型错误和非有限值。尤其拒绝 steps、strategy、provider、device、command、lease、authorized、expected 等控制字段。配置或意图不能提升权限。实际允许集合为主体授权与请求限制的交集。把允许对象、源面、目标区及操作范围传给受信执行上下文，运动禁令覆盖工具状态改变。只读目标已成立时不要求运动权限。

### 2.2 目标编译与实体绑定

GoalCompiler 先生成下表中的条件树，存在 constraint 时在外层增加 all。再由 M2 编译器一次性校验参数、表达式深度、节点数和单位。保留原始字段路径供解释。目标模板定义验收条件，不含步骤名。

| 目标 | 参数与必要条件 |
|---|---|
| locate | o 为 Object，要求 Located(o)。执行定位时从作用域另补 r 为 Body |
| deliver | r 为 Body，o 为 Object，z 为 Zone。要求 At(o,z)、SupportedBy(o,z)、Stable(o,z)、not Holding(r,o)、CarryFree(r) 同时为真 |
| 附加条件 | all、any、not、布尔谓词和同单位数值比较。只能收紧目标。不能用单独 At 覆盖交付目标，不能将持物作为外部任务的成功终点 |

1. 解析实体时检查当前配置、作用域和授权。无匹配返回 TARGET_NOT_FOUND，多匹配无消歧规则返回 AMBIGUOUS_TARGET。禁止按容器首项选择。未声明变量、类型或单位不符进入 REJECTED。
2. 任务保留具名类型绑定及目标原树。显式把任务参数投影到各技能的参数域。比如交付任务中的 z 作为抓取的 destination 额外传递，不放入 PickUp 的 r、o、s 参数表。PlaceObject 只传 r、o、z。
3. SupportedBy(o,z) 的效果索引仍用 Object、Zone。事实查询按世界配置将 z 映射到支撑面，delivery 对应 delivery_pad。SupportedBy(o,s) 的 Surface 变量只能在允许源面内取值。禁止将所有 Zone 与 Surface 字符串互换。
4. 按 M2 逻辑求值。对 all、any 保留每个子项解释，not UNKNOWN 仍为 UNKNOWN。比较节点只消费可用的属性证据。没有改变质量或宽度的技能时，不为假比较虚构生产者。
5. 目标存在可静态判定的矛盾时给出冲突路径。目标语法合法但当前技能无法满足，属于规划失败。不能通过忽略附加条件使任务成功。

下例是交付模板展开后送给 M2 的内部表达式。以身体 C 为例，求值时另传变量表 r → Body(robot_c)、o → Object(box)、z → Zone(delivery)。五项与当前放置技能的 post 一致。实现中目标契约须独立版本化，防止未来修改技能 post 时悄然改变任务的成功定义。

```json
{
  "parameters": {"r": "Body", "o": "Object", "z": "Zone"},
  "condition": {
    "all": [
      {"pred": "At", "args": [{"var": "o"}, {"var": "z"}]},
      {"pred": "SupportedBy", "args": [{"var": "o"}, {"var": "z"}]},
      {"pred": "Stable", "args": [{"var": "o"}, {"var": "z"}]},
      {"not": {"pred": "Holding", "args": [{"var": "r"}, {"var": "o"}]}},
      {"pred": "CarryFree", "args": [{"var": "r"}]}
    ]
  }
}
```

### 2.3 幂等、准入与查询

处理次序固定。先认证和校验外层结构，再对请求做与世界无关的规范化，然后查幂等表。已存在的任务通过访问控制后优先返回，最后才对新任务检查执行槽位、实体和当前作用域。

- 键空间为 session、principal、idempotency_key。规范化保留请求来源、目标、约束、限制和原 timeout_ms。对象键排序，集合按稳定字节序排列，表达式子节点顺序保留。比较规范化内容本身，不只比较哈希。生成 ID、当前时间、动态权限、观测版本不参与比较。
- 同键同内容返回原 task_id，包括执行中、受阻和终态。重发不重置截止、不触发新搜索或命令。同键异内容返回 IDEMPOTENCY_CONFLICT。跨主体不可读取原任务。新会话重新建立幂等表，旧命令永不恢复。
- 外层非法、身份拒绝、索引容量不足、TASK_BUSY 均不占用新任务 ID 或幂等键。已接收后才发现的目标语义错误保留 REJECTED 和错误路径。校验与占槽在单写循环内完成，两个同时到达的新请求最多接受一个。所有非终态含 BLOCKED 都占槽。停止锁存、外部隔离或迟迟未清的执行风险即使无活动任务也不能接收普通动作。
- TaskView 至少返回 task_id、trace_id、scope、revision、state、created_ms、deadline_ms、goal_truth、plan_id、current_step、已验证前缀、待证假设、等待原因、预算余量、持物摘要、隔离清单、错误链与最终证据引用。查询不推进时间、不触发绑定。终态视图冻结，后来的事实变化只影响新请求。

## 3. 运行时契约

### 3.1 领域记录与端口

| 记录 | 必备内容 |
|---|---|
| Task | 不变的请求、真实主体引用、Goal 与绑定、任务作用域、截止、幂等摘要，另有状态、当前计划、执行历史、取消锁存和预算账本 |
| PlanningFrame | 同一 now 的 WorldSnapshot、ResolutionFrame、目录、档案、ResourceView、真实 CarryView、控制与授权版本、变化序号 |
| Literal | 符号、正负极性、有序类型和已绑定实体。索引签名与具体事实键分别保存 |
| Assumption | 事实或结构要求、产生步骤、验证点、失败动作、相关实体、依赖键及版本。区分已有证据、预计效果和等待观测 |
| SkillStep | 计划内序号、技能 ID 与版本、类型化参数、可选 destination、成立所需条件、待验证项、预期增删效果、估计成本与候选解释。无执行句柄 |
| Plan | plan_id、task_id、父计划 ID、快照标记、有序步骤、总估价、有效前缀、未执行后缀、搜索统计和失效原因。发布后不可改写，游标由任务持有 |
| SearchReport | 已扩展节点数、最深层、候选排序、剪枝及字段原因、缺证集合、覆盖不足、预算截断位置、可回溯的父节点索引 |
| ExecutionView | 活动步骤、实际方法、普通命令是否在途、最后静止证明、未决影响、停止锁存、受阻原因、保留项、隔离项、持物状态及版本 |
| TaskResult | 终态、最终真实目标解释、技能与计划历史、未决风险、物理影响、已耗预算、根因及后续处置错误、处置建议 |

```text
FramePort.capture(task_id, now)              → Result<PlanningFrame>
GoalEvaluator.evaluate(goal, frame)          → Result<GoalReport>
Planner.plan(goal, frame, budget)            → Result<PlanDecision>
ProbePort.probe(step, frame)                 → Result<StrategyReport>
StepPort.submit(execution_request)           → Result<StepHandle>
StepPort.get(task_id, step_id)               → Result<StepView>
StepPort.observe(task_id, demand, deadline)  → Result<ObservationHandle>
StepPort.cancel(task_id, step_id)            → Result<CancelReceipt>
StepPort.stopTask(task_id, cause)            → Result<StopHandle>
StepPort.inspect(task_id)                    → Result<ExecutionView>
```

PlanDecision 是带判别字段的结果。SATISFIED 携空计划与真实证明，READY 携有首步的计划，OBSERVE 携明确证据需求，WAIT 携变化订阅与截止，FAILED 携完整诊断。接口错误使用 Result 的 Error。禁止把空列表同时解释成已完成、缺证和无解。

### 3.2 单写时序

1. 复用 M4 单调时钟和控制优先级，任务与步骤共享一次调度。先锁存停止、撤权、取消与关机，再接收状态、观测、租约、超时和回执。M5 在 M4 普通派发前可关闭任务推进权限。
2. 每次推进取所有定时器、事实到期、续租、步骤与任务截止、输入事件中的最早时刻。过期边界为 now ≥ deadline，同刻取消阻止成功提交和下一步。停止与复核按独立安全时钟完成。
3. 通过装配层在同一轮冻结快照，核对 session、epoch、body、配置、世界、注册表和档案作用域。捕获中途发生变化则废弃混合视图。控制事件和采样通知只入队，回调不直接提交下一步。
4. 搜索按固定节点数分片，每片后让出控制权。处理新高优先级输入并检查依赖，搜索期间持物仍须刷新和续租。若快照关键假设被推翻，废弃搜索结果并按 §6 记账。无关刷新不重新开始搜索。
5. M4 现有 tick(until) 可在一次调用内处理多个事件。新增“推进至下一调度边界”适配，或把任务回调纳入同一循环。到达步骤完成、受阻、取消或下一次派发边界时必须先交回控制。禁止先 tick 到任务截止再倒推中间决策。

### 3.3 状态与转移

| 状态 | 进入与处理 | 可能出口 |
|---|---|---|
| RECEIVED | 固定身份、权限上限、时间和请求摘要，完成目标校验 | PLANNING、REJECTED、CANCELING |
| PLANNING | 真实目标求值，执行有限搜索 | SUCCEEDED、RUNNING、WAITING、REPLANNING、FAILED、CANCELING、BLOCKED |
| RUNNING | 每次只提交一个当前步骤，等待验证并检查目标 | RUNNING、WAITING、REPLANNING、SUCCEEDED、FAILED、CANCELING、BLOCKED |
| WAITING | 保存等待类型、归属、原截止和返回位置。保持处理控制与安全事件 | PLANNING、RUNNING、REPLANNING、SUCCEEDED、FAILED、CANCELING、BLOCKED |
| REPLANNING | 退役旧后缀，保留历史与现实占用，使用剩余预算重新求解 | RUNNING、WAITING、SUCCEEDED、FAILED、CANCELING、BLOCKED |
| CANCELING | 禁止普通派发，通知活动步骤或跨步处置入口 | 无风险时 CANCELED，否则 BLOCKED |
| BLOCKED | 固定进入原因，保留处置记录，只接受查询、停止、授权复核或接管 | 只按原原因进入 CANCELED 或 FAILED |
| SUCCEEDED、FAILED、CANCELED、REJECTED | 持久保留本会话内的只读结果和审计关联 | 无出边 |

故障停机期间在当前非终态公开 stopping 标志和 stop_id，禁止普通推进。任何准备写入终态的分支都要经过 §6.4 的安全检查。重复 cancel 返回现有收据，终态返回 ALREADY_TERMINAL。已因失联受阻后收到取消，不能覆盖原始故障。

## 4. 有限目标回溯

### 4.1 输入、配置与边界

建议新增 configs/planning.json。三个搜索上限取自总体架构 §9.2。分片大小和容量为本版建议值，用于保证控制事件可及时处理，实施后由验收记录冻结。

```json
{
  "schema_version": 1,
  "revision": 1,
  "max_depth": 8,
  "max_nodes": 128,
  "max_replans": 2,
  "nodes_per_slice": 8,
  "max_session_tasks": 1024
}
```

配置整体校验后原子发布。版本、修订和容量为正整数。深度、节点和重规划可向下调至 1、1、0。分片范围为 1 至 max_nodes。拒绝重复键、未知字段、超限和回绕。任务接受时固定预算版本。M3 的角色组合预算、M4 的动作时限和 M5 的搜索计数独立，任一层搜索被截断都要标明所属层。幂等表满时拒绝新键，不能通过淘汰在途或终态记录容纳重放。

| 计量 | 精确定义 |
|---|---|
| 深度 | 从当前根目标到最深生产技能的未返回递归层数。进入第一项技能为 1。合取拆解、已成立叶子、同层兄弟和逻辑运算符不增加深度 |
| 节点 | 根搜索状态记 1。每次生成一个具体的目标分支、技能实参组合或补证分支，在执行检查前记 1，包含最终被剪枝的候选。惰性生成，不预先物化笛卡尔积 |
| 单轮搜索 | 一次初始求解或一次已扣费重规划。分片、等待和预定观测的继续求解沿用剩余节点数。每轮最多 128 个节点 |
| 重规划 | 已有搜索或计划的实质假设被推翻，必须重新从根目标搜索时扣 1。初始规划不计。默认最多 3 轮、累计最多 384 个节点 |
| 边界 | 恰好在上限内完整求解可以成功。仍有未决分支且下一次扩展会超限，返回 SEARCH_LIMIT 和 depth、nodes 或 replans，不能使用截断候选执行物理动作 |

### 4.2 预测状态与三值语义

Prediction 保存对不可变真实快照的引用、分支私有的文字覆盖表、失效集合、条件假设、抽象持物需求及产生步骤索引。键包含谓词与全部实体，不能只按符号覆盖。对未来状态的查询顺序为本分支最新覆盖、明确失效、仍可引用的真实事实。旧值被删除后保持 UNKNOWN，不回退读取原事实。

| 来源 | 搜索中允许的用途 | 运行前要求 |
|---|---|---|
| OBSERVED | 真实快照上的 TRUE 或 FALSE，附依赖版本与有效期 | 重新检查时效、作用域和相关变化 |
| PREDICTED | 按技能效果推导后继条件，可用于构造后缀 | 必须由产生步骤的真实 post 和当前事实证实 |
| NEED_EVIDENCE | 具有观测路径的未知量，允许形成带验证点的假设 | 得到有效观测才可进入依赖它的物理步骤 |
| UNKNOWN | 无信息、冲突、过期或预测失效 | 不能当作 TRUE 或 FALSE，无法补证则报告缺项 |

在副本中先按操作语义失效，再一次性应用技能声明的全部正负效果。正文字令对应原子为真，负文字令其为假，覆盖相反的旧结论。绝不把缺记录解释成假。复用 M2 的逻辑运算与比较语义，新增只读预测求值入口，返回带来源的预测解释，禁止生成真实 Evidence、时间戳、租约或 WorldSnapshot 的新发布版本。

| 技能 | 失效和覆盖规则 |
|---|---|
| LocateObject | 仅预计在成功分支获得 Located。观测可能改变位置、身份与支撑解释，标记相关推导待复核。不得推断质量、可抓性、具体位置或源面一定有利 |
| PickUp | 让旧 pose、toolPose、占用、接合、位置、支撑与稳定推导失效。应用 Holding、非原面支撑、非 CarryFree。抽象记录“需原链释放”，不创建 CarryView |
| PlaceObject | 让搬运位置、原支撑和持物相关推导失效。应用目标区域、目标支撑、Stable、非 Holding、CarryFree 五项，消除抽象持物需求。不能把目标中心当成测量位姿 |

区域支撑和表面支撑在预测读写时用已校验的映射统一事实键，效果匹配仍保留原类型。后续步骤若破坏已满足的子目标，将其重新放入未满足集合。完整目标的预测评估只用于比较候选。真实任务成功走 §6.4 的独立路径。

### 4.3 目标展开与变量统一

1. 在一致视图上求整个 Goal。真实目标已成立且符合安全结束条件时返回空计划。真实目标 UNKNOWN 且有只读途径时，先处理可能免除实体搬运的证据需求。若某个合取项已确定为假，也要检查其余未知项是否影响当前动作。
2. 保留原目标树用于最终验证。搜索时按三值逻辑把否定下推，双重否定消去，all 与 any 按德摩根律转换。数值比较的否定保留表达式，缺值仍未知。all 逐项满足并在应用效果后重检，any 分别搜索可行子树。不得提前展开成指数规模的析取范式。
3. 为每个未满足文字查询 byEffect。包含负极性和类型信息。按技能 ID、版本和变量顺序稳定枚举。只读守卫没有生产者时，真则跳过，假则剪枝，未知则查补证路径。
4. 局部变量按技能调用重命名。将效果位置上的变量与目标实体逐项统一，检查类型、常量、重复变量一致性和授权。未绑定参数仅从当前活动身体、指定物体、允许源面和目标区域的交集中枚举，排序后逐个检查。不创建新实体，不猜测物体在哪个表面。
5. 先对候选检查结构可行性，再回溯满足全部 pre。hold 和策略适用条件作为进入与执行期间必须验证的守卫。缺 Ready、工具健康或权限时，不用重复搬运来尝试修复。先满足前置条件，再复查它们能否同时成立。
6. 追加技能时应用全部效果，按最新副本重新求父目标和上层未满足项。若已有步骤同时满足多个子项，只追加一次。完整候选不得遗留抽象持物义务。任务不允许以孤立的抓取结束。

**统一示例**　Stable(box,delivery) 查找正极性的 Stable(Object,Zone)，得到 PlaceObject 的 o 和 z。r 来自活动身体。其前提 Holding(r,box) 引出 PickUp，缺少的 s 从允许的 Surface 中取已证实的 source。将上层放置目标 delivery 作为 PickUp.destination 传递，供 M3 检查释放路径。Located(box) 不成立时再查询 LocateObject。回溯返回的顺序自然形成定位、抓取、放置。若 Holding 和同任务持物凭证均成立，抓取子树为空。

### 4.4 搜索过程与终止

实现建议使用显式搜索栈。栈帧保留未满足项、父目标、下一个候选、变量表、预测覆盖、步骤前缀、假设与成本。以下为求解语义，实际执行在分片边界保存游标。

```text
solve(goal, frame, budget)
    evaluate actual goal and outstanding risk
    if safe and proven then return SATISFIED
    enqueue root obligation with empty prefix
    while frontier has work
        yield to controls at slice boundary
        restore one branch and recheck all pending obligations
        if complete
            validate whole predicted goal and save candidate if valid
            continue
        choose a pending literal or logical alternative
        for each next typed producer or observation branch
            charge budget before expansion
            reject cycles, contradictions and proven structural failures
            if observation only
                record demand and continuation without assuming its outcome
                continue
            push unmet prerequisites before the producer continuation
            on return recheck guards, probe when grounded, apply all effects
            enqueue remaining obligations with updated prediction
    if incomplete then return SEARCH_LIMIT with limiting layer
    choose a feasible prefix or report evidence, wait or failure
```

- **循环检测**　当前路径键由目标子树、极性、类型化实参、有效预测文字、失效集合、未解决假设、持物义务和剩余目标构成。忽略临时 ID、日志序号和计划长度。等价键再次入栈剪枝并记录回路。若所有分支均被完整排除且只有循环，返回 NO_PLAN，细因 CYCLIC_DEPENDENCY。
- **支配剪枝**　同一轮内，相同逻辑状态及依赖下，已保留前缀成本不高、剩余预算不少、约束不更强时可剪掉劣项。不能合并不同工具连续性、证据来源或未决义务。新一轮不得复用过期的失败缓存。
- **确定性**　优先处理确定矛盾、能免除物理动作的观测、其余未满足文字。等价文字使用结构键和路径排序。枚举顺序不等于最终选择顺序。提前结束前必须证明没有更优分支。首版可穷尽有限分支。相同输入不能受哈希迭代顺序或墙钟快慢影响。
- **不可解的解释**　对每个候选保留首次决定性原因、相关依赖、缺项或限制值。一个分支缺证不能抹掉另一分支的可行计划。确定无解和搜索截断必须严格区分。

## 5. 从候选计划到实际步骤

### 5.1 当前步骤与未来步骤

M3 的 probe 会检查真实 pre、hold、CarryView、资源和几何条件。直接拿空手快照探测未来放置会产生 CARRY_REQUIRED。M5 依下表区分可判定范围。

| 情形 | 探测方法 | 后续处理 |
|---|---|---|
| 当前步骤的实际参数与前提已就绪 | 在原始 PlanningFrame 上构造 StepRequest，调用 StrategyResolver::probe | SELECTED 才能送执行层绑定。报告中的实例仅供诊断 |
| 尚需真实定位的抓取 | 查技能版本、策略角色、能力契约与已有确定限制。可用真实 probe 的逐项原因辅助诊断 | 缺位姿、几何变换或可观测属性时记录待证项。禁止补造坐标 |
| 依赖未来抓取的放置 | 用抓取的 release_strategy、成对约束、目标和释放见证做条件评估 | 记录原工具连续性要求。成功抓取后必须用真实 HELD 再 probe 和 bind |
| 当前任务已有 HELD | 查上下文归属、对象、原句柄、TCP、标定、保留资源以及最新 Holding | 只允许原链放置或受控处置。不得插入独立定位或发起另一次抓取 |
| 其他任务持有、无上下文却显示 Holding、处于 PENDING / RELEASING / UNCERTAIN | 普通计划不能继承此状态 | 异主请求 TASK_BUSY。已有任务报告风险并请求执行层复核，禁止伪造空闲 |

未来步骤的结构检查仅剪除已证明的硬失败。把当前状态下的 PRECONDITION_FAILED、CARRY_REQUIRED 和资源忙简单转成永久无解，会错误排除正常抓放路径。相反，缺少定位能力、全部运动链无同工具释放、已知超载等确定失败应在接触前报告。NEED_OBSERVATION 只对确有观测来源的未知成立。SEARCH_LIMIT 不允许降级为“当前最佳”。

**决策顺序**　先处理风险与真实目标，再处理会影响是否值得搬运的未知证据。若 LocateObject 正好覆盖需求，优先执行这一已规划的只读步骤，避免再次采集相同帧。其余需求用 OBSERVE 暂停并保存搜索游标。没有上述阻断项时，依次选择可执行方案、可补证分支、可等待分支。只有全部候选都被排除后才汇总失败。若多个策略均失败，保留 M3 报告的主因及全部候选明细，不用最后一个失败覆盖前面的解释。

### 5.2 成本、方法与稳定排序

- 计划估价按实际需要执行的技能各计一次对应策略 cost。已完成前缀不计入剩余成本。技能已经满足则成本为零。释放见证不单独收费，真正计划了 PlaceObject 时才计放置成本。检查整数累加溢出。
- 当前步骤使用 M3 排名第一的合格方法。配套放置采用这一方法支持的释放策略成本。未来未决步骤使用满足已知约束的最低估价并标成条件成本，不承诺最终方法。当前可执行的完整方案优先于仍需猜测的方案。必要的防重复搬运补证先行，不以成本跳过。
- 同一可行等级内按总成本升序，再按技能 ID、版本、规范化实参和方法 ID 序列进行字典序比较。实例决胜沿用 M3 的有序角色键。任务不向执行层指定方法。若实际重新绑定改变估价或方法，但仍满足后缀的角色和释放义务，只更新执行记录和剩余估价。
- 例如身体 C 搬运 box，未定位时 VisualLocate 成本 1，JawPick 与 JawPlace 各 10，合计 21。吸盘路径为 1 + 15 + 15 = 31。已定位时两者为 20 和 30。选夹爪的前提是两条路径均合格。M3 抓取报告仍只计本步 10 或 15。

### 5.3 观测与资源等待

| 证据需求 | 合法途径与结束条件 |
|---|---|
| Located 是待达成的目标或必要前提 | 计划中生成 LocateObject，执行本轮 capture、observe、坐标转换和提交验证。已有新鲜位姿则跳过 |
| 可能已交付，仅 Stable 或支撑证据不足 | 通过 StepPort.observe 请求获准的场景采样，核对目标区、支撑、全部工具、占用和跟踪。双帧达标后可直接结案 |
| 缺质量、宽度、适用性等属性 | 使用世界配置登记的权威通道与覆盖范围。观测请求显式列出所需字段，不能把定位成功等同于属性已经补齐 |
| Ready、服务健康、标定或动态变换缺失 | 等待对应权威来源或返回缺项。禁止用视觉猜测控制器状态，禁止靠延长 TTL 解锁 |
| 持物中缺少关键监控 | 优先交 M4 处置。仅 M4 可在已登记的运动影响窗口内等待 Holding 重建 |
| 候选资源暂时忙 | 有其他完整合格方案可立即使用时优先选它。否则由等待所有者订阅相关变化，在首次冲突截止前重新探测 |

StepPort.observe 是新增的执行层内部只读路径。沿用观测角色解析、授权、必要租约、门决策、独立命令关联和来源封帧。请求返回采样状态、事实版本及缺项，不能声明业务谓词为真。无可用通道时直接返回 MISSING_EVIDENCE。补证期间绝不发运动或工具命令。

每项需求以任务、对象、证据集合和当前物理影响边界标识。首次采集后最多追加两轮，重复通知、步骤改名和重新规划不能重置额度。定位和辅助采样若覆盖相同需求则共享计数与已有证据。已有验证窗口不得因上层等待而延长。执行默认来源上限为 600 ms，刷新周期 250 ms，Stable 需要间隔 200 至 400 ms 的两帧，位移不超过 0.005 m。重复、同毫秒、过期或跨影响边界的帧不能凑数。

资源等待以任务和未完成的资源需求为键，首次冲突时记录 min(任务截止，当前技能截止若存在，now + 2000 ms)。没有步骤时由 TaskManager 等待；M4 已接受步骤时由 M4 等待，任务只镜像进度。交接时传原绝对截止。不能叠加两个等待窗口，不能占着部分新增项等待，不能释放原持物租约。

### 5.4 发布与执行交接

1. 发布 Plan 前再看真实目标、相关版本与风险。若已满足则丢弃候选并按空计划结案。若只有后缀依赖未决，标明第一个验证点。只允许提交当前已具备真实入口条件的首步。
2. TaskManager 分配会话内唯一 plan_id 和任务内单调递增 step_id。计划内序号不能作为全局步骤标识。StepRequest 填入请求 ID、task_id、step_id、skill、version、精确参数、必要的 destination 和原任务 deadline。执行 Request 另带 trace 和受信授权引用。
3. 实际派发前由 M4 重新 bind、原子申请、复查和最终授权。任务侧不复用探测结果作命令。提交响应丢失时先按原 task_id、step_id 查询，只可重传完全相同的规范化请求，不能用新 ID 试探。
4. 同一时刻最多存在一个未结步骤。步骤成功要保留 proof、实际策略、物理影响、资源及持物摘要。再取最新视图复查真实完整目标，若尚未完成，验证下一步入口与原假设。计划游标不能单凭收到任意成功回执递增。
5. 已完成步骤被新计划引用时仅保留历史关联。重规划后只有新提交的步骤分配新 step_id。与旧计划关联的重复、乱序和迟到事件不能推进新游标。涉及未知影响的事件仍交 M4 处置。

## 6. 重规划、取消与结案

### 6.1 什么变化需要重规划

每个计划保存 Goal、下一步守卫及剩余步骤假设的依赖。记录相关事实键和有效期、目录修订、身体代次、能力结构与健康、标定、授权、持物上下文和资源需求。变化事件负责唤醒，执行决定依据重新读取的权威视图。全局 revision 增长只触发相关性判断。

| 事件 | 处理 | 消耗重规划次数 |
|---|---|---|
| 无关事实刷新、相同语义的新证据、有效原租约续期 | 更新检查记录和下次唤醒时间，重新核对需要时效的条件 | 否 |
| 预定定位或补证取得预期结果 | 兑现假设，继续原有搜索或推进验证点 | 否 |
| 完整目标提前成立 | 确认无风险后提前完成，退役后缀 | 否 |
| 后续某步效果已真实成立且没有待履行的持物或资源义务 | 复验余下前提后跳过相应步骤，记录 SKIPPED | 否 |
| 首次派发前夹爪下线，M4 可在同一技能内改选完整吸盘链 | 记录重新绑定和实际方法，验证后缀仍可兑现 | 否 |
| 资源临时繁忙、已承诺的观测尚在等待 | 进入 WAITING，不进行高频搜索 | 否 |
| 观测推翻原源面、目标关系或其他关键假设，旧技能或参数不再可用 | 确认旧步已安全结束，从真实目标重算未执行部分 | 是 |
| 目录变更、有效限制变化导致原计划失效且仍有安全替代入口 | 重新编译受影响目标与目录引用，再从根搜索 | 是 |
| epoch 改变、权限撤销、停止锁存、未确认动作、持物链丢失 | 禁止普通重规划。按风险拒绝、失败或停止并受阻 | 否 |

**边界示例**　规划前源面 s1 已证实，允许范围还包含 s2。首次提交前新观测证明物体转移到 s2，s1 支撑为假。旧绑定参数已失效，重新统一 s 并生成新计划。若 s2 不在允许范围内，不能扩大授权。当前默认工作台只有 source 获准作为源面，此示例使用单独扩展的登记夹具。

### 6.2 重规划事务

1. 锁住原计划的普通提交入口，按 task_id、plan_id、step_id、attempt 核对事件，合并同一变化批次。保留原始失败链与触发依赖。任何在途命令先交 M4 确认影响和停止状态。
2. 刷新执行视图。已受阻、正在处置、PENDING、RELEASING、UNCERTAIN、令牌未决或原链不可信时不得启动普通搜索。有效 HELD 只能延续同一任务的原链放置，无法放置时转 BLOCKED。
3. 检查取消、截止和权限，先用最新真实证据求完整目标。提前完成无需占用重规划次数。原步骤仍可安全继续时按 §6.1 处理。不得借重规划清理别人的资源或改写终态步骤。
4. 确需重算时，将旧后缀标为 RETIRED，保留已执行前缀及证据引用。检查并原子扣减任务剩余重规划次数，分配新 plan_id 并关联 parent_plan_id。若已无额度，报告 SEARCH_LIMIT，含原始触发原因。存在持续风险时优先落实受阻处置。
5. 从当前快照重新求解完整目标。上一轮的预测、临时变量、候选句柄和缓存可行性全部丢弃。保留任务授权上限、截止、已发生影响、观测与操作预算、真实持物和隔离。搜索结果发布前再次验证，不可用旧计划兜底派发。

| 预算 | 归属与防重复规则 |
|---|---|
| 求解与重规划 | TaskManager 维护。初始搜索加最多 2 次重算。搜索过程中的同批变化只记一次。已耗节点随搜索报告归档 |
| 观测 | M4 负责实际采集并向任务账本记账。每项需求最多首次加 2 轮。周期健康刷新和命令重复查询不抵作新证据 |
| 物理尝试 | 按任务、对象、逻辑技能义务和阶段语义记录。跨 plan_id、step_id、策略和工具保留。例行的预张开与最终释放是不同阶段，夹持和吸附实现的接合属于同一义务 |
| 等待与时间 | 首次绝对截止逐层取最小值。已有逻辑步骤在重试或换计划时不得重置技能时钟。M4 必须接受更早的剩余时限，独立停止确认窗口仍按 1000 ms 处理 |

只有 M4 确认无未决影响、静止、无持物、入口条件重新成立且允许尝试，才可对同一操作额外尝试一次。已执行前缀禁止自动重放。M4 需要在每次实际尝试前从共同账本取得许可，现有单步 m_retries 归零不能清除任务历史。M5 不把 NEED_REPLAN 提示视为安全证明。没有可安全恢复的中间入口则明确失败或受阻。

### 6.3 取消、停止和受阻

| 时点 | 控制动作 | 结论 |
|---|---|---|
| 接收后、搜索中、纯等待且无活动步骤 | 锁存取消，撤销待提交工作和订阅，检查执行视图 | 无持物、无在途、无未决风险才 CANCELED |
| M4 已接收步骤 | 调用 cancel 并等 M4 结果。若已跨过结束边界，重新读取步骤与持物状态 | 不能用取消回执推断已停 |
| 抓取已成功，尚未提交放置 | 调用新增 stopTask，按当前任务和真实持物链请求 M4 停止与复核 | 保留 HELD 或 UNCERTAIN，禁止自行松开、换体或改用其他工具 |
| 停止确认超时、物理影响未决或任务到期仍持物 | 锁存禁止普通任务，记录缺失确认、保留原因和隔离明细 | BLOCKED，原截止不能中断处置 |
| 受权复核确认已停、已脱离且空闲，或完成明确接管 | 核对 case_id、stop_id、scope、授权和新鲜证据。由 M4 核销资源并通知任务层 | 取消引起的受阻转 CANCELED，其他转 FAILED。外部接管的资源仍隔离 |

M4 的 cancel 只覆盖活动步骤。stopTask 须在无活动步骤时也校验任务归属，并产生任务级处置事件。抓取的 SUCCEEDED 记录保持不变，受阻记在任务上。授权复位独立于任务复核，复位不恢复已取消的计划。关机先拒绝新任务，随后按相同协议处置。重启只接受新会话证据。

### 6.4 终态判定与错误

按下列顺序在同一串行提交点判定。判断后到写入结果前若有更高优先级控制事件，先处理控制事件并重新判定。

1. **风险优先**　核对当前作用域、无在途动作、相关端点已静止、未决影响清零、持物已清、无待处理的隔离与停止。仍处于正常受监管 HELD 且可继续放置时，只能继续原链。需要停止的风险交 M4，未能安全结束时 BLOCKED。
2. **控制优先**　取消已生效则不得提交成功。普通任务在 now ≥ deadline、撤权或硬故障后不得继续。终态成功提交后到达的取消只能读取原结论。
3. **真实目标**　在当下 WorldSnapshot 上以完整 GoalBindings 调用 evaluate，保留所有子句、真值、原因、证据来源代次、采样时间、版本、有效期和世界修订。发生物理影响后，相关证据必须越过对应影响的完成边界，禁止使用失效前或已被覆盖的窗口。未受影响的静态条件按配置版本验证。
4. **成功路径**　目标 TRUE 且风险清零、无未归还的本任务资源，才能写 SUCCEEDED。区分初始已满足、逐步验证完成和独立复核后目标已满足。若动作回执报错但目标实际成立，必须有独立静止与动作后新证据，保留失败的步骤和错误链。不能把超时尝试改写成成功，不能从 BLOCKED 自动转成功。
5. **尚未完成**　FALSE 且有剩余合法步骤则继续；UNKNOWN 按缺项补证；计划不再成立按重规划事务处理。游标耗尽本身不构成成功。无合法路径且风险已清时 FAILED。

| 对外主因 | 必须附带的诊断 |
|---|---|
| INVALID_ARGUMENT、TARGET_NOT_FOUND、AMBIGUOUS_TARGET、PERMISSION_DENIED | 输入路径、实体类型、缺失权限范围，无敏感凭据 |
| NO_CAPABILITY、NO_COMPATIBLE_BINDING、OUT_OF_RANGE、UNREACHABLE | 失败角色、候选、有效限制与输入。UNSUITABLE 作为 NO_COMPATIBLE_BINDING 的细因 |
| NO_PLAN | 未满足文字、冲突条件、缺少效果生产者或循环路径 |
| MISSING_EVIDENCE、RESOURCE_BUSY | 缺失事实、可用来源、观测次数或冲突资源、首次等待时间和原截止 |
| SEARCH_LIMIT | 所属层、预算名、已用量、上限、未展开分支。不得报告为物理不可行 |
| DEADLINE_EXCEEDED、CANCEL_REQUESTED、HOLD_LOST、DEVICE_LOST、OUTCOME_UNKNOWN | 活动步骤、原始影响、确认状态、停止目标、风险与处置建议 |

错误沿用 Error 并附 module、关联 ID、details、impact 和 recovery_hint。根因与处置错误分别保留，例如先 DEVICE_LOST 后 STOP_UNCONFIRMED。整体影响按未决 UNKNOWN、PARTIAL、APPLIED、NONE 的顺序合并，独立记录风险是否已解除。历史执行过的动作不会因计划退役而消失。

## 7. 场景、诊断与回放

### 7.1 身体 C 的三条路径

相同请求使用 §2.1 的 box 和 delivery，范围保持不变。下面的计划、费用和结果为设计预期。时间与命令记录以 M5 实测为准。

| 时点 | 实际证据与控制状态 | 计划决定 |
|---|---|---|
| 接收 | 身体已就绪，空手，source 支撑为真，delivery_pad 支撑为假，精确位姿未知 | 完整交付目标为假。从放置效果回溯，得到定位、抓取和放置。仅定位可立即提交 |
| 定位完成 | 本轮确认 box 在源面，质量 0.4 kg，宽度 0.08 m，可夹可吸 | 重新 probe 抓取。JawPick 成本 10，有同工具 JawPlace 见证。提交 PickUp，不绑定后续步骤 |
| 抓取完成 | 抬升后两帧证明 Holding，已离开 source，原臂和夹爪保留 | 目标仍未满足。实际 CarryView 为 HELD，以同任务和新步骤 ID 提交 PlaceObject |
| 经过目标上方 | At 可能已经为真，工具仍接合，目标支撑不成立 | 保持 RUNNING，禁止提前成功 |
| 撤离与验证完成 | 动作后稳定双帧、支撑、脱离、空闲均成立，资源已归还 | 独立求值全部五项，冻结成功证据及实际方法 |

**分支一，目标提前达成**　初始目标未知，定位发现物体实际在目标区且已脱离，只有一帧。以同一场景流补采第二帧。若稳定证据满足，任务从等待直接成功，抓取与放置启动数均为零。若观察到相反证据，则按最新状态重新求解，不能沿用旧源面假设。

**分支二，工具状态变化**　第一次普通派发前夹爪下线，若 M4 能在同一抓取步骤重绑吸盘并保留可行释放链，继续原计划，记录实际方法变化。若抬升后夹爪失联，先受控停止，保留隔离并进入 BLOCKED。后续吸盘操作、重新抓取和新计划提交次数都为零。

### 7.2 Inspector 与事件契约

建议新增 TaskInspector，沿用仓库根目录作为工作目录。无参数运行跨身体矩阵。单任务模式由装配层选择身体和初态，任务内容不包含硬件信息。下列命令为拟交付入口。

```powershell
.\build-v008\TaskInspector.exe
.\build-v008\TaskInspector.exe C configs/task-deliver.json --key demo-1
.\build-v008\TaskInspector.exe D configs/task-locate.json --key demo-2
.\build-v008\TaskInspector.exe --scenario configs/task-replan.json
ctest --test-dir build-v008 -R '^(P[0-9]+|planning_acceptance)$' --output-on-failure
```

故障脚本是测试适配器输入，不能嵌入 TaskRequest。以下示例使用扩展夹具，在初次计划发布后、首步提交前，将物体移到另一个允许源面。该夹具应在世界、观测来源和绑定覆盖中同时登记 alternate，并让测试主体拥有相应权限。

```json
{
  "schema_version": 1,
  "scenario_id": "source-changed",
  "body": "robot_c",
  "fixture": "two_sources",
  "request_file": "configs/task-two-sources.json",
  "idempotency_key": "source-change-1",
  "events": [
    {
      "on": "PLAN_PUBLISHED",
      "occurrence": 1,
      "kind": "move_object_and_resample",
      "surface": "alternate"
    }
  ]
}
```

task-two-sources.json 沿用交付请求，仅将 source_surfaces 扩展为 source、alternate。初始位姿已知。适配器在下一调度边界改变虚拟场景并提交新观测，旧 source 支撑为假，新 alternate 为真。预期第二版计划保留同一 task_id，更新抓取参数，第一次计划无物理启动。脚本不能直接写逻辑谓词、指定正确答案或注入设备命令。触发器未命中、重复命中或缺少夹具声明均使验收失败。

| 事件组 | 关键载荷 |
|---|---|
| TASK_RECEIVED、TASK_STATE、TASK_TERMINAL | 请求摘要、目标种类、任务状态、截止、预算、错误与证据引用 |
| GOAL_EVALUATED、EVIDENCE_NEEDED、WAIT_STARTED、WAIT_ENDED | 各子项真值与路径、真实世界版本、缺项、采样和等待边界 |
| SEARCH_STARTED、BRANCH_PRUNED、PLAN_PUBLISHED | 快照标记、效果匹配、类型绑定、候选估价、决胜键、待证假设和可执行前缀 |
| STEP_SUBMITTED、STEP_VERIFIED、SKIPPED | 计划与步骤标识、实际方法、M4 记录引用、前缀长度和复查依据 |
| PLAN_INVALIDATED、REPLAN_STARTED、PLAN_RETIRED | 触发变化、旧新计划关系、继承资源、剩余预算和退役后缀 |
| CANCEL_REQUESTED、STOP、BLOCKED、REVIEW | 首个根因、在途影响、未决目标、隔离和复核结果 |

JSONL 使用 session_id、epoch、seq、time_ms、trace_id、task_id、plan_id、step_id、attempt_id、command_id、event_type、payload。无关 ID 用 null。由共享事件出口分配全局序号，保留 M4 原始序号用于交叉定位。区分真实事实、预测效果和假设，敏感授权只保留不可复用的版本引用。

同一输入在两个新会话重放，固定配置、初态、事件顺序、虚拟时钟和种子。归一化新会话 ID 及其引用，逐项比较计划及父关系、候选顺序、控制决定、错误链、事实修订、实际启动次数和结余。禁止删除时间边界、实例代次或重规划原因来规避差异。

### 7.3 可机器检查的不变量

- 每个已接受的幂等键只生成一个 task_id。终态最多提交一次。每个终态之后，属于该任务的普通启动数为零。
- 每个 STEP_SUBMITTED 都能定位到当前计划、唯一逻辑义务和实际入口证据。退役后缀、假设对象、重复查询触发的普通启动数为零。
- 每个实际命令沿 M4 记录可回溯到匹配的步骤、有效租约、授权决策和端点。持物移交无所有权空隙，受阻隔离资源不得再授予。
- 每次成功都能重建完整目标的真实解释。空计划没有步骤和命令。只读补证后成功需记录补证历史，不能伪装成初始空计划。
- 每次重算有唯一失效事件和扣费记录。履行预定观测、等待和同一步重新绑定均不产生虚假重规划。预算不得因新 ID 而增长。
- 搜索前后真实世界、资源、持物和端点计数保持不变。测试在冻结输入的条件下比较，排除独立传感事件造成的变化。

## 8. 验收与交付顺序

### 8.1 主矩阵

从 [独立场景数据](RobotMind-scenarios.json) 读取初态属性和断言。每种物体仅替换 object 参数，同列 A–D 共用请求内容、技能和策略文件。每格新建会话，单独检查按目标提交、空手起步和资源清理。主矩阵使用已定位初态，缺位姿另由专项测试覆盖。

| 身体 | bottle | plate | box | heavy |
|---|---|---|---|---|
| A | jaw | UNSUITABLE | jaw | OUT_OF_RANGE |
| B | UNSUITABLE | cup | cup | OUT_OF_RANGE |
| C | jaw | cup | jaw | OUT_OF_RANGE |
| D | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY |

jaw 代表 JawPick 与 JawPlace，cup 代表 VacuumPick 与 VacuumPlace。7 格应以真实完整目标成功，其中夹爪 4 格、吸盘 3 格。9 格应明确失败且零运动、零工具动作，允许必要只读采证。无故障基准共 42 次 arm.move、8 次 jaw.open、4 次 jaw.close、3 次 vacuum.on、3 次 vacuum.off。按端点实际接受的操作计数。每格结束时无本任务残余租约和隔离。

### 8.2 专项测试

以下 P01–P36 为本版新增测试。括号内 T 编号表明与总体架构专项的交集。复杂逻辑分支和循环用只读目录替身构造，不放宽生产目录校验。涉及物理执行的成功、停止和持物场景必须运行真实仿真链。

| 编号 | 输入或触发 | 最少断言 |
|---|---|---|
| P01 | 合法交付请求与定位请求 | 编译为五项合取和单项定位。作用域自动补齐，任务参数与各步参数准确分离 |
| P02 | 未定义字段、驱动指令、重复键、非法单位或超深表达式（T24） | 拒绝并报告字段路径，无设备调用、无半发布配置 |
| P03 | 未登记物体、歧义候选、类型不符、越权区域 | 分别解释目标和权限错误，不自动选择第一项或扩大范围 |
| P04 | 同键同内容乱序 JSON、执行中重发与终态重发（T21） | 返回原任务 ID，截止、搜索与实际启动数不变 |
| P05 | 同键异目标、异截止、跨主体访问、容量耗尽 | 冲突或拒绝，原结果不泄露、不覆盖，已有键仍可查询 |
| P06 | 两个并发到达的不同请求，分别在等待和受阻时提交新任务 | 仅一项占槽，另一项 TASK_BUSY。取消回执不能提前释放执行槽 |
| P07 | D 仅定位且初始无位姿（T02） | 只产生 LocateObject，真实 Located 为真，运动和工具调用为零 |
| P08 | 初态五项均真、无持物、无未决动作（T11） | SATISFIED、空计划、零命令。结果关联原始有效证据 |
| P09 | 初始位姿已知、源面已证实 | 跳过定位，按索引生成抓取与放置。检查 s、z 和 destination 的传递 |
| P10 | C 搬运 box，初始缺位姿 | 生成带观测验证点的三步方案，观测后夹爪胜出，真实完成。预定补证不扣重规划 |
| P11 | 已在目标区仅缺第二帧，随后稳定（T10） | 只读补证后成功，不能重复搬运。补不到第二帧时不能成功 |
| P12 | At 为真，仍持有或没有目标面支撑（T22） | 目标不成立，不能将单项位置或步骤成功当成任务成功 |
| P13 | 同任务真实抓取成功，清除未执行计划后求解（T12） | 仅生成放置，原臂、工具、TCP 和租约连续，零附加抓取 |
| P14 | 构造持物事实与凭证缺失、异主、过期、代次不符 | 不伪造 CarryView，不普通放置或重新抓取，按风险拒绝或受阻 |
| P15 | 在预测分支应用抓取正负效果并回溯（T08） | 真实快照、资源、命令计数和兄弟分支不变。预测 Holding 不能结案 |
| P16 | SupportedBy 的 Zone 与 Surface、重复变量、空参数域 | 按类型查索引，事实键正确映射，冲突统一失败，不越权枚举 |
| P17 | all、any、双重否定、数值守卫及 not UNKNOWN | 三值正确，保留完整附加条件。一个分支缺证时可选另一个合法分支 |
| P18 | 一个动作满足多个子项，后续动作破坏早先条件 | 生产者不重复，整树重检会重新打开被破坏的义务 |
| P19 | 自环、双技能循环、存在另一个无环生产者（T13） | 同状态循环剪枝，有替代时仍成功，无替代时给出回路 |
| P20 | 深度、节点恰达边界及超出，M3 角色搜索截断（T13） | 边界完整搜索可用，超限返回分层 SEARCH_LIMIT，不发布部分物理计划 |
| P21 | 等价方案、插入顺序反转、抓取与释放成本不同 | 总成本无重复，决胜稳定，执行仍按 M3 当步排名 |
| P22 | 空手时规划未来放置、删除配套释放能力（T04） | 正常见证可保留条件后缀。缺释放能力时抓取前拒绝 |
| P23 | 观测恰到期、缺属性、冲突或无获准来源（T06、T07） | 不沿用旧值。无来源报告 MISSING_EVIDENCE，同一需求最多追加两轮 |
| P24 | 异主占用臂，分别在原截止前释放及持续占用（T14） | 前者复验后继续，后者在 2000 ms 返回 RESOURCE_BUSY，无部分锁和双重等待 |
| P25 | 首次发令前 C 的夹爪离线（T15） | 同一步重绑吸盘，旧夹爪零启动，重规划次数不变 |
| P26 | 抬升后失联或持物监控丢失（T16、T20） | 停止、隔离、BLOCKED，保留根因，无新普通计划、换工具或松开动作 |
| P27 | 初版计划发布后源面变化，另测同批多条变化 | 原后缀退役，重算一次，父计划关联正确，旧参数零启动 |
| P28 | 无关事实变化、同义刷新、原租约续期及正常 post 达成 | 不触发重规划风暴，变化后仍检查时效 |
| P29 | 同一任务连续三次实质失效 | 前两次各生成新计划，第三次 SEARCH_LIMIT。截止和已耗预算不变，有风险先处置 |
| P30 | 已发生物理前缀后失败，更换策略或步骤 ID 再尝试（T09） | 拒绝隐式重播。明确无影响且允许时最多一次额外尝试，空抓不进入正常放置 |
| P31 | 规划中、等待中、在途和持物步间取消（T18） | 分别撤销未提交工作、终止等待、确认停止、进入受阻。持物时禁止换体 |
| P32 | 截止、成功回执与取消同刻，迟到旧计划事件（T17） | 控制优先，旧结果不推进游标，不重复派发，处置可以越过任务截止 |
| P33 | 步骤报错但新观测满足目标，另测缺少停止确认 | 有独立安全证明且未受阻时可按目标结案并保留原错。缺确认时不得成功 |
| P34 | 受阻后未授权复核、接管、复位、关机与跨会话旧事件（T19） | 原因决定 CANCELED 或 FAILED，接管隔离不误释放，旧任务不续跑 |
| P35 | 正常、补证、重规划和失联场景各回放两轮（T23） | 归一化后的计划、证据、错误、实际方法、时间边界和命令计数一致 |
| P36 | 模块依赖和事件链检查 | 规划器不读真值或答案，不写世界、不派发。逐项断言 §7.3 的不变量 |

### 8.3 实施顺序与产物

| 顺序 | 建议位置 | 可独立验收的成果 |
|---|---|---|
| 1 | include/robotmind/domain/task.h、ports/task.h、src/adapters/json/task.cpp | TaskRequest、GoalCompiler、TaskView、规范化、授权边界和配置校验 |
| 2 | include/robotmind/planning、src/planning | 效果统一、预测副本、回溯栈、搜索预算、候选解释和稳定排序 |
| 3 | src/execution、include/robotmind/execution | 调度边界、执行风险视图、只读补证、跨计划预算和步间停止通知。保留 E01–E32 |
| 4 | include/robotmind/runtime、src/runtime | TaskManager、幂等表、状态机、重规划事务与终态证据 |
| 5 | examples/task_inspector、configs | TaskInspector、规划配置、定位和交付请求、双源面与故障脚本 |
| 6 | tests/PlanningTests.cpp、tests/planningAcceptance.cmake、CMakeLists.txt、README.md | P01–P36、任务矩阵、双构建回放、依赖检查和运行说明 |

**交付门槛**　Debug 与 Release 均构建成功，保留 M4 的 100 项基线。按 36 项专项和 1 项 planning_acceptance 注册时，每种配置预期 137 项。构建目录保留 planning-matrix.jsonl、planning-faults.jsonl、planning-build.log、planning-ctest.log。验收记录应列明每格任务终态、实际方法、步骤和命令数、重算次数、证据、资源结余及跨构建差异。任何无证明成功、未解释的物理重放、越权派发或未披露的资源残留都阻断交付。本文是设计基线，实测数据在实现后另行归档。
