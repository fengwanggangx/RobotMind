# RobotMind V0.0.4｜CapabilityResolver 与能力选择机制

**详细设计评审稿 · 面向 C++20 · 单进程虚拟身体 · 尚未实现**

[总体架构 §8](RobotMind-V1.0.md) · [能力模型](RobotMind-V0.0.2.md) · [注册中心](RobotMind-V0.0.3.md) · [现有运行入口](../include/robotmind/capability/runtime.h) · [标准契约](../src/capability/catalog.cpp)

**目标**　给定一个有明确语义的能力需求、一组具体参数和必要约束，从当前身体的所有兼容实现中选出一个可解释、可复核的实例。相同输入与相同评估视图必须得到相同结果。无合格实例时返回可供上层决策的原因。

**验收主线**　身体 C 的夹爪可用时，目标开度 0.06 m、所需载荷 0.8 kg 的 jaw.close 可以选中。改为 1.3 kg 应被拒绝。夹爪故障后，吸盘即使可用也不能入选 jaw.close。另用两个同契约实现验证稳定选择、故障重选和旧提案失效。

[TOC]

## 1. 设计边界与核心决策

### 1.1 两层选择

| 层次 | 输入与职责 | 产物 | 本版 |
|---|---|---|---|
| Skill | 描述 PickUp 等行为的意图、对象、前置条件和预期效果 | SkillStep | 只规定交互边界 |
| StrategyResolver | 选择夹持或吸附策略，检查多角色、运动链、标定、世界事实和跨步一致性 | BoundStep | 后续实现，沿用总体架构 §8 |
| CapabilityResolver | 在一个操作契约内匹配实例、检查参数和附加约束、排序与复核 | ResolutionReport、BindingProposal | 本版实现目标 |
| Executor / 资源管理器 | 原子申请资源、复查、派发、观察执行结果和释放 | 执行记录 | 后续实现 |

例如“取水”可以交给搬运技能。抓取策略可提出 jaw.close 或 vacuum.on 两种不同操作。前者需要目标开度，后者需要吸附配置，两者的输出、接触证据和释放动作均不同。只有上层策略知道何时允许换方法。单项解析器不得把两者互相替代，也不能把接触停止解释成已持物。

### 1.2 与已有对象的关系

~~~text
SkillStep → StrategyResolver（未来）
                   │ 一个角色的需求，可枚举全部合格项
                   ▼
          CapabilityResolver ─── SelectionPolicy
                   │
          ResolutionFrame（一次捕获）
            ├─ RegistrySnapshot ── 句柄、索引、实例、状态证据
            └─ AssessmentContext ─ 同一轮 Body / Provider / Service 状态
                   │
          CapabilityInstance.evaluateRequest
                   │
          CandidateReport → ResolutionReport → BindingProposal
~~~

| 对象 | 权威数据与允许的依赖 | 禁止行为 |
|---|---|---|
| CapabilityRegistry | 通过 RegistrySnapshot 提供当前成员、版本、精确定义和反查关系 | 为某个请求改写实例可用性，保存全局赢家 |
| CapabilityInstance | 提供契约、有效限制、资源声明和请求判定 | 持有 Skill、其他候选或部署偏好 |
| Provider | 装配时导出实现，运行时由 Runtime 采集状态 | 参与自身打分、由解析器直接探测或发命令 |
| Device / Body | 通过现有装配绑定和作用域进入评估 | 按设备型号或 JSON 路径编写选择分支 |
| CapabilityRuntime | 串行同步、捕获上下文、检查时钟和重入 | 在每个候选之间重新采样 |
| Skill / 策略适配层 | Skill 只声明语义。适配层构造具体参数、必要限制和角色关联 | Skill 模板写死 provider_id、设备编号、代次或排序权重 |

本版只处理参数已经具体化的单次请求。缺对象宽度时上层先观测，不能填零或省略必填参数进行试探。仅查能力是否存在继续使用 RegistrySnapshot.find。没有执行、资源预留、学习排序、跨身体搜索、能力图推导、自动故障切换或后台线程。

## 2. 基于 V0.0.3 的接口增量

### 2.1 保留的事实来源

| 现有入口 | 具体用法 |
|---|---|
| [RegistrySnapshot](../include/robotmind/capability/registry.h) 的 find(minimum, false) | 按定义索引枚举全部兼容句柄，保留不可用项用于解释。禁止传 true 后把故障误判为缺能力 |
| [索引实现](../src/capability/index.cpp) 的 get(handle)、entries() | 获取实例和证据。仅在 find 返回 NO_CAPABILITY 时扫描同名定义，区分不存在与版本不符 |
| [CapabilityInstance](../src/capability/instance.cpp) 的 evaluateRequest(ctx, minimum, args) | 每个兼容实例调用一次，沿用状态、输入、时效、单位和实例限制判定 |
| [CapabilityDefinition](../include/robotmind/capability/definition.h) | supports 同名、同 major，实际 minor 不低于最小值。validateInput 负责默认值和类型。执行特征来自 getExecutionTraits |
| getLimits、getDeviceRefs、getServiceRefs、getResourceClaims | 读取装配后的有效范围、角色、来源及实际资源。保留强类型键和 Access 模式 |
| [CapabilityRuntime](../src/capability/runtime.cpp) 的 dispatch、refresh | 在一次写入保护内捕获同源快照与上下文，沿用已有的队列、通知和异常隔离 |

### 2.2 为什么需要 ResolutionFrame

现有 snapshot() 是上次提交的视图。单独调用 context() 会重新采样。逐个调用 Runtime.evaluateRequest 也会多次 dispatch，期间可能排空回调写入或推进时钟。两种方式均无法证明整个列表来自同一轮。

新增 Runtime.captureResolutionFrame(now)。沿用单实例 evaluateRequest 的重入保护，在一次 dispatch 内调用一次 refresh(false, false, captured)，在该动作返回前取得同步后的快照和上下文。捕获完成再按现有顺序投递通知。通知中的写请求继续延至下一轮。需要合并 dispatch 返回的通知诊断，禁止在回调中发起实时解析。

- Frame 由 Runtime 构造，外部只读。保存共享的不可变快照和拥有所有权的上下文值，不保留 BodyManager 或 Provider 裸指针。允许多次只读 probe，禁止把不同轮次拼装成 Frame。
- 校验 Ready、scopeOf(ctx) 等于快照作用域、身体状态版本一致、ctx.now 等于请求时刻。快照没有变化时 publishedAt 可以早于 now。禁止用发布时间代替当前时间。
- 同轮任一候选的身份、主状态、规范化原因、依赖版本或有效期与缓存矛盾，整轮返回 RESOLUTION_INCONSISTENT。允许不相关设备变化导致旧评估时间和旧身体状态版本不同。禁止跳过矛盾项继续选第二名。
- probe 本身无副作用。实时入口的同步可能发布正常的注册表变化，单次选择结果不会触发注册表事件。

## 3. 类结构与值对象

下表为拟议接口契约。字段采用逻辑名称，后续实现延续现有成员命名、Result、Error、可选值与强类型 ID 约定。新增类型位于 robotmind 的 capability 模块。

### 3.1 输入模型

| 类型 | 字段、类型与默认值 | 约束 |
|---|---|---|
| CapabilityRequirement | minimum 为 DefinitionKey，args 为 Argument 有序列表，limits 为 LimitDemand 列表，traits 为 TraitDemand | 一次只描述一个操作。保留原始参数列表到重复项检查结束 |
| LimitDemand | key、kind、value、unit | 数值区间传具体有限数值，枚举传单个字符串，权限表达必须允许，三种互斥 |
| TraitDemand | allowedEffects 默认允许全部，requireRepeatable 默认否，allowedCancellation 默认允许全部 | 显式允许集合，不对枚举整数做强弱推断。空集合为请求错误 |
| ResolutionOptions | expectedScope、requiredHandle、preferredHandle、deadlineMs 均可空，excludedHandles 默认为空集合 | 由运行层或策略适配层提供。绝对单调毫秒，截止时刻不含在内 |
| ResolutionRequest | requestId、requirement、options | requestId 非空，仅作追踪。同一 ID 不作为缓存键、授权或幂等凭据 |
| SelectionPolicy | policyId、revision、defaultCost、costByExport | 部署侧只读值。默认内置 stable-v1，revision 为 1，默认成本 0，覆盖表为空 |
| ExportSelector | 完整 DefinitionKey、providerId、exportId | 精确命中，区分大小写。仅用于成本，不参与身份验证。跨代沿用同一逻辑导出的配置 |
| ResolutionFrame | snapshot、context、同步诊断、运行会话标识 | 只读短生命周期，事实时间取 context.now |

**参数与限制分离。** jaw.close 的 target_opening_m 属于输入。rated_payload_kg 在标准定义中没有关联输入参数，因此把它放入 args 会产生未知参数错误。策略应通过 LimitDemand 提交实际所需载荷。若未提供，报告只能声明检查了本次显式请求，不得推断任意物体均可承载。抓取策略必须在具体抓取前提供质量及联合载荷证据。

### 3.2 结果模型

| 类型 | 必备内容 |
|---|---|
| ResolutionStamp | 运行会话、RegistryScope、revision、structureRevision、observedBodyRevision、now、maxAge、策略标识和版本 |
| CandidateIssue | 阶段、稳定原因码、字段或角色、来源键、来源版本、期望值与实际值摘要、原始 Error 或 Reason |
| CandidateReport | 完整句柄、精确定义、实现版本、RequestAssessment、有效限制证据、资源声明、检查明细、阻断原因集合、是否合格、可选 RankKey 与名次 |
| RankKey | preferencePenalty、cost、InstanceKey，按第 6 节依次比较 |
| ResolutionReport | requestId、stamp、决策、同名可用版本清单、所有兼容候选、合格句柄有序列表、可选首选句柄、原因计数及同步诊断 |
| BindingProposal | 不可变的请求副本、策略快照或共享只读引用、stamp、选中句柄、精确定义、规范化输入、资源、绑定角色、限制证据、来源版本与时间上界 |
| ResolutionDecision | 完整 report 和可空 proposal。仅选中时有提案，二者的选中句柄必须相同 |
| RevalidationReport | 原句柄、当前 stamp、Valid / Invalidated、原因、仍有效时的新证据提案。永不返回另一实例 |

检查结果使用 Pass、Fail、Unknown、NotEvaluated。现有 RequestAssessment 的若干布尔值默认是 false，遇到 Stale 会提前返回。不能把未执行的参数或范围检查翻译成失败。保留原始错误以便定位，展示层仅输出允许的摘要，避免写入整帧图像和完整对象数据。

### 3.3 类与依赖方向

| 类 | 持有的状态 | 对外职责 |
|---|---|---|
| CapabilityResolver | 无可变状态 | 基于单一 Frame 做 probe、select、revalidate。可独立测试，无全局单例 |
| CandidateEvaluator | 无状态，内部协作者 | 调用实例判定，检查角色绑定之外的请求约束、限制和策略选项，生成检查明细 |
| CandidateRanker | 无状态，内部协作者 | 从已合格报告和已验证策略生成全序，不访问 Runtime |
| SelectionPolicy | 只读版本和成本映射 | 构造时验证，按精确定义和逻辑导出查成本 |
| CapabilityRuntime | 复用现有串行运行状态，增加只读策略和解析器 | 对应用开放实时入口，负责捕获、策略生命周期和会话隔离 |

Resolver 依赖 RegistrySnapshot 和领域值类型。Runtime 单向调用 Resolver。禁止让注册中心反向引用解析器、策略或 Skill。初版不开放任意比较回调，不增加抽象工厂或全局注册服务。

## 4. 接口与调用契约

### 4.1 应用入口

| 所属类与操作 | 输入 | 返回值与语义 |
|---|---|---|
| SelectionPolicy.create | 标识、版本、默认成本、覆盖项列表 | Result〈SelectionPolicy〉。先查重再建表，失败不安装 |
| CapabilityRuntime 构造 | 现有 BodyManager 引用，新增可选不可变策略 | 兼容现有构造方式。默认策略无需配置文件，运行期不热换 |
| Runtime.captureResolutionFrame | now | Result〈ResolutionFrame〉。建议作为受控只读入口供批量探测 |
| Runtime.probe | request、now | Result〈ResolutionReport〉。同步一次，返回全体候选和推荐顺序，不产生提案 |
| Runtime.resolve | request、now | Result〈ResolutionDecision〉。一次捕获、一次枚举，按首选构造提案 |
| Runtime.revalidate | proposal、now | Result〈RevalidationReport〉。重新捕获并只检验原实例 |
| CapabilityResolver.probe | frame、request、policy | Result〈ResolutionReport〉。纯计算，适合多个角色共用同一视图 |
| CapabilityResolver.select | frame、request、policy | Result〈ResolutionDecision〉。内部复用同一次 probe 的中间结果，拒绝调用方传入任意候选报告 |
| CapabilityResolver.revalidate | frame、proposal、policy | Result〈RevalidationReport〉。供 Runtime 使用，历史重放结果不代表当前有效 |

实时入口均在同一事件循环串行执行。对外保留 V0.0.3 的单实例 evaluateRequest。已有调用方无需迁移。对同一时刻的两次实时调用不承诺同一版本。需要跨角色一致性时先捕获一次 Frame，再逐角色 probe。上层只能在同一 Frame 内组合候选。

### 4.2 返回通道

| 情况 | 返回方式 | 上层动作 |
|---|---|---|
| 请求结构非法、策略非法、时钟回退、重入、运行期关闭、无可读快照、内部一致性错误 | Result 失败，保留原因和原始错误 | 修正请求、等待就绪或恢复运行时。不得继续选择 |
| 请求结构合法但没有候选、参数不符合契约、能力繁忙、限制不满足 | Result 成功，report 给出非选中决策，proposal 为空 | 根据报告补充证据、等待或换策略 |
| 有合格候选 | Result 成功，决策 Selected | probe 给出首选，resolve 同时给出提案 |
| 已有提案因身体、代次、约束或证据变化失效 | 成功返回 Invalidated 及原因，未生成新提案 | 上层决定是否重新解析 |
| 复核时运行时不可读或捕获失败 | Result 失败 | 当前不能证明有效，旧提案禁止使用 |

Ready 空表对应 NoCapability。Empty、Pending、Invalid、Closed 分别报告未激活、装配未完成、注册表失效或已关闭，沿用底层错误并附 mode。不能把这些情况统计成“机器人不具备能力”。通知投递异常但已提交视图仍有效时，保留 RESYNC_REQUIRED 诊断，无需伪造候选失败。

## 5. 选择流水线

### 5.1 请求预检与枚举

1. 校验 requestId、定义名非空、major 大于零、minor 非负。拒绝空字段名、重复参数、重复限制、非有限数、无效约束类型和互斥选项。不得先转字典静默覆盖。契约特有的参数错误留在候选级。
2. 检查 requiredHandle 与 preferredHandle 不能同时出现，且均不能被显式排除。expectedScope 与 requiredHandle 的作用域如同时提供必须相同。禁用模糊名称、正则和跨代自动匹配。
3. 捕获可读视图。若 now 大于等于 deadlineMs，返回 DeadlineExceeded。若 expectedScope 不一致，返回 ScopeChanged。二者均不枚举实例。截止时间与时效策略独立。
4. 强制句柄存在时，先检查所属作用域、get 和精确定义兼容性。若不成立返回 RequiredBindingLost，保留底层原因。若存在且兼容，其他候选仍报告但标为 NOT_REQUIRED_HANDLE。偏好句柄缺失仅记 PREFERENCE_MISSED。排除项只按完整句柄匹配。
5. 调用 find(minimum, false)。仅对 NO_CAPABILITY 扫描 entries 中的同名精确定义，去重并升序输出。没有同名项为 NoCapability，有同名项为 VersionMismatch。其他查询错误原样上抛。
6. 按 KeyOrder 枚举，逐个 get。若同一快照的 find 与 get 互相矛盾，整轮失败。候选数按完整句柄计，不按 Provider 去重。一个 Provider 可导出多个操作或多个同名实例。

### 5.2 候选检查表

| 顺序 | 检查与证据 | 未通过时的处理 |
|---|---|---|
| 1 | 实例 evaluateRequest 使用同一 ctx、原始 minimum 与 args | Result 本身失败视为评估异常，终止本轮。正常返回中的拒绝进入候选报告 |
| 2 | 核对状态、原因、来源版本和有效期 | 与快照矛盾终止本轮。Stale 不再推测参数错误 |
| 3 | 读取 contract_match、input_valid、limit_match、eligible | 保留参数类型、默认值、单位、开闭边界、Frame 身体代次、Pose / Frame 时效等原始判定 |
| 4 | 计算额外 LimitDemand | 每一项都要满足。未知证据阻断，明确超限则拒绝 |
| 5 | Effect、repeatable、Cancellation 与显式允许集合 | 任意不满足记 TRAIT_MISMATCH。可重复不等于自动重试 |
| 6 | requiredHandle、excludedHandles | 硬性绑定和排除不可被偏好覆盖 |
| 7 | 提取实际资源、设备 / 服务角色和来源指纹 | 只声明未来需要的资源。没有锁表时不能声称锁可用 |
| 8 | 汇总所有可独立判定的检查 | 仅原始 eligible 为真、状态为 Available 且额外硬条件全部通过的实例进入排序 |

优先复用现有 validateInput 产生的规范化值。建议把现有实例评估内部的规范化结果作为只读附加结果返回，保留旧签名。若首轮实现选择在生成提案时再次 validateInput，只允许对同一精确定义及同一参数做纯校验，禁止再调用 assess 或采样。复验不一致视作内部错误。

### 5.3 额外有效限制

| 条件 | 判定 |
|---|---|
| 明确要求的 key 不存在 | LIMIT_UNSUPPORTED，契约未声明所需能力，不可用无限范围代替 |
| 已声明但 known 为假或缺少必要证据 | LIMIT_UNKNOWN，阻断并列出待补证据 |
| 需求种类或单位与 LimitSpec 不同 | LIMIT_KIND_MISMATCH 或 LIMIT_UNIT_MISMATCH。单位精确匹配，不做隐式换算 |
| Interval | 所需值必须属于 EffectiveLimit.range，遵循 include_min、include_max。合法缺省端点表示该侧无界。额定载荷要求明确上界并且需求值非负 |
| Choices | 指定值必须在有效集合内。已知空集不通过 |
| Permission | 只接受“必须允许”需求。allowed 为真通过，为假拒绝，缺失为未知 |
| 已关联参数的限制 | 仍由 evaluateRequest 检查实际参数。额外需求只能再增加一项必须满足的条件，不能改写实际参数或扩大有效范围 |

只读取装配后限制，记录 key、实际边界、单位和 LimitEvidence 中的来源、路径、版本。判定与现有实例范围算法共享同一规则，不引入误差补偿。对超限、缺字段、证据过期分别给出不同诊断。单项载荷通过无法证明运动链、工具、组合标定共同满足载荷。

### 5.4 无赢家时怎样归因

候选保存全部阻断项。先排除违反已知硬约束、不可用、受限或过时代次的实例，再判断余下候选是否可以通过补证据或等待恢复。Unknown 不能提升为 Available。对 Stale 的未执行检查保留 NotEvaluated。

| 决策 | 确定条件，按表从上到下命中 |
|---|---|
| Selected | 至少一项合格 |
| WaitResource | 至少一项仅被 Busy 阻断，无其他失败、未知或未完成的必要检查。只表示现有状态繁忙，不表示已排队 |
| NeedEvidence | 至少一项仅缺运行状态、请求时效或限制证据，可同时 Busy。列出要更新的数据及来源 |
| NoEligible | 其他非空候选集均被拒绝。区分参数错误、超限、契约特征、限制、排除和故障 |

空集、截止、作用域及强制句柄问题使用 §5.1 的专门决策。Busy 与明确超载同时存在时不能建议只等待。过期图像可请求新帧，过时代次必须重建绑定。统计按候选和原因码去重，同一原因的不同来源仍保留明细。上层应读取具体原因，不能依赖中文描述解析业务逻辑。

## 6. 确定性选择策略

### 6.1 默认策略与比较规则

先过全部硬条件，再对合格候选按以下元组升序排列。名次从 1 开始，拒绝项没有名次和成本排名。报告的候选明细始终按 KeyOrder 排列，另存有序合格句柄，便于跨轮比对。

1. **偏好惩罚**　未指定偏好时全部为 0。指定时，仅与 preferredHandle 完全相同的候选为 0，其余为 1。偏好已失效时全部为 1，继续比较成本。
2. **部署成本**　精确命中 ExportSelector 则取覆盖成本，否则取默认值。成本为无符号 32 位整数，数值越小越优。禁止负值、小数、溢出、重复键和依赖系统时间的动态权重。
3. **实例键**　复用 KeyOrder，依次比较 body_id、epoch、provider_id、generation、export_id。字符串按现有字节序，整数按数值。禁止依赖容器插入顺序、指针地址或本地化排序。

不计算加权总分。成本 0 无法让故障或超限实例入选。更高 minor 只表示契约兼容，无自动优先权。实现版本字符串只作诊断。实例成本和总体架构中的策略成本属于不同层级，不能直接相加。多角色组合应先枚举全部可行组合，再由 StrategyResolver 按策略成本、策略 ID 和稳定组合键决定。

### 6.2 两个同契约实现的对照

测试夹具为同一身体添加两个合法 camera.capture 1.0 导出 A、B，要求 format 为 rgbd。完整键 A 先于 B。下表各行独立，均使用真实装配路径。该夹具需要新增测试数据，现有双工具身体不代表同契约双实现。

| A 状态与成本 | B 状态与成本 | 选项 | 结果 |
|---|---|---|---|
| Available，10 | Available，10 | 无 | A 由实例键胜出，调换注册顺序不影响结果 |
| Available，10 | Available，3 | 无 | B 胜出，A 保留为第二名 |
| Available，10 | Available，3 | 偏好 A | A 胜出，报告标明偏好优先 |
| Unavailable，0 | Available，3 | 偏好 A | B 胜出，A 仍列故障原因 |
| Busy，0 | Available，3 | 强制 A | WaitResource。B 因非指定实例而拒绝 |
| A 已被替换 | Available，3 | 强制旧 A | RequiredBindingLost。新代次不能接管旧身份 |
| Available，10 | Available，3 | 排除 B | A 胜出。排除不改变 B 的注册状态 |

## 7. 绑定提案与复核

### 7.1 提案包含什么

BindingProposal 是本轮选择的不可变记录。构造受控，仅由成功的 select 或 revalidate 创建。禁止只传 provider_id 或仅凭排名索引重建。提案不持有设备、驱动、资源锁、世界状态或可执行回调。

- **身份**　保存运行会话边界、完整 scope、InstanceHandle、精确定义和实现版本。不同 Runtime 的提案不能混用，即使序号碰巧相同。可用 Runtime 独有的共享身份对象比较归属，不依赖可复用地址。
- **意图**　保留原始请求、参数单位、默认值展开后的输入、额外限制、硬选项和策略版本。更改任何请求参数均产生新请求。
- **证据**　保存来源键与 SourceStamp、Assessment.versions、限制来源、角色到设备及服务的映射、资源名和访问模式。保留结构版本和数据版本用于解释，避免把 revision 当成唯一有效性条件。
- **时效**　取请求 deadlineMs、评估 valid_until、所有受时效约束的 Frame / Pose 输入的 sample_time_ms 加 maxAge 中最早的有限值，记作 validBefore。采用检查溢出的加法，超出时钟上界的时点不参与最小值。无有限上界时留空。无上界仍须复核。

### 7.2 复核顺序

| 顺序 | 条件 | 结果 |
|---|---|---|
| 1 | 捕获最新 Frame，确认同一运行会话和完整作用域 | 身体、配置、epoch 或运行会话变化即 Invalidated |
| 2 | 当前时刻不得早于原评估时刻，且必须早于原 validBefore | 时间倒退返回错误。到期即 Invalidated，即使此刻有新样本也需重新选择 |
| 3 | 策略标识与版本一致，原完整句柄仍能 get | 撤销、换代、导出变化或策略变化均失效 |
| 4 | 精确定义、实现版本、设备与服务绑定、资源声明、限制语义保持一致 | 结构改变失效。无关实例增删不单独使提案失效 |
| 5 | 基于新上下文重跑原实例的全部硬检查，使用原请求和当前 maxAge | 若不合格则失效并保留具体原因。来源版本改变但仍满足要求，可返回同句柄的新证据提案 |
| 6 | 生成复核报告 | 新提案重新计算时效，原请求截止时间不能延长。旧对象保持不变 |

**复核检验原选择是否仍合格。** 出现成本更低的候选时，原选择仍可有效。需要重新比价须显式 resolve。换代或故障后重新 resolve 可以选另一个合格实例，前提是上层尚未承诺同工具或持物约束。复核没有原子占用能力。未来 Executor 必须在取得资源后复查绑定、事实、权限和截止时间。物体已经接触或持有时由 CarryContext 管理处置，禁止静默更换工具。

## 8. 端到端场景

### 8.1 身体 C 的夹爪

依据 [robot_c.json](V0.0.1/robot_c.json) 和 [现有装配表](../configs/providers.json)。夹爪设备开度为 0.02 至 0.10 m，额定载荷 1.2 kg，吸盘额定载荷 1.5 kg。下表假设完成模拟自检，状态与时间证据有效，装配限制未进一步收紧。判定始终以有效限制为准。

| 输入变化 | 预期结果 | 解释 |
|---|---|---|
| jaw.close 1.0，target_opening_m 为 0.06 m，额外要求 rated_payload_kg 为 0.8 kg | Selected | 返回 jaw_provider 对应的完整句柄及资源声明 |
| 改为 0.11 m | NoEligible | 实例报告 OUT_OF_RANGE，注册状态仍可为 Available |
| 改为 1.3 kg，开度恢复 0.06 m | NoEligible | 额外载荷需求超限，吸盘不属于同一契约 |
| 夹爪故障，恢复 0.8 kg | NoEligible | 仍有兼容实例并可解释故障。原提案复核失败 |
| 夹爪恢复后重新解析 | Selected | 新报告带最新依赖版本，旧报告不改写 |
| 切到身体 D，复核旧提案 | Invalidated | 新身体无法复用旧句柄。新请求去掉旧作用域后重新查询 |

### 8.2 Skill 接入与联合约束

1. PickUp 提交对象和目标效果。策略层从世界模型取得带时间和来源的质量、开度、姿态与材质。必要事实未知时先补观测。
2. 夹持策略为 arm.move、jaw.open、jaw.close 分别构造需求，共用一个 Frame 进行 probe。每个角色保留所有合格项，读取实例中的角色绑定与资源声明。
3. 若开工具候选为 A、B，关工具仅 B 合格，联合选择必须尝试 B 与 B。不同操作的 InstanceHandle 本来就不同，不能要求开和关句柄完全相等。应核对同一作用域内真实工具的 DeviceRef、运动链、TCP、标定及资源一致性。
4. 若组合不可行，策略层可在未接触前独立评估吸附策略。吸盘要求新的 profile_id、材料证据和释放路径。Resolver 不会自行把开度换算成吸附配置。
5. 上层未来可用 requiredHandle 指定同一操作的既选实例。单角色提案无法证明整组操作一致。跨操作绑定和整步原子复核由后续 BoundStep 设计完成。

## 9. 诊断、性能与兼容性

| 范围 | 要求 |
|---|---|
| 请求错误 | 新增 INVALID_REQUIREMENT、INVALID_RESOLUTION_OPTIONS、INVALID_SELECTION_POLICY，定位重复项、非法值和互斥字段 |
| 运行时错误 | 透传 CLOCK_REGRESSION、REGISTRY_REENTRANT_READ、REGISTRY_CLOSED 及现有读取错误。内部矛盾使用 RESOLUTION_INCONSISTENT |
| 候选诊断 | 保留原始 Reason / Error，补充 LIMIT_UNSUPPORTED、LIMIT_UNKNOWN、LIMIT_KIND_MISMATCH、LIMIT_UNIT_MISMATCH、LIMIT_VIOLATION、TRAIT_MISMATCH、EXCLUDED_HANDLE、NOT_REQUIRED_HANDLE |
| 排序说明 | 输出每个合格项的偏好命中、成本来源、实际成本、稳定键及首个决定胜负的字段。落败不等于不合格 |
| 追踪 | 记录请求 ID、作用域、版本、时钟、候选数、合格数、选中键、拒绝分布和提案上界。保留全量诊断接口，普通日志不输出原始传感器内容 |
| 性能 | K 个兼容实例、E 个合格项。每个兼容实例评估一次，排序 O(E log E)。另计同步、索引查找、实例复制和证据校验成本。空匹配时允许一次 O(N) 同名诊断扫描 |
| 缓存 | 首版不跨请求缓存赢家，不创建第二份注册表，不订阅变化维护私有副本。历史报告只用于追踪，实时调用始终先同步 |
| 配置 | 继续使用原 Body、Provider 配置和标准定义。成本通过部署侧值对象注入。暂不引入配置解析器、脚本或新 JSON Schema |
| 复用 | 使用现有 Result、Error、KeyOrder、容器工具和 Runtime 串行保护。成本查找和排序直接采用标准容器，无需引入 XEngine 线程、行情或交易依赖 |

## 10. 验收矩阵

以下均为待实现的验收条件。每行独立准备前置状态，使用虚拟时间。禁止依赖实际等待、系统时间或无序容器遍历顺序。

| 编号 | 场景 | 必须验证的结果 |
|---|---|---|
| S01 | Ready 空表 | NoCapability，候选数为零 |
| S02 | 同名不同 major 或 minor 太低 | VersionMismatch，列出实际版本 |
| S03 | 同 major 更高 minor | 兼容且记录精确定义，无版本优先加分 |
| S04 | Empty、Pending、Invalid、Closed | 分别报告运行状态，禁止沿用旧表 |
| S05 | 重复参数、重复限制、非有限值 | 结构错误，不产生提案 |
| S06 | 缺必填、类型或参数单位错误 | 保留候选级错误，无静默转换 |
| S07 | 可选参数缺省 | 提案包含精确定义的默认值 |
| S08 | 两候选输入约束不同 | 一项拒绝不影响另一合格项 |
| S09 | 开度恰好落在开闭端点 | 与实例判定一致，边界外拒绝 |
| S10 | C 夹爪 0.8 kg 和 1.3 kg | 前者通过，后者额外限制拒绝 |
| S11 | 限制不存在、未知、单位错误 | 三者诊断不同，均阻断 |
| S12 | Choices 与 Permission | 验证允许、禁止和未知三条路径 |
| S13 | 执行效果、取消和重复性 | 显式硬要求任一不符均拒绝 |
| S14 | Stale 提前返回 | 不生成虚假输入错误 |
| S15 | 仅 Busy，另有故障候选 | WaitResource，保留故障明细 |
| S16 | 同一实例 Busy 且超载 | NoEligible，两个原因均保留 |
| S17 | 缺状态或过期证据 | NeedEvidence，指出来源 |
| S18 | Frame 来自旧身体或未来采样 | 不合格，区分代次与时效 |
| S19 | Restricted 与 Unavailable | 不参与排序，保留原始原因 |
| S20 | 故障夹爪和健康吸盘 | jaw.close 不得选中 vacuum.on |
| S21 | 同成本、反转装配顺序 | 名次与赢家相同 |
| S22 | 成本覆盖与默认成本 | 精确匹配，低成本合格项胜出 |
| S23 | 偏好与成本冲突 | 偏好合格时优先，不合格时退回成本 |
| S24 | 强制项繁忙、撤销、换代 | 分别等待或报告绑定丢失，不改选 |
| S25 | 排除全部、互斥选项 | 前者 NoEligible，后者请求失败 |
| S26 | 成本负值、溢出、重复项 | 策略构造失败 |
| S27 | 同一 Provider 多个导出 | 不按 Provider 去重，完整键可追溯 |
| S28 | 多候选及回调写入 | 每轮每个已装配 Provider 仅随同一次上下文采样，回调写入下一轮可见 |
| S29 | 时钟倒退、回调实时解析 | 原错误透传，无重入评估 |
| S30 | 缓存评估与同轮事实冲突 | 整轮失败，禁止返回次优项 |
| S31 | deadline 到达，输入比设备先过期 | 按最早上界失效，等于上界不可用 |
| S32 | 无时效策略、时间加法溢出 | 无回绕，无上界仍需复核 |
| S33 | 无关设备或其他 Provider 变化 | 原提案仍可复核，历史报告不变 |
| S34 | 同一依赖新版本仍健康 | 复核通过且证据更新，原句柄不变 |
| S35 | 更低成本候选恢复 | 复核保持原实例，重新 resolve 可选新赢家 |
| S36 | 身体切换、重激活或跨 Runtime | 拒绝旧提案，即使逻辑 ID 相同 |
| S37 | 多角色独立第一名不一致 | probe 保留可组成同工具方案的次选，单项不宣称整步成功 |
| S38 | 连续重复 probe | 注册表不因选择改变，不占资源、不派发动作 |
| S39 | 随机置换、故障、替换、时钟推进 | 全量独立对照的候选集合、顺序、原因和赢家一致 |
| S40 | 原有回归 | T01–T28、C01–C36、R01–R46 及原 Inspector 用例继续通过 |

**对照方法**　固定种子至少重放 200 轮。测试侧直接遍历同一 Frame 的 entries，独立筛选契约，复用单实例的公开请求判定，以手工期望表验证额外限制，以逐对比较实现独立排序对照。禁止调用被测 Ranker、find 或复用其候选清单作为预期值。失败输出种子、轮次、输入摘要、来源版本和第一个不同的候选。另以计数 Provider 验证一次采样，以模拟命令计数为零验证无执行副作用。

## 11. 后续实现顺序

| 阶段 | 拟涉及位置 | 完成条件 |
|---|---|---|
| 1 | capability/resolver.h、runtime.h 与 runtime.cpp | 定义需求、报告、Frame 和实时捕获，验证多候选同源与回调边界 |
| 2 | capability/resolver.cpp | 串通枚举、单实例评估和额外限制，跑通 C 的开度与载荷案例 |
| 3 | capability/selection.cpp | 策略构造、稳定排序和诊断完成，双实现夹具覆盖全部排序分支 |
| 4 | capability/resolver.cpp 与 runtime.cpp | 提案构造、时间上界、原绑定复核和代次隔离完成 |
| 5 | tests/ResolverTests.cpp、CapabilityInspector、CMake、README | 覆盖 S01–S40，展示候选、淘汰原因、排序依据、故障与恢复 |

**首个纵向切片**　加载 C，完成自检，捕获一次 Frame，以 0.06 m 开度分别探测 0.8 kg 与 1.3 kg。验证同一个 Available 实例产生不同请求结论，注册表版本不因两次探测变化。然后增加第二个同契约实现，验证成本、偏好、强制绑定和复核。这两个实验分别证明请求适配与多实现选择。

**交付边界**　本说明书只定义设计和待验收行为。后续完成条件为单项能力可发现、可解释、可选择、可复核。多角色联合绑定、Skill 执行、资源仲裁和真实设备控制另行设计。
