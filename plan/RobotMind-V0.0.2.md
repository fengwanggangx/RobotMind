# RobotMind V0.0.2｜能力定义、能力实例与 Provider 详细设计

**M1 第二阶段 · 设计评审稿 · 仅描述与评估 · 未实现**

[总体架构 V1.0](RobotMind-V1.0.md) · [身体模型 V0.0.1](RobotMind-V0.0.1.md) · [双工具身体 C](V0.0.1/robot_c.json) · [项目说明](../README.md)

**本版要回答的问题**　给定一份已激活的身体快照、支持的操作契约和一组实现配置，系统能列出哪些操作、由谁提供、依赖什么、适用范围多大、此刻有哪些阻碍？换身体后，哪些结论还能用？

以 C 的平行夹爪为例。jaw.close 定义闭合操作及返回含义。虚拟夹爪 Provider 声明自己实现这项操作。装配后，一个实例将它绑定到本次激活的 gripper_main，并给出 0.02–0.10 m 的开度范围。若夹爪故障，该实例仍可查看，评估结果变为不可用。另一套吸盘的能力保留。任何一项都不能单独证明机器人能拿起某个水瓶。

[TOC]

## 1. 版本边界与关键决策

| 阶段 | 必须具备 | 本版如何衔接 |
|---|---|---|
| V0.0.1 已有 | 设备、属性、身体装配、状态更新、代次与快照 | 只读使用现有接口，五份身体配置原样保留 |
| **V0.0.2 本次设计** | 三个核心模型、显式依赖映射、一次性装配、契约检查、限制求交、单次状态评估及诊断 | 输入确定时结果可重复。调用者显式提供新快照并重新评估 |
| V0.0.3 计划 | CapabilityRegistry、按依赖建索引、动态登记与撤销、更新通知、增量刷新 | 消费本版不可变实例与评估结果，负责缓存和失效传播 |
| 后续运行时 | Strategy、Planner、ResourceManager、SafetyGate、Dispatcher、执行与取消 | 在下发前重新检查。V0.0.2 没有硬件命令入口 |

总体设计中的 CapabilitySpec 在本版统一称 CapabilityDefinition。Provider 表示实现操作的软件角色。ProviderDescriptor 是实现声明，ProviderBinding 是一次装配的配置，ProviderSnapshot 是该实现的运行状态。后面三者均为辅助值对象。

**最小可验收结果**　用同一套定义和模拟实现说明，在 A、B、C、D 上分别形成 6、6、8、2 个实例。仅加载配置时能列出静态声明，不能把未激活身体变成有效实例。数字依赖第 8 章的显式配置，不能仅根据设备类型推断。

## 2. 对象关系与所有权

### 2.1 谁知道谁

```text
应用装配入口
├── 持有定义集合 ─────────────── CapabilityDefinition
├── 持有 Provider 实现 ──────── ProviderDescriptor + ProviderSnapshot
├── 读取装配配置 ─────────────── ProviderBinding
└── 取得 Body 值快照 ────────── Device / BodyTopology / 身体运行状态
                  │
                  ▼
           一次性装配与校验
                  │
                  ├── CapabilityInstance [0..N]  不可变绑定
                  └── 装配诊断
                          │
         新鲜快照 + 可选请求参数
                          ▼
               Assessment  单次评估结果
```

| 关系 | 基数与方向 | 设计约束 |
|---|---|---|
| Body → Device | 一对多 | 沿用 Body 的唯一所有权。Device 不持有 Provider 或实例 |
| Provider 实现类型 → ProviderBinding | 一对多 | 左右两台相机可以使用同一实现类型，各有独立 provider_id |
| ProviderBinding → Device | 多对多，可为零 | 按角色引用。一个融合实现可使用多个设备，同一相机也可被多个实现使用 |
| Provider → Definition | 多对多 | 夹爪实现可同时声明开和闭。不同厂商可支持同一份定义 |
| Instance → Definition | 恰好一份精确版本 | 只保留不可变定义键，不能自行改变输入类型、成功语义和单位 |
| Instance → Provider | 恰好一个已装配实现 | 引用 provider_id 和 generation。禁止静默变更提供者 |
| Instance → Body | 恰好一个激活代次 | 即使纯算法不直接依赖设备，本版实例也限定在一次身体激活内 |
| Instance → Assessment | 一对多 | 同一实例可以在不同快照、不同请求下得到不同结论 |

### 2.2 模块边界

- 领域层只包含值对象、契约和校验规则。Device、Body 不包含 capability 或具体适配器头文件。接口层只依赖领域类型和只读身体信息。
- 应用装配入口拥有 Provider 运行对象。定义、描述、绑定和实例按值或不可变共享数据保存。禁止跨调用保存 BodyManager 内部指针、临时快照引用或设备裸指针。
- 所有查询通过同一单写事件循环进行。一次评估读取同一轮取得的 Body、Provider 和服务状态，禁止在遍历角色时重新获取多个版本的 Body。
- 实现选择归策略层。装配器只展开已明确指定的绑定，不能在多个相机中默认挑第一个。Provider 不调用 Skill、Planner 或其他 Provider 的运行实例。
- 本版只做依赖与参数判断。输出 AVAILABLE 说明具备参与后续选择的条件。它不授予执行权限，不预留资源，也不保证任务成功。

### 2.3 现有接口对照

| V0.0.1 接口 | 用途 | 易混淆处 |
|---|---|---|
| BodyManager.getActiveSnapshot() | 获取 Result 包装的独立 Body 值 | 先检查成功。历史快照的 isActive() 也可能为真，必须另用当前活动上下文核对 |
| Body.getId()、getEpoch() | 限定运行身份 | A → B → A 后首次 A 的实例必须失效 |
| Body.getRevision() | 配置修订字符串 | 只用于装配一致性，不据此判断设备状态是否更新 |
| Body.getState().m_revision | 身体运行版本 | 记录评估依据，不能写进实例身份 |
| Body.getDevice(id)、getDeviceNode(id) | 按逻辑 ID 查设备和节点 | DeviceId、NodeId 分开，设备名称与序列号不参与绑定 |
| Body.getTopology().isAncestor(parent,child) | 验证指定工具属于指定机械臂 | 只能证明装配归属，不能证明可达、标定正确或允许同时运动 |
| Device.getProperties()、getLimits() | 读固定参数及额定限制 | 保留缺失、类型错误、零和有效值的差异 |
| Device.getState() | 读生命周期、健康、活动、失联、版本与时间 | isReady() 不包含健康和空闲判断，isBusy() 为假也可能是 UNKNOWN |
| Body.getRequiredDevices() | 查看身体级关键设备 | 不能替代某一操作自身的必需角色 |
| Result、Error、PropertySet | 复用已有结果、错误与数据结构 | 带单位、约束和语义的字段必须另有定义，不能只靠属性名称 |

## 3. CapabilityDefinition｜跨身体操作契约

### 3.1 类结构

```text
CapabilityDefinition
├── DefinitionKey       操作名、主版本、次版本
├── OperationSemantics  目的、成功条件、明确排除的结论
├── inputs[]            ParameterSpec
├── outputs[]           ParameterSpec
├── limits[]            LimitSpec
├── resourceRoles[]     ResourceRoleSpec
├── executionTraits     副作用、幂等、取消及完成语义
└── errors[]            ErrorSpec
```

| 字段 | 类型及必填性 | 约束 |
|---|---|---|
| key | DefinitionKey，必填 | 操作名使用小写点分段，每段以字母起始，其余为字母、数字或下划线。major ≥ 1，minor ≥ 0 |
| display_name、description | 文本，必填 | 用于说明，不用于匹配 |
| inputs、outputs | 有序字段列表，必填，允许空 | 方向内名称唯一。输出声明限于操作实际能证明的数据 |
| limits | LimitSpec 列表 | 声明可收窄的维度、类型、单位、来源要求及作用对象 |
| resource_roles | 角色与最低访问模式 | 仅描述相机读、工具独占等抽象要求，不出现设备 ID |
| effect_class | READ_ONLY、STATE_CHANGE、MOTION | 体现操作的主要物理影响。实现不得将运动降为只读 |
| idempotency | REPEATABLE、NON_REPEATABLE | 区分重复采样与重复物理动作。命令去重由后续执行层统一处理 |
| cancel_mode | NOT_SUPPORTED、BEST_EFFORT、CONFIRMED_STOP | 描述契约承诺。收到取消请求与确认停止分开 |
| completion、exclusions | 必填文本及输出约束 | 明确成功依据、需要返回的反馈及无法推断的业务事实 |
| errors | ErrorSpec 列表 | 稳定错误码、含义、物理影响是否可能未知。厂商错误只能附加详情 |

**ParameterSpec** 包含 name、value_type、required、unit、可选范围或枚举、可选 default、description。必填字段不设默认值。默认值必须先通过本字段校验。拒绝未知输入、重复输入、非有限数、非法枚举、错误维度及单位。缺失与空字符串、零、false 分开处理。

**类型复用**　标量采用 Boolean、Int64、Double、String，集合沿用 PropertyValue 的 Array、Object。复合类型必须附命名结构规范。Pose 包含 frame_id、translation_m[3]、rotation_xyzw[4]、sample_time_ms、calibration_revision，范数误差沿用 0.000001。FrameRef 包含 frame_id、source、body_id、epoch、sample_time_ms、calibration_revision、format。后续运行时验证句柄所有权和有效期，本版只验证结构与上下文一致性。

**LimitSpec** 包含 key、额定或请求维度、数据类型、单位、合并方式、必需来源、可选参数引用。区分直接约束请求的开度范围与仅向策略提供的额定负载。全局定义只写语义范围，例如开度不能为负，不填写某一机械臂的实际额定值。

### 3.2 版本与变更管理

| 场景 | 规则 |
|---|---|
| 目录身份 | name、major、minor 三者唯一，重复键即拒绝。内容变化必须产生新版本 |
| 实现声明 | 每条 export 指向精确键。不得把仅支持 1.0 的实现登记为 1.1 |
| 调用要求 | 同名、同 major、实例 minor ≥ 消费方最低 minor。满足版本后仍检查具体参数与限制 |
| 次版本升级 | 仅允许增加有向后兼容默认值的可选输入或可忽略的可选输出。既有合法请求的含义必须保持 |
| 主版本升级 | 改单位、改效果、删除字段、增加必填项、收窄契约本身接受域或降低取消承诺 |
| Provider 版本 | 实现软件版本、运行 generation 与操作接口版本独立。升级实现不自动改变契约版本 |

### 3.3 定义接口

以下均为逻辑接口说明，R(T) 表示现有 Result 语义。集合默认按稳定键排序。编程或配置错误返回 Error，正常业务上的不可用状态返回带原因的评估结果。

| 接口 | 返回 | 责任 |
|---|---|---|
| getKey()、getSemantics() | DefinitionKey、OperationSemantics | 读取身份和完成语义 |
| getInputs()、getOutputs()、getLimits() | 只读规格集合 | 不携带身体状态 |
| getResourceRoles()、getExecutionTraits()、getErrors() | 对应规格 | 为后续资源和执行模块提供契约 |
| validateDefinition() | ValidationReport | 验证名称、重复键、范围、默认值、字段引用和语义完整性 |
| matches(requirement) | MatchReport | 只判断操作名称和版本，返回不匹配原因 |
| validateInput(values) | R(NormalizedInput) | 类型校验、补合法默认值、检查契约范围，保留原始错误路径 |
| validateOutput(values) | R(NormalizedOutput) | 校验结构与必需反馈，不写世界事实，不判定 Skill 成功 |

### 3.4 首批八项定义

以下为本版模拟契约基线，均为 1.0。表中列出的输入、输出均必填，角色选择和调用截止时间在请求上下文中传递。控制相关数据仅作类型设计，不包含真实控制参数。

| 操作 | 输入 | 输出与完成依据 | 资源及边界 |
|---|---|---|---|
| camera.capture | format 枚举 | frame 为 FrameRef，采样时间与标定版本可追溯 | camera 共享读。未识别物体 |
| scene.observe | frame、object_id 字符串、predicates 非空字符串数组 | observations 结构数组、unknown_reasons 字符串数组。请求的每项均须有结果或未知原因 | vision 服务共享读。不得直接改世界模型 |
| arm.move | target 为 Pose、speed_m_s 为正数、tcp_id 字符串 | actual_pose 为 Pose、reached 为真并有到位反馈 | arm 与工作空间独占。到位不表示已抓取 |
| arm.hold | control_context 字符串 | holding_mode_confirmed 为真 | 原机械臂上下文独占。保持控制模式与 Holding 物体事实不同 |
| jaw.open | target_opening_m 非负数 | actual_opening_m、contact 布尔值和到位确认 | jaw 独占。不能断言物体已稳定 |
| jaw.close | target_opening_m 非负数 | actual_opening_m、contact 布尔值、stop_reason 枚举 TARGET 或 CONTACT | jaw 独占。允许到位但未接触，不能断言持有 |
| vacuum.on | profile_id 字符串 | enabled 为真、pressure_status 枚举 STABLE 或 UNSTABLE | cup 独占。吸附回路开启与物体随动要分开验证 |
| vacuum.off | profile_id 字符串 | enabled 为假、pressure_status 为 RELEASED 或 RESIDUAL | cup 独占。不能证明已经脱离 |

初始配置将两项感知操作标为 READ_ONLY、REPEATABLE、BEST_EFFORT。arm.move 与 jaw 两项为 MOTION，其余三项为 STATE_CHANGE。六项有副作用的操作统一采用 NON_REPEATABLE、BEST_EFFORT。即便未来接入执行器，未确认动作结果也禁止自动重试。共同输出错误包括无有效反馈、超时和依赖丢失。场景观测的单项候选记录至少含 object_id、predicate、value、source 与 sample_time_ms。

## 4. Provider｜实现、依赖与装配

### 4.1 类结构和职责

| 类型 | 主要字段 | 创建者与生命周期 |
|---|---|---|
| IProvider | 只读描述、自检状态、声明候选输出的接口 | 应用装配入口持有。具体实现位于模拟适配层 |
| ProviderDescriptor | type_id、implementation_version、device_roles、service_roles、topology_rules、exports | 实现作者定义，按实现类型共享，激活期间不可改 |
| DeviceRoleSpec | role、允许的 type 集合、必需属性、是否允许与其他角色共用设备 | 静态声明。首版每个必需角色恰好绑定一个设备 |
| ServiceRoleSpec | role、service_contract、major、最低 minor | 纯服务依赖单列，例如视觉模型。服务无需在 Body 中伪装为设备 |
| ExportSpec | export_id、definition_key、所用角色、资源映射、限制来源、实现支持范围 | 同一实现内 export_id 唯一。每个导出项只实现一个精确操作 |
| ProviderBinding | provider_id、type_id、body_id、body_revision、role_bindings、service_bindings、enabled_exports、settings | 配置负责选择具体对象。与 Body 文件分开，按定义绑定，不复制设备属性 |
| ProviderSnapshot | provider_id、body_id、epoch、generation、revision、phase、diagnostics、sample_time_ms | 单次运行快照。由实现维护自身状态，不能写 Device 状态 |
| CapabilityOffer | export_id、已解析角色、支持范围、资源、来源证据 | 仅作为装配中间值。经独立检查后才成为实例 |

**类型和实例分开**　sim.parallel_jaw 是实现类型。jaw_main_provider 是 C 上的一次具体装配。该装配的 open 和 close 产生两个实例，引用同一个工具、相同的资源键和相同 generation。另一台夹爪需要另一个 provider_id 和新的绑定，无需复制定义或增加厂商专属 Skill。

### 4.2 Provider 接口

| 接口 | 调用方与返回 | 约束 |
|---|---|---|
| describe() | 装配入口 → ProviderDescriptor | 无需活动身体即可调用，不枚举硬件，不依赖外部 I/O |
| validateBinding(binding, body, services) | 装配器 → ValidationReport | 检查身体修订、角色个数、设备存在性、类型、服务和拓扑。允许对 LOADED 做静态预检 |
| prepare(context) | 应用 → R(ProviderSnapshot) | 仅对当前激活代次准备模拟实现，创建新的 generation，重复准备同一运行对象应报错 |
| getSnapshot() | 评估方 → ProviderSnapshot | 仅读取自身状态与诊断，不能为满足查询而启动硬件 |
| describeOffers(context) | 装配器 → R(CapabilityOffer[]) | 展开启用的导出项并提供约束证据，不能自授 AVAILABLE，不能任意选择未声明的设备 |
| retire() | 应用 → R(Unit) | 标记运行对象退役。重复退役无副作用，之后拒绝新装配，历史快照保留 |

prepare 和 retire 只管理模拟实现生命周期。总体设计中 Provider.start、cancel 是未来面向 Dispatcher 的命令端口，本版不提供这些方法。禁止通过配置执行脚本、按文件名动态装载库或自行寻找替代设备。

### 4.3 状态、故障隔离和替换

| phase | 进入条件 | 对评估的影响 |
|---|---|---|
| CREATED | 已创建实现对象 | 只能检查静态声明 |
| PREPARING | 已取得活动上下文，自检尚未完成 | UNKNOWN，原因 PROVIDER_NOT_READY |
| READY | 本实现自检完成 | 继续检查具体导出项的设备和服务 |
| FAULT | 整个实现失效 | 相关实例 UNAVAILABLE。保留诊断，不自动改绑 |
| RETIRED | 身体已切换、实现停用或被替换 | 旧实例 STALE，不得恢复为当前实例 |

正常路径为 CREATED → PREPARING → READY → RETIRED。准备或运行中可进入 FAULT，故障对象先退役再创建新一代。generation 由应用在同一会话、身体代次和 provider_id 下单调分配，失败后不得复用。revision 表示同一代内的状态变化。

设备单独 BUSY 或故障时，仅影响依赖它的导出项。不能一律把整个 Provider 标为 FAULT。无设备的算法 Provider 仍需自检。服务契约缺失属于装配错误，已绑定服务运行中不可达属于状态变化。

### 4.4 角色绑定与资源声明

| 例子 | 角色 | 必须校验 | 明确禁止 |
|---|---|---|---|
| 单相机采集 | camera → camera_front | 类型支持请求格式，分辨率与标定元数据来源已声明 | 按设备列表第一个 sensor 选择 |
| 夹爪 | jaw → gripper_main | 类型为 gripper.parallel，开度上下界有效 | 用吸盘填补 jaw 角色 |
| 工具与臂组合 | tool、arm | 从两设备取得节点，用 isAncestor 校验装配归属 | 把左右臂的工具和 TCP 随意混用 |
| 视觉算法 | vision → sim_vision | 服务契约匹配，输入帧来源可追溯 | 仅因当前身体有相机就宣称识别可用 |
| 多设备同时采集 | left、right | 两个角色默认必须不同，具体导出依赖同时满足 | 用同一个设备填两次充当双目 |

资源键由身体作用域、资源类别与真实资源身份组成。例如 C 的夹爪开闭共用同一个 device/gripper_main 独占资源。两个不同 Provider 控制同一夹爪，也必须产生同一资源键。相同资源先去重，读写混合按独占写处理。两个工具与 arm.move 的组合计划均需声明共享的机械臂与工作空间。绑定到同一机械臂不自动增加每次单独查询夹爪状态的资源需求。

本版仅输出资源声明。设备活动 BUSY 可作为设备当前不可供新操作的证据，不能当作已有资源租约。对共享服务是否允许并发，以其明确声明为准。首版保守地要求所有参与的物理设备均空闲。

## 5. CapabilityInstance｜当前身体上的具体操作

### 5.1 类结构和唯一身份

```text
CapabilityInstance
├── InstanceKey
│   ├── body_id / epoch
│   ├── provider_id / generation
│   └── export_id
├── definition_key
├── body_revision / implementation_version
├── role_bindings[]     角色、DeviceRef、NodeId
├── service_bindings[]  角色、服务标识、精确版本
├── effective_limits[]  取值域、单位、证据链
├── resource_claims[]   资源键、访问模式
└── built_at            建立时使用的版本记录
```

**身份规则**　实例键是以上五项的结构化元组，显示文本仅供日志使用。它在当前应用会话内唯一，跨会话审计须附 session_id。同一运行代内，一个 export_id 只能绑定一份精确定义和一组依赖。变更导出含义、静态限制、设备映射或实现版本须产生新 generation。禁止覆盖同键异义实例。

| 版本 | 改变时机 | 处理 |
|---|---|---|
| definition_key | 操作契约演进 | 重新匹配、重新装配 |
| body_revision | 身体配置修订 | 拒绝不匹配配置，重新加载并激活 |
| epoch | 新一轮激活 | 所有旧实例 STALE，即使逻辑设备 ID 相同 |
| provider generation | 同一身体内重建某实现 | 仅该实现的旧实例 STALE |
| body_state_revision、device_revision | 状态更新、诊断、遥测 | 重算 Assessment，不能因为版本变化就生成新的实例身份 |
| provider_revision、service_revision | 自检或服务状态变化 | 重新评估相关结果。V0.0.2 允许全量重算 |

### 5.2 实例接口

| 接口 | 返回 | 说明 |
|---|---|---|
| getKey()、getDefinitionKey()、getProviderRef() | 对应不可变键 | 不暴露可执行 Provider 指针 |
| getDeviceRefs()、getServiceRefs() | 按角色排序的引用 | 读取真实依赖，允许空列表 |
| getLimits()、getLimit(key) | LimitSet、R(EffectiveLimit) | 区分未知上限、未知字段及实际限定为零 |
| getResourceClaims() | ResourceClaim[] | 只提供声明，不能检查租约 |
| checkScope(activeContext) | ScopeReport | 校验当前会话、活动身体、epoch、Provider 代次和配置修订 |
| assess(context) | R(Assessment) | 评估本实例此刻的依赖就绪情况，不假设请求参数 |
| evaluateRequest(context, requirement, values) | R(RequestAssessment) | 合并定义匹配、参数验证、实例约束与实时评估，返回具体拒绝原因 |

实例不提供 setAvailable、setDevice、setProvider、execute。只允许装配器在验证通过后构造。状态变化由新快照计算，新旧结论可以并存以便调试。

### 5.3 限制计算与证据链

每个 EffectiveLimit 记录 key、unit、kind、domain、status 及 sources[]。每个来源包含来源种类、对象 ID、字段路径、原始值、版本及是否必需。按以下规则逐项聚合。

1. 先核实语义和单位。例如额定载荷、机械臂净载荷和当前负荷是三个不同字段。未声明换算关系的物理量不得混算。
2. 数值区间取各下界最大值与各上界最小值。边界相等时，仅在所有来源都允许该端点时有效。离散集合取交集。标志位只有所有必需来源明确允许才为真。
3. 选填限制没有配置时不额外收窄。必需证据缺失记 UNKNOWN，并保留缺失路径。字段类型错误、单位冲突、范围反转或交集为空是装配错误，不创建该活动批次。
4. 配置允许进一步缩小域，不能放大设备或实现的能力。运行时降级未提供可信的新范围时，不沿用旧范围批准请求。
5. 输出按字段名与来源排序。实际请求超出可用域，只拒绝这次参数，不能把整个实例变成故障。

**示例一 · 夹爪开度**　C 的设备范围为 [0.02, 0.10] m。测试用 Provider 的实现范围为 [0.01, 0.09] m。若额外装配限制为 [0.03, 0.12] m，则最终为 [0.03, 0.09] m。0.09 通过，0.091 返回 OUT_OF_RANGE。此例专门验证求交，第 8 章正常基线不施加这两条测试限制。

**示例二 · 负载边界**　C 的机械臂额定 3 kg、夹爪额定 1.2 kg、吸盘额定 1.5 kg。不能把 3 kg 当成带工具后的净载荷。[总体场景数据](RobotMind-scenarios.json) 另给出模拟净载荷 2 kg、夹爪组合上限 1 kg、吸盘组合上限 1.3 kg。后续组合策略可分别得到 1 kg 和 1.3 kg。V0.0.2 只输出有证据的局部限制，缺少组合证据时不能宣称能搬运相应重量。

## 6. 单次装配与评估流程

### 6.1 输入与输出

| 辅助对象 | 内容 |
|---|---|
| AssemblyInput | 定义集、实现描述、绑定清单、活动 Body 快照、服务清单、准备用的运行上下文 |
| AssemblyReport | 身体作用域、验证错误与警告、成功时的实例集合、建立时版本。失败时不提供可消费的半套实例 |
| AssessmentContext | 当前活动 Body 快照、ProviderSnapshot 集合、服务状态、会话与评估时刻。必须来自可信的应用装配入口 |
| Assessment | instance_key、status、primary_reason、reasons[]、评估版本、evaluated_at、可选 valid_until |
| Requirement | name、major、min_minor、必需属性或范围、可选角色约束。不能直接指定厂家 |
| RequestAssessment | contract_match、input_validation、limit_match、availability、eligible、reasons[]。没有传入请求时不返回 eligible |

**接口分工**　CapabilityAssembler.validatePlan 接收静态输入，返回 ValidationReport。CapabilityAssembler.assemble 接收完成准备的上下文并返回 AssemblyReport。它们都不持有长期注册表。评估结果由 CapabilityInstance.assess 和 evaluateRequest 返回。调用方主动拉取当前快照，不能靠旧 Body 自证仍为活动身体。

### 6.2 装配顺序

1. 检查定义集合的唯一性和自洽性。检查实现类型及 export_id 是否存在、精确版本是否登记、选用的导出集合是否重复。
2. 按 body_id 与配置修订选择装配清单。校验 provider_id 唯一性，禁用项不生成实例。发现缺失角色、非法设备引用、服务契约错误或无效拓扑则报告所有可定位问题。
3. 只有 LOADED 快照时结束于预检。构建活动实例必须重新取当前 Body，确认 ACTIVE、有效 epoch 与目标身份。
4. 应用建立模拟 Provider 运行对象，逐项 prepare。准备失败的候选退役，整批不发布。已有设备运行状态异常但结构绑定合法时，仍可构造实例并记录不可用原因。
5. 按启用的 export 展开候选，仅保留该项所需依赖。验证候选没有额外设备、未授权角色、弱化的资源要求或伪造的定义。计算限制及资源声明，检查实例键冲突。
6. 发布前重查活动身份及 Provider generation。若仅运行版本变化则重新取快照评估。若作用域变化则弃用候选。成功后按操作名、版本、provider_id、export_id 升序返回。
7. 运行时查询只重算结果，不启动设备、不登记资源、不更改实例。无导出项与存在不可用实例必须分别报告。

**事务边界**　现有 BodyManager 先激活身体。V0.0.2 的原子性只适用于本轮能力集合。若新身体已经激活但 Provider 准备失败，返回“当前身体无有效能力集合”及原因，绝不能继续使用旧身体实例。只有 BodyManager 本身拒绝切换、原活动作用域未变时，旧集合才仍可重新评估。跨模块联合提交留给后续装配协调器。

### 6.3 就绪状态和判定优先级

按表从上到下选择主状态。除作用域不符必须立即终止之外，同一作用域内保留全部独立原因。相同优先级按 role、对象 ID、错误码排序。未发现阻塞原因时才返回 AVAILABLE。

| 优先级 | 状态 | 条件 | 处理 |
|---|---|---|---|
| 1 | STALE | 无当前活动身体、会话或 epoch 不符、配置修订不符、Provider 被替换或退役 | 旧引用只可审计，不向新设备转发 |
| 2 | UNAVAILABLE | Provider 故障、必需服务确认离线、设备确认失联、OFFLINE、DISABLED、SHUTTING_DOWN 或 FAULT | 记录具体依赖。禁止自动换实现 |
| 3 | UNKNOWN | 缺失当前状态、未完成准备或自检、证据过期、健康或活动 UNKNOWN、必需范围缺失 | 重新取证，缺值不能当成零或无限制 |
| 4 | RESTRICTED | WARNING 或 DEGRADED，缺少明确批准的降级策略 | 本版保守拒绝，保留原始诊断 |
| 5 | BUSY | 依赖设备 BUSY 或 STOPPING | 拒绝本轮新操作，可等待新快照 |
| 6 | AVAILABLE | 实现与依赖均就绪，必需限制明确，设备健康且空闲 | 允许进一步检查请求和组合约束 |

同一来源的状态序号和时间合法性由 V0.0.1 的状态入口保证。V0.0.2 读取版本，不重复处理原始事件。若某项策略声明 max_age_ms，必须使用同一单调时基，当前时间达到采样时间加有效期时即过期。时间在未来或无法对齐时为 UNKNOWN。基线模拟未配置自动心跳期限，失联来自显式模拟事件。无新快照时不能声称自动检测到了断线。

BodyHealth 作为整体诊断随结果返回。局部能力检查只关注本项依赖。身体处于 FAULT 时，独立相机仍可能满足局部条件。未来全局安全门仍有权拦截任务。关键设备的 required 标志不会使全部无关实例自动失效。

### 6.4 请求判断与错误语义

请求判断依次验证作用域、操作版本、必填输入、单位和类型、定义范围、实例范围、当前依赖。eligible 仅当所有适用检查都通过且状态为 AVAILABLE 时为真。参数不合法、版本不兼容和状态阻塞需要分字段返回。对已失效实例不再检查新身体的参数或限制。

| 情况 | 返回方式 | 示例 |
|---|---|---|
| 合法查询没有定义对应的导出 | 空集合及 NO_CAPABILITY | D 查询 arm.move |
| 有实现但当前不可用 | 保留实例和 Assessment | A 夹爪 FAULT |
| 参数不符合定义 | 请求校验失败，带字段路径 | 把宽度写为字符串或省略必填输入 |
| 参数合法但超出实例范围 | 请求拒绝并给出请求值、有效边界及来源 | 夹爪开度 0.11 m |
| 已装配实例所属代次失效 | STALE 与原始实例键 | 重建同 id 的 Provider |
| 输入上下文本身矛盾 | Result 返回 Error | 同一 provider_id 同时出现两份不同运行快照 |

### 6.5 错误与追踪

沿用现有 Error 的 code、module、message、path、related_id、details。额外的结构化证据保存在 Reason 中，包含 role、source_kind、source_id、expected、actual、unit、source_revision。不要把多个原因拼成无法检索的整段文字。

| 模块 | 建议错误码 |
|---|---|
| 定义 | CAPABILITY_DUPLICATE_KEY、CAPABILITY_INVALID_SPEC、CAPABILITY_VERSION_MISMATCH、CAPABILITY_INVALID_INPUT、CAPABILITY_INVALID_OUTPUT |
| 实现 | PROVIDER_UNKNOWN_TYPE、PROVIDER_DUPLICATE_ID、PROVIDER_EXPORT_UNKNOWN、PROVIDER_NOT_READY、PROVIDER_FAULT、PROVIDER_RETIRED |
| 装配 | BINDING_ROLE_MISSING、BINDING_DEVICE_UNKNOWN、BINDING_TYPE_MISMATCH、BINDING_TOPOLOGY_MISMATCH、BINDING_SERVICE_MISSING、BINDING_RESOURCE_MISSING |
| 限制 | LIMIT_UNKNOWN、LIMIT_UNIT_MISMATCH、LIMIT_EMPTY_INTERSECTION、OUT_OF_RANGE |
| 评估 | BODY_NOT_ACTIVE、BODY_STALE_EPOCH、PROVIDER_STALE_GENERATION、DEVICE_FAULT、DEVICE_BUSY、DEVICE_STATE_UNKNOWN、EVIDENCE_EXPIRED、SERVICE_OFFLINE |

成功记录至少应能还原定义键、实例键、设备引用、来源版本、限制计算过程和评估时间。拒绝记录应说明下一步是修复配置、等待状态、重新取证还是重新装配。

## 7. 类职责与模块依赖检查

| 设计问题 | 责任对象 | 禁止的做法 |
|---|---|---|
| 同一操作应接收什么输入 | CapabilityDefinition | 由厂商实现修改全局输入含义 |
| 哪些实现支持该操作 | ProviderDescriptor.exports | 通过 Device.category 猜测 |
| 当前实现选择哪台设备 | ProviderBinding | 依赖枚举顺序 |
| 具体范围来自哪里 | CapabilityInstance.effective_limits | 将计算值写回 DeviceDescriptor |
| 某个实例此刻可否作为候选 | Assessment | 保存可被任意模块写入的 available 布尔值 |
| 哪个候选成本较低 | 未来 StrategyResolver | Provider 自行替换已选实例 |
| 能否执行，谁持有资源 | 未来安全与资源模块 | 用 AVAILABLE 代替授权或租约 |
| 抓取是否成功 | 未来 WorldModel 与 Skill | 将 jaw.close 的接触反馈直接写成 Holding |

**演进约束**　新增同类型相机只需新增绑定。新增同契约的厂商驱动只需增加适配实现和绑定。双工具身体新增第三件工具需调整装配、资源和约束。新增具有不同操作语义的工具需要新增定义及 Provider。上述改变均不要求修改通用 Body 和 Device 的领域接口。

## 8. 四种身体的装配基线

### 8.1 模拟实现目录

下表是设计数据，尚未注册进程序。每个导出指向第 3.4 节的 1.0 定义。五个实现类型均使用 1.0.0 的模拟版本。装配清单以独立文件维护，计划名为 providers.json，避免改写已经通过验证的身体文件。此处只定义字段与内容，文件格式冻结留到实现阶段。

| 实现类型 | 本地 provider_id | 依赖映射 | export_id → 操作 |
|---|---|---|---|
| sim.rgbd | camera_provider | camera → camera_front，类型 camera.rgbd | capture → camera.capture |
| sim.vision | vision_provider | vision → sim_vision，服务契约 vision.infer 1.0，零直接设备 | observe → scene.observe |
| sim.serial_arm | arm_provider | arm → arm_main，类型 arm.serial | move → arm.move，hold → arm.hold |
| sim.parallel_jaw | jaw_provider | jaw → gripper_main，类型 gripper.parallel | open → jaw.open，close → jaw.close |
| sim.vacuum | cup_provider | cup → vacuum_main，类型 gripper.vacuum | on → vacuum.on，off → vacuum.off |

基线假设 sim_vision 已明确配置、状态 READY，相机模拟实现支持 rgbd 格式，工具限制来自各自设备文件。arm.hold 由模拟实现显式声明。不能把这些假设用于未验证的真机。服务无法读取相机设备，scene.observe 的输入帧由上层提供。

| 身体 | 启用的实现 | Provider 数 | 实例数 | 能力差异 |
|---|---|---:|---:|---|
| [A 夹爪](V0.0.1/robot_a.json) | camera、vision、arm、jaw | 4 | 6 | 具有 jaw.open 与 jaw.close |
| [B 吸盘](V0.0.1/robot_b.json) | camera、vision、arm、cup | 4 | 6 | 具有 vacuum.on 与 vacuum.off |
| [C 双工具](V0.0.1/robot_c.json) | camera、vision、arm、jaw、cup | 5 | 8 | 两套工具均可列出，共用同一机械臂 |
| [D 观察](V0.0.1/robot_d.json) | camera、vision | 2 | 2 | 无机械臂与工具实例 |
| [自定义探头](V0.0.1/robot_custom.json) | 显式空清单 | 0 | 0 | 身体合法，尚未声明能力。空清单与缺失装配文件须区分 |

### 8.2 完整实例追踪

| 项目 | C 的 jaw.close 示例 |
|---|---|
| 定义 | jaw.close，major 1，minor 0 |
| 身体 | robot_c，配置修订 1.0.0，示例 epoch 7 |
| Provider | jaw_provider，类型 sim.parallel_jaw，generation 2 |
| 实例键 | (robot_c, 7, jaw_provider, 2, close) |
| 设备引用 | (robot_c, 7, gripper_main)，节点 gripper_node，父节点 arm_node |
| 限制 | target_opening_m ∈ [0.02, 0.10] m。来源为 gripper_main 的 min_opening_m 与 max_opening_m |
| 补充能力指标 | 工具额定 max_payload_kg 为 1.2。此值不能单独代表物体搬运上限 |
| 资源 | 当前身体作用域内的 device/gripper_main，独占写，与 open 相同 |
| 请求 | target_opening_m 为 0.065。契约及实例范围通过，若自检、状态均正常则 eligible 为真 |
| 下一轮 | gripper_main 变为 BUSY，键保持，结果为 BUSY。vacuum.on 不因此改变 |
| 实现重建 | generation 变为 3。旧键 STALE，新键重新计算限制和就绪状态 |
| 换身体 | 切换 D 后全部 C 实例 STALE。D 的 camera_front 虽然同名，也不能复用 C 的引用 |

### 8.3 反例与边界

- A 的 camera_front 在身体配置中是非必需设备，仍是 camera.capture 的必需依赖。相机故障会使采集不可用。若 sim_vision 正常，scene.observe 仍可处理来源合法且仍有效的已有帧。没有有效帧时请求不能通过。
- 两个相机 Provider 支持同一 camera.capture，须返回两个不同实例。查询结果稳定排序，调用者明确选择。某一实现故障不能把请求悄悄改发给另一个实现。
- C 的夹爪与吸盘能分别声明操作。将 jaw.close 与 vacuum.off 组合成一次夹取和释放，虽然两项都存在，仍不满足同一工具约束。联合选择留给 StrategyResolver。
- 将两个探头声明为一项融合操作时，两台设备是同一个实例的两个角色。任一必需设备未知都会阻塞该项，不应拆成两个貌似独立的融合实例。

## 9. 验收矩阵

以下为待实现的测试要求。本次仅交付设计。涉及时间、故障和切换的场景使用模拟输入。涉及多臂或双目的反例需要后续增加测试夹具，不改写现有五份配置。

| 编号 | 范围 | 输入或操作 | 预期 |
|---|---|---|---|
| C01 | 定义 | 重复的精确定义键 | 拒绝，报告两处来源 |
| C02 | 定义 | 同名 1.0 和 1.1 共存 | 精确引用各自定义，不能覆盖 |
| C03 | 定义 | 请求最低 1.1，实例为 1.0 或 2.0 | 两者都不匹配 |
| C04 | 定义 | 声明必填默认值、重复字段、越界默认值 | 逐项拒绝 |
| C05 | 定义 | 输入缺字段、额外字段、非有限数或单位错误 | 拒绝并定位输入路径 |
| C06 | 定义 | jaw.close 到位但 contact 为假 | 允许有效操作反馈，不能推导持有 |
| C07 | 定义 | 只有 ACCEPTED 或缺实际反馈 | 不能认定操作完成 |
| C08 | 定义 | Pose 维度错误或四元数不合格 | 校验失败 |
| C09 | 装配 | 只加载 D，未激活 | 预检可用，禁止构造活动实例 |
| C10 | 装配 | A、B、C、D 加载相应清单并激活 | 依次得到 6、6、8、2 个唯一实例 |
| C11 | 装配 | 自定义身体明确指定空清单 | 成功返回空集合，不产生推测能力 |
| C12 | 装配 | 缺失装配文件或未知 Provider 类型 | 明确失败，不能当成空清单 |
| C13 | 装配 | 相同 provider_id 重复，或重复 export_id | 拒绝歧义，整批不发布 |
| C14 | 装配 | 角色未绑定、设备不存在、设备类型不符 | 分别指出缺失角色、设备和类型 |
| C15 | 装配 | 双目两个角色映射到同一设备 | 默认拒绝，除非规格明确允许共用 |
| C16 | 装配 | 工具不属于指定机械臂子树 | 拒绝并列出节点路径 |
| C17 | 装配 | 同一 Provider 导出开闭两个操作 | 两实例同一设备、同资源、不同 export_id |
| C18 | 装配 | 两个 Provider 提供同名操作 | 保留两实例，按稳定键排序 |
| C19 | 装配 | 零设备算法、服务契约缺失 | 不能因零设备就放行，报告缺失服务 |
| C20 | 装配 | 两个设备参与一个融合操作 | 两条引用、一个实例，任一故障均阻塞 |
| C21 | 限制 | 第 5.3 节开度交集 | 最终 [0.03, 0.09]，保留三条来源 |
| C22 | 限制 | 分别输入 0.03、0.09、0.091 m | 通过、通过、拒绝，实例身份不变 |
| C23 | 限制 | 必需限制缺失或单位冲突 | 前者 UNKNOWN，后者装配失败 |
| C24 | 限制 | 两个闭区间仅共享一个端点，另测不相交 | 前者保留单点，后者拒绝 |
| C25 | 限制 | 仅提供机械臂额定载荷 | 不能宣称实际可搬重量 |
| C26 | 状态 | A 的非关键相机故障 | 采集不可用，视觉服务与夹爪独立评估 |
| C27 | 状态 | Provider 处于 FAULT，设备健康 | 该实现关联实例全部不可用 |
| C28 | 状态 | 设备为 READY、HEALTHY、STOPPING | 结果 BUSY，不能用 isBusy 为假放行 |
| C29 | 状态 | 健康告警、降级或活动未知 | 依次为 RESTRICTED、RESTRICTED、UNKNOWN |
| C30 | 状态 | 正好达到有效期限、时间在未来 | 两项均拒绝使用过期或无效证据 |
| C31 | 状态 | 无关设备遥测更新 | 身体运行版本改变，未变绑定的实例键保持 |
| C32 | 状态 | 切换 A → B → A | 首次 A 的全部引用 STALE |
| C33 | 状态 | Provider 重建，设备 ID 和身体未变 | 仅该 Provider 旧代次失效 |
| C34 | 状态 | 新身体激活成功但实现准备失败 | 不发布半套集合，不沿用旧身体实例 |
| C35 | 状态 | 持有旧 Body 值，查询时当前已停用 | 返回 STALE，历史记录仍可读取 |
| C36 | 边界 | 重复执行同一只读评估 | 结果稳定，设备版本、资源占用和世界事实不变 |

## 10. 后续开发顺序与完成条件

| 顺序 | 建议模块 | 可独立验收的结果 |
|---|---|---|
| 1 | capability / definition | 先冻结 jaw.close 的名称、输入、输出和版本，完成定义自检与参数匹配。无需 Body 即可测试 |
| 2 | provider / descriptor 与 binding | 读取 A 的活动快照，解析 jaw 角色，验证设备、开度及资源声明。只有预检时不构造实例 |
| 3 | capability / instance 与 assembler | 同一个模拟夹爪实现产生 open、close 两实例。展示实例键、角色、资源和限制来源 |
| 4 | capability / assessment | 从现有模拟状态入口注入故障、忙碌和恢复。重新取快照，实例键不变，评估结果按规则变化 |
| 5 | adapters / sim 与应用装配 | 补齐相机、视觉、机械臂和吸盘。检查四种身体、空清单和多实现反例 |
| 6 | tests 与检查工具 | 执行 C01–C36，检查跨代次失效和只读性。为 V0.0.3 输出稳定实例和反向依赖输入 |

**完成门槛**　保持 V0.0.1 的 Device、Body 文件格式、状态写入路径和现有测试兼容。同一批定义可跨身体复用。每个有效实例都能追溯到精确契约、实现代次、依赖及限制来源。所有不适用结论可解释。全程无设备动作。注册中心、监听线程、动态插件、资源锁和真实硬件不列入本版验收。
