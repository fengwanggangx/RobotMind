# RobotMind V0.0.3｜能力注册中心、依赖索引与状态自动更新

**M1 第三阶段 · 详细设计评审稿 · 单进程虚拟身体 · 尚未实现**

[总体架构](RobotMind-V1.0.md) · [身体模型](RobotMind-V0.0.1.md) · [能力模型](RobotMind-V0.0.2.md) · [当前装配清单](../configs/providers.json)

**目标**　应用只提交设备、服务和装配变化，或推进模拟时钟。注册中心自动找出受影响的能力，调用现有评估逻辑，一次发布一致的查询结果。调用者无需知道某台设备背后有哪些能力，也无需手工刷新每个实例。

**验收主线**　双工具身体 C 有八个实例。夹爪故障时只重评 jaw.open 和 jaw.close，两项仍可查询并带有故障原因。替换夹爪 Provider 时只撤销原两项并登记新两项。切到 D 后仅剩两项，任何旧键都不能命中新身体。

[TOC]

## 1. 本版交付边界

| 设计问题 | 本版决定 | 直接约束 |
|---|---|---|
| 谁维护事实 | BodyManager 管身体与设备，Assembler 管 Provider，服务适配层管服务 | Registry 保存派生视图，不能反向改写源状态 |
| 谁判断能力 | 继续调用 CapabilityInstance.assess 和 evaluateRequest | 注册表不复制状态判定规则，不自行把错误转成 AVAILABLE |
| 谁触发更新 | CapabilityRuntime 串行接收命令，提交后同步处理变更。tick 负责时间推进和外部快照对账 | 无需后台线程。没有 tick 时，虚拟时间不自行流逝 |
| 如何找到受影响项 | 用实例的直接依赖反向索引，按实例键去重 | 禁止按整个 BodyHealth 一刀切，禁止把装配树当成运行依赖图 |
| 如何避免半更新 | 结构变更先构建候选集合，状态变更按批评估，再一次发布 | 同一快照里的实例、索引、评估、作用域和版本必须一致 |
| 如何发现漏更新 | 每次同步对比来源快照及版本，保留全量重建途径 | 增量指减少 assess 调用次数。现有 context 仍复制完整 Body |
| 是否自动选实现 | 查询保留全部匹配项，稳定排序 | 不自动切换实现，不加锁，不发动作，不承诺技能成功 |

不引入分布式注册表、数据库、动态插件加载、动作执行、资源租约、任务规划和跨进程事件总线。保留 V0.0.1、V0.0.2 原有独立用法及测试。旧用法本身不会自动同步新注册表。

## 2. 从现有实现到新模块

### 2.1 核心对象关系

```text
应用 / 模拟器
    │ 设备更新、身体切换、装配命令、服务状态、虚拟时钟
    ▼
CapabilityRuntime ────────────────────────── 单写入口
    ├── BodyManager → Body → Device          权威身体快照
    ├── CapabilityAssembler → IProvider      运行对象与精确绑定
    ├── ServiceStateStore                    服务状态
    └── CapabilityRegistry
          ├── RegistrySnapshot               已发布的只读版本
          │     ├── RegistryEntry × N
          │     │     ├── CapabilityInstance 不可变操作绑定
          │     │     └── Assessment         最近一次有效评估记录
          │     ├── DefinitionIndex          按操作名与版本查实例
          │     └── DependencyIndex          依赖与实例双向查询
          ├── UpdateCoordinator              比对来源、合并变化、组织重评
          ├── ExpirySchedule                 证据时间边界
          └── ChangePublisher                提交后通知
```

| 对象 | 与 Registry 的关系 | 生命周期与禁止事项 |
|---|---|---|
| Device | 以 DeviceRef 和角色被实例引用，设备状态是评估输入 | 不持有 Registry 指针，不实现“本设备有哪些能力”的第二套表 |
| Body | 限定当前实例集的身体 ID、配置修订与 epoch | 由 BodyManager 持有。历史 Body 值只作证据，不能证明仍处于活动状态 |
| Provider | 一个运行代次可导出多个实例，由 Assembler 持有 | Registry 不负责 prepare、retire，不保存实现裸指针。故障改变状态，退役改变成员身份 |
| CapabilityDefinition | 定义键提供检索与版本匹配依据 | 按精确版本引用。改变契约需重新装配 |
| CapabilityInstance | 每个有效作用域内的唯一注册单元 | 只能来自经校验的装配结果。状态变化不改写实例，不给实例添加可写 available |
| Assessment | 属于某个实例、某批输入的计算结果 | 结果与绑定分开存放，允许未受影响实例沿用旧证据 |
| 调用方 | 读快照、按实例键查状态、订阅变更 | 不持有可变索引，不直接写判断结果，不把排序第一项当成默认执行对象 |

### 2.2 对现有代码的衔接要求

| 已有入口 | 当前行为 | V0.0.3 接入办法 |
|---|---|---|
| [BodyManager](../include/robotmind/body/manager.h) 的 applyStateUpdate | 成功返回 Unit，拒绝过期序号或错误代次，成功后设备和身体各自递增版本 | 运行入口只在成功后记录受影响设备。无需让设备主动调用能力模块 |
| getActiveSnapshot | 返回独立 Body 值 | 每轮同步只取一次完整评估上下文，用当前身份核对作用域 |
| [CapabilityAssembler](../include/robotmind/capability/assembler.h) 的 assemble | 成功后已切换实现集合并退役旧对象 | 全量装配必须与全量发布配对，不能认为返回的是可回滚预览 |
| replaceProvider | 仅返回指定实现的新导出项 | 必须额外传递替换目标。局部报告即使为空，也表示该实现旧项全部撤销 |
| context(services, now, maxAge) | 汇总 Body、Provider 和服务值，带 session 和时钟 | 同批使用同一份。服务由本版运行入口托管，沿用统一 maxAge |
| [CapabilityInstance](../include/robotmind/capability/instance.h) | checkScope 检查运行身份，assess 产生状态与证据，evaluateRequest 还检查输入 | 读取 getDeviceRefs、getServiceRefs、getKey 等建立依赖。请求结果不得写成全局状态 |
| [ProviderSnapshot、ServiceSnapshot](../include/robotmind/provider/provider.h) | 前者有 generation 和 revision，后者只有契约、状态、修订与时间 | 不虚构服务 generation。服务换约必须识别为结构变化，同约服务重启按第 7 章处理 |

## 3. 身份、版本与一致性

### 3.1 逻辑键

| 类型 | 字段及唯一性 |
|---|---|
| RegistryScope | assembler_session、body_id、epoch、body_config_revision。例为会话 S、robot_c、7、1.0.0 |
| InstanceKey | 复用 body_id、epoch、provider_id、generation、export_id。只在所属会话内唯一 |
| InstanceHandle | RegistryScope 加 InstanceKey。供跨轮次保存、订阅和按键查询。严禁裸用 export_id |
| DefinitionBucket | name、major。桶内保存精确 minor 和实例键 |
| DeviceDependency | scope、device_id。由实例绑定的 DeviceRef 归一化得到 |
| ProviderDependency | scope、provider_id、generation。另以 provider_id 维护当前代次定位 |
| ServiceDependency | scope、service_id、精确服务契约。另有按 service_id 的宽索引，用于检测换约与缺失 |
| DeadlineKey | scope、instance_key、assessment_token。旧计时项不能唤醒新一代实例 |

键采用有类型字段逐项比较，禁止直接拼接字符串充当唯一身份。现有 InstanceKey 只有相等比较。若采用有序容器，必须补充外部字典序比较器。若采用散列表，哈希与相等比较必须覆盖完全相同的字段。不同依赖类别即便 ID 文本相同也必须相互隔离。

### 3.2 版本规则

| 标识 | 变化时机 | 用途 |
|---|---|---|
| session、epoch | 新装配器会话或新身体激活 | 身份隔离。进程重启不能沿用旧句柄 |
| body_config_revision | 身体静态配置改变 | 对应 Body.getRevision() 字符串，需重新装配 |
| body_state_revision | 身体状态被接受 | 对应 Body.getState().m_revision，标记本轮看到的源版本 |
| device_revision、provider_revision、service_revision | 各自来源更新 | 检测变化，不跨来源比较大小 |
| registry_revision | 每次成功发布可见数据时加一，同一 Runtime 生命周期内跨身体连续 | 读者识别快照、通知丢失与提交顺序。初始为 0 |
| structure_revision | 完整作用域、实例集合、静态绑定、依赖或索引结构改变时加一 | 查询方判定缓存的结构能否继续使用 |
| assessment_token | 某实例重评后替换的调度令牌 | 去除旧定时任务。不参与实例身份，不作为状态变化通知依据 |

一次提交最多递增一次 registry_revision。单纯推进时钟、空查询、重复事件或被拒绝的写入不递增。接受了新来源版本，即使可用状态相同，也要记录新证据并发布新快照，但可不发送状态变化通知。新版本可包含零个业务变化项。

**重要区别**　快照的 observed_body_revision 表示最近同步的身体版本。每个 Assessment.m_body_revision 保留真正调用 assess 时的身体版本。夹爪故障导致身体从 20 变到 21，未受影响的相机结果仍可保留 20。禁止给未经重评的记录伪造 21。判断其有效性要核对作用域、相关依赖证据与时间边界。

## 4. 类结构与接口

本章均为待实现的逻辑接口，不是 C++ 声明。R(T) 表示沿用 Result 的成功或结构化错误。首期可将内部协作类型设计为普通值对象或私有函数，无需为每个名称建立独立服务。

### 4.1 类与数据成员

| 类型 | 主要成员 | 单一职责 |
|---|---|---|
| CapabilityRuntime | body_manager、assembler、services、registry、clock、pending_changes、phase | 串行编排输入、获取同一时刻上下文、控制发布顺序 |
| CapabilityRegistry | published_snapshot、registry_revision、structure_revision、mode | 唯一发布者。校验报告、提交候选、提供只读接口 |
| RegistrySnapshot | scope、mode、两项修订、observed_body_revision、published_at、entries、definition_index、dependency_index、diagnostics | 不可变历史视图，可独立持有 |
| RegistryEntry | handle、instance、assessment、typed_evidence、assessment_token、next_check_at | 保持绑定、评估和时效依据一致 |
| DefinitionIndex | by_operation、按精确版本分组的键集合 | 合约筛选与稳定排序 |
| DependencyIndex | forward、by_device、by_provider_generation、by_provider_id、by_service_contract、by_service_id | 正向追踪及从变化源定位实例 |
| DependencySet | 设备、实现、服务的去重键，按角色保存引用证据 | 重复角色只触发一次重评，解释时不丢角色 |
| ServiceStateStore | 本作用域内的服务快照、最新修订、来源标记 | 接受服务状态，拒绝乱序和跨身体污染 |
| UpdateCoordinator | last_source_stamps、dirty_keys、pending_events、policy_version | 计算差异、合并触发原因、组织增量或全量重评 |
| ExpirySchedule | 有序到期项、按实例反查的当前令牌 | 为每个实例安排最早的下一次必要检查 |
| ChangePublisher | subscriptions、pending_batches、delivery_state | 只在发布之后发送不可变差异与重同步信号 |

应用拥有一个运行入口。构造顺序为 BodyManager、Assembler、服务状态、注册中心、调度与通知。析构先停止接收输入，再清空通知、定时项和活动快照，最后销毁 Assembler 与 BodyManager。历史快照只持有值或不可变共享数据，不延长驱动和实现对象寿命。

### 4.2 应用侧写入口

| 操作 | 返回 | 行为 |
|---|---|---|
| activateAndAssemble(bodyId, input, plan, now) | R(UpdateReceipt) | 先预检目标配置和绑定，再激活并建表。已有其他活动身体时按切换规则执行 |
| reload(input, plan, now) | R(UpdateReceipt) | 在同一身体内全量重装配。重新生成的 Provider 代次必须反映到所有实例键 |
| replaceProvider(input, singlePlan, now) | R(UpdateReceipt) | 只更换一个现存 Provider，强制核对旧代次和新报告范围 |
| withdrawProvider(providerRef, now) | R(UpdateReceipt) | 撤销该代次全部实例并退役运行对象，需要为现有 Assembler 补充受控退役接口 |
| applyDeviceUpdate(update, now) | R(UpdateReceipt) | 调用原 BodyManager 状态入口。被接受的变更在返回前完成同步或进入受限状态 |
| submitServiceState(scope, serviceId, snapshot, now) | R(UpdateReceipt) | 校验服务身份和时间，写入服务状态存储，刷新依赖项 |
| tick(now) | R(UpdateReceipt) | 对账 Provider 和其他源，处理到期证据。无需外部显式指定实例 |
| setMaxAge(optionalDuration, now) | R(UpdateReceipt) | 改变全局新鲜度策略，全量重算并重建调度 |
| deactivate(now) | R(UpdateReceipt) | 先受 BodyManager 空闲检查约束。成功后清空活动集合，退役实现，发布作用域失效 |
| recover(now) | R(UpdateReceipt) | 对账失败后用可信源重新构建。无法证明成员完整时要求重新装配 |

UpdateReceipt 至少含 source_accepted、published、mode、revision_before、revision_after、affected_count、evaluated_count、diagnostics。若源已提交但同步失败，必须让调用者知道源已经改变，禁止误导其重复提交原设备事件。

### 4.3 只读查询

| 接口 | 返回 | 精确语义 |
|---|---|---|
| snapshot() | RegistrySnapshot | 取最后已提交视图。允许诊断读取 EMPTY、PENDING 和 INVALID 状态 |
| get(handle) | R(RegistryEntry) | 精确匹配会话与代次。旧键绝不重定向 |
| find(minimum, filter) | R(QueryResult) | 同名同主版本且 minor 足够。默认含不可用项，可选 only_available |
| list() | R(RegistryEntry[]) | 活动集合全表，稳定排序。合法空装配返回空数组 |
| explain(handle) | R(Explanation) | 返回定义、Provider、设备节点、限制来源、资源、主因、全部原因和评估版本 |
| dependents(sourceKey) | R(InstanceHandle[]) | 按类型化来源反查受影响项，未使用的合法依赖返回空列表 |
| dependencies(handle) | R(DependencySet) | 返回绑定的真实直接依赖与角色 |
| evaluateRequest(handle, requirement, values, now) | R(RequestAssessment) | 运行入口先同步到 now，再对同一上下文调用实例原接口。输入拒绝不污染缓存 |
| subscribe(filter, observer) / unsubscribe(token) | SubscriptionToken / Unit | 订阅已提交批次。取消订阅幂等，订阅令牌与实例令牌分离 |

QueryResult 含 scope、registry_revision、matched_count、returned_count、items 和可选 explanation。匹配总数为零时，沿用 AssemblyReport.find 的 NO_CAPABILITY 语义。匹配存在但全部被可用性过滤时返回成功、零条和非零 matched_count。不能将暂时忙碌解释为没有能力。排序依次比较 name、major、minor、provider_id、export_id，再以完整键破平局。

读取历史快照没有任何副作用。实时查询统一由运行入口在读之前完成同步，快照本身不触发轮询。不得在更新提交过程中开放中间查询。若调用者只持有旧快照，其结果只代表该版本，禁止作为当前能力凭证。

## 5. 依赖索引

### 5.1 建表依据

对每个 CapabilityInstance 只读取其最终绑定结果。通过 getKey 取得所属 Provider，getDeviceRefs 取得设备角色与节点，getServiceRefs 取得服务角色与精确契约，getDefinitionKey 取得检索键。索引不解析 JSON、不依据名称前缀推断依赖、不重新执行 Provider 的角色选择。

| 索引 | 键 → 值 | 主要用途 |
|---|---|---|
| entries | InstanceKey → RegistryEntry | 精确读取。整个表限定在当前 scope |
| by_operation | (name, major) → 有序的 minor 与实例键 | 兼容性筛选，保留多实现 |
| forward | InstanceKey → DependencySet | 说明来源、撤销时清理全部反向边 |
| by_device | DeviceDependency → 实例键集合 | 设备状态变化 |
| by_provider_generation | ProviderDependency → 实例键集合 | 同一实现运行故障、精确退役 |
| by_provider_id | (scope, provider_id) → 当前 generation 与实例键集合 | 单实现替换，防止按旧事件误删新一代 |
| by_service_contract | ServiceDependency → 实例键集合 | 同约服务状态变化 |
| by_service_id | (scope, service_id) → 实例键集合 | 服务消失、恢复、换约时命中原绑定 |
| resource_usage，可选 | 资源键 → 实例键集合 | 仅用于解释共享资源。不得参与首版就绪传播 |

**正反索引不变量**　每条正向依赖都必须有对应的反向边，反向边必须指向有效条目。重复引用同一设备的多个角色只产生一条反向边。不同 Provider 控制同一设备时保留多个实例键。逻辑 ID 定位索引必须同步更新，不能只维护精确版本索引。

设备安装祖先、资源冲突和参数数据流不自动形成状态依赖。一个操作确实需要两个设备时，必须在导出项中明确绑定这两个角色。首版只有来源到实例的一跳传播，禁止 Provider 互相调用形成递归能力依赖。

### 5.2 以身体 C 为例

下表以[实际装配清单](../configs/providers.json)为准，省去同一作用域内重复的 session、epoch 和 generation。正式索引必须保留这些身份信息。

| 变化源 | 直接受影响的操作 | 重评数 | 不应跟随变化的示例 |
|---|---|---:|---|
| 设备 camera_front | camera.capture | 1 | scene.observe 只依赖视觉服务，帧有效性在请求时判断 |
| 设备 arm_main | arm.hold、arm.move | 2 | jaw.close、vacuum.on 不因装配祖先而自动加入 |
| 设备 gripper_main | jaw.close、jaw.open | 2 | vacuum.off、vacuum.on |
| 设备 vacuum_main | vacuum.off、vacuum.on | 2 | 两个夹爪操作 |
| 服务 sim_vision | scene.observe | 1 | camera.capture |
| 实现 camera_provider | camera.capture | 1 | scene.observe |
| 实现 vision_provider | scene.observe | 1 | camera.capture |
| 实现 arm_provider | arm.hold、arm.move | 2 | 工具操作 |
| 实现 jaw_provider | jaw.close、jaw.open | 2 | 吸盘操作 |
| 实现 cup_provider | vacuum.off、vacuum.on | 2 | 夹爪操作 |

C 基线共有 8 条实例记录、7 条设备到实例边、8 条 Provider 到实例边、1 条服务到实例边。主依赖边合计 16 条，不含按逻辑 ID 建立的辅助索引和定义桶。gripper_main 与 jaw_provider 同时变化时，命中集合的并集仍是两项。再加 sim_vision 则重评三项。

**为什么机械臂故障后夹爪仍可能显示 AVAILABLE？**　当前夹爪契约表达局部开闭能力。机械臂失效会阻止组合搬运方案，但不能凭装配关系认定夹爪控制器也失效。若某型号夹爪必须经臂控制板通信，应在其 Provider 导出项显式增加控制板依赖，重新装配后索引自然覆盖。

### 5.3 变更接口与复杂度

| 内部接口 | 语义 |
|---|---|
| build(entries, scope) | 以空索引构建新表，拒绝重复键、跨代次引用、无对应 Provider 的条目 |
| attach(instance) | 在候选表中建立定义桶、正向依赖和全部反向边。禁止对活动表逐步写入 |
| detach(key) | 按 forward 删除各桶中的该键，空桶清理。旧事件在身份校验阶段丢弃 |
| collectAffected(changes) | 对设备、服务和实现变化求并集，合入到期键，去重后稳定排序 |
| verify(entries, scope) | 逐项检查正反边、引用范围及定义桶。结构提交前必须通过 |

设 N 为实例数、E 为直接依赖边数、K 为受影响实例数。使用散列结构时全量建表预期 O(N+E)，另计输出排序。状态批次只执行 K 次 assess，收集成本与命中的边数有关。首期允许结构更新复制整表以保证一致性，状态更新可先使用值快照。每次 context 的设备与实现快照采集、版本对账、复制成本需单独统计，不能宣称整条路径只有 O(K)。

## 6. 注册、替换、撤销和身体切换

### 6.1 注册中心工作模式

| mode | 含义 | 查询行为 |
|---|---|---|
| EMPTY | 当前无活动身体 | 实时请求返回 BODY_NOT_ACTIVE |
| PENDING | 已有活动身体，尚未形成可信的能力集合 | 拒绝可用性查询，允许读取状态和失败原因 |
| READY | 已完整装配并评估，可能有零个实例 | 正常查询。READY 不代表每个实例 AVAILABLE |
| INVALID | 身份或来源一致性无法保证，或源已更新而派生提交失败 | 禁止返回旧 AVAILABLE。仅允许诊断和恢复 |
| CLOSED | 已停止运行 | 拒绝新输入，历史快照依然可读 |

PENDING 是可观察的安全状态，不等于正在逐条构表。若整个切换在同一轮顺利完成，可直接发布新 READY。允许从 READY 切到另一个 scope 的 READY，但必须发出 ScopeChanged。不得有一个版本同时包含两个 epoch 的实例。

### 6.2 整批注册

1. 应用验证目标 Body 和 ProviderPlan，调用现有 validatePlan。纯静态错误不改变原作用域。
2. 获得活动 Body 后调用 assemble。仅接收成功报告，明确标记为 FullReplace。即使原来已登记相同定义，也要按实际 generation 重新检查。
3. 取得装配后的 context。检查每个实例的 checkScope、完整键唯一性、定义版本、角色、资源和引用。装配报告与当前绑定的启用导出项应一一对应。
4. 构建所有索引，逐项调用 assess，初始化证据和调度。设备异常是有效的不可用结果，不能因此丢掉实例。若首次评估就出现意外 STALE，视为装配上下文已改变，停止发布。
5. 发布前核对来源身份，禁止在此期间运行用户回调。通过后原子替换快照，记录版本变化，最后生成通知。
6. 明确空装配可发布 READY 且 count 为 0。任何解析错误、未知实现或缺失文件都不得被解释为空清单。

### 6.3 单 Provider 替换

内部登记命令必须区分 FullReplace、ReplaceProvider、WithdrawProvider、ClearScope。AssemblyReport 本身不携带差量语义，禁止通过数组长度推断。ReplaceProvider 命令应带 scope、provider_id、expected_generation、目标配置和预期结构版本。

| 时点 | C 上更换 jaw_provider 的结果 |
|---|---|
| 提交前 | 假设旧 generation 为 4，所有八项可见 |
| 准备 | 验证原目标存在、代次匹配，拒绝同时更换多个 Provider 的单项请求 |
| 替换成功 | Assembler 返回新 generation 下的两项。新值只要求与旧值不同且按来源单调增加，不假定恰好加一 |
| 候选表 | 删除旧两项及其所有边、到期项，保留其余六项。插入新两项并评估。若同时有其他来源变化，同批处理 |
| 发布后 | 共八项。旧键查得 STALE，新键可查。不产生给其他六项的伪状态变化 |
| 新实现只导出 open | 同样先删除全部旧项，再登记一项，最终七项。不得保留旧 close |

新增 Provider 首版可以通过全量 reload 完成，代价是已有实现也会生成新代次。只替换已有 Provider 时必须走局部路径。Provider 进入 FAULT 不撤销实例，退役才撤销。显式撤销还要更新实际装配意图，防止下次自动对账把已退役项重新加入。

### 6.4 事务边界与失败处理

| 已发生的事实 | 正确处理 |
|---|---|
| 预检不通过或 BodyManager 因忙碌拒绝切换 | 原身体和实现未变，保留旧 READY。返回失败原因 |
| 同身体中 prepare 失败，原实现仍在 | 丢弃候选，与当前快照核对后继续旧集合 |
| 切到新身体成功，后续 assemble 失败 | 清除旧 scope、索引、计时和缓存，发布新 scope 的 PENDING，禁止继续使用旧项 |
| Assembler 已成功替换并退役旧实现，Registry 建表失败 | 原实例物理身份已经失效。发布 INVALID，隔离旧表，重新装配或从可信完整清单恢复 |
| 设备状态已被 BodyManager 接受，增量评估出错 | 立即尝试同一上下文全量重评。仍失败则 INVALID，保留 source_accepted 标记，禁止回滚设备事实 |
| 同一身体 ID 再激活 | 以当前 epoch 判断。同一活动项的幂等激活无变化，停用后重激活必须换作用域 |
| 当前身体停用 | 清除活动索引和计时，显式退役原实现，发布 EMPTY，旧通知只用于审计 |

本版优先兼容现有 Assembler 的“先切换、后返回报告”行为。跨模块不会天然形成事务。若未来需要无间隙热替换，需单独设计 prepare、commit、abort 接口，本版不作该保证。

## 7. 自动更新机制

### 7.1 触发源与一致性保证

| 触发源 | 如何获知 | 定位与动作 |
|---|---|---|
| 设备状态提交 | Runtime 包装 applyStateUpdate，成功后立即同步 | 以设备 ID 命中 by_device。所有被接受的版本变化都要重评，不能只比较健康状态 |
| Provider 自身变化 | 每个 tick 和实时查询前通过 context 比对 ProviderSnapshot | 同 generation 的 phase、revision 或采样时间变化命中该实现。换代必须走结构更新 |
| 服务状态提交 | submitServiceState 接受后同步 | 同约 online 变化只重评相关项。服务条目暂缺为 UNKNOWN，明确离线为 UNAVAILABLE |
| 契约变化 | 服务同 ID 不同精确契约 | 用 by_service_id 查原实例，保留 STALE 诊断并要求重新装配。不能把新版本静默塞给旧绑定 |
| 时间边界 | 运行入口调用 tick(now)，或实时查询前推进虚拟时钟 | 只提取当前令牌且到期的实例，无变化也能触发过期 |
| 身体、实现身份变化 | 每次同步先核对 session、BodyId、epoch、Provider 集合及 generation | 身体改变则整表失效。未通过入口的 Provider 增删或换代须重新获取完整装配结果 |
| 更新遗漏或绕过入口 | 当前来源快照与上一次成功发布的来源记录不一致 | 同作用域下通过逐来源差异补算。身份、成员不确定时停止输出并重建 |

同步动作由提交入口自动触发，普通应用无需逐个调用 assess。对外部独立改变的 Provider，本版承诺最迟在下一次 tick 或实时读取前反映。程序没有运行事件循环时不能承诺墙钟毫秒级响应。每次 tick 只能看到当前终值，若某实现两次轮询之间故障后又恢复，单靠轮询无法重建故障历史。需要完整历史的来源必须逐条上报、按序审计。

### 7.2 变更封装和去重

SourceChange 包含 kind、scope、source_key、source_revision、sample_time、received_at、sequence、cause 与可选关联 ID。变更只指示“哪里可能变化”，最终评估读取可信快照。不能将事件里的 available 值直接写入注册表。

- 设备事件的原始 source、seq 和时间校验交给 BodyManager。Registry 使用接受后的设备 revision，不能把设备事件序号与身体版本混为一谈。
- Provider 的对账字段至少包括 id、epoch、generation、phase、revision、sample_time。相同版本且内容相同的通知丢弃。相同版本内容冲突时记录协议错误，重取可信状态，不能继续沿用旧 AVAILABLE。
- 服务同一身份的 revision 必须单调递增，sample_time 不得倒退。相同版本相同内容为幂等。服务重启后若版本从零开始，要求显式重置来源并重建相关 Provider 绑定，不能把版本回退当作一次普通更新。
- 旧会话、旧身体、旧代次的事件只记审计，不删除新条目。来源版本跳跃时以当前完整快照对账。缺少可靠快照则进入 INVALID。
- 一次公开写调用默认构成一批。多个来源可在同一次 tick 中共同命中。结构变化先处理，运行状态只作用于新表中仍存在的实例。多条输入的审计记录不能因合并最终状态而删除。

### 7.3 一轮同步步骤

1. **固定时间。** 接收非递减的虚拟毫秒时间。时间回退直接拒绝，不改变已发布版本。先处理已到达的身份与生命周期变化。
2. **取得上下文。** 由 Assembler.context 取得本轮唯一 AssessmentContext。对照当前注册作用域，先处理无身体、换身体、Provider 集合异常等情况。
3. **建立候选结构。** 若有完整或局部报告，在副本中按第 6 章更新成员和索引。收集新增项，移除被撤销键的计时令牌。
4. **定位变化。** 比较设备、实现和服务的当前证据与上次记录，合入显式事件、策略改变及到期项。使用所有相关反向桶求并集。与候选表有效键取交集，加入新增实例。
5. **重评。** 受影响键稳定排序，每个键仅调用一次 assess。保留所有 Reason 和 typed_evidence，不复用请求参数。记录最早未来检查时间。
6. **失败保护。** 检查源身份、候选索引与评估结果。错误结果与合法的 UNAVAILABLE 有明确区别。不能完成可靠增量时执行全量核对。仍不可信则隔离。
7. **提交。** 原子替换本轮快照、来源记录及调度状态。只在数据变化时增加版本，生成单一 ChangeBatch 和 UpdateReceipt。
8. **通知。** 结束写入阶段后交付已提交的差异。回调再次请求写入时延至下一轮。禁止回调在构表期间读取候选数据。

### 7.4 到期调度与时钟

沿用现有 m_max_age 的统一时限语义。基线默认关闭，启用时取正整数毫秒，0 拒绝。设备依据 m_last_update，Provider 与服务依据自身 sample_time。当前模拟 Provider 只有准备时刻的采样值，启用时限后若无新自检证据，它也会过期。不能用轮询时间冒充新的自检或设备采样。

| 样本情况 | 当前处理 | 下一次调度 |
|---|---|---|
| 时间有效，启用 maxAge | now 小于 sample_time 加 maxAge 时有效 | 到达边界立即检查，等于边界即过期 |
| 已过期 | 由 assess 返回 UNKNOWN 或更高优先级状态，保留证据原因 | 不得把过去的时间重新压入队列，等待新证据或其他未来边界 |
| 采样时间在未来 | 当前为 UNKNOWN | 在可信来源允许保留该样本时，安排 sample_time 重新检查 |
| 时间缺失 | UNKNOWN | 等待新来源状态，不忙等 |
| maxAge 关闭 | 不因自然老化失效，未来样本仍不能放行 | 只保留未来样本的重新检查点 |
| 加法会超过时间类型上限 | 使用经校验的差值比较，不允许整数回绕 | 超出可表达时间的边界不入队，保留诊断 |

**不能直接复用 valid_until 作为唯一调度依据。** 现有 assess 将所有可计算的期限取最小值，其中可能已有过期值。调度器应从实例实际引用的设备、Provider 与服务采样记录中，逐一求出严格大于 now 的最早边界。时效检查逻辑建议与现有评估函数抽取为共用规则。调度器只决定何时重评，最终状态仍由 assess 产生。

每个实例最多有一个有效调度令牌。推荐有序集合加按键反查，也可用最小堆与失效令牌。重评后替换令牌，撤销时取消，换身体时清空。若选择惰性删除，物理队列超过有效项两倍加 64 时重建。时间一次跨过多个边界时按当前 now 直接重评一次，不回放没有实际观测的中间状态。

**边界例子**　maxAge 为 100 ms，夹爪 Provider 在 10 ms 自检，设备在 40 ms 更新。109 ms 时有效，110 ms 实现先过期，整个实例 UNKNOWN。下个检查点为 140 ms，而不是再调度 110 ms。若 120 ms 时收到新的实现自检，设备未过期，状态可恢复。140 ms 时设备过期，再次变为 UNKNOWN。若 139 ms 设备更新，则旧 140 ms 令牌失效，下一边界改为 220 ms。

### 7.5 可用性规则

| 优先级 | 结果 | 注册中心处理 |
|---|---|---|
| 1 | STALE | 身份失效或服务契约被替换。旧作用域记录只供历史查询 |
| 2 | UNAVAILABLE | 设备或实现故障、确认离线等。保留成员及具体原因 |
| 3 | UNKNOWN | 缺证据、未就绪、过期、必要限制未知 |
| 4 | RESTRICTED | 告警或降级。首版拒绝普通请求 |
| 5 | BUSY | 正在工作或正在停止。不得自动换实现 |
| 6 | AVAILABLE | 具备局部依赖条件，尚需逐次参数与后续执行校验 |

业务状态按 V0.0.2 原规则决定。只缓存不带请求的 Assessment。请求的目标开度、位姿、帧时效、对象与参数单位必须逐次验证。某次请求超出范围时不改变 registry_revision、实例身份或可用性，除非读前同步确实发现了新的来源变化。

## 8. 快照、通知与异常恢复

### 8.1 变更批次

ChangeBatch 包含 scope_before、scope_after、revision_before、revision_after、structure_revision、committed_at、trigger_ids、changes 和可选 requires_resync。每条变化含类型、旧键、新键、原状态、新状态、原因及证据版本。订阅者可按定义、Provider、设备、事件类型筛选。

| 事件 | 触发条件 | 防止误报 |
|---|---|---|
| ScopeChanged | 激活、切换或停用 | 批内先交付作用域变化，再交付移除及新增 |
| Removed / Added | 完整实例键消失或出现 | 代次替换按先移除后新增，禁止发成同一实例恢复 |
| AvailabilityChanged | 同键的主状态改变 | 一轮内只报告提交前与提交后的差异，同时保留全部新原因 |
| ReasonsChanged | 主状态未变但原因集合发生语义变化 | 以状态、角色、源 ID、错误码比较，忽略纯时间和版本漂移 |
| EvidenceRefreshed | 只有证据版本、采样或期限变化 | 默认订阅不发送，诊断订阅可选 |
| RegistryInvalidated / ResyncRequired | 视图不可用、通知丢失或订阅队列溢出 | 告知订阅方重取快照。不得伪造某个设备已故障 |

同一批先按作用域、移除、新增、状态、原因、证据排序，各组内部按实例稳定键排序。新增项携带初始状态，不重复发状态变化。通知发生在提交之后。订阅者异常只影响自身交付，记录错误并继续其他订阅者，不能撤销提交。

快照版本可以因订阅过滤自然跳号，不能仅凭跳号断言事件丢失。需要可靠消费时，订阅令牌维护独立 delivery_sequence，从 1 开始。订阅初始化在同一串行轮次取得基线快照和后续订阅令牌。首期同步有序投递，慢回调应由适配层另行排队。若采用有界队列，溢出必须触发明确的重同步标志，禁止静默遗失更新。

### 8.2 查询一致性与诊断

- 一次查询只使用一个 RegistrySnapshot。调用者若需多次查询期间版本不变，应固定同一快照。跨版本保留的句柄在使用前必须重新核对。
- 状态记录中的 m_versions 是现有展示字段，不能直接充当类型化依赖键。RegistryEntry 单独维护来源类别、完整身份、版本、采样时间与有效期，避免角色名及 ID 拼接冲突。
- 更新阶段禁止外部回调和设备 I/O。若发生重入写请求，返回延迟处理回执或明确拒绝。单个实现只能选择一种行为。首版选择延迟入下一轮，不在原回调中递归执行。
- 对账发现 index 不完整时，先从有效实例重建索引并全量评估。若实例清单本身已不可信，重新获取成功的完整装配结果后再恢复 READY。
- 诊断记录应包含触发源、原始输入序号、受影响键数、实际评估次数、免重评数量、构表耗时、到期项数、全量回退次数、拒绝或隔离原因。首版以可测试计数为准，不承诺特定机器上的实时性能。

### 8.3 错误契约

| 错误码 | 场景 | 调用方动作 |
|---|---|---|
| BODY_NOT_ACTIVE、BODY_STALE_EPOCH | 无活动身体或旧身体句柄 | 读取当前 scope |
| NO_CAPABILITY | 当前 READY 下没有兼容操作 | 查询其他定义或改变方案 |
| REGISTRY_PENDING、REGISTRY_INVALID、REGISTRY_CLOSED | 当前不能提供可信结果 | 查看诊断，等待装配或恢复 |
| REGISTRY_REVISION_CONFLICT | 结构写入基于过时版本 | 重新读结构后再决定 |
| REGISTRY_DUPLICATE_INSTANCE、REGISTRY_SCOPE_MISMATCH | 重复键或跨作用域数据 | 拒绝候选，核对来源是否已改变 |
| REGISTRY_INDEX_INCONSISTENT | 正反依赖或定义桶不一致 | 从可信成员全量重建 |
| PROVIDER_STALE_GENERATION、PROVIDER_RETIRED | 旧实现引用 | 重新查找，不自动转发 |
| SERVICE_STALE_UPDATE、SOURCE_VERSION_CONFLICT | 服务回退或同版本不同内容 | 丢弃旧事件或重新对账 |
| CLOCK_REGRESSION、INVALID_MAX_AGE | 虚拟时间倒退或时限非法 | 拒绝本次输入，不改变策略 |
| RESYNC_REQUIRED | 订阅缺口 | 重新取得最新快照与订阅基线 |

## 9. 运行轨迹示例

假设已激活 C，运行代次为 7，五个实现均健康，未设置自动过期。R 表示 registry_revision，S 表示 structure_revision。下表每行是一轮独立提交，未列出的状态保持不变。

| 轮次 | 输入 | R / S | 当前实例 | assess 次数 | 结果 |
|---|---|---|---:|---:|---|
| 1 | 首次成功装配 C | 1 / 1 | 8 | 8 | 八项 AVAILABLE |
| 2 | gripper_main 进入 BUSY | 2 / 1 | 8 | 2 | 夹爪开闭两项 BUSY |
| 3 | 同一设备提交重复序号 | 2 / 1 | 8 | 0 | BodyManager 拒绝，无通知 |
| 4 | 夹爪确认空闲并上报 FAULT | 3 / 1 | 8 | 2 | 两项 UNAVAILABLE |
| 5 | 仅刷新夹爪温度，故障未消除 | 4 / 1 | 8 | 2 | 原状态不变，仅证据更新 |
| 6 | 自检确认健康且空闲 | 5 / 1 | 8 | 2 | 两项恢复 AVAILABLE |
| 7 | 只替换 jaw_provider | 6 / 2 | 8 | 2 | 旧两项移除，新两项加入 |
| 8 | 旧 generation 的故障通知迟到 | 6 / 2 | 8 | 0 | 审计留痕，无状态变化 |
| 9 | sim_vision 确认离线 | 7 / 2 | 8 | 1 | 仅 scene.observe 不可用 |
| 10 | 切到 D 且新作用域服务初始化健康 | 8 / 3 | 2 | 2 | 旧八项失效，新两项可用 |

本表的 assess 次数仅统计注册中心缓存重评，不包括外部逐请求的 evaluateRequest，也不将输入快照复制计为评估。正确性优先于减少重评次数，遇到身份冲突时必须执行安全回退。

## 10. 验收矩阵

以下为未来实现的验收规格，并非测试运行结果。用例默认每轮只注入表中指定的变化。模拟 Provider 需增加可控的自检时间、运行故障及版本输入。多设备、多实现、索引故障和通知缺口采用独立测试夹具。

| 编号 | 范围 | 输入 | 预期 |
|---|---|---|---|
| R01 | 装配 | 首次登记 A、B、C、D、custom | 实例数依次为 6、6、8、2、0，空表为 READY |
| R02 | 装配 | 未激活时查询 | EMPTY，返回 BODY_NOT_ACTIVE |
| R03 | 装配 | 报告含重复 InstanceKey | 拒绝整批，返回冲突键 |
| R04 | 装配 | 将旧 epoch 实例混入候选 | 拒绝，不产生跨身体索引 |
| R05 | 查询 | 同一操作两个实现和两个次版本 | 按最低版本筛选，全部合格实现稳定排序 |
| R06 | 查询 | 存在兼容项但全部忙碌 | matched_count 非零，可用列表为空 |
| R07 | 查询 | D 请求 jaw.close | NO_CAPABILITY，区别于暂不可用 |
| R08 | 查询 | C 请求开度 0.11 m | OUT_OF_RANGE，状态及版本不受该请求改变 |
| R09 | 索引 | 构建 C 的完整依赖表 | 8 个实例，设备、Provider、服务主边分别 7、8、1 |
| R10 | 索引 | 夹爪开闭共享设备 | 一个设备桶包含两个不同实例键 |
| R11 | 索引 | 同一实现的两个角色合法共用设备 | 正向保留角色，反向只命中一次 |
| R12 | 索引 | 一个融合操作依赖两台设备 | 任意一台变化均命中该项，同时变化仅评估一次 |
| R13 | 索引 | 两个 Provider 共用设备 | 设备故障影响两实现，单实现故障仅影响本实现 |
| R14 | 索引 | 臂状态变化且工具仅有安装关系 | 只重评 arm.move 和 arm.hold |
| R15 | 索引 | 模拟删除一条反向边 | verify 检出并从可信实例重建 |
| R16 | 更新 | C 夹爪 BUSY → STOPPING → IDLE | 每轮两项重评，前两轮保持 BUSY，第三轮恢复 |
| R17 | 更新 | A 非关键相机确认失联 | 仅相机采集 UNAVAILABLE，视觉服务独立 |
| R18 | 更新 | 服务暂缺、显式离线、恢复 | 依次为 UNKNOWN、UNAVAILABLE、AVAILABLE |
| R19 | 更新 | 同 ID 服务契约改变 | 原实例 STALE 或隔离待重装，不能静默换约 |
| R20 | 更新 | 设备和 Provider 同一批命中夹爪 | 两项各评估一次，保留多来源原因 |
| R21 | 更新 | 设备仅更新有效遥测 | 运行证据更新，结构版本不变，不发恢复通知 |
| R22 | 更新 | 设备拒绝旧序号 | 无重评，无注册版本变化 |
| R23 | 更新 | 未经过统一入口的合法设备更新 | 下一次对账检出并刷新，不能永久漏更新 |
| R24 | 更新 | 同版本不同服务内容 | 诊断并重取可信状态，无法确认则隔离 |
| R25 | 时间 | maxAge 关闭且时间推进 | 不因自然老化触发重评 |
| R26 | 时间 | 样本期限前一毫秒和恰好到期 | 前者有效，后者 UNKNOWN |
| R27 | 时间 | 实现和设备先后过期 | 只调度未来边界，不在过去的最小期限空转 |
| R28 | 时间 | 到期前更新某一来源 | 旧令牌失效，按所有来源重算下一检查点 |
| R29 | 时间 | 跨多个期限一次推进 | 每个受影响键最多重评一次 |
| R30 | 时间 | 未来样本、缺时标、时间倒退、期限溢出 | 来源不能误放行，倒退被拒绝，溢出不回绕 |
| R31 | 时间 | maxAge 从关闭改为开启，再关闭 | 两次均全量重评并重建调度。零时限被拒绝 |
| R32 | 替换 | C 局部替换 jaw_provider | 保留其他六项身份，只更新目标两项 |
| R33 | 替换 | 两项导出变为一项，再变成零项 | 最终实例数 7、6，旧索引及计时项全部清除 |
| R34 | 替换 | 迟到的旧 generation 退役事件 | 不能删除新实例 |
| R35 | 替换 | 同身体准备阶段失败 | 核实旧实现尚在后保留原表 |
| R36 | 替换 | 实现已提交但新索引失败 | 进入 INVALID，禁止旧结果继续可用 |
| R37 | 切换 | 忙碌时切换被拒绝 | 原作用域和当前实例保留 |
| R38 | 切换 | A → B → A，三次激活成功 | 首轮 A 句柄均失效，逻辑 ID 重复无影响 |
| R39 | 切换 | 切到新身体后装配失败 | 新作用域 PENDING，旧表仅供审计 |
| R40 | 切换 | 停用后收到旧设备及过期事件 | 保持 EMPTY，活动索引为空 |
| R41 | 通知 | 状态未变但来源故障原因增加 | 发布 ReasonsChanged，保留全部原因 |
| R42 | 通知 | 回调发起写入，另一订阅者抛异常 | 下轮处理写入，其余订阅者仍看到完整提交 |
| R43 | 通知 | 订阅过滤导致版本跳号 | 不误报丢失。真实投递缺口触发重同步 |
| R44 | 恢复 | 状态源已提交而增量评估报错 | 全量恢复或隔离，回执明确源已接受 |
| R45 | 一致性 | 保存旧快照后提交新状态 | 旧视图不变，新视图条目和索引同一版本 |
| R46 | 一致性 | 随机重放设备、服务、替换与时钟变化 | 每轮增量结果与同一上下文全量重算一致 |

### 增量正确性对照

测试方在同一个上下文中另行遍历所有实例，逐项调用 V0.0.2 的 assess，作为全量对照。每轮比较实例集合、精确定义、主状态、规范化原因、依赖版本、有效期限和正反边。对未重评条目的 evaluated_at 和旧 body_revision 允许不同，前提是相关依赖指纹与时间判断一致。对照过程不得复用被测反向索引，也不计入运行时重评次数。

用固定种子与虚拟时钟记录失败轮次、原始输入、当前作用域、受影响键及第一个差异。至少覆盖空表、一个设备对应多个实现、一个实例含多项依赖和重复替换。所有新测试通过的同时，V0.0.1 的 T01–T28 和 V0.0.2 的 C01–C36 必须保持通过。

## 11. 后续编码顺序与交付门槛

| 阶段 | 计划模块 | 退出条件 |
|---|---|---|
| 1 | RegistryScope、RegistryEntry、RegistrySnapshot、DefinitionIndex | 读取现有完整装配结果，A 到 D 与 custom 可稳定列出和筛选 |
| 2 | DependencyIndex、verify、解释查询 | C 的 16 条直接依赖边可双向核对，能回答夹爪故障影响哪些实例 |
| 3 | CapabilityRuntime、UpdateCoordinator、ServiceStateStore | 受控写入自动同步，来源状态与缓存一致，重复更新不重评 |
| 4 | ExpirySchedule、时效策略 | 无新设备事件也能在 tick 到期时更新，旧定时项不能影响新代次 |
| 5 | Provider 撤销接口、局部替换、切换和恢复 | 完成第 6 章的全部失败路径，不发布混合快照 |
| 6 | ChangePublisher、检查工具、回归与全量对照 | R01–R46 逐项核验，保留自动化运行结果与失败追踪信息 |

**建议的第一个实现切片**　让 CapabilityInspector 使用现有 C 装配报告创建只读注册表，反查 gripper_main 得到两个键。通过原有模拟状态入口注入一次故障，观察八条记录仍在、重评数为二、可用数为六。再恢复健康，确认同两个实例键重新可用。运行该实验不需要动作执行器、世界模型或新的硬件配置。

**版本完成条件**　应用不再手工维护能力清单或逐项调用刷新。每个可见结果都能追到当前作用域中的实例、实现、设备或服务以及评估时间。一次状态变化只重评必要实例，结构或来源不可信时明确回退。所有通知只反映已提交视图。任何情况下均不下发设备动作。
