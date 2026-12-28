# RobotMind V0.0.6｜技能与策略系统

**详细设计 · M3 技能与策略 · C++20 单进程仿真 · 已实现**

[运行说明](../README.md) · [领域数据与解析端口](../include/robotmind/strategy/resolver.h) · [目录编译](../src/adapters/json/strategy.cpp) · [联合解析](../src/strategy/resolver.cpp) · [专项测试](../tests/StrategyTests.cpp) · [回放验收](../tests/strategyAcceptance.cmake)

**实现说明**　首版采用封闭的三个技能和五个策略模板。目录在临时值中编译完成，调用方只发布成功的只读快照。检查器使用固定的项目配置路径。仿真工作台与基座同轴，档案提供平移、工具偏移及区域目标。解析按角色稳定枚举，完整组合逐项检查，缺角色时提前返回，搜索预算限制总展开量。抓取与配套放置分别检查观测角色。资源与持物由只读视图提供，实际执行、授权及租约变更留给 M4。

[总体架构 §7、§8、§12、§13](RobotMind-V1.0.md) · [V0.0.4 能力选择](RobotMind-V0.0.4.md) · [V0.0.5 世界与证据](RobotMind-V0.0.5.md) · [主矩阵](RobotMind-scenarios.json)

**目标**　给定一个已实例化的技能步骤、当前身体与世界快照，列出所有可行方法及淘汰依据，生成至多一个可复查的绑定提案。相同输入、版本与虚拟时间必须产生相同结论。

**贯穿示例**　身体 C 面对两用盒时，夹持和吸附都可行。夹持成本 10，吸附成本 15，选 JawPick 并给出 JawPlace 可行的依据。如果夹爪无法张开，即便能闭合也不能选它。若已用夹爪持物，复查发现夹爪失效，则禁止改用吸盘。

[TOC]

## 1. 交付范围与依赖

| 层次 | 本版职责 | 边界 |
|---|---|---|
| 技能 | 三份技能契约、表达式编译、效果索引、参数绑定 | 不搜索任务计划，不把预期效果写入世界 |
| 策略 | 五份策略、角色与数据流、约束、阶段和验证描述 | 不创建动作线程、不执行阶段 |
| 解析 | 只读枚举、抓放联合检查、排序、绑定、复查 | 不持有 Provider、世界写端口或租约管理器 |
| 仿真检查器 | 同一程序加载 A 至 D，构造观测，输出候选报告，核对 16 格 | 无派发、无真机、无运动或工具命令 |
| 后续 | M4 负责资源、授权、执行、验证与持物状态变迁，M5 负责目标分解和重规划 | M3 只定义交接数据及拒绝条件 |

### 1.1 数据流

```text
技能 JSON + 策略 JSON + 能力定义 → 校验、编译 → CatalogSnapshot
身体、设备、Provider 状态 → CapabilityRuntime → ResolutionFrame
仿真传感器 → ObservationPort → WorldModel → WorldSnapshot
拓扑、标定与限制 → BindingProfile       占用记录、持物记录 → 只读视图
                                  ↓ 同一时刻冻结
StepRequest + ResolutionContext → StrategyResolver.probe → StrategyReport
                                → StrategyResolver.bind  → Report + BoundStep?
BoundStep + 新上下文             → revalidate             → 有效或逐项失效原因
```

检查器在解析前完成仿真输入和时间推进。解析过程中只读冻结值，不调用可能推进过期处理的 snapshot(now)，不读取模拟器真值，不按身体名称或对象名称分支。身体切换、配置更新与快照装配在 Runtime 的同一串行边界完成。装配期间版本变化则丢弃整组输入并返回 SCOPE_CHANGED。

### 1.2 复用现有接口

- [CapabilityResolver](../include/robotmind/capability/resolver.h) 负责单个能力需求。联合解析读取完整候选及检查项，保留被占用和缺少证据的候选。禁止把各角色的第一名直接拼接成策略。
- [RegistryScope 与 InstanceHandle](../include/robotmind/capability/registry.h) 提供实例身份。[CapabilityInstance](../include/robotmind/capability/instance.h) 提供设备引用、节点、服务、有效限制和资源。操作不同的实例可指向同一设备。
- [世界类型](../include/robotmind/domain/world.h) 和 [条件端口](../include/robotmind/ports/world.h) 提供 compile、evaluate、Dependencies 和解释树。使用一个活动身体、一个活动对象。先校验实体身份再映射到省略身体和对象的 FactKey。
- 下文新增的目录、档案、视图与端口均为设计接口。沿用既有 Result、Error 和结构化字段路径。联合报告取名 StrategyReport 与 CombinationReport，避免与单能力 ResolutionReport、CandidateReport 混用。

## 2. 输入契约与快照

### 2.1 请求和上下文

| 记录 | 必需数据与约束 |
|---|---|
| StepRequest | request_id、task_id、step_id、skill_id、version、args、deadline_ms。ID 非空，deadline_ms 为同一单调时钟下的绝对截止点 |
| DeliveryIntent | PickUp 必填 destination，类型 Zone，作为后续释放约束单独传入。其他请求不得携带。缺失返回 DESTINATION_REQUIRED |
| ResolutionContext | now_ms、ResolutionFrame、WorldSnapshot、CatalogSnapshot、BindingProfile、ResourceView、可选 CarryView、搜索预算 |
| CatalogSnapshot | schema_version、revision、已编译的技能与策略、按有符号效果及技能版本建立的索引 |
| ResourceView | scope、revision、每项资源的完整占用集合、owner、访问模式及有效期。明确空集合表示空闲，缺记录表示未知 |
| CarryView | context_id、revision、task_id、object_id、scope、状态、原运动与抓持句柄、工具设备、release 句柄、TCP、标定版本、保留资源及租约引用、有效期 |

校验顺序为字段与版本、截止时间、快照一致性、实体、持物限制。错误返回首个类别及同类全部字段路径，不进入候选排序。未知技能和版本分别返回 UNKNOWN_SKILL、SKILL_VERSION_MISMATCH。对齐 RegistryScope 与 WorldScope 的 session、body、epoch、config，另核对世界配置 revision、标定、档案绑定版本及快照时间。不同域的 revision 不相互比较。保留原运行时会话身份，跨进程复用序列化提案无效。

```json
{
  "request_id": "q1", "task_id": "t1", "step_id": "s2",
  "skill_id": "PickUp", "version": 1,
  "args": {
    "r": {"kind": "Body", "id": "robot_c"},
    "o": {"kind": "Object", "id": "box"},
    "s": {"kind": "Surface", "id": "source"}
  },
  "destination": {"kind": "Zone", "id": "delivery"},
  "deadline_ms": 9000
}
```

### 2.2 联合绑定档案

在身体及世界配置之外增加只读 BindingProfile，补足单个能力无法描述的组合关系。每条记录有稳定 ID 与 revision。档案由装配层按当前身体解析，不能含策略优先级、期望结果或按对象列出的选法。

| 记录 | 数据 | 校验 |
|---|---|---|
| chain | arm 节点、tool 节点、世界工具别名、tcp_id、基座、有效变换、calibration、arm_net_kg、combined_kg | 节点与实际设备相符，工具属于该运动链，TCP 唯一，标定与世界匹配 |
| perception | capture 输出格式、observe 接收格式、相机坐标系、内参版本、可见区域、可观测通道及获准来源 | 帧、外参和标定可衔接，输出与证据通道对应 |
| geometry | 世界到基座变换、源抓取偏移、目标区放置位姿、接近高度、撤离高度、工作空间界限 | 位姿有限、四元数有效、单位一致、目标点在区内、支撑面存在 |
| operation | 速度、开爪目标、夹持目标生成规则、吸附和释放 profile_id、仿真可达范围 | 引用能力定义并校验类型、单位、静态上下限与工具兼容性 |

档案引用不存在的设备、重复键、非正质量上限或错误单位，拒绝装配。没有某种工具允许没有对应记录。已存在工具缺少组合许可、静态 TCP 或必要上限时屏蔽该组合并报告缺项，不能用身体最大载荷代填。动态变换过期可补观测。静态表不存储物体质量、宽度或适配性。

## 3. 技能契约与目录

### 3.1 SkillSpec

目录文件根为 schema_version = 1、revision 与 skills 数组。每项含 id、version、parameters、pre、hold、expected_effects、post、evidence、timeout_ms。版本和超时为正整数，参数使用 V0.0.5 实体类型。LocateObject 的 r 由当前身体隐式注入，其余参数须精确提供。身份可解析指唯一绑定活动对象 ID，定位前无需已知坐标或已有跟踪证据。

| 技能与参数 | pre | hold（含进入检查） | expected_effects 与 post，同行合取 | 超时 |
|---|---|---|---|---|
| LocateObject(o:Object)，隐式 r:Body | 实体解析成功，条件列表为空 | Ready(r) | Located(o) | 3000 ms |
| PickUp(r:Body,o:Object,s:Surface) | Located(o)、SupportedBy(o,s)、CarryFree(r) | Ready(r)、IdentityConsistent(o) | Holding(r,o)、¬SupportedBy(o,s)、¬CarryFree(r) | 8000 ms |
| PlaceObject(r:Body,o:Object,z:Zone) | Holding(r,o)、PlacementAllowed(z) | Ready(r)、PlacementAllowed(z) | At(o,z)、SupportedBy(o,z)、Stable(o,z)、¬Holding(r,o)、CarryFree(r) | 8000 ms |

列表元素为 V0.0.5 JSON 条件节点。仅 pre 可为空，表示无额外世界谓词。编译时对非空列表包装 parameters 和 condition.all。SupportedBy 的 Zone 参数按世界配置解析到 support_surface，保留区域配置依赖。¬P 只在 P 明确为假时成立。

```json
{
  "id": "LocateObject", "version": 1,
  "parameters": {"r": "Body", "o": "Object"},
  "pre": [],
  "hold": [{"pred": "Ready", "args": [{"var": "r"}]}],
  "expected_effects": [{"pred": "Located", "args": [{"var": "o"}]}],
  "post": [{"pred": "Located", "args": [{"var": "o"}]}],
  "evidence": ["object_tracking", "calibrated_pose"],
  "timeout_ms": 3000
}
```

### 3.2 效果和证据

| 技能 | 必须覆盖的语义证据 | M4 的成功判据 |
|---|---|---|
| LocateObject | object_tracking、calibrated_pose | 本次观测证明身份及有效世界位姿，返回位姿、采样时间、标定及事实版本 |
| PickUp | tool_feedback、object_tracking、support_observation、occupancy | 指定工具接合、两帧随动、原支撑明确消失、身体非空闲，全部 post 同时成立 |
| PlaceObject | tool_feedback、object_tracking、support_observation、occupancy、stability | 释放后确认脱离、空闲、区域、目标面支撑及两帧稳定，使用实际观测位置 |

M3 检查来源、通道与阶段是否覆盖要求。尚未执行的动作不要求当前已有其结果。M4 按 V0.0.5 的动作影响与验证窗口取得新证据。闭合、达到压力或释放回执均不能替代 post。技能文件禁止设备、工具实现、Provider、命令与成本字段。

效果仅允许谓词或单层否定谓词。规范化为符号、极性、按序类型化实参。拒绝重复、相反效果及缺少证明的效果。本版要求每项效果直接出现在 post 顶层合取中，谓词内部推导复用世界规则，不尝试一般逻辑蕴含。by_effect 按符号、极性、类型签名返回稳定排序的技能与参数位置映射。查询 ¬Holding 得到 PlaceObject，查询 Holding 得到 PickUp。索引只供查询，不判定当前可执行性。

## 4. 策略描述与阶段协议

### 4.1 StrategySpec

目录文件根为 schema_version = 1、revision 与 strategies 数组。每项以 (id, version) 唯一标识，精确引用 (skill_id, skill_version)。同一快照每个策略 ID 只激活一个版本。cost 为非负 32 位整数。roles 为角色到最低能力版本的映射，constraints 为封闭的联合检查名，applicable 为条件列表，stages 为有序数组，retain 为跨步骤保留角色，release_strategy 为抓取专用的配套策略引用。

| 策略 v1 | 必需角色，均要求 1.0 兼容 | 适用与配对 | cost | retain |
|---|---|---|---|---|
| VisualLocate | capture、observe | 相机与算法兼容，覆盖搜索区域 | 1 | 空 |
| JawPick | capture、observe、move、open、close | Graspable(o)，宽度及夹爪限制，JawPlace v1 | 10 | move、close 对应的臂和工具 |
| VacuumPick | capture、observe、move、on | Suctionable(o)，吸附配置有效，VacuumPlace v1 | 15 | move、on 对应的臂和工具 |
| JawPlace | capture、observe、move、open | 原夹爪、原臂与原 TCP | 10 | 延续原保留项至清除 |
| VacuumPlace | capture、observe、move、off | 原吸盘、原臂与原 TCP | 15 | 延续原保留项至清除 |

角色分别映射至 camera.capture、scene.observe、arm.move、jaw.open、jaw.close、vacuum.on、vacuum.off。首期只有上述五种策略。可选 arm.hold 不作为正常运动的隐含能力，后续恢复若需要须显式声明。策略不能引用实例 ID、直接设备 ID 或物体名称。

下面给出完整定位策略。阶段使用已注册模板，模板固定输入输出类型、完成事件和允许的影响。失败分支 stop 表示停止推进并上报，observe_only 表示仅在当前验证预算内补采。

```json
{
  "id": "VisualLocate", "version": 1,
  "skill_id": "LocateObject", "skill_version": 1, "cost": 1,
  "roles": {
    "capture": {"name": "camera.capture", "major": 1, "minor": 0},
    "observe": {"name": "scene.observe", "major": 1, "minor": 0}
  },
  "constraints": ["frame_compatible", "evidence_coverage"],
  "applicable": [], "retain": [],
  "stages": [
    {"id": "image", "template": "capture", "role": "capture", "timeout_ms": 500, "failure": "stop"},
    {"id": "detect", "template": "observe", "role": "observe", "frame_from": "image.frame", "timeout_ms": 800, "failure": "stop"},
    {"id": "transform", "template": "to_world", "timeout_ms": 400, "failure": "stop"},
    {"id": "confirm", "template": "submit_verify", "timeout_ms": 1300, "failure": "observe_only"}
  ]
}
```

### 4.2 阶段表

所有阶段均要求前一阶段完成、当前 hold 为真、预算未耗尽。首阶段还要求 pre。下表括号为阶段最大毫秒数。各阶段有效截止取阶段上限、技能总截止和请求截止的最早值。仅验证的证据不足可追加最多两轮采集，不重置时限，不重复物理动作。

| 策略 | 顺序与预算 | 特有门槛 |
|---|---|---|
| VisualLocate | capture(500) → observe(800) → to_world(400) → submit_verify(1300) | 帧可追溯、身份唯一、世界变换有效，观测经授权入口提交 |
| JawPick | pre_grasp(1200) → open(600) → approach(1200) → close(800) → contact(400) → lift(1200) → verify(2600) | 张开到位才接近，闭合后确认接触才抬升 |
| VacuumPick | pre_grasp(1200) → approach(1200) → on(800) → pressure(600) → lift(1200) → verify(3000) | 启动后 enabled 为真且压力 STABLE 才抬升 |
| JawPlace | transfer(2000) → lower(1200) → open(800) → retreat(1200) → verify(2800) | 释放前持续检查持物，到达放置点才张开，确认张开到位才撤离 |
| VacuumPlace | transfer(2000) → lower(1200) → off(800) → retreat(1200) → verify(2800) | 释放前同上，关闭且压力 RELEASED 才撤离 |

运动阶段由 move 完成，要求 reached 与实际位姿反馈。contact、pressure 检查上一回执。verify 展开为采集、识别、转换、提交、窗口求值，保留原阶段总预算。submit_verify 使用本轮转换结果。失败默认 stop。接触后或释放结果不明时向 M4 报告影响未知，不能回到选工具阶段。运动使 Holding 证据失效时暂停推进并补证，不能沿用旧值。进入释放阶段前最后检查 Holding，释放动作开始后改验脱离，避免正常释放触发维持条件失败。

### 4.3 参数来源与加载检查

| 角色 | 参数构造 | 解析期可判定范围 |
|---|---|---|
| capture | format 固定 rgbd | 格式、只读副作用、资源与标定 |
| observe | frame 引用本轮 capture 输出，object_id 来自 o，predicates 来自证据映射 | 输出字段 Frame 类型、区域覆盖、算法输入契约与来源权限，实际帧留到执行期 |
| move | target 来自对应阶段的 TCP 目标，speed_m_s、tcp_id 来自组合档案 | 同一实例分别校验全部阶段位姿、速度及限制 |
| open、close | target_opening_m 来自档案开度和观测宽度 | 检查开闭两端有效范围、接触宽度及预张开余量 |
| on、off | profile_id 来自同一吸盘的配套配置 | 两操作均支持所选配置 |

加载按解析、单项验证、交叉引用、建索引、一次性发布执行。拒绝重复 JSON 键、未知字段、空 ID、缺少角色、错版技能、未知约束、非法阶段顺序、引用未来输出、缺少验证、抓放不匹配、循环引用、无界重试和超时溢出。必需约束由模板给出最低集合，配置不可删除。空 applicable 表示无额外条件。失败报告 file、path、code、reason，保留原快照。合法策略在当前身体上缺实例只影响运行时选择。

## 5. 联合解析算法

### 5.1 端口与执行顺序

```text
SkillPort.by_effect(pattern)            → ordered SkillMatch[]
StrategyPort.for_skill(id, version)     → ordered StrategySpec[]
StrategyResolver.probe(step, context)   → Result<StrategyReport>
StrategyResolver.bind(step, context)    → Result<Decision>
StrategyResolver.revalidate(bound, ctx) → Result<RecheckReport>
```

输入非法、快照不一致和内部错误走 Result 错误通道。合法请求无解时仍返回完整报告。Decision 包含报告与可选 BoundStep。probe 和 bind 共用一次解析函数，bind 不接受外部提供的胜者或可篡改的报告。

1. 校验输入，展开隐式变量，计算技能 pre、hold。保留每项的真值、原因、依赖和缺项。即使证据不足也检查结构性缺失，保证 D 的缺能力可解释。
2. 按策略 ID 和角色名排序，查注册表的同名能力、支持版本、实例健康、服务依赖、限制和资源。缺角色时生成带空位的拒绝记录，不静默删除策略。
3. 对静态参数完整的阶段调用 CapabilityResolver.probe，按 InstanceHandle 求各阶段可用实例交集。若参数依赖所选链，先枚举结构候选，再按组合构造参数复核。单能力成本、preferred 和默认胜者不参与联合排序。
4. 对未来帧等延迟输入，用注册表条目、assess 和能力定义检查角色与类型，将未取得的输出登记为 DeferredInput(producer, field, type, consumer)。已知参数仍需逐项检查。缺失的当前世界事实不得标记为延迟输入。M4 取得实值后须以 required 指定原句柄，完整校验后方可派发。
5. 按角色稳定顺序深度优先枚举，尽早执行已具备输入的联合约束。抓取还须枚举配套释放组合。失败分支记录已选前缀、首个失败约束和未检查项。可独立检查的原因一并保留。
6. 汇总占用、硬约束、缺项和成本，按 §6 决策。仅合格且搜索完整时构造提案。

默认每请求最多展开 4096 个非根节点，含释放预检，每尝试追加一个角色实例计一次。下一个节点超限即返回 SEARCH_LIMIT，标记 incomplete，禁止使用部分最优结果。无可配对项的结构诊断不计节点。测试固定预算和遍历顺序，不依赖机器运行速度。

### 5.2 不可放宽的组合条件

| 检查 | 通过标准 | 失败或未知 |
|---|---|---|
| contract | 名称和 major 一致，minor 满足最低兼容版本，输入和副作用符合契约 | NO_CAPABILITY、VERSION_MISMATCH、INVALID_ARGUMENT |
| health | 实例、所依赖设备和服务可用，状态未过期 | UNAVAILABLE 或 HEALTH_UNKNOWN |
| same_chain | 运动设备与工具沿身体拓扑连接，开闭或吸放映射到同一设备和控制端点，使用同一标定 TCP | CHAIN_MISMATCH、TOOL_MISMATCH、TCP_MISSING |
| frame_compatible | capture 与 observe 格式、时标、内外参相容，动态变换仍有效 | FRAME_MISMATCH 或 TRANSFORM_UNKNOWN |
| evidence_coverage | 所有要求的证据均有已注册来源，工具反馈与工具别名一致，视觉覆盖源与目标的必要区域 | EVIDENCE_UNSUPPORTED 或暂时缺证 |
| suitability | JawPick 要求 Graspable 真，VacuumPick 要求 Suctionable 真 | UNSUITABLE 或缺少对应属性 |
| limits | 质量、夹持宽度、开闭目标、速度、吸附配置逐项符合限制 | OUT_OF_RANGE、LIMIT_MISSING 或缺观测 |
| geometry | 源、目标和中间 TCP 点均可达，放置区允许使用 | UNREACHABLE、PLACEMENT_DENIED 或缺变换 |
| release_path | 存在同链、同工具、同 TCP、可验证的配套放置组合 | NO_RELEASE_PATH 并附嵌套原因 |
| continuity | 与当前持物记录及绑定身份相符 | CARRY_MISMATCH、CARRY_UNCERTAIN |
| resources | 当前步骤声明可同时满足，无异主冲突 | RESOURCE_BUSY 或 RESOURCE_UNKNOWN |

净载荷按 kg 计算。允许上限为 min(arm_net_kg，move 有效额定载荷，抓持操作有效额定载荷，档案工具额定载荷，combined_kg)。有额外设备限制只可进一步收紧。仅抓持操作提供工具载荷时，释放操作沿用该工具证明。上限含等号，不加容差。夹爪宽度取档案与有效 opening_m 的交集，吸盘不读取 Width。质量、宽度来自世界事实，冲突或到期为未知。报告记录操作数、单位、来源和限制项。

仿真几何采用固定姿态与直线段。将源物体位姿合成抓取偏移，目标区使用配置放置位姿，按工具标定换算 TCP，再统一到臂基座坐标。预抓、抬升、撤离沿世界 +Z 偏移。检查各端点落在闭合工作空间盒与臂可达球的交集，凸域内的直线段随之满足该简化模型。不据此推断真机逆解、碰撞安全或轨迹可执行性。

### 5.3 抓取前检查放置路径

为每个抓取组合生成只读 ReleaseCheck，携带 o、目标区、运动句柄、工具设备、TCP 和标定。精确引用对应 Place 策略，枚举释放与观测角色。JawPick 的预张开与 JawPlace 的释放使用同一个 open 句柄。VacuumPick 的 on 与 VacuumPlace 的 off 必须控制同一吸盘。逐一校验可达性、限制、区域许可、证据覆盖和资源声明可构造性。

此时只豁免未来才成立的 Holding 与 HELD 上下文，记录为待执行时证明的前提。不得更改当前 CarryFree、创建持物记录或验证假想 post。未来独有资源的当前占用只作提示，不提前申请。保留至少一个合格释放见证及其依赖。若全部见证被拒则淘汰抓取组合，仅缺可补证据则保留未知。预检成功不保证将来仍然可用。

## 6. 决策、绑定和失效

### 6.1 状态归并与排序

每个检查项记录 PASS、FAIL、UNKNOWN 或 NOT_EVALUATED。未执行的检查不可当作通过。确认占用与永久不兼容分别记录。按下表从上往下确定单个组合的状态。

| 条件 | 组合状态 | 调用方处理 |
|---|---|---|
| 任一确定硬失败 | REJECTED | 保留原因，不参加成本排序 |
| 无硬失败，至少一个所需事实、健康或资源状态未知 | NEED_OBSERVATION | 返回缺失键、来源、过期点与刷新对象 |
| 其余检查通过，仅当前资源冲突 | WAIT_RESOURCE | 返回资源及冲突模式，不排队 |
| 全部通过 | ELIGIBLE | 参与排序 |

请求汇总优先级为存在 ELIGIBLE 则 SELECTED，否则依次取 WAIT_RESOURCE、NEED_OBSERVATION、NO_COMPATIBLE_BINDING。候选同时缺证和被占用时先补证。所有候选失败时，若每条策略都缺必需角色，主因取 NO_CAPABILITY。否则只从具备所需角色的策略中选主因。优先顺序为版本、健康、链与标定、技能条件、适配性、数值范围、可达性、释放路径、其他。类内按策略、角色、原因码排序。保留全部次因。例如 A 对光滑板同时不适合夹持且过宽，主因为 UNSUITABLE，缺吸盘的另一路不覆盖此结论。

合格项按当前策略 cost 升序、strategy_id 字典序、按角色名排列的 InstanceKey 元组升序排序。同一当前绑定有多个释放见证时按释放策略 cost、ID 和角色元组选第一个。使用固定区分大小写的字节序和注册表键顺序。抓取成本不累加放置成本。输出排名与首个决胜字段。成本不能抵消任何失败或未知。

### 6.2 资源与持物连续性

合并所选当前角色的实际资源声明，以资源 ID 去重并排序，Exclusive 强于 Read。顺序阶段重复使用同一资源只声明一次。读与读可共享，任一独占则冲突。保留集合只包括原臂和工具的独占项，工作空间及相机按步骤申请。无法区分臂和工作空间的记录须补齐映射后才能绑定。M3 只计算 acquire、reuse、retain 集合，不获取或转移锁。

| CarryView | PickUp | PlaceObject |
|---|---|---|
| 无或 CLEARED | 仍需 CarryFree 真 | 拒绝 CARRY_REQUIRED，即使 Holding 真 |
| HELD | 拒绝已有持物 | 任务、对象、作用域、原句柄、TCP、标定、租约与 Holding 全匹配才允许 |
| PENDING、RELEASING、UNCERTAIN 或记录过期 | 禁止新抓取 | 禁止普通放置，交由 M4 处置 |

仅原上下文明确保留且所有权和租约仍有效的项可复用，同任务 ID 本身不足以豁免冲突。PlaceObject 按原工具约束求值 Holding，并复查原运动、抓持与释放实例。失联返回 REQUIRED_BINDING_LOST。不得通过排除旧句柄重新择优。M4 在接触前创建 PENDING，验证抓取后转 HELD，释放前转 RELEASING，确认脱离与资源可用后转 CLEARED。影响不明转 UNCERTAIN，取消不清除记录。

### 6.3 BoundStep 与复查

| 数据组 | 固化内容 |
|---|---|
| 身份 | 原请求、会话、身体、epoch、配置、技能与策略 ID 和版本、目录及档案 revision |
| 角色 | 每个角色的 InstanceHandle、实际契约版本、设备节点、TCP、标定、阶段参数及 DeferredInput |
| 条件 | pre、hold、适用性解释、所读 FactKey 与版本、最早到期点、区域及变换依赖 |
| 可行性 | 载荷与开度计算、几何检查、证据通道、释放见证、资源集合、持物引用 |
| 时效 | 生成时间、valid_before、注册表结构和状态版本、资源视图版本、检查报告关联 ID |

合并所选组合及释放见证的依赖，包括直接读取的 pose、Mass、Width、变换与证明依据。相同键出现不一致版本时拒绝构造。valid_before 取请求截止、所有有时限事实、能力评估、占用视图及相关租约到期的最小值。使用半开区间，now 等于边界即失效。技能执行超时从 M4 实际进入技能另计，不能延长绑定有效期。

复查先比对会话、时钟、作用域、目录、档案和持物身份，再按 V0.0.5 依赖版本检查事实。无关事实变化不拒绝原提案。复核原句柄的存在、健康、限制和联合约束，重新核对释放见证与资源。注册表状态或占用版本变化时重新检查相关项，不能仅凭全局版本判失败。返回 VALID、EXPIRED、SCOPE_CHANGED、DEPENDENCY_CHANGED、REQUIRED_BINDING_LOST、WAIT_RESOURCE 等及差异列表。复查只验证原方案，不能延寿或替换角色。

M4 申请当前步骤全部资源后须带上本次授权的租约再复查，并经过安全门。首个动作前失效可释放未使用资源后重新解析。开始动作后只检查相应阶段的条件、持物与安全约束，避免把动作主动改变的 pre 当作持续条件。

## 7. 诊断与可复现验收

### 7.1 检查器输出

建议新增 StrategyInspector。输入为身体配置、Provider 配置、世界配置、技能与策略目录、绑定档案和步骤夹具。支持单请求与矩阵两种模式，按请求输出一行 UTF-8 JSONL。配置或请求非法返回非零退出码。矩阵中预期的拒绝属于正常结果，断言不符、搜索未完成或产生副作用均使验收失败。

StrategyReport 包含请求标识、时间、作用域和版本、技能条件解释、各策略的角色候选、组合或裁剪前缀、检查结果、缺项、资源冲突、释放见证、排名、主因、节点计数及选中索引。引用单能力诊断时以角色和候选键关联。按稳定键输出数组。以下为 C 与 box 的报告投影，省略实例与证据明细。

```json
{
  "request_id": "q1", "status": "SELECTED", "incomplete": false,
  "combinations": [
    {"strategy": "JawPick", "release": "JawPlace", "cost": 10,
     "limit_kg": 1.0, "status": "ELIGIBLE", "rank": 1},
    {"strategy": "VacuumPick", "release": "VacuumPlace", "cost": 15,
     "limit_kg": 1.3, "status": "ELIGIBLE", "rank": 2}
  ],
  "selected_index": 0, "deciding_field": "cost"
}
```

### 7.2 夹具装配

1. 从 [原始场景](RobotMind-scenarios.json) 读取身体和物体条目。A 至 D 分别加载 [身体目录](V0.0.1/) 的 robot_a 至 robot_d 与 [Provider 配置](../configs/providers.json)。工具别名 jaw、cup 映射实际设备 gripper_main、vacuum_main。按实际身体裁剪世界工具清单。
2. 基于 [世界配置](../configs/world.json) 为每格单独激活对象。仿真传感器提交 ready、identity、pose、support(source)、occupied 与现有工具的 engaged 等输入。kg、width_m、jaw、cup 经过观测变为 Mass、Width、Graspable、Suctionable。不得把夹具属性作为解析器的备用数据源。
3. 补充仿真几何。世界与基座参考轴对齐，以米计，源点 (0.30,0,0.10)，交付点 (0.50,0,0.10)，上方偏移 0.10，工具偏移取零，姿态单位四元数。工作空间盒取 [0,0.7] × [−0.3,0.3] × [0,0.4]，臂可达半径 0.8。速度 0.1 m/s，开爪 0.10 m，闭合目标 0.02 m，吸盘使用同一已登记的仿真配置。两处均可见。目标区 delivery 对应 delivery_pad。
4. 按夹具取净载荷 2 kg，夹爪额定 1.2 kg、组合 1 kg，吸盘额定 1.5 kg、组合 1.3 kg。初始无占用，世界与能力在同一虚拟时刻有效。先冻结输入，再向解析器提交 PickUp 和释放意图。
5. 断言端独立读取 expected。成功格另启独立持物夹具，以原绑定构造 HELD、资源视图和两轮有效随动观测，再请求正式 PlaceObject。不得把 PickUp 提案视作抓取成功。失败格断言无提案且主因一致。

### 7.3 主矩阵

表中 jaw 表示 JawPick + JawPlace，cup 表示 VacuumPick + VacuumPlace。拒绝格比较 NO_COMPATIBLE_BINDING 下的主因。

| 身体 | bottle | plate | box | heavy |
|---|---|---|---|---|
| A | jaw | UNSUITABLE | jaw | OUT_OF_RANGE |
| B | UNSUITABLE | cup | cup | OUT_OF_RANGE |
| C | jaw | cup | jaw | OUT_OF_RANGE |
| D | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY |

共 7 个成功格、9 个拒绝格。C 与 box 必须同时报告两个合格方案。D 独立提交 LocateObject 应选 VisualLocate，不要求 CarryFree。所有格均断言命令、租约申请、解析期间观测写入和持物变更计数为零。

### 7.4 专项测试

| 编号 | 输入或变更 | 必须观察到的结果 |
|---|---|---|
| S01 | 重复键、未声明变量、矛盾效果、未经 post 证明的效果 | 分别拒绝，字段路径准确，旧目录仍可用 |
| S02 | 错版技能、错误角色、未来帧引用、缺验证、无界循环 | 加载失败，不发布半成品 |
| S03 | 查询正负 Holding、Located，交换技能加载顺序 | 结果与参数位置稳定，极性不混淆 |
| S04 | 参数类型错误、对象错配、漏目的区、截止相等 | 输入错误，无候选提案 |
| S05 | D 缺位姿但身份 ID 唯一，另注入帧格式不匹配 | 前者可选定位，后者拒绝，无伪造帧 |
| S06 | 同名不同 major、minor 不足，多个可兼容实例 | 逐项报告差异，兼容实例仍入选 |
| S07 | 首选开闭属于不同夹爪，次选可以配对，再移除次选 | 先选完整组合，再拒绝，不能拼接 |
| S08 | 错运动链、错 TCP、过期动态变换、缺组合上限 | 分别报告结构失败、缺证或限制缺失 |
| S09 | A 质量 1.000 与 1.001 kg，宽度在两端及越界 | 端点通过，越界拒绝，成本不起作用 |
| S10 | B 缺 Width，A 缺 Width，C 两种方法均缺 Mass | B 不受影响，后两者要求补证 |
| S11 | 适配性冲突、位姿到期、支撑明确为假 | 前两者未知，后者拒绝，缺事实不推定为假 |
| S12 | 源可达但目标不可达、禁止放置、缺 off、缺放置证据来源 | 抓取无提案，报告释放检查失败位置 |
| S13 | 空手但释放路径齐全，直接申请放置 | 抓取预检可过，正式放置缺持物记录 |
| S14 | 异主独占、共享读、缺资源记录、同一资源重复声明 | 等待、可共享、未知、最强模式去重 |
| S15 | C 的夹爪忙而吸盘空闲，再让两者均忙 | 先选吸盘，再返回 WAIT_RESOURCE |
| S16 | 相同成本、候选插入顺序反转、预算不足 | 稳定决胜，超限无提案 |
| S17 | 无关事实更新、依赖事实换版本、now 等于 valid_before | 分别有效、依赖失效、过期 |
| S18 | 切换 epoch、跨会话、档案替换、旧实例下线 | 原提案失效，禁止隐式改绑 |
| S19 | C 在首次动作前夹爪失效，随后显式重新 bind | 首先复查失败，新请求可选吸盘 |
| S20 | 原夹爪已持物后失联、任务不符、租约到期、UNCERTAIN | 均无替代方案，不更改上下文或释放资源 |
| S21 | 同输入重复 probe 与 bind，比较快照、事件和资源计数 | 胜者和原因一致，零副作用 |
| S22 | 新增同契约虚拟夹爪，打乱目录和注册顺序 | 技能无改动，新实例可参与联合选择，回放一致 |

对应总体架构 T02–T06、T12、T14–T16、T19、T23 的解析部分。涉及实际动作、锁、故障恢复、规划与任务结果的断言留给 M4 至 M6，不以本版报告替代。

## 8. 实施顺序与退出条件

| 顺序 | 建议新增位置 | 完成标志 |
|---|---|---|
| 1 | include/robotmind/domain、ports，src/skill，src/adapters/json | 技能目录与效果查询可独立测试 |
| 2 | src/strategy，configs/skills.json、strategies.json、binding-profiles.json | 五个策略编译成功，模板、参数和档案可静态校验 |
| 3 | src/strategy 下的角色枚举、联合检查、释放预检与排序 | 单能力诊断可追溯，16 格主矩阵一致 |
| 4 | 绑定与复查、examples/strategy_inspector | 角色固定、过期、持物连续性与 JSONL 回放可验证 |
| 5 | tests/StrategyTests.cpp、tests/strategyAcceptance.cmake，CMake 与 README | 注册 CTest，记录命令、配置版本与回放路径 |

**退出条件**　同一程序和同一份技能、策略目录通过 16 格主矩阵、7 个配套放置夹具及 S01–S22。Debug 与 Release 保持既有回归通过。同一输入回放两遍，归一化会话标识后比较策略、角色、原因、成本、排名和副作用计数。依赖检查确认解析模块不引入派发、设备写入、模拟真值和 expected 数据。验收记录区分设计预期与实际运行结果。
