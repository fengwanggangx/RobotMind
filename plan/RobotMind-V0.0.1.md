# RobotMind V0.0.1｜Device 与 Body 详细设计

**设计基线 · M1 第一阶段 · 目标语言 C++20 · 仅虚拟身体**

配套 [总体架构 V1.0](RobotMind-V1.0.md) · [配置规范](V0.0.1/body.schema.json) · [夹爪示例](V0.0.1/robot_a.json) · [最小示例](V0.0.1/robot_d.json)

本版的交付目标是让同一程序读入不同 JSON，准确回答身体由什么组成、设备安装在哪里、当前状态是否可信。第一条可独立验收的路径是加载 D，查询 camera_front，沿 camera_node 找到 base_link，输出设备状态 CREATED。此时不能报告硬件已连接。

[TOC]

## 1. 决策和边界

| 决策 | 设计约束 |
|---|---|
| 统一 Body，以组合表达身体 | 轮式、人形、飞行、机械臂等形态均用同一模型。标签仅用于检索，核心不按型号或形态分支 |
| 统一 Device，以 type 和属性表达差异 | 核心无需为每种电机、传感器建立子类。厂商驱动留在适配层 |
| 分离描述与状态 | 激活期间描述和拓扑不可变。实时数据只能通过受控更新入口写入 |
| 分离位置与身份 | 节点引用设备 ID，安装关系引用节点 ID。移动安装点不改变设备逻辑身份 |
| 单一活动身体 | 可加载多份配置，仅一个活动实例。切换时采用新代次，拒绝旧更新 |
| 只描述物理装配 | 控制、供电、通信、运动学与能力依赖各有语义，后续分别扩展 |
| 只读对外 | 无 move、capture、canGrasp、executeSkill 等入口。后续 Provider、Capability 从只读快照消费信息 |

本版细化总体设计中的 BodySpec 子集。暂不要求 Provider、资源冲突组、联合限制或标定服务。总体设计中的 BUSY、FAULT 分别落在活动维度和健康维度。未来的 DeviceManager 将承担驱动生命周期管理，本版先由 Body 持有设备并串行更新。

## 2. 类结构与所有权

```text
Application
└── BodyManager ── 使用 BodyLoader → BodyValidator
    ├── 已登记身体表，活动项只是其中一个 BodyId
    └── Body [0..N]
        ├── BodyDescriptor
        ├── requiredByDevice [DeviceId → bool]
        ├── devices [DeviceId → Device]
        │   ├── DeviceDescriptor
        │   └── DeviceState
        ├── BodyTopology
        │   ├── BodyNode [NodeId → 节点] ── 可选引用 DeviceId
        │   ├── MountRelation [父子边] ── 可选 Transform
        │   └── parentIndex / childrenIndex / deviceNodeIndex
        └── BodyState
             ↓ 同一提交点读取全部数据
           BodySnapshot → 只读 DeviceView / 拓扑 / 身体汇总
```

- BodyManager 独占已登记的 Body。每个 Device 实例只属于一个 Body。设备模板可以复用，可变状态不可共享。
- BodyTopology 按 ID 关联，无回指 Body 的强引用。节点和边是原始事实，查询索引从边和设备引用构建。禁止分别编辑父索引与子索引。
- Descriptor、Node、Relation、Transform、State、Diagnostic、Snapshot 均按值语义设计。只读视图持有快照的有效生命周期，禁止悬空指针。快照可以共享不可变结构，动态状态首版按值复制。
- Loader 和 Validator 按需使用，构造失败不登记半成品。Application 负责装配。JSON 解析库只在加载适配层使用。核心不依赖驱动、ROS、UI 或具体 JSON 类型。

## 3. 公共类型与接口约定

| 类型 | 契约 |
|---|---|
| BodyId、DeviceId、NodeId | 独立逻辑类型，格式为 `^[a-z][a-z0-9_]{0,63}$`。BodyId 在已登记集合内唯一，另外两者各自在本身体命名空间内唯一 |
| DeviceRef | 同一进程内由 body_id、epoch、device_id 组成。跨进程记录另附 session_id |
| PropertyValue | Boolean、Integer、Double、String、Array、Object。嵌套值遵守同一类型集合，不接受 null、非有限值及重复键 |
| PropertySet / Metadata | 字符串键映射。Metadata 仅作说明，不据此放行操作 |
| Timestamp | 会话内单调毫秒值。未采样使用缺省标记，不用零表示未知 |
| Result&lt;T&gt; | 成功时返回 T，失败时返回 Error。Unit 表示无业务返回值。下表的 R(T) 是此类型的简写 |
| Optional(T) | 合法缺省，例如根节点无父节点。引用不存在则返回错误 |
| Diagnostic | id、severity、source、code、message、sample_time。按来源和 id 合并，可显式消除 |
| Error | code、module、message、related_id、details。配置问题另附 JSONPath 字段路径 |

集合查询无匹配时返回空列表，单个对象缺失返回错误。设备列表按 DeviceId 字典序，兄弟节点按 NodeId 字典序，子树按深度优先先序输出。查询无副作用。文档中数组写作 T[]，描述对象均只读。

### 3.1 PropertySet

| 接口 | 返回 | 约束 |
|---|---|---|
| has(key)、empty() | Boolean | 不插入默认键 |
| get(key)、getAs(key,type) | R(PropertyValue)、R(T) | 区分不存在和类型错误。整数与浮点仅允许明确的无损数值转换 |
| getOrDefault(key,value) | R(T) | 仅非关键属性缺失时采用默认值。类型错误仍报告 |
| getType(key) | R(ValueType) | 不从字符串猜测数值 |
| keys()、size() | String[]、UInt | 键按字典序返回 |

固有特征写入 properties，允许范围写入 limits，实时测量写入 telemetry。例：机械臂自由度 dof、最大载荷 max_payload_kg、当前负载 current_payload_kg。缺失限制表示未知，禁止当作无限制。已知属性检查类型、上下界和单位，自定义键可保留，不能自动推导操作能力。

| 物理量 | 统一字段后缀 |
|---|---|
| 长度、质量、角度、时长 | _m、_kg、_rad、_ms |
| 线速度、角速度、加速度 | _m_s、_rad_s、_m_s2 |
| 力、扭矩、功率 | _n、_nm、_w |
| 电压、电流、温度、频率、像素 | _v、_a、_c、_hz、_px |

## 4. Device 领域模型

能独立识别、替换、诊断、寻址或管理的硬件单元可以建为 Device。购买的一体机可整体登记，自研机械臂可细分控制板、电机和编码器。无独立运行状态的连杆、外壳、支架采用 structure 节点。避免把一体设备和内部组件的物理量重复计入汇总。

### 4.1 DeviceDescriptor

| JSON 字段 | 类型 | 语义 |
|---|---|---|
| id、name | DeviceId、非空字符串，必填 | 逻辑身份与显示名称 |
| type | 非空字符串，必填 | 小写点分类型，例如 camera.rgbd、motor.bldc、custom.robotmind.probe |
| category | 枚举，必填 | sensor、actuator、controller、computing、power、communication、interface、mechanism、other |
| description、manufacturer、model | 可选字符串 | 描述、厂商、型号 |
| serial_number、revision | 可选字符串 | 物理序列号和硬件修订号。换兼容硬件可保留逻辑 ID |
| tags | 不重复的字符串数组 | 例如 left、wheel、front |
| properties、limits、metadata | 可选对象 | 缺省为空映射 |
| required | 必填布尔值，仅装配输入 | 解析至 Body.requiredByDevice，不能写入设备固有属性 |

已知类型例如 arm.serial 的 dof 必须是正整数，reach_m 必须是正数。夹爪开度满足 0 ≤ min_opening_m ≤ max_opening_m。额定质量和载荷不能为负。未知类型只做通用校验并保留原数据。类型和 category 都不能作为操作许可。

### 4.2 DeviceState 与状态机

| 维度 | 取值 | 初始值 |
|---|---|---|
| lifecycle | CREATED、OFFLINE、INITIALIZING、READY、DISABLED、SHUTTING_DOWN | CREATED |
| health | UNKNOWN、HEALTHY、WARNING、DEGRADED、FAULT | UNKNOWN |
| activity | UNKNOWN、IDLE、BUSY、STOPPING | UNKNOWN |
| telemetry、diagnostics | PropertySet、Diagnostic[] | 空 |
| last_update、last_heartbeat | 可选 Timestamp | 未采样 |
| revision | UInt64，单次激活内单调增加 | 0 |

允许的生命周期转换如下。状态更新只改变健康、活动或遥测时允许保持原 lifecycle。

```text
CREATED → OFFLINE → INITIALIZING → READY → SHUTTING_DOWN → OFFLINE
             ↕            │          │
          DISABLED        └→ OFFLINE ←┘
```

初始化失败或失联进入 OFFLINE。失联时活动置 UNKNOWN，保留故障及最近数据并标明失效。健康恢复须收到新自检结果。仅心跳不能证明空闲。READY 可与 BUSY、WARNING 同时存在。新工作仅允许从 READY 下的 IDLE 开始，正常结束回 IDLE，停止流程为 BUSY → STOPPING → IDLE，最后一步需要停止确认。失联后的 UNKNOWN 只能由明确回读解除。

### 4.3 Device 接口

| 只读接口 | 返回与语义 |
|---|---|
| getId()、getName()、getType()、getCategory() | 对应标识、名称、类型、分类 |
| getDescriptor()、getTags()、hasTag(tag) | DeviceDescriptor、String[]、Boolean |
| getProperties()、getLimits() | PropertySet |
| getProperty(key)、getLimit(key)、hasProperty(key) | R(PropertyValue)、R(PropertyValue)、Boolean |
| getState()、getLifecycle()、getHealth()、getActivity() | 同一视图下的 DeviceState 与三个维度 |
| getTelemetry(key)、getDiagnostics() | R(PropertyValue)、Diagnostic[]。陈旧遥测不可作为当前值 |
| isReady()、isHealthy()、isBusy() | 分别判断 READY、HEALTHY、BUSY。isBusy 为假不能推断 IDLE |

内部写入统一经 applyStateUpdate(update)。updateTelemetry、updateHeartbeat、reportDiagnostic、clearDiagnostic 都是该入口的受限操作。更新携带 DeviceRef、source、seq、sample_time 和字段变更。先验来源、活动代次、设备 ID、来源内递增序号、时间顺序和状态转换，再一次提交。拒绝的事件不改变 revision。接受一次更新，设备和身体的运行版本各加一，汇总与快照同步发布。

## 5. Body 与物理拓扑

### 5.1 BodyDescriptor 和 BodyNode

| 对象 | 必填 | 可选 |
|---|---|---|
| BodyDescriptor | id、name、revision、root_node | model、description、tags、properties、limits、metadata |
| BodyNode | id、name、kind | properties、metadata。仅 kind 为 device 时必须有 device_id |
| MountRelation | parent、child、motion_type、detachable | transform |
| Transform | translation_m 三元数组、rotation_xyzw 四元数组 | 无 |

Body.revision 是配置修订字符串，例如 1.0.0。schema_version 管文件格式，DeviceDescriptor.revision 管硬件修订，BodyState.revision 管运行时变化。四者独立。已登记 BodyId 不允许覆盖，更新配置需停用并卸载旧版本。

节点 kind 取 structure 或 device。一个 Device 对应且只对应一个设备节点。Body.root_node 指向唯一根节点，可为结构或设备。根无父边，其他节点恰有一个父边。节点 N 个时边数为 N−1，且必须从根访问所有节点、无环、无自引用。物理复杂闭链在首期只描述装配生成树，不能依此计算闭链运动。

### 5.2 空间语义

motion_type 取 fixed 或 movable，detachable 独立表示可否拆卸。可拆卸不授予热插拔权限。子系相对于父系的位姿记作 T_parent_child，子系点变换到父系时先旋转再平移。采用右手系，身体基准 X 向前、Y 向左、Z 向上。四元数顺序 xyzw，单位旋转为 [0,0,0,1]。分量必须有限，建议首版接受范数与 1 的绝对差不超过 0.000001。

缺少 transform 表示未知。movable 上的变换仅是参考值。示例中 arm_node 表示整台机械臂的基座，工具相对该基座可动。C 的两个工具在末端固定并存，相对基座均为 movable，不能据此推断独立运动链。不计算运动学、实时位姿或碰撞。

### 5.3 BodyTopology 接口

| 接口 | 返回与约束 |
|---|---|
| getRoot()、getNode(id)、hasNode(id) | BodyNode、R(BodyNode)、Boolean |
| getAllNodes() | BodyNode[]，根开始先序 |
| getParent(id)、getChildren(id) | R(Optional(NodeId))、R(NodeId[])。根无父，叶无子 |
| getAncestors(id)、getDescendants(id) | R(NodeId[])，排除自身。祖先从父到根，后代按先序 |
| getNodeByDevice(deviceId) | R(BodyNode)，使用 deviceNodeIndex |
| getPath(from,to) | R(NodeId[])，沿唯一无向路径，含两端。相同节点返回单元素 |
| getMountRelation(childId) | R(Optional(MountRelation))，根返回空值 |
| isAncestor(parent,child)、getDepth(id) | R(Boolean)、R(UInt)。严格祖先，根深度 0 |
| validate() | ValidationReport，重查拓扑不变量 |

例如 A 中 gripper_main 的设备路径应为 base_link → arm_node → gripper_node。夹爪与相机之间的路径为 gripper_node → arm_node → base_link → camera_node。该关系仅证明安装归属。

### 5.4 Body 查询接口

| 接口 | 返回与语义 |
|---|---|
| getId()、getName()、getModel()、getDescriptor() | BodyId、String、Optional(String)、BodyDescriptor |
| getRevision()、getEpoch()、getState()、getSnapshot() | 配置修订、代次、BodyState、BodySnapshot |
| getDevices()、getDevice(id)、hasDevice(id)、getDeviceCount() | DeviceView[]、R(DeviceView)、Boolean、UInt |
| findDevicesByType(type)、findDevicesByCategory(category) | DeviceView[]，精确匹配 |
| findDevicesByTag(tag)、findDevicesByHealth(health) | DeviceView[]，按完整标签或健康值匹配 |
| getRequiredDevices()、getFaultDevices() | DeviceView[]，分别按装配要求、设备 FAULT 查询 |
| getTopology()、getRootNode()、getDeviceNode(deviceId) | BodyTopology、BodyNode、R(BodyNode) |
| getDevicesUnder(nodeId)、getDevicePath(deviceId) | R(DeviceView[])，包含起点设备。R(NodeId[])，根到设备节点 |
| isActive()、isHealthy()、hasFault()、hasRequiredDeviceFault() | Boolean。后两项指设备明确故障及必需设备故障或确认失联 |
| isDeviceReady(id) | R(Boolean)，缺失设备不能与未就绪混淆 |

## 6. BodyState、快照与切换

BodyState 包含 lifecycle、health、epoch、revision、last_update、diagnostics、device_count、ready_count、fault_count、offline_count。汇总计数按各维度独立计算，互有重叠，不能相加作为总数。生命周期为 LOADED → INITIALIZING → ACTIVE → DEACTIVATING → INACTIVE，可从 INACTIVE 再初始化。加载完成时健康 UNKNOWN，未激活 epoch 为 0。

### 6.1 健康汇总优先级

| 优先级 | 判定条件，首条命中生效 | BodyHealth |
|---|---|---|
| 1 | 必需设备 FAULT、确认失联或被禁用 | FAULT |
| 2 | 必需设备尚未完成初始化、健康未知或关键状态已过期 | UNKNOWN |
| 3 | 任一设备告警或降级，或非必需设备未就绪、状态未知、故障 | DEGRADED |
| 4 | 全部 READY 且 HEALTHY | HEALTHY |

初次连接前的 OFFLINE 不等于确认失联。仿真更新的诊断信息区分二者。ACTIVE 只说明当前选中了这具身体。某个设备故障时仍应能查询快照，不将故障身体从管理器中静默移除。

### 6.2 BodySnapshot

快照包含 body_id、epoch、revision、timestamp、descriptor、requiredByDevice、body_state、device_snapshots、topology。初次激活发布 revision 1，此后同一代次单调递增。读取时只发布整个快照，读者不能看到新设备状态配旧统计。旧快照可用于分析，禁止作为当前代次写入凭据。

### 6.3 BodyManager

| 接口 | 返回与约束 |
|---|---|
| loadBody(path)、registerBody(body) | R(BodyId)，加载校验和登记分离，重复 ID 拒绝 |
| getBody(id)、getBodies() | R(BodySnapshot)、BodySnapshot[]，按 BodyId 排序 |
| getActiveBody()、getActiveSnapshot()、hasActiveBody() | R(只读 Body 视图)、R(BodySnapshot)、Boolean，无活动项返回 BODY_NOT_ACTIVE |
| activateBody(id)、switchBody(id) | R(BodySnapshot)。已有其他活动项时用 switchBody。同一活动 ID 重复请求返回当前快照 |
| deactivateBody()、unloadBody(id) | R(Unit)。活动身体必须先停用才能卸载 |

1. 加载并验证候选配置。模拟器独立准备候选设备状态，不能对现有活动身体发布更新。
2. 切换前核对当前快照。任一设备 BUSY、STOPPING 或活动未知且无法确认停止，均拒绝切换。首期只通过模拟状态确认空闲。未来还要检查持物、资源、任务与停止锁存。
3. 串行提交前重查当前 epoch 和 revision。确认可停用旧身体，再发布新活动引用、代次和快照。全局激活计数递增，A → B → A 也必须产生三个不同代次。
4. 候选校验、准备失败时原活动项及代次不变。若旧身体已失效且无法恢复，进入无活动身体状态并明确报告，不伪造回滚。停用后拒绝该代次的所有运行时更新。

## 7. JSON 配置与校验

正式结构见 [body.schema.json](V0.0.1/body.schema.json)，采用 JSON Schema 2020-12。UTF-8、无注释、不允许重复键。除属性映射、metadata 与 extensions 之外，结构层不接收未知字段。未提供可选数组或映射时默认空集合，未提供物理数值时保留未知。

| 顶层键 | 约束 |
|---|---|
| schema_version | 必填字符串，本版精确接受 1.0 |
| body | 必填 BodyDescriptor |
| devices | 至少一个设备，每项含 required |
| nodes | 至少一个身体节点 |
| mounts | 必填数组，单节点时可为空 |
| extensions | 可选对象，按扩展名称隔离。不得覆盖已有字段或获得执行权限 |

### 7.1 完整最小配置

以下为 D 的文件内容。示例参数仅用于描述和检查配置，不能作为硬件选型依据。

```json
{
  "schema_version": "1.0",
  "body": {
    "id": "robot_d",
    "name": "观察机器人",
    "revision": "1.0.0",
    "root_node": "base_link"
  },
  "devices": [
    {
      "id": "camera_front",
      "name": "前置深度摄像头",
      "type": "camera.rgbd",
      "category": "sensor",
      "required": true,
      "properties": {
        "resolution_width_px": 1280,
        "resolution_height_px": 720,
        "frame_rate_hz": 30
      },
      "limits": {
        "min_depth_m": 0.2,
        "max_depth_m": 5
      }
    }
  ],
  "nodes": [
    {
      "id": "base_link",
      "name": "底座",
      "kind": "structure"
    },
    {
      "id": "camera_node",
      "name": "前置深度摄像头节点",
      "kind": "device",
      "device_id": "camera_front"
    }
  ],
  "mounts": [
    {
      "parent": "base_link",
      "child": "camera_node",
      "motion_type": "fixed",
      "detachable": true,
      "transform": {
        "translation_m": [
          0,
          0,
          0.6
        ],
        "rotation_xyzw": [
          0,
          0,
          0,
          1
        ]
      }
    }
  ]
}
```

### 7.2 配套示例与预期

| 配置 | 设备 | 设备 / 节点 / 边 | 必需设备 |
|---|---|---|---|
| [A 夹爪](V0.0.1/robot_a.json) | 深度相机、机械臂、平行夹爪 | 3 / 4 / 3 | arm_main |
| [B 吸盘](V0.0.1/robot_b.json) | 深度相机、机械臂、吸盘 | 3 / 4 / 3 | arm_main |
| [C 双工具](V0.0.1/robot_c.json) | 深度相机、机械臂、夹爪、吸盘 | 4 / 5 / 4 | arm_main |
| [D 观察](V0.0.1/robot_d.json) | 深度相机 | 1 / 2 / 1 | camera_front |
| [自定义](V0.0.1/robot_custom.json) | custom.robotmind.probe | 1 / 2 / 1 | probe_main |

[总体场景数据](RobotMind-scenarios.json) 是后续能力与策略测试的简化输入，不能直接交给 BodyLoader。设备额定载荷与装配后的净载荷、组合标定上限含义不同，不能互相替代。

### 7.3 加载与验证接口

| 模块 | 接口 | 语义 |
|---|---|---|
| BodyLoader | loadFromFile(path)、loadFromString(json)、loadFromConfig(config) | R(Body)，只构造 LOADED 对象 |
| BodyLoader | validateFile(path)、getSupportedSchemaVersions() | ValidationReport、String[] |
| BodyValidator | validate(config)、validateTopology(topology,devices) | ValidationReport，尽可能一次返回独立问题 |

加载顺序为解析和查重 → 格式与版本 → 设备属性 → 节点引用 → 拓扑及位姿 → 构建索引 → 创建初始状态 → 返回完整 Body。Schema 检查基本字段、枚举、数组维度和对象形状。重复键必须在解析时捕获。嵌套属性值、跨对象唯一性、引用、树约束、四元数范数和物理取值范围由语义校验器负责。

ValidationReport 包含 valid、errors[]、warnings[]。每项含 code、severity、path、message、related_id。任何 error 阻止登记。warning 保留并可查询。解析错误应附行列，引用错误定位到原始输入，不能只输出内部索引位置。

```json
{"code":"DEVICE_DUPLICATE_ID","severity":"error","path":"$.devices[2].id","message":"设备标识 camera_front 与第 1 项重复","related_id":"camera_front"}
```

### 7.4 错误码

下表按模块前缀列出完整后缀。例如 DEVICE_ 与 NOT_FOUND 组合为 DEVICE_NOT_FOUND。

| 前缀 | 后缀 | 处理 |
|---|---|---|
| DEVICE_ | NOT_FOUND、DUPLICATE_ID、INVALID_ID、INVALID_TYPE、INVALID_CATEGORY | 拒绝查询或配置，附设备 ID |
| DEVICE_ | INVALID_PROPERTY、PROPERTY_NOT_FOUND、PROPERTY_TYPE_MISMATCH、INVALID_LIMIT | 附属性名及预期类型或范围 |
| DEVICE_ | INVALID_STATE_TRANSITION、STALE_UPDATE | 拒绝更新并保留原状态 |
| BODY_ | NOT_FOUND、DUPLICATE_ID、CONFIG_INVALID、SCHEMA_UNSUPPORTED | 返回文件、路径及版本 |
| BODY_ | ROOT_NOT_FOUND、MULTIPLE_ROOTS、DUPLICATE_NODE、NODE_NOT_FOUND | 指出节点与引用路径 |
| BODY_ | TOPOLOGY_CYCLE、MULTIPLE_PARENTS、ORPHAN_NODE、DEVICE_UNMAPPED、DEVICE_MULTIPLE_NODES、INVALID_TRANSFORM | 拒绝建树并附相关边或设备 |
| BODY_ | NOT_ACTIVE、BUSY、STALE_EPOCH、ACTIVATION_FAILED | 返回当前活动项及失败阶段 |

## 8. 验收清单

以下是待实现的行为测试规格。T18 至 T25 等动态测试需要模拟器提供带时间和代次的更新。静态配置检查不能替代运行时测试。

| 编号 | 输入或动作 | 预期 |
|---|---|---|
| T01 | A 加载 | LOADED，设备初始 CREATED，未宣称健康 |
| T02 | A 设备集合 | 3 个设备，4 个节点，3 条边 |
| T03 | 按 ID 查询 arm_main | 返回六轴机械臂描述，缺失 ID 返回 DEVICE_NOT_FOUND |
| T04 | C 按 gripper.parallel 查询 | 仅返回 gripper_main |
| T05 | C 按 mechanism 查询 | 机械臂和两件工具 |
| T06 | 按整数读取 dof | 返回 6，错误类型被拒绝 |
| T07 | 查询不存在的属性 | DEVICE_PROPERTY_NOT_FOUND |
| T08 | 读取同一快照两次 | revision 相同，内容一致 |
| T09 | D 获取根 | base_link，深度 0，无父 |
| T10 | A 查询 arm_node 子节点 | 仅 gripper_node |
| T11 | A 查询夹爪祖先 | arm_node、base_link |
| T12 | C 查询 arm_node 子树 | 机械臂和两件工具 |
| T13 | A 从夹爪查相机路径 | 经 arm_node、base_link 到 camera_node |
| T14 | A 将机械臂父改为夹爪 | 检测到环，拒绝加载 |
| T15 | A 删除夹爪挂载边 | 报告孤立节点或多根 |
| T16 | A 节点引用缺失设备 | DEVICE_NOT_FOUND 并附 JSONPath |
| T17 | A 重复设备 ID | DEVICE_DUPLICATE_ID |
| T18 | 模拟 D 初始化 | CREATED → OFFLINE → INITIALIZING → READY，健康与活动由模拟器确认 |
| T19 | 模拟设备故障 | 更新设备状态、汇总、诊断及版本 |
| T20 | A 仅相机故障 | DEGRADED，fault_count 为 1 |
| T21 | D 相机故障 | FAULT |
| T22 | 空闲 A → B → A | 代次严格递增 |
| T23 | 切换到校验失败的身体 | 保留当前身体和代次 |
| T24 | 向新身体发送旧代次更新 | BODY_STALE_EPOCH，版本不变 |
| T25 | 切换后读取旧快照 | 内容未变，不能写入当前身体 |
| T26 | 加载自定义类型 | 保留 channels 属性，无需核心分支 |
| T27 | 注入 BUSY、STOPPING、未确认的 UNKNOWN | 各自拒绝切换 |
| T28 | 四元数全零及重复序号 | 前者拒绝配置，后者拒绝更新 |

## 9. 建议工程划分及首个里程碑

| 未来目录 | 主要内容 |
|---|---|
| include/robotmind/core、src/core | 标识、属性、Result、Error |
| include/robotmind/spatial | Vector3、Quaternion、Transform |
| include/robotmind/device、src/device | Device、DeviceDescriptor、DeviceState、枚举及更新协议 |
| include/robotmind/body、src/body | Body、描述、节点、安装、拓扑、汇总、快照、管理器、验证器 |
| src/adapters/json | BodyLoader 的 JSON 适配，领域头文件不暴露解析库 |
| configs/bodies、schemas | 身体示例、版本化 Schema |
| examples/body_inspector、tests | 控制台检查器、属性、状态、拓扑、切换测试与无效输入 |

建议按以下顺序实现，每一步都可独立验收。

1. 完成标识、属性和错误类型，建立 Device 描述、初态、只读查询。
2. 用 D 打通加载、校验和拓扑查询，再用 A 验证路径。加入 B、C 和自定义配置，验证同一程序无需重新编译。
3. 引入状态更新、BodyState、不可变快照。模拟正常初始化、设备失联、恢复与乱序更新。
4. 实现 BodyManager 受控切换。完成验收清单后再进入 V0.0.2 的 CapabilityDefinition、CapabilityInstance 和 Provider。

### BodyInspector 预期输出节选

以下展示 A 经虚拟初始化后的状态。仅加载时应显示 LOADED、CREATED 和 UNKNOWN。

```text
RobotMind Body Inspector  V0.0.1
robot_a    revision 1.0.0    epoch 1    ACTIVE    HEALTHY

base_link
├── arm_node       [arm_main]       READY  HEALTHY  IDLE
│   └── gripper_node [gripper_main] READY  HEALTHY  IDLE
└── camera_node    [camera_front]   READY  HEALTHY  IDLE

Devices 3    Nodes 4    Mounts 3    Errors 0    Warnings 0
```

发布门槛为全部配置可解释、非法装配可定位、状态汇总一致、旧代次不污染新身体。首版不引入动作执行、真实硬件接入或任务规划。
