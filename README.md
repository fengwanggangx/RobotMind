# RobotMind V0.1 仿真版

C++20 单进程虚拟身体与能力模型。设计基线见 [Device 与 Body](plan/RobotMind-V0.0.1.md)。原始配置和 Schema 统一保留在 [plan/V0.0.1](plan/V0.0.1)，无需复制到工作目录。技能执行仅作用于虚拟工作台，无真机驱动和硬件控制。

## V0.2 W3 只读定位闭环

[开发计划](plan/RobotMind-V0.2.md) · [W0 对照](plan/RobotMind-V0.2-W0.md) · [W1 验证](plan/RobotMind-V0.2-W1.md) · [W2 验证](plan/RobotMind-V0.2-W2.md) · [W3 验证](plan/RobotMind-V0.2-W3.md) · [新增用例](tests/perception/cases.json)

原任务入口保持仿真。新程序 `PerceptionInspector` 使用同一 D 体定位请求，分别运行仿真和文件回放。外部装配只允许采集与识别，任务不能指定文件、修改权限或发起交付。Windows 使用系统 BCrypt，非 Windows 构建需本地 OpenSSL Crypto 开发库。按下方双配置流程构建并运行 CTest，当前每种配置 184 项。将代码块最后一行的冻结命令替换为以下命令，输出目录须尚不存在。

```powershell
python -B tests/perception/verify.py "$run/Debug" "$run/Release" "$run/verification"
```

汇总程序逐名核对全量 JUnit，保留 `full.xml` 和 `selection.json`，比较两轮及跨配置结果，再将原 173 项的副本交给原冻结验收器并运行六项对照。新增 11 项覆盖 W1 至 W3。用 `ctest --test-dir $dir -L W3 --output-on-failure` 单独运行 5 组定位测试。复现原标签请运行 `./tests/perception/w0/reproduce.ps1`。

在仓库根目录运行。下例依次执行仿真、遮挡后恢复和持续遮挡。生成样本时须指定新目录。固定标记和相机标定见 [合成夹具](tests/perception/fixtures.json)，识别器针对正视或近正视、四分之一圈旋转的 6 × 6 黑白编码。未验证真实相机。

```powershell
$inspect = "$run/Release/PerceptionInspector.exe"
$request = "configs/task-locate.json"
& $inspect sim $request
python -B tests/perception/recording.py "$run/recovery" occluded A
& $inspect replay "$run/recovery/manifest.json" $request
python -B tests/perception/recording.py "$run/blocked" occluded occluded occluded
& $inspect replay "$run/blocked/manifest.json" $request
```

标准输出为单个 JSON。先检查 `state` 和 `code`，仅 `SUCCEEDED` 含工作台坐标系位姿，单位为米，四元数顺序为 xyzw。沿 `sources → frames → calls` 可核对采集命令、标定版本和原始摘要。`replies`、`submissions`、`events` 和 `task_events` 记录缺失原因、补采及终态复核。退出码 0 表示已生成终态报告，包含有界失败。参数错误返回 2，请求或装配被拒返回 1，错误写入标准错误流。

### W2 独立文件回放

单独生成无答案的合成样本并以 1000 ms 为会话起点回放。输出每行对应一次成功消费，列出命令号、原始帧序号、曝光、到达、回执时间和三项 SHA-256。

```powershell
python -B tests/perception/recording.py "$run/clip"
& "$run/Release/FrameReplay.exe" "$run/clip/manifest.json" 1000
& "$run/Release/FrameReplay.exe" "$run/clip/manifest.json" 1000 delay 102 37
```

最后一行只将第 102 号帧的到达推迟 37 ms。也可将 `delay 102 37` 换成 `reject 102`、`drop 102`、`disconnect 102` 或 `corrupt 102`。遇到首次失败即停止，标准错误输出原因，进程返回非零。样本目录只需 `manifest.json`、`calibration.json`、配对的 P6 RGB8 和大端 P5 16 位深度文件。仅支持规范化 PNM 头，预加载像素总量上限 64 MiB。

## V0.1 仿真回归与冻结

冻结标签为 `V0.1`，CMake 工程版本为 `0.1.0`。参见[冻结复审报告](plan/RobotMind-V0.1-freeze-reassessment.md)。

[详细设计](plan/RobotMind-V0.0.9.md) · [专项映射](tests/acceptance/cases.json) · [运行器](tests/acceptance/ScenarioRunner.cpp) · [验收脚本](tests/acceptance/check.py)

在 x64 Developer PowerShell 仓库根目录执行。测试使用 Ninja、Python 3.9 以上及其标准库。关闭 BUILD_TESTING 时无需 Python。使用新目录，给两个构建和报告预留约 2 GB。

```powershell
$run = Join-Path $env:TEMP ("RobotMind-" + [guid]::NewGuid().ToString("N"))
foreach ($mode in "Debug", "Release") {
    $dir = Join-Path $run $mode
    cmake -S . -B $dir -G Ninja "-DCMAKE_BUILD_TYPE=$mode" -DBUILD_TESTING=ON
    if ($LASTEXITCODE) { throw "$mode configure" }
    cmake --build $dir -j 3
    if ($LASTEXITCODE) { throw "$mode build" }
    ctest --test-dir $dir -j 2 --output-on-failure --no-tests=error --output-junit results.xml
}
cmake "-Ddebug_dir=$run/Debug" "-Drelease_dir=$run/Release" "-Doutput=$run/report" -P tests/freezeAcceptance.cmake
```

每种配置共 173 项，含原有 144 项、端口替身 P44 和 28 项 M6 验收。用 `ctest --test-dir $dir -L M6 --output-on-failure` 单独排查 M6。完整汇总需要两个全量 results.xml 和对应 m6 证据目录，输出目录须尚不存在。检查 summary.md、coverage.json、comparisons.json 和 SHA256SUMS。重复诊断请另选目录，避免覆盖原始证据。报告含当前工作树的源码副本，分享前请核对范围。

策略可用 `method_template` 指定已支持的动作模板，新 ID 的抓取与放置仍须按模板配对。换体重建执行器时传入当前虚拟时间。初次启动默认从 0 开始。

### V0.1 仿真冻结复审

按[首次评审](plan/RobotMind-V0.1-freeze-review.md)复测时，继续从仓库根目录运行下列命令。脚本在临时副本上验证原样输入、合法会话改名及四种证据破坏，单独输出 results.json。

```powershell
python -B tests/acceptance/verify_freeze.py "$run/Debug" "$run/Release" "$run/controls"
```

核对 manifest.json 的 candidate 与 inputs.sha256 的 SHA-256。会话编号在新进程中重新生成，跨轮、跨构建比较采用同一场景各文件共用的会话映射。原始事件、端点和证明保留真实编号。T03 验证版本差异和缺失能力，T05 固定宽度复测载荷，T19 分开试验换体与重启。snapshot.json 中的 proofs 和 goal_proof 可核对采样时刻、截止时间与版本。

装配时通过 [CapabilityQuery](include/robotmind/ports/capability.h) 读取能力快照，通过 [ResolutionPort](include/robotmind/ports/resolution.h) 注入策略查询、绑定和复验。原先直接调用静态 StrategyResolver 方法的调用方需改用实例方法。真实端口和替身示例分别见 [Station](examples/execution_inspector/station.h) 与 [P44](tests/PlanningTests.cpp)。

## 构建与测试

使用 Visual Studio 的 x64 Developer PowerShell，确保 CMake 3.21 以上和 Ninja 在 PATH 中。构建无需联网或安装 XEngine。

```powershell
cmake -S . -B build-v01 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build-v01 -j 3
ctest --test-dir build-v01 --output-on-failure
.\build-v01\BodyInspector.exe .\plan\V0.0.1\robot_d.json
.\build-v01\BodyInspector.exe .\plan\V0.0.1\robot_a.json --simulate
```

默认只读配置，对应 LOADED / CREATED / UNKNOWN。加 `--simulate` 后使用模拟器完成离线、初始化和自检，显示 ACTIVE / READY / HEALTHY。退出码 0 表示成功，1 表示加载或激活失败，2 表示命令行参数错误。Release 版可将目录改成 build-v01-release，并指定 CMAKE_BUILD_TYPE=Release。

## V0.0.8 任务规划与重规划

[详细设计](plan/RobotMind-V0.0.8.md) · [任务入口](include/robotmind/runtime/task.h) · [规划器](include/robotmind/planning/planner.h) · [搜索预算](configs/planning.json) · [验收用例](tests/PlanningTests.cpp)

从仓库根目录运行下列命令。TaskInspector 无参数时运行 A–D 与四种物体的交付矩阵。单任务模式中，身体由仿真装配选择。任务 JSON 只声明目标、限制和超时。示例键的幂等作用域为同一进程会话内的调用主体。

```powershell
.\build-v01\TaskInspector.exe
.\build-v01\TaskInspector.exe C configs/task-deliver.json --key demo-1
.\build-v01\TaskInspector.exe D configs/task-locate.json --key demo-2
.\build-v01\TaskInspector.exe --scenario configs/task-replan.json
ctest --test-dir build-v01 -R '^(P[0-9]+|planning_acceptance)$' --output-on-failure
```

- 交付要求在目标区、受目标面支撑、稳定、未持有且身体空闲。TaskManager 在每一步结束后用世界快照和任务参数复核目标。已满足目标可以零动作结束。
- 规划器从效果索引反查生产技能，分片搜索的默认深度为 8，单轮最多扩展 128 个节点，每个任务最多重规划 2 次。未来步骤只做条件估价。实际执行经 M4 重新绑定，原链持物期间禁止换工具。
- 双源面脚本在首个计划发布后改变物体支撑。输出应包含 PLAN_RETIRED、REPLAN_STARTED 和第二版 PLAN_PUBLISHED。旧计划无物理启动。普通任务中不能传入故障、步骤或设备命令。
- 输出是 JSONL。任务事件与执行事件按场景、seq 排序。用 TASK_TERMINAL 的 state 和 reason 判断业务结果。BLOCKED 需要独立复核或接管。检查器正常处理了失败任务也可以返回 0。
- 嵌入应用时链接 robotmind_planning，按主体和会话保留同一个 TaskManager，串行驱动 tick。受阻时继续处理停止与复核。subscribe 返回指定游标后的事件副本。测试大量重复键时请在同一会话内做，独立启动检查器会新建会话。
- planning_acceptance 运行两轮回放，在构建目录生成 planning-matrix.jsonl 和 planning-faults.jsonl。后者是双源面重规划场景，其他故障由 P01–P43 单独覆盖。
- 同一任务绑定一个物体。执行层按技能和阶段共享预算，跨计划保留技能截止时间、资源等待截止时间和实际启动次数。START 事件中的 obligation、phase、attempts、samples 分别记录技能、阶段、物理尝试次数和采集轮数。定位与辅助定位共用额度，识别与健康刷新不重复扣账。

## V0.0.7 执行、安全与恢复

[详细设计](plan/RobotMind-V0.0.7.md) · [执行接口](include/robotmind/execution/runtime.h) · [租约接口](include/robotmind/execution/resources.h) · [运行配置](configs/execution.json) · [专项测试](tests/ExecutionTests.cpp)

在仓库根目录运行。无参数时，ExecutionInspector 按独立场景夹具验证 16 个组合。7 个可行组合各自在同一会话内完成抓取、原工具持物移交和放置。其余 9 格验证拒绝原因及物理调用为零。

```powershell
.\build-v01\ExecutionInspector.exe
.\build-v01\ExecutionInspector.exe configs/execution-normal.json
.\build-v01\ExecutionInspector.exe configs/execution-carry-loss.json
ctest --test-dir build-v01 -R '^(E[0-9]+|execution_acceptance)$' --output-on-failure
```

脚本按顺序提交步骤，前一步成功才提交下一步。正常脚本中身体 C 使用夹爪搬运两用盒。故障脚本在抬升后断开原夹爪，应看到 DEVICE_LOST、UNCERTAIN、停止回读和 BLOCKED。检查器退出码 0 表示运行与审计完成，业务结果看 JSONL 中的终态。格式错误、未命中的故障和断言失败返回非零。

- Runtime 的调用方负责串行驱动 tick。等待后继步骤时仍须推进虚拟时间，以便续租、采样和检查任务截止。资源与端口的生命周期应覆盖 Runtime。
- 控制端口和传感器由仿真装配提供。普通命令仅经安全门派发，单次回执不能代替完整技能后置条件。取消不自动松开工具。复核、接管和复位使用独立的仿真权限。
- execution_acceptance 在构建目录写入 execution-matrix.jsonl 与 execution-faults.jsonl，逐行对照两轮归一化回放。E01 至 E32 另行覆盖故障、时序、授权和隔离。Debug 和 Release 可分别用 Get-FileHash 对照两个文件。
- 本版只接受内部步骤和仿真脚本。任务分解、自动规划与重规划留给 M5。仿真时间和授权不能用于真机安全控制。

## V0.0.6 技能与策略系统

[详细设计](plan/RobotMind-V0.0.6.md) · [解析接口](include/robotmind/strategy/resolver.h) · [技能配置](configs/skills.json) · [策略配置](configs/strategies.json) · [绑定档案](configs/binding-profiles.json) · [专项测试](tests/StrategyTests.cpp)

在仓库根目录运行。无参数时检查器依次解析 A 至 D 的 16 个抓取请求，并为 7 个合格组合另建持物夹具，检查正式放置。单请求模式接受身体代号、场景物体名和步骤 JSON。示例使用身体 C 和两用盒。

```powershell
.\build-v01\StrategyInspector.exe
.\build-v01\StrategyInspector.exe C box configs/step-pick.json
ctest --test-dir build-v01 -R '^(S[0-9]+|strategy_acceptance)$' --output-on-failure
```

每个请求输出一行 JSONL。示例中 JawPick 与 VacuumPick 均合格，成本分别为 10 和 15，选择 JawPick。witness 给出 JawPlace 的释放见证。仅 SELECTED 产生绑定提案。NEED_OBSERVATION 要求补证，WAIT_RESOURCE 表示当前占用冲突，NO_COMPATIBLE_BINDING 需查看 reason 和各组合的 failures。单请求模式使用初始空手场景，直接请求放置会被拒绝。矩阵断言失败、非法输入和预算耗尽返回非零退出码。

strategy_acceptance 在构建目录写入 strategy-matrix.jsonl，比较两轮回放并检查解析模块依赖。S01 至 S22 覆盖配置、候选、边界、冲突、失效与持物连续性。整个 M3 只读解析，不执行抓放、不申请租约。验证所需的后续帧在执行期提供。

## V0.0.5 世界模型与条件系统

[详细设计](plan/RobotMind-V0.0.5.md) · [领域类型](include/robotmind/domain/world.h) · [读写端口](include/robotmind/ports/world.h) · [运行入口](include/robotmind/world/model.h) · [验收测试](tests/WorldTests.cpp)

从仓库根目录运行。检查器使用已激活身体的注册表作用域，回放虚拟传感器和动作影响事件，全程不发送设备命令。

```powershell
.\build-v01\WorldInspector.exe plan/V0.0.1/robot_c.json configs/providers.json configs/world.json configs/world-initial.json configs/world-delivery.json
.\build-v01\WorldInspector.exe plan/V0.0.1/robot_c.json configs/providers.json configs/world.json configs/world-initial.json configs/world-conflict.json
ctest --test-dir build-v01 -R '^(W[0-9]+|world_)' --output-on-failure
```

输出为 JSONL。每行包含虚拟时间、事件、事实变化、验证状态和完整条件树。查询成功退出 0，包括 FALSE 和 UNKNOWN，输入或回放失败退出 1，命令行参数错误退出 2。world_acceptance 会把两条轨迹各回放两次，比较规范化结果，并在构建目录保留 world-delivery.jsonl 和 world-conflict.jsonl。

| 场景 | 应观察到的结果 |
|---|---|
| 交付 | 1010 ms 拒绝释放前采样的迟到帧。1050 ms 等待第二帧，1250 ms 完成交付验证。1650 ms 首帧到期，实时条件变为 UNKNOWN，已验证的历史尝试仍为 VERIFIED |
| 冲突 | 质量观测 0.55 kg 与 1.3 kg 冲突时条件为 UNKNOWN。第二来源在 302 ms 到期后恢复 TRUE |

单个 WorldScope 固定一个身体与一个目标，FactKey 的第二项按谓词表示区域、表面、工具或坐标系。写入前通过 connect 绑定来源与代次。每轮观测使用相同 Round 和采样时间，在所有分量投递后调用 sealFrame。跨来源联合观测由调用方统一分配轮次。替换来源时调用 revoke，重新连接递增后的代次。使用者定期调用 drainChanges 取出事件，积压 4096 个变更集后须先清空队列。

当前按固定工作台小场景全量推导，再按事实内容差异发布版本。传感器时间均为同一虚拟时钟的毫秒数，位姿坐标为米。世界配置、仿真初态与脚本分开加载。业务读取 WorldPort，规划预测只能写入独立副本。M3 读取世界快照选择策略，M4 用新观测验收执行结果。

## V0.0.4 能力解析与选择

[设计](plan/RobotMind-V0.0.4.md) · [数据结构与接口](include/robotmind/capability/resolver.h) · [运行入口](include/robotmind/capability/runtime.h) · [评估与复核](src/capability/resolver.cpp) · [策略与排序键](src/capability/selection.cpp) · [测试](tests/ResolverTests.cpp)

```powershell
.\build-v01\CapabilityInspector.exe .\plan\V0.0.1\robot_c.json .\configs\providers.json --demo-resolver
```

示例以 0.06 m 目标开度请求 jaw.close。额定载荷要求为 0.8 kg 时选中夹爪，改为 1.3 kg 后报告 LIMIT_VIOLATION。模拟夹爪故障使原提案失效，恢复后重新选择。全程不发送动作指令。

### 构造一次请求

以下片段假定 runtime 已通过 activateAndAssemble 进入 Ready，now 为当前虚拟毫秒。

```cpp
ResolutionRequest req;
req.m_request_id = "pick-1";
req.m_requirement.m_minimum = { "jaw.close", 1, 0 };
req.m_requirement.m_args = { { "target_opening_m", { 0.06 }, "m" } };
req.m_requirement.m_limits = { { "rated_payload_kg", LimitKind::Interval, 0.8, "kg" } };
Result<ResolutionDecision> decision = runtime.resolve(req, now);
```

| 调用方 | 使用约定 |
|---|---|
| 部署 | 构造 CapabilityRuntime 时可传 SelectionPolicy::create 验证过的策略。成本按精确定义、Provider ID 和导出 ID 覆盖。默认成本全为零。 |
| 实时选择 | probe 返回完整报告。resolve 同时生成只读提案。先检查 Result，再检查 m_status 和 m_proposal。无合格者也是正常决策。 |
| 多角色探测 | captureResolutionFrame 只采样一次。将同一个 Frame、各角色请求和 runtime.policy() 传给 CapabilityResolver::probe。历史 Frame 仅代表当时状态。 |
| 筛选与排序 | 硬条件全部满足后，先匹配偏好，再按成本和 KeyOrder 升序。m_required 固定完整句柄，m_preferred 允许回退。报告的 m_candidates 按实例键排列，m_order 才是合格项排名。 |
| 复核 | revalidate 只检查原句柄。Result 成功且 valid() 为真时使用返回的新提案。旧截止时间到达、换代、跨会话时需重新解析。 |
| 范围 | 只判断已声明的单操作需求。资源是声明，尚未申请锁。多角色联合载荷、工具一致性、Skill 策略和执行均由后续层负责。 |

S01–S39 在 ResolverTests 中运行，含固定种子 41004 的 200 轮独立排序对照。S40 由完整 CTest 中已有的模型、能力、注册表及 Inspector 回归项验证。

## V0.0.3 注册中心与自动更新

[设计说明](plan/RobotMind-V0.0.3.md) · [运行入口](include/robotmind/capability/runtime.h) · [快照与索引](include/robotmind/capability/registry.h) · [回归测试](tests/RegistryTests.cpp)

```powershell
.\build-v01\CapabilityInspector.exe .\plan\V0.0.1\robot_c.json .\configs\providers.json --demo-fault
```

此演示取双工具身体 C 的八个实例，反查 gripper_main 的两个依赖项。注入夹爪故障时可用数降为 6，恢复时回到 8。两次各重评 2 项。不发送控制命令。

| 调用顺序 | 约定 |
|---|---|
| 准备 | BodyManager 先加载身体，生命周期长于 CapabilityRuntime。运行入口独占本次装配器，所有操作串行执行 |
| 装配 | activateAndAssemble 预检、切换并建表。reload 全量重装。replaceProvider 和 withdrawProvider 使用 scope、provider_id、generation 和结构版本，局部更新不覆盖其他实现 |
| 写入 | applyDeviceUpdate 和 submitServiceState 成功后同步重评。检查 Result 与回执中的 mode、source_accepted、diagnostics，源写入和派生表发布可能有不同结果 |
| 读取 | read(now) 先同步再返回视图。snapshot() 仅获取上次提交的不可变版本。使用视图的 find、list、get、explain、dependencies 和 dependents。跨轮次保留完整 InstanceHandle |
| 时钟 | tick(now) 对账和处理到期项。虚拟时间以毫秒计，必须单调不减。setMaxAge 默认关闭。没有后台线程，调用者要推进时钟，获取快照不会自动刷新采样时间 |
| 通知 | subscribe 同时返回基线和令牌。默认过滤纯证据刷新，按订阅者独立计序。回调读取 ChangeBatch 的前后快照，回调写请求延至下一轮。投递异常后的下一次更新附 ResyncRequired |
| 恢复 | PENDING 或 INVALID 时禁止使用旧可用结果。核实源后 reload 或 recover。需要修正装配时用新的完整配置。deactivate 受身体空闲约束，close 停止能力管理，不替代设备停机 |

当前以单个 Runtime 会话为身份边界。重评复用 CapabilityInstance.assess，依赖索引仅缩小重评集合。每次对账仍需采集完整源快照，发布时复制候选视图。服务缺乏证据时将 online 设为空值，明确离线时设为 false。服务重启或换约需显式重新装配。实时状态变化只保证在写入成功返回或下次 tick / read 前被观察到，无法追补轮询间隔内的瞬态故障。

## V0.0.2 能力检查

[设计基线](plan/RobotMind-V0.0.2.md) · [装配清单](configs/providers.json) · [测试](tests/capability.cpp)

```powershell
.\build-v01\CapabilityInspector.exe .\plan\V0.0.1\robot_c.json .\configs\providers.json
.\build-v01\CapabilityInspector.exe .\plan\V0.0.1\robot_a.json .\configs\providers.json --jaw-close-m 0.065
```

检查器使用模拟自检，显示实例、依赖、资源和约束来源。A、B、C、D、custom 的实例数分别为 6、6、8、2、0。带 --jaw-close-m 时只校验夹爪目标开度，单位为米。0.065 在 A 与 C 上通过，0.11 超出上限，B 与 D 缺少该操作。拒绝或装配失败返回 1，命令行格式错误返回 2。整个过程不发出动作。

| 入口 | 使用方式 |
|---|---|
| [CapabilityDefinition](include/robotmind/capability/definition.h) | standardDefinitions 提供八个精确 1.0 契约。Argument 以名称、强类型值和单位传入，长度用 m，线速度用 m/s，无单位传空字符串 |
| [IProvider](include/robotmind/provider/provider.h) | describe、validateBinding、prepare、describeOffers、getSnapshot、retire。通过 simulationInput 获取五个模拟实现描述及模拟视觉服务 |
| [CapabilityAssembler](include/robotmind/capability/assembler.h) | 生命周期短于关联的 BodyManager。validatePlan 做静态预检。assemble 原子替换整批。replaceProvider 只接收一个现有 provider_id 的清单并只返回替换项，其余实例保持有效 |
| [CapabilityInstance](include/robotmind/capability/instance.h) | 通过 assess 获取单次就绪状态。evaluateRequest 另行检查契约、参数、证据和范围。保留其所属 AssemblyReport 或按值复制实例 |

装配文件 schema_version 固定为 1.0。bodies 按身体 ID 索引，每项含 revision 和 providers。空数组明确表示无实现。单项必填 provider_id、type_id、exports，按角色填写 devices、services。可选 limits 按定义的维度名收窄，例如夹爪的 `"limits":{"opening_m":{"unit":"m","min":0.03,"max":0.09}}`。数值范围默认含端点。离散集合由 choices 取交集，布尔权限由 allowed 取逻辑与。实现目录在 [模拟适配层](src/adapters/sim/provider.cpp)，配置不会自动加载动态库。

每次检查都应通过 assembler.context 获取当前代次、设备、服务和实现状态。上下文为一次性值快照，旧上下文只能用于历史重放，不能证明当前可用性。now、maxAge、服务和设备采样时间采用同一虚拟毫秒时基。maxAge 缺省不启用过期计时。通过 snapshot 评估的 AVAILABLE 和请求的 ELIGIBLE 均不包含资源锁、安全授权或任务成功。V0.0.3 再接入动态注册和自动刷新。

## 身体模型开发入口

| 路径 | 用途 |
|---|---|
| [core/types.h](include/robotmind/core/types.h) | 强类型 ID、错误结果、递归属性。整数使用 int64_t |
| [device/device.h](include/robotmind/device/device.h) | 设备描述、三维状态、诊断与状态更新 |
| [body/body.h](include/robotmind/body/body.h) | 身体、节点、拓扑、配置加载和验证接口 |
| [body/manager.h](include/robotmind/body/manager.h) | 身体登记、激活、切换与快照 |
| [loader.cpp](src/adapters/json/loader.cpp) | UTF-8 解析、Schema 校验、领域对象转换 |
| [validator.cpp](src/body/validator.cpp) | 物理属性、图结构和引用校验 |
| [model.cpp](tests/model.cpp) | T01–T28 行为检查及扩展回归用例 |

BodyLoader 加载后，检查 Result.ok() 再访问 value() 或 error()。validateFile 对格式错误报告首处错误，进入语义校验后汇总多个问题。程序内 BodyConfig 输入需由调用者提供合法的类型化字段，直接走语义校验。CMake 将原 Schema 使用的局部引用与 const 约束映射到 RapidJSON 支持的 draft-04 表达并嵌入构建产物。更新原 Schema 时需复核关键字兼容性。

BodyManager 在单线程事件循环中使用。调用方串行执行读写。Body 和 Device 采用独立的只读值快照，代替额外的 Snapshot 和 View 包装类。使用引用访问器时先保留快照对象。设备状态通过 applyStateUpdate 统一提交。source 固定为 simulator，seq 按设备和代次递增，sample_time 是虚拟毫秒时标，遥测按整组替换。失联由模拟事件显式通知，未实现后台心跳计时器。切换要求所有设备均确认 IDLE，重复激活同一身体保持原代次。

## 复用与来源

基于本机 XEngine 版本 eb38bdc。仅迁入与领域无关的部分。

- 解析器复用已从 XEngine 适配的 container::with 和 container::try_vfind，进行允许集合、排除句柄与成本覆盖查询。排序沿用 RobotMind 的 KeyOrder。
- [双向索引](src/capability/index.cpp) 沿用 system/CSubscriptionMgr 的正反向去重、反查和空桶清理方法，将行情标识改为强类型来源与实例键。
- [到期调度](src/capability/registry.cpp) 参考 timer/CTimerManager 的时间与任务标识排序以及失效检查。使用调用方提供的虚拟时间和可直接删除的有序表，无 XEngine 后台线程及墙钟依赖。

- [common/numeric.h](include/robotmind/common/numeric.h) 从 XEngine/common/utility.h 提取 to_number，用于严格解析命令行宽度并拒绝尾随字符。
- [common/container.h](include/robotmind/common/container.h) 改编自 XEngine/common/container.h。保留 with、try_vfind 和 remove_at，使用 C++20 requires 区分关联与顺序容器。try_vfind 失败时保持输出不变，调用方必须检查返回值。
- 解析层复用 XEngine/strategy/CStrategyService.cpp 的 RapidJSON DOM 读取方式，保留布尔、整数、浮点、字符串、数组和对象类型。
- [RapidJSON](third_party/rapidjson/license.txt) 头文件来自 XEngine/include/release/rapidjson，保留原版权信息，作为解析层的私有依赖。交易、网络、日志和数据库组件均未引入。
