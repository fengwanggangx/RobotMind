# RobotMind V0.2 · W0 冻结基线复现报告

**2026-12-30 · 通过，可进入 W1。** 从 `v0.1.0` 独立检出，Debug 和 Release 各通过 173 项，原冻结汇总无差异。四类增量对照覆盖 7 个场景，两个构建各两轮共 28 份记录一致。本次只验收仿真基线与夹具准备情况。外部帧定位、拒采替身和设备试验尚未执行。

[开发计划](RobotMind-V0.2.md) · [原始 173 项](../tests/perception/w0/tests.json) · [增量基准](../tests/perception/w0/reference.json) · [新增用例](../tests/perception/cases.json) · [夹具清单](../tests/perception/fixtures.json) · [复现脚本](../tests/perception/w0/reproduce.ps1)

## 1. 复现对象与差异

| 项目 | 本次记录 |
|---|---|
| 软件 | `v0.1.0` → `ab8473a2b4d360245ddbb06be7050e9d7ce8db91`，工程 0.1.0 |
| 工作树 | 开始时 `main` 为 `b5b79a2`，与标签仅差 V0.2 计划的 Markdown 和 HTML。另建 detached worktree，构建前后均干净 |
| 工具链 | Windows x64，MSVC 19.52.37032.0，CMake 4.3.1-msvc1，Ninja 1.13.2，Python 3.13.15，`BUILD_TESTING=ON` |
| 输入摘要 | [manifest.json](../out/V0.2-W0/report/manifest.json) 的 candidate 为 `75b92733f6fcbe19b6ae96d9fd4d5b8ca185441d4217d0e2332f884669ff4ccb`。已复算 [inputs.sha256](../out/V0.2-W0/report/inputs.sha256) 并逐一核验 164 份输入和 [SHA256SUMS](../out/V0.2-W0/report/SHA256SUMS) 的 1,561 条记录 |
| 构建差异 | 首次 Debug 增量链接时 `PlanningTests.exe` 和 `ScenarioRunner.exe` 报 LNK1104。确认无在运行的相关进程后，沿用旧归档 Debug 的 `/debug /INCREMENTAL:NO` 重新链接成功。Release 使用默认值。保留首次失败日志 |

本地 `out/V01-final` 对应首次冻结 `V0.1`（`4a5f76c`），未找到可逐文件比对的旧 `ab8473a` 报告。本次从标签重建，未沿用历史通过数或复审候选摘要。与首次冻结实物交叉核对，两个构建的测试名、16 格汇总以及 D 四格交付、C 搬盒、T16、T15 和 T23 重规划的两轮归一化记录一致。标签间的代码修复保留。D 无初始位姿的完整记录由本次补采。

本机 `core.autocrlf=true`。对照本次归档的 164 项路径，主工作树与独立检出有 68 项仅换行不同，统一 LF 后内容差异为 0。candidate 按独立检出的实际字节计算，跨环境比对摘要时需保留换行设置。两个 Git 标签、原 CTest 注册及 M6 验收器均未改动。

## 2. 双配置与冻结验收

| 配置 | 全量通过 | 失败 / 跳过 | CTest 实耗 | M6 | 编译依赖 / 自检反例 |
|---|---:|---:|---:|---:|---:|
| [Debug](../out/V0.2-W0/report/Debug/results.xml) | 173/173 | 0 / 0 | 98.56 s | 28/28 | 9 个单元 / 27 项 |
| [Release](../out/V0.2-W0/report/Release/results.xml) | 173/173 | 0 / 0 | 30.54 s | 28/28 | 9 个单元 / 27 项 |

原 `freezeAcceptance.cmake` 逐名检查 144 项历史回归、P44 和 28 项 M6。两份 JUnit 与保存名单一致，无重复、缺项或额外项。[覆盖记录](../out/V0.2-W0/report/coverage.json)含 T01–T24、矩阵、扩展、依赖和自检。[跨轮及跨构建差异](../out/V0.2-W0/report/comparisons.json)为 `[]`。

[交付矩阵](../out/V0.2-W0/report/Debug/cases/matrix/matrix.json)共 7 格成功、9 格预期拒绝。数字为单次任务的端点启动数，含采集与识别。所有拒绝格均零启动。

| 身体 | 水瓶 | 光滑板 | 两用盒 | 重箱 |
|---|---|---|---|---|
| A | 夹爪 35 | UNSUITABLE | 夹爪 35 | OUT_OF_RANGE |
| B | UNSUITABLE | 吸盘 32 | 吸盘 32 | OUT_OF_RANGE |
| C | 夹爪 35 | 吸盘 32 | 夹爪 35 | OUT_OF_RANGE |
| D | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY |

- T15 首派前复验由 `REQUIRED_BINDING_LOST` 转为 `VALID`，切换吸盘后成功，32 次启动，无夹爪启动。
- T19 换体拒绝旧序号 900，重启后旧观测与命令分别报 `SCOPE_MISMATCH` 和 `STALE_BINDING`，新任务成功。
- T23 在序号 5、7、8、11 分别发布计划 1、撤销、启动重规划和发布计划 2。全部启动归属计划 2。
- T24 顶层和目标参数层的三种非法字段共六次拒绝，均无调用。
- X1 正序和反序注册均由 alternate_jaw 完成三次夹爪调用，缺失释放能力时以 TOOL_MISMATCH 零启动拒绝。X2 光滑板从 UNSUITABLE 变为吸盘抓放成功，改名为 PadPick / PadPlace 后仍通过，双工具搬盒仍选夹爪。
- [完整汇总对照](../out/V0.2-W0/controls/results.json) 6/6 符合预期。原样与合法会话改名退出 0。篡改计划、世界版本、租约令牌和证据到期时间均退出 1，两个构建分别命中 `proof ownership 99`、`proof world 99`、`lease token command 1`、`evidence window 99`。

## 3. W1 增量对照

| 场景 | 输入与实际调用 | 验证与资源结余 |
|---|---|---|
| [D 定位](../out/V0.2-W0/incremental/Debug/D.locate/round-1/raw.log) | P07 同条件，D、bottle、无初始位姿，禁运动，期限 5000 ms。世界版本 3，目标 UNKNOWN。单步 LocateObject / VisualLocate | 序号 24 在 10 ms 验证世界版本 4，序号 31 以 Located 版本 4 成功。占用、隔离、影响令牌、停止均为 0 |
| D 交付 × 4 | 原 matrix 的 D.bottle、D.plate、D.box、D.heavy，各 6 个事件 | 均在 0 ms 以 FAILED / NO_CAPABILITY 结束，无调用、证明、占用或隔离 |
| [C 搬盒](../out/V0.2-W0/report/Debug/cases/matrix/C.box/round-1/snapshot.json) | JawPick → JawPlace。采集与识别各 13，臂移动 6，开爪 2，闭爪 1 | 序号 99、210 在 560、1580 ms 验证世界版本 17、35。序号 222 成功，持物链已清，零占用、零隔离 |
| [C 抬升后失联](../out/V0.2-W0/report/Debug/cases/T16/lost/round-1/snapshot.json) | T16 在 lift 生效后断开原夹爪。采集与识别各 4，臂移动 3，开闭各 1，无吸盘启动 | 285 ms 依次 UNCERTAIN、STOP、LATE，306 ms 完成 STOP_REVIEW，任务 BLOCKED / DEVICE_LOST。停止 1 次，保留原臂和夹爪，5 项隔离、10 条资源占用记录，等待处置 |

[独立 D 探针](../tests/perception/w0/locate.cpp)链接同配置已测的三个静态库，沿用 P07 的 `m_pose=false` 和 [定位请求](../configs/task-locate.json)。普通 TaskInspector 默认有初始位姿，T23/locate 是 C 的交付任务，二者均不能代替 P07。探针与冻结测试分开构建，不改变原 173 项集合。

D 的[实际调用与目标证据](../out/V0.2-W0/incremental/Debug/D.locate/round-1/snapshot.json)显示，命令 1 在 0 ms 通过 capture 角色调用 `camera_provider@1` 的 `camera.capture`，截止 500 ms。命令 2 在 5 ms 通过 observe 角色调用 `vision_provider@2` 的 `scene.observe`，截止 805 ms。两个门禁均放行，租约覆盖前置相机和模拟视觉服务，序号 27 释放。identity 和 pose 同属 sensor 代次 1、序号 2，采样 5 ms，605 ms 到期。识别回执为 10 ms，未将证据刷新至回执时刻。

[对照程序](../tests/perception/w0/compare.py)保留原始会话号，在同一场景内对事件和快照共用原 M6 的 `normalize` 映射。逐字段核对两轮及两种配置，再对排序键、紧凑 JSON 的 `[events,snapshot]` 计算 SHA-256 与[锁定值](../tests/perception/w0/reference.json)比较。`verified` 的三列依次为事件序号、虚拟毫秒、世界版本。[本次实测](../out/V0.2-W0/incremental/observed.json)与锁定值相同。

## 4. 新增用例和合成夹具

- [离线与设备清单](../tests/perception/cases.json)包含 V02-01 至 V02-12 共 69 个离线分支，以及 V02-H1 至 H3 共 10 个设备分支。预留 12 个离线 CTest 名称，与原名单不重叠。清单记录工作包、输入、分支及判据，均未注册为通过项。后续独立包装器须核对全量并集，再将原 173 项证据交给未改动的 `freeze.py`。
- [夹具](../tests/perception/fixtures.json)固定无噪声 320 × 240 的 P6 RGB8 和配准 P5 大端 16 位深度，单位 0.001 m，零值无效。采用 96 mm 的 6 × 6 非对称平面编码标记。固定内参、相机到工作台及物体到标记的变换，坐标以 m 和 xyzw 表示。运行时按 `T_table_object = T_table_camera × T_camera_marker × T_marker_object` 组合。
- [生成器](../tests/perception/w0/fixtures.py)只读取夹具描述。每份输出均使用 `color.ppm`、`depth.pgm` 和 `calibration.json`，共 7 组、21 个文件，重新生成后[摘要](../tests/perception/w0/frames.json)一致。W2 装配时仅向帧源提供选中组的同名文件和受控时间清单，不传夹具描述、分组目录名或[独立期望](../tests/perception/expected.json)。
- A 的参考位置为 (0.28, 0, 0.10)，B 为 (0.43, 0.07, 0.10)，B 绕工作台 z 轴旋转 π/2。[从像素边界、编码方向和深度反算](../out/V0.2-W0/geometry.json)与参考一致，两位置相距 0.16553 m。采用计划建议的合成数据阈值，位置欧氏误差 ≤ 0.005 m，最小相对旋转角 ≤ 0.035 rad。该检查只核对夹具几何，未测量识别器性能。
- 另有无标记、错标记、双标记、零深度和半遮挡。已列出持续异常和遮挡恢复序列。帧清单、故障注入和生命周期替身按 W1–W4 实现。W5 设备型号、驱动、时钟、标定、录制授权与实测阈值待登记，未执行实机试验。

## 5. 独立复现与交接

在 Windows x64 Developer PowerShell 中从仓库根目录执行。需要本地 `v0.1.0` 标签、CMake、Ninja、MSVC 和 Python 3.9+，预留约 2 GB。脚本要求输出目录尚不存在，保留独立工作树和证据供核验。

```powershell
./tests/perception/w0/reproduce.ps1
```

脚本按 [README](../README.md) 配置两套 Ninja 构建，编译并行度 3、CTest 并行度 2，再运行冻结汇总、完整反例、增量对照及夹具校验。本次使用相同步骤分段执行，首次 Debug 链接失败后补上非增量链接参数。脚本已包含该参数。

本机证据位于 [out/V0.2-W0](../out/V0.2-W0/)，该目录由 Git 忽略。`report/` 保存源码副本、JUnit、M6 两轮证据和原始构建日志，`controls/` 保存反例结果，`incremental/` 保存 D 探针原始输出及七场景汇总，`frames/` 保存合成输入。下一步按 W1 先复用 D 定位对照，再让替身拒绝一次采集，核实无识别、无定位成功且可结束，随后分离 Station 端点。
