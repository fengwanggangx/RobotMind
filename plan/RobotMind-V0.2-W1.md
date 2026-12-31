# RobotMind V0.2 · W1 分离端点验证

**2026-12-30 · 仿真端点拆分通过。** 两种构建各通过 175 项，含原 173 项与两个 W1 测试入口。D 无初始位姿定位与 [W0 基准](RobotMind-V0.2-W0.md)一致。拒采时没有识别请求、有效定位证明或遗留占用。未启用文件帧源、外部识别器或设备。

[开发计划](RobotMind-V0.2.md) · [用例与实施范围](../tests/perception/cases.json) · [复现说明](../README.md) · [双配置汇总](../out/V0.2-W1/verification/summary.json)

## 1. 先对照，再拆分

| 阶段 | 检查对象 | 结果 |
|---|---|---|
| [原 Station](../out/V0.2-W1/before/LastTest.log) | 复用 P07 场景和 [W0 探针](../tests/perception/w0/locate.cpp)，用现有 capture 拒绝脚本采集失败路径 | 正例两轮对齐 W0，拒采共 22 条事件 |
| [注入替身](../out/V0.2-W1/stub/LastTest.log) | 接入启动接口，保留原 Station 的采集和识别实现。[替身](../tests/perception/Endpoints.cpp)记录全部尝试并在启动时拒绝 | 只收到命令 1 的 capture 请求，未调用完成函数或识别端点，22 条事件逐字段一致 |
| [拆分后](../out/V0.2-W1/split/LastTest.log) | 将正常采集和识别改为独立模拟端点，继续运行相同正反对照 | 成功和拒采路径均保持一致，随后完成双配置全量回归 |

- [成功路径](../out/V0.2-W1/verification/Debug/perception/D.locate/round-1/snapshot.json)使用 D、bottle、无初始位姿、禁止运动、期限 5000 ms。LocateObject / VisualLocate 先于 0 ms 启动 camera.capture，再于 5 ms 启动 scene.observe。identity 和 pose 同属 sensor 代次 1、序号 2，采样 5 ms，到期 605 ms。世界版本从 3 到 4，序号 24 验证，序号 31 在 10 ms 成功。占用、隔离、影响令牌和停止数均为 0。
- [拒采路径](../out/V0.2-W1/verification/Debug/perception/D.reject/round-1/raw.log)在序号 16 收到 LOCAL_REJECTION，序号 18 释放租约，序号 22 以 FAILED 结束。实际启动 0 次，未执行 VERIFY，Located 保持版本 3、UNKNOWN。三个阶段按原有会话映射归一化后，事件 SHA-256 均为 `60853d6735e6b9d97b5666a6f690cc2b4817abeca2a1a8a071426637af02181e`。
- 两类端点各验证缺失、契约版本错误和实例代次错误。Station 构造时分别拒绝为 MISSING_ENDPOINT 或 ENDPOINT_MISMATCH，不进入任务派发，不回退默认实现。

## 2. 代码边界

- [命令类型](../include/robotmind/ports/command.h)保留原命名空间和字段，将 Lease、Identity、Command、Reply 下沉到端口层。[感知端口](../include/robotmind/ports/perception.h)提供实例、契约、启动、完成和重置接口，不依赖设备或 Provider 实现。
- [装配与路由](../examples/execution_inspector/perception.cpp)按能力快照逐实例绑定，核对完整作用域、实例键和操作版本。默认使用仿真工厂，可通过 Session、Run 或 Station 注入工厂。命令仍经原执行器和安全门，只有端点接受后才记录启动。
- [模拟采集和识别](../src/adapters/sim/perception.cpp)共享一个待消费的仿真帧。采集生成受控引用，识别核对作用域、任务、步骤、尝试与引用，消费后清空。停止和关闭时重置。[Station](../examples/execution_inspector/station.cpp)保留模拟场景采样、虚拟时钟、故障调度、运动工具和世界提交。
- 现阶段使用串行仿真完成时刻。W2 仍需实现原始 RGB-D 缓冲区、文件清单、采样与到达时间映射及跨代次的载荷生命周期。外部装配不能调用 Station 的真值采样。

## 3. 验证结果与复现

| 项目 | Debug | Release |
|---|---:|---:|
| 全量 JUnit | [175/175](../out/V0.2-W1/verification/Debug/full.xml) | [175/175](../out/V0.2-W1/verification/Release/full.xml) |
| 失败 / 跳过 | 0 / 0 | 0 / 0 |
| 原测试名单 | [173 项](../out/V0.2-W1/verification/Debug/selection.json) | [173 项](../out/V0.2-W1/verification/Release/selection.json) |
| M6 / 编译依赖单元 / 自检反例 | 28 / 9 / 27 | 28 / 9 / 27 |
| CTest 实耗 | 158.16 s | 28.28 s |

[独立汇总程序](../tests/perception/verify.py)逐名核对全量并集，将筛选后的 JUnit 副本交给未修改的原验收器。对 D 定位、D 四格交付、C 搬盒和 T16 失联的 W0 基准以及新增拒采场景，每个构建核验两轮，共 32 份记录。原矩阵维持 7 格成功和 9 格零启动拒绝。[原汇总差异](../out/V0.2-W1/verification/report/comparisons.json)为空。[六项完整对照](../out/V0.2-W1/verification/controls/results.json)涵盖原样、合法会话改名和四种证据篡改。[新增汇总反例](../out/V0.2-W1/wrapper-controls.json)检出缺项、重复、跳过、意外新增、失败、未运行和拒采时刻篡改。

按 [README](../README.md) 在 x64 Developer PowerShell 运行双配置 CMake、Ninja、CTest 并输出 results.xml，再执行以下命令。汇总输出目录须尚不存在。只跑 W1 时可用 `ctest --test-dir <构建目录> -L V02 --output-on-failure`。

```powershell
python -B tests/perception/verify.py "$run/Debug" "$run/Release" "$run/verification"
```

本次使用 Windows x64、MSVC 19.52.37032.0、CMake 4.3.1-msvc1、Ninja 1.13.2 和 Python 3.13.15。受磁盘空间限制，使用 D 盘 Debug 与 C 盘 Release 两个独立目录。最终 Debug 链接参数为 `/INCREMENTAL:NO`，省略链接器 PDB，保留 `/Zi /Ob0 /Od /RTC1 /MDd` 编译。两种构建均开启 BUILD_TESTING。

本次输入为 `b5b79a2` 加工作树修改，[归档清单](../out/V0.2-W1/verification/report/manifest.json)的 candidate 为 `8af8b6b6925427f88278a359f459336e247ec58a2335e2f9576a7da2193bc2b1`。已核验 183 个输入和 1,572 个原汇总文件。新增测试只覆盖 V02-01 的 sim、缺端点与契约错配，以及 V02-07 的拒采分支。replay、超时和迟到分支留待对应工作包。
