# RobotMind V0.2 W3 定位闭环验证

2026-12-30 至 12-31 · Windows x64 · [开发计划](RobotMind-V0.2.md) · [W2 文件采集](RobotMind-V0.2-W2.md) · [自动汇总](../out/V0.2-W3/verification/summary.json)

**W3 退出条件已满足。** D 体从无初始位姿开始，同一只读请求在两处位置分别得到可追溯的新证据。持续遮挡在两次补采后结束，恢复时只有新帧进入成功证明。所有回放场景的运动和工具启动数均为零。

输入为 W0 合成图像。下文时刻均为虚拟时间。未测试真实相机、现场时钟或运动设备。W4 完整离线候选验收及 W5 设备验证尚未执行。

## 1. 复现

[独立演示包](../out/V0.2-W3-demo.zip)含 Windows x64 Release 程序、运行配置及五段编号录制，不带位姿答案。解压后在根目录执行以下命令。已在临时空目录验证六次运行。压缩包 SHA-256 为 `505256982fd10748f181f1217617991e6eef7690db7f5db93d9ef8d335dc11d2`。

```powershell
./PerceptionInspector.exe sim configs/task-locate.json
1..5 | ForEach-Object { ./PerceptionInspector.exe replay "clip$_/manifest.json" configs/task-locate.json }
```

| 报告 | 场景 | 终态 | 采集 / 识别 | 完成时间 |
|---|---|---|---:|---:|
| [sim](../out/V0.2-W3/examples/run0.json) | D 仿真 | SUCCEEDED | 1 / 1 | 10 ms |
| [clip1](../out/V0.2-W3/examples/run1.json) | A | SUCCEEDED | 1 / 1 | 11 ms |
| [clip2](../out/V0.2-W3/examples/run2.json) | B | SUCCEEDED | 1 / 1 | 11 ms |
| [clip3](../out/V0.2-W3/examples/run3.json) | 遮挡后恢复 | SUCCEEDED | 2 / 2 | 262 ms |
| [clip4](../out/V0.2-W3/examples/run4.json) | 持续遮挡 | FAILED，MISSING_EVIDENCE | 3 / 3 | 513 ms |
| [clip5](../out/V0.2-W3/examples/run5.json) | 错码、重复、B | SUCCEEDED | 3 / 3 | 513 ms |

返回码 0 表示已生成 JSON 终态报告。只在 `state=SUCCEEDED` 时读取 `pose`。请求拒绝或装配失败返回 1，错误写入标准错误流。更多用法及源码构建步骤见 [README](../README.md)。

## 2. 识别与配准

先独立运行 [MarkerTests](../tests/perception/MarkerTests.cpp) 与[精度判定器](../tests/perception/check_marker.py)，通过 A、B 和五个缺失分支后再接入任务。首次试跑检出第二列基向量未归一化，已修正。随后增测 180°、270°、倾斜深度与离群点。生产路径不加载[独立参考](../tests/perception/expected.json)。

[grid6-kabsch-1](../src/adapters/marker/detect.cpp)提取暗色连通域，按四个方向解码 6 × 6 码字。匹配不唯一时拒绝选取。对唯一标记的 36 个格心按深度和内参反投影，利用平面协方差的秩二 Kabsch 解求旋转，再组合相机到工作台、标记到物体的刚体变换。格心拟合残差超过 4 mm 时拒绝。输出单位为米，四元数顺序 xyzw，角误差计算将 q 与 −q 视为同一旋转。

| [单测结果](../out/V0.2-W3/verification/Release/perception/marker_accuracy/round-1.json) | 工作台位置或条件 | 位置误差 | 角误差 |
|---|---|---:|---:|
| A | (0.28, 0, 0.10) m | < 0.001 mm | 0 rad |
| B | (0.43, 0.07, 0.10) m，转 90° | < 0.001 mm | 0 rad |
| 180° / 270° | 改变码字方向 | < 0.001 mm | 0 rad |
| 倾斜深度 | 0.1 rad 深度梯度，毫米量化 | 0.1585 mm | 0.00527 rad |

两处相距 0.16553 m，大于 0.10 m。误差满足 5 mm、0.035 rad 上限。单格深度离群触发 REGISTRATION_ERROR。算法使用轴对齐包围框和固定明暗阈值，适用于本轮正视或近正视、四分之一圈旋转的合成夹具。倾斜测试只改变深度，未模拟完整透视畸变。

## 3. 装配与证明

- [D 配置](../configs/perception/providers-d.json)仅声明 file.rgbd 和 marker.grid6，复用[声明式 Provider 生命周期](../src/provider/declared.cpp)与 W1 路由。[外部装配](../examples/perception_inspector/offline.cpp)独立实现执行端口，不调用仿真真值。[D 专用世界](../configs/perception/world-d.json)没有工具，身体只报告 ready，sensor 绑定 vision_provider 实际代次，只提供 identity 和 pose。原 configs/world.json 保持不变。
- [检查器](../examples/perception_inspector/main.cpp)在装配前校验只读请求。TaskManager、Planner、Resolver 和 Runtime 执行 LocateObject / VisualLocate，核对授权版本、只读租约、实例及期限。默认识别耗时设为虚拟 1 ms，任务期限 5000 ms。
- [识别端点](../src/adapters/marker/observe.cpp)消费指定帧。合法缺失返回 SUCCEEDED，两个通道均写 m_missing，unknown_reasons 给出原因。[派发器](../src/safety/dispatcher.cpp)核对输出、采样、对象与原因。外部端口复核序号、帧号和对齐状态，经 ObservationPort 原子提交并封帧。缺失时由原执行器走 SUPPLEMENT，共用剩余预算。
- [任务复核](../src/runtime/task.cpp)重新检查采样下限、当前世界和资源状态。沿 sources 的来源、代次、序号和帧号，可追溯到 frames 的标定、图像摘要及 calls 的采集命令。clip3 第 101 号帧被遮挡，第 102 号帧在 105 ms 曝光、110 ms 到达。补采命令 3 在 261 ms 发起，识别命令 4 完成后使用第 102 号帧结案，证据到 705 ms 失效。回放保留录制时间，现场模式的命令后新帧要求留给设备验证。
- 停止时清空在途和缓存引用。首次故障联调检出停止锁存误影响身体健康，已将两者分开。停止确认后按身体快照更新 ready，Runtime 复核并结算读租约。断连撤销视觉来源和采集 Provider，无自动重连。

## 4. 对照与回归

[位置对照](../out/V0.2-W3/verification/Debug/perception/v02_02/round-1.json)保持请求和相对路径不变，依次替换 A、B 和无标记帧。在独立工作目录只改期望，映射会话号后运行输出一致，判定器拒绝错误期望。[缺失与恢复](../out/V0.2-W3/verification/Debug/perception/v02_03/round-1.json)覆盖五类持续失败、一次及两次补采后恢复。[入口拒绝](../out/V0.2-W3/verification/Debug/perception/v02_10/round-1.json)覆盖交付、设备命令、帧路径和扩大权限。

[23 项契约对照](../out/V0.2-W3/verification/Debug/perception/closure_contract/round-1.json)覆盖以下边界、九类批次或输出错配、四种采集异常和识别超时。

| 从曝光起计龄 | 599 ms | 600 / 601 ms |
|---|---|---|
| 识别门禁 | 放行 | INVALID_FRAME，未启动该次识别 |
| 入库 | 接收 | 世界模型拒绝 EXPIRED，步骤返回 MISSING_EVIDENCE |
| 终态复核 | 成功 | 先前步骤已成功，复核时证据过期。单帧录制耗尽，最终 END_OF_RECORDING |

另在 Release 上运行 [12 项装配和延迟对照](../out/V0.2-W3/additional-controls.json)及 [12 项证据修改检查](../out/V0.2-W3/evaluator-controls.json)，未计入 CTest 数量。

| 构建 | 全量 JUnit | 失败 / 跳过 | CTest 实耗 |
|---|---:|---:|---:|
| Release | [184/184](../out/V0.2-W3/verification/Release/full.xml) | 0 / 0 | 27.66 s |
| Debug | [184/184](../out/V0.2-W3/verification/Debug/full.xml) | 0 / 0 | 107.38 s |

[汇总程序](../tests/perception/verify.py)核对原 173 项与新增 11 项，保存筛选依据，将原测试副本交给未修改的 freeze.py。W3 新增 marker_accuracy、closure_contract、v02_02、v02_03、v02_10。跨轮次及构建比较仅映射会话号。[基线差异](../out/V0.2-W3/verification/report/comparisons.json)为空，16 格矩阵保持 7 成功、9 预期拒绝，[六项冻结对照](../out/V0.2-W3/verification/controls/results.json)符合预期。

使用 MSVC 19.52.37032.0、CMake 4.3.1-msvc1、Ninja 1.13.2、Python 3.13.15。因 C 盘空间不足，两个新构建目录与临时文件放在 D 盘，按 Release、Debug 顺序执行。Debug 保留 /Ob0 /Od /RTC1 /MDd，省略调试符号并禁用增量链接。仅验证 Windows x64。源码为 b5b79a2 加工作树修改，未提交。[输入摘要](../out/V0.2-W3/verification/report/manifest.json)为 `436da1a8118714a2fd3241ffe803223245739be69f595ffd9f7ce580f792d6b8`。已核对 209 个源码输入和 3,065 个[验证文件](../out/V0.2-W3/verification/SHA256SUMS)。[完整证据包](../out/V0.2-W3.zip)含源码及测试期望，请单独分发演示包。
