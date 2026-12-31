# RobotMind V0.2 W2 文件采集验证

2026-12-30 · Windows x64 · [开发计划](RobotMind-V0.2.md) · [W1](RobotMind-V0.2-W1.md) · [汇总](../out/V0.2-W2/verification/summary.json)

**W2 退出条件已满足。** 文件采集端点通过契约及生命周期测试，能够检出错帧、错代次、过期和坏载荷。试验使用 W0 的确定性合成数据。默认任务继续使用仿真。W3 的标记识别、3D 配准、D 体任务装配和观测提交尚未执行。未接入真实设备，未验证运动控制。本报告仅覆盖 W2。

## 1. 快速复现

在仓库根目录运行保留的 Release [FrameReplay.exe](../out/V0.2-W2/FrameReplay.exe)。[独立样本包](../out/V0.2-W2-recording.zip)只有清单、标定和 8 对编号图像，共 18 个文件。已在临时空目录解压，核对 SHA-256，逐行复现 [8 帧正常轨迹](../out/V0.2-W2/clip.jsonl)。

```powershell
$exe = "./out/V0.2-W2/FrameReplay.exe"
$manifest = "./out/V0.2-W2/clip/manifest.json"
& $exe $manifest 1000
& $exe $manifest 1000 delay 102 37
& $exe $manifest 1000 drop 102
```

前两次应各输出 8 行 JSON。第 102 号帧的曝光均为 1105 ms，正常到达 1110 ms，[推迟后](../out/V0.2-W2/delay.jsonl)到达 1147 ms。最后一次只输出第 101 号帧，第 102 号帧到达命令截止时间时报 `CAPTURE_TIMEOUT`，退出码 1。

按 [README](../README.md) 可从源码构建、运行双配置 CTest、生成新样本和汇总。完整[验证包](../out/V0.2-W2.zip)包含源码、测试期望、日志和对照数据，分发采集输入时只取独立样本包。样本包 SHA-256 为 `6a30e0522b5fb0e979f3db1d8d6260399d2baf5bcb782779c0b8c7b97cb955bd`。

## 2. 接口与边界

- [文件读取](../src/adapters/replay/manifest.cpp)在装配阶段校验 schema_version 1 的 [manifest.json](../out/V0.2-W2/clip/manifest.json)、同目录 [calibration.json](../out/V0.2-W2/clip/calibration.json) 和全部图像。逐帧记录序号、曝光、到达、文件名及双通道摘要。校验相机、标定版本、变换、内参、单位、对齐、规范化 PNM 头、字节数和摘要。拒绝目录跳转和未知字段。清单最多 1 MiB、标定最多 64 KiB、最多 4096 帧，预加载像素总量最多 64 MiB。
- [帧接口](../include/robotmind/ports/frame.h)交付 RGB8、解码后的 uint16 深度及只读标定。样本为 320 × 240，深度每单位 0.001 m，零值保留为无效深度。采集阶段不判定目标身份或位姿。文件端点不读取仿真世界或测试期望。
- [FileCapture](../src/adapters/replay/capture.cpp)实现 W1 的采集端点与一次性帧读取接口。按串行执行模型为每个实例保留一个待消费槽。实例作用域、身体、epoch、Provider、导出及代次绑定到采集命令，帧引用沿用命令号。消费时另核对识别实例、任务、步骤、尝试、授权版本、对象和完整帧引用。消费转移像素所有权，超时、取消和撤销释放引用，迟到回调不能恢复旧帧。录制结束不循环。
- 映射时间为 `会话起点 + (录制时刻 − origin_ms)`。曝光与到达分别映射。驱动通过 `wake()` 获取下次到达、命令截止或缓存过期时刻。提前轮询返回 RUNNING，完成回执使用当前虚拟时间。有效期从曝光开始，默认 600 ms，边界不含 600。回放不依赖墙钟或磁盘读取耗时。
- [回放程序](../examples/perception_inspector/replay.cpp)使用独立测试绑定，按命令串行推进，无需 Station。可对单个录制序号注入一次故障。示例绑定为 camera_front、标定版本 1，采集预算 500 ms。超过预算的帧不会产生成功证据。

| 注入 | 检查结果 |
|---|---|
| reject | 启动拒绝 LOCAL_REJECTION |
| delay | 只改变到达时刻，曝光与后续录制时间轴保持不变 |
| drop | 等至命令截止，CAPTURE_TIMEOUT，迟到完成仍失败 |
| disconnect | DEVICE_LOST，撤销实例及未消费帧 |
| corrupt | 完成时模拟坏载荷，INVALID_PAYLOAD。真实文件破坏另由装配测试覆盖 |

## 3. 验证结果

| 项目 | Debug | Release |
|---|---:|---:|
| 全量 JUnit | [179/179](../out/V0.2-W2/verification/Debug/full.xml) | [179/179](../out/V0.2-W2/verification/Release/full.xml) |
| 失败 / 跳过 | 0 / 0 | 0 / 0 |
| 原始基线 / W1 / W2 | 173 / 2 / 4 | 173 / 2 / 4 |
| CTest 实耗 | 93.21 s | 31.89 s |

[专项测试](../tests/perception/ReplayTests.cpp)和[文件对照](../tests/perception/check_replay.py)每配置各跑两轮。[汇总程序](../tests/perception/verify.py)比较四份结果并核对 W0 夹具摘要。以下只列本周覆盖分支，任务检查点、批次一致性和重连见[后续清单](../tests/perception/cases.json)。

| 用例 | 已验证结果 |
|---|---|
| [V02-04](../out/V0.2-W2/verification/Debug/perception/v02_04/round-1.json) | 验证载荷、时间映射和不等间隔。首帧曝光 1005、到达 1010、延后回执 1012 ms。缓存龄 599 ms 通过，600、601 ms 拒绝。回退清空缓存 |
| [V02-05](../out/V0.2-W2/verification/Debug/perception/v02_05/round-1.json) | 27 组异常输入均在首帧成功前被拒绝，含未来曝光、时标回退、非法标定、截断、坏头、额外字节及摘要不符 |
| [V02-06](../out/V0.2-W2/verification/Debug/perception/v02_06/round-1.json) | 交换引用、越权、改对象或时间、重复消费、乱序命令被拒。正常帧逐条推进，零深度保留 |
| [V02-08](../out/V0.2-W2/verification/Debug/perception/v02_08/round-1.json) | 验证五种故障、旧实例、跨会话、跨 epoch、取消、识别超时、在途及缓存撤销 |

原 `freeze.py` 未修改，筛选前核对全量并集。[原汇总差异](../out/V0.2-W2/verification/report/comparisons.json)为空。16 格交付矩阵维持 7 成功、9 预期失败。W0 七组行为和 W1 拒采对照保持一致。[六项冻结对照](../out/V0.2-W2/verification/controls/results.json)均符合预期。另在临时副本检查 [11 项汇总反例](../out/V0.2-W2/wrapper-controls.json)，检出 JUnit 缺项、重复、意外新增、失败、跳过、未运行及 5 项回放证据篡改。

## 4. 构建与归档

使用 MSVC 19.52.37032.0、CMake 4.3.1-msvc1、Ninja 1.13.2 和 Python 3.13.15。两套新目录均开启 BUILD_TESTING。受磁盘空间限制，Debug 位于 D 盘，Release 位于 C 盘。Debug 使用 `/INCREMENTAL:NO`，省略链接器 PDB，保留 `/Zi /Ob0 /Od /RTC1 /MDd`。Windows 使用系统 BCrypt，非 Windows 的 OpenSSL Crypto 分支未验证。归档后仅清理本次两套构建的编译产物，单独保留 Release 回放程序。

源码为 `b5b79a2` 加本地工作树修改。[输入摘要](../out/V0.2-W2/verification/report/manifest.json)为 `a100e17f172da2eec029a62eed327f982c7b7b5b9948b5796bf7963aae9ed0a8`。逐项核验 193 个输入、1,582 个原汇总文件及 [3,029 个完整验证文件](../out/V0.2-W2/verification/SHA256SUMS)。归档中的录制文件与单独分发包逐字节一致。
