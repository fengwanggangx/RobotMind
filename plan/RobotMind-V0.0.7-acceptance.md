# RobotMind V0.0.7 仿真验收记录

[详细设计](RobotMind-V0.0.7.md) · [执行入口](../include/robotmind/execution/runtime.h) · [专项测试](../tests/ExecutionTests.cpp) · [回放与依赖检查](../tests/executionAcceptance.cmake)

## 构建与回归

在 Windows x64 上使用 MSVC、CMake、Ninja 和 CTest 运行。两种配置均保留 67 项历史测试，新增 E01–E32 及 execution_acceptance。验收范围限于单进程虚拟工作台。

| 配置 | 构建 | CTest | 耗时 |
|---|---|---:|---:|
| x64-debug | 成功 | 100/100 | 16.34 s |
| x64-release | 成功 | 100/100 | 4.35 s |

在仓库根目录的 x64 Developer PowerShell 中复跑。首次使用时按 [README](../README.md) 配置构建目录。

```powershell
foreach ($mode in 'debug','release') {
    $dir = "out/build/x64-$mode"
    cmake --build $dir -j 3
    if ($LASTEXITCODE -ne 0) { throw "Build failed in $dir" }
    ctest --test-dir $dir -j 6 --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw "CTest failed in $dir" }
    Get-FileHash "$dir/execution-matrix.jsonl","$dir/execution-faults.jsonl"
}
```

## 16 格主矩阵

每格从独立初态启动。通过抓取验证的场景在原会话中继续放置，使用抓取阶段保留的臂与工具。方法和拒绝原因由 [场景夹具](RobotMind-scenarios.json) 独立断言。

| 身体 | bottle | plate | box | heavy |
|---|---|---|---|---|
| A | 夹爪 | UNSUITABLE | 夹爪 | OUT_OF_RANGE |
| B | UNSUITABLE | 吸盘 | 吸盘 | OUT_OF_RANGE |
| C | 夹爪 | 吸盘 | 夹爪 | OUT_OF_RANGE |
| D | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY | NO_CAPABILITY |

7 格完成抓放，4 格用夹爪，3 格用吸盘。共 14 个成功步骤，每个步骤均有本步骤的 VERIFIED 记录。PENDING、HELD、CLEARED 各出现 7 次。其余 9 格按预期拒绝，物理命令数为零。全部 16 格结束时保留项和隔离项均为空。D 的独立定位由 E01 验证。

| 实际接受的命令 | 次数 |
|---|---:|
| camera.capture / scene.observe | 各 88 |
| arm.move | 42 |
| jaw.open / jaw.close | 8 / 4 |
| vacuum.on / vacuum.off | 各 3 |

## 失联与恢复

[故障脚本](../configs/execution-carry-loss.json) 在身体 C 搬运 box 的 lift 阶段注入夹爪失联。虚拟时间 285 ms 记录 DEVICE_LOST，持物转为 UNCERTAIN。同刻收到的成功回执只记为 LATE。305 ms 收齐 5 个静止回读，306 ms 复核新观测后进入 BLOCKED。保留原臂和夹爪，隔离臂、夹爪、相机、视觉服务与工作空间。未启动放置，吸盘命令数为零。

该脚本实际启动 13 次，其中 8 次只读，3 次运动，夹爪张开与闭合各 1 次。其余专项故障通过 CTest 独立注入。E25 还验证了非法输出触发停止后，重复查询原命令得到 CLOSED。

## 回放核对

每种配置独立回放两次。另对 Debug 和 Release 的原始 JSONL 逐字节比较，两组均一致。逐行核对场景内序号、单调时间、命令 ID、ALLOW、START 和成功前验证。主矩阵 236 次启动及失联场景 13 次启动均有唯一对应的放行记录。

| 构建目录内的文件 | 行数 | SHA-256 |
|---|---:|---|
| execution-matrix.jsonl | 1487 | `d234aee983d88959a5d067be9b8ca936ccaa4233065138db7302a089ccc74d20` |
| execution-faults.jsonl | 79 | `f7726414854bfbaa229285a526808ae5ab2cb6705d764d38522ecb2f94321dba` |

本次构建与测试日志分别保存在两个构建目录的 execution-build.log 和 execution-ctest.log。执行器依赖调用方持续推进虚拟时钟。授权、停机和接管均由仿真端口提供，结果不用于真机安全认证。自主任务分解与重规划留给 M5。
