# 当前开发交接

本工作区绑定私有 GitHub 仓库 `smartlotus/k230-f407-transport-car-final`。`main` 从原整车仓库 `c8d4d32` 的已验收文件建立。历史任务与源提交留在 [仓库关系](../docs/handoff/REPOSITORIES.md) 和 `docs/handoff/source-ops/`。

先读 [最新交接](../docs/handoff/HANDOFF.md)、[原计划](../docs/plan/00-README.md) 和 [OPS 协议](PROTOCOL.md)。运行 `python -B .ops/tools/ops.py status` 核对任务和所有者。开发命令见 [AGENTS.md](../AGENTS.md)。M5-2 的通过记录见 [验收清单](../evidence/m5/blender-round.json)。

模块完成和交接时，按已授权配置将任务检查点推到本仓库的 `ops/` 任务分支。大型证据使用已审查的 Git LFS 路径或本仓库 Release。主线集成按审查和授权执行。涉及电机运动的实测按硬件 runbook 执行，现场须有人。
