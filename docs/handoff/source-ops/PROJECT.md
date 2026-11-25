# 项目交接入口

## 目标与明确不做的范围

让 K230 CanMV + STM32F407ZGT6 搬运车完成初赛全流程：扫码、雷达避障、两批物料抓放、同色码垛、回到抽中的启停区。目标和验收见 `docs/plan/01-goals-and-baseline.md` 第 1 节。

不做：重训模型（除非决策门 D4 批准）、决赛任务、任何人工定位标识、修改旧仓库。

## 目录与关键接口

- 架构、坐标系、模块接口：`docs/plan/02-architecture.md`。
- 双板线上契约：`docs/contracts/protocol-v2.md`（M0-5 之后）；规划草案在 `docs/plan/03-protocol-v2.md`。
- 固件唯一硬件接缝：`firmware/core/ports.h`。
- 配置数据和生成链：`config/`、`host/tools/gen_config.py`。

## 启动、构建与验收命令

见 `AGENTS.md` 的“命令”。每个任务的验收条件在 `docs/plan/04-work-plan.md` 第 3 节，证据放 `evidence/`。

## 约束、用户授权与主线集成规则

- 任务分支 `ops/<任务编号>`，完成后快进合入 `main` 并用 `finish` 登记。
- 没有配置远端，自动同步关闭。推送和建远端仓库需要用户另行授权。
- H 任务（需要人在场）只由 agent 准备步骤和判据，实测由用户执行。

## 当前阶段与任务入口

运行 `python .ops/tools/ops.py status`，再读任务最新 handoff。任务状态以同机共享运行库为当前登记，仓库 JSON 是持久快照。
