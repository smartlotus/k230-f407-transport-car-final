# K230 + STM32F407 搬运车

这是整车项目的唯一开发入口。新仓库从原整车仓库的 Blender 验收提交 `c8d4d32` 建立，`main` 含 F407 和 CanMV 工程、模型、地图、比赛规则、车体与材料三维文件、配置、硬件交接和可重放的 M5-2 证据。

- [最新交接和实车接续](docs/handoff/HANDOFF.md)
- [各仓库关系和资料位置](docs/handoff/REPOSITORIES.md)
- [M5-2 四轮验收及故障对照](evidence/m5/blender-round.json)
- [历史归档下载](https://github.com/smartlotus/k230-f407-transport-car-final/releases/tag/archive-20261125) · [归档和模型 SHA-256](docs/handoff/archive-index.json)

克隆后运行 `git lfs pull` 获取由 Git LFS 管理的较大遥测 ZIP。当前运行使用 `k230/models/` 和 `assets/models/` 下的冻结模型。历史 KModel 位于 `research/model-archive/`，来源记录在归档清单中。

```sh
python -B tools/run.py doctor
python -B tools/run.py test
python -B tools/run.py build arm
```

开发前读 [AGENTS.md](AGENTS.md) 和 [项目交接入口](.ops/PROJECT.md)。
