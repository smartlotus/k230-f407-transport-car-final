# RB-1 硬件事实采集（任务 M0-3）

需要：一个人、卡尺、卷尺、万用表、手机。不需要给电机上电，除了第 2 步。

1. 打开 [FACTS.md](../hardware/FACTS.md)，按表逐项填。每量一项拍一张带直尺的照片，文件名写进“量法或来源”。
2. 电机地址和方向：把车架空，四轮离地。逐个地址发低速正转指令，记下哪个轮在转、向哪个方向。这一步必须有人在场，手不要靠近车轮。
3. 相机：在 CanMV 里运行 `UVC.probe()` 记下设备名；确认臂上相机和前视相机各接在哪个口。
4. 俯视照片：车放平，从正上方拍，画面里放一把直尺，在照片上标出云台轴、镜头中心、夹爪闭合中心。
5. 把结果同步到 `config/`，运行 `python -B tools/run.py gen-config`。再运行 `python -B tools/run.py gen-config --target vehicle --check`，它会列出还缺的必需项。

验收：表里每项有值和来源，或写明“待测”和负责人；`gen-config --target vehicle --check` 的缺项列表贴进 `evidence/m0/m0-3.json`。
