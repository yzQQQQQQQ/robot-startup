# 大圣机器人比赛启动脚本

同一份脚本分别放在 X5 和 Orin。X5 默认启动底盘、雷达、云台、TTS、AMCL 和 Nav2。升降驱动是 X5 的可选组件。Orin 启动头部 RGB-D、双腕相机，并可启动真机双臂、夹爪和 MoveIt。脚本使用板上已有的 ROS 2 Humble 和厂家工作空间。

## 换机器人时做一次

把 `robot-startup` 目录分别复制到两块板的家目录，在各板进入该目录。X5 用 `bash start_robot.sh --profile profiles/x5.example.json enroll`，Orin 用 `bash start_robot.sh --profile profiles/orin.example.json enroll`。生成的 `.local.json` 与该板绑定。

使用 `~/LSJQR` 部署时，将本仓库的 `start.sh` 安装到两块板各自的 `~/LSJQR/start.sh`。

- 两板使用同一个 ROS 域。模板中的 `41` 是历史示例，按新设备实际配置填写。检查 DDS XML 的网卡和工作空间路径。
- X5 的 `map_file` 指向当天使用的地图 YAML。模板指向已归档的比赛导航包，地图 YAML 和对应图像要一起部署。
- 检查 Orin 左右腕 USB 相机映射、头部 RGB-D 和手眼标定。更换设备后按本机核对外参，不直接套用旧机数据。
- 先对时，尤其是掉电后时间回到 1970 的板卡。

## 每次开机

### 从 Orin 一条命令启动两块板

在 Orin 的 `~/LSJQR/robot-startup` 安装本版本。首次使用时，确认 Orin 已核验 X5 的 SSH 主机密钥，再注册一次仅允许校时、启动、预览和查询状态的专用 SSH 密钥：

```bash
python3 ~/LSJQR/robot-startup/start_all.py setup --x5-peer sunrise@192.168.127.10
```

之后在 Orin 运行：

```bash
python3 ~/LSJQR/robot-startup/start_all.py
```

入口先核对两板 ROS 域和时钟，把两板时间差核对到 1 秒内后，再启动 X5 和 Orin。优先用 Orin 系统时钟，其次用 Orin 的 RTC，并以 X5 的有效时间为后备。两板的系统时钟和 RTC 都失效时，用 `--reference-time` 提供带时区的准确当前时间。Orin 校时如需系统授权，终端会提示输入 sudo 密码。可用 `clock` 单独校时，用 `plan` 列出启动计划，用 `status` 查看状态。

Orin 启动真机驱动时会直接回零，机械臂和两个夹爪都会动作。脚本保留原有的 CAN、发送队列和节点检查。已正常在线的节点会被复用。首次配置 CAN 若要求 sudo 密码，在对应板的本地终端完成 CAN 配置。

### 分别启动两块板

**X5**

```bash
cd ~/robot-startup
bash start_robot.sh --profile profiles/x5.local.json start --prepare-can
bash start_robot.sh --profile profiles/x5.local.json status
```

X5 只在 `components` 包含 `lift` 时启动升降并检查 `can0`。如需升降，在本机配置中加入 `lift`，再按现场流程处理升降使能和回零。地图和导航启动后，在 RViz 对照现场确认 AMCL 初始位姿。

**Orin**

```bash
cd ~/robot-startup
bash start_robot.sh --profile profiles/orin.local.json can-setup
bash start_robot.sh --profile profiles/orin.local.json start --arm real
bash start_robot.sh --profile profiles/orin.local.json status --arm real
```

`can-setup` 配置尚未启用的 `can1`、`can2`。`start --arm real` 先启动相机，再检查 CAN 和发送队列。输入 `HOME` 后，厂家驱动会使左右臂及夹爪回零。确认活动区和急停后再输入。

不加 `--arm` 时只启动配置中的相机和传感设备。`--arm planning` 可检查 MoveIt 模型服务，硬件保持 unconfigured。切换到真机前先退出规划实例。

脚本复用已在线的完整节点组。发现部分启动、重名节点或地图路径不一致时会停下并报出原因。日志位于 `logs/`。在线 CAN 告警或积压单独处理，见[双臂恢复脚本](https://github.com/yzQQQQQQQ/robot-arm-recovery)。如需灯带或语音识别，把 `led` 或 `asr` 加到 Orin 配置的 `components`。

## 开跑前和任务入口

`status` 采样里程计、雷达、IMU、腕图、RGB-D 和关节。开跑前检查 `head_rgbd_ready`、左右腕图的 `fresh`、`fresh_arm_joints` 是否为 14、CAN 是否匹配且队列为空，以及 AMCL 和 Nav2 的生命周期状态。节点上线后，仍需确认新机实际定位及标定。

| 环节 | 已有程序 |
|---|---|
| 去柜前与返程 | [X5 比赛导航](https://github.com/yzQQQQQQQ/x5-match-nav)的 `match_nav.sh work` 和 `home`。先更新本场起点、柜前点及朝向。启动脚本已起 Nav2 时，可调用该包的 `status`、`work`、`home`。 |
| 柜前粗定位 | [粗定位仓库](https://github.com/yzQQQQQQQ/green-button-coarse)的 `locate_b1_b2_e1.py`。按 B1 → B2 → E1 输出位置并支持规划预览，需要可用的 YOLO/PyTorch 环境。 |
| 腕部精定位 | [已验证全图红钮微调版](https://github.com/yzQQQQQQQ/right-wrist-align-demo/tree/verified-full-frame-20261211)的 `run_full_frame.sh`。按实际轴向间隙预览，此版用于红钮。 |
| 按压、撤回和赛程编排 | 使用针对本机、本场验证的任务程序。启动脚本将服务准备好。 |

`bash start_robot.sh --profile profiles/orin.example.json plan --arm real` 可以列出计划命令。X5 使用相应模板执行 `plan`。本包完成离线逻辑验证，新机实际启动仍需现场复验。
