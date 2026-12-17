# BXI 本地导航工作台

基于 `/opt/third_party/G1导航前端.zip` 适配。原 ZIP 保留；本项目独立运行，不修改机器人主控制程序。

访问本机 `http://127.0.0.1:8090`，或同一局域网内访问 `http://192.168.2.89:8090`（IP 随网络变化）。页面打开时只读状态，不自动发送运动指令。

## 已实现

- 开始建图、结束并保存地图、加载官方地图、设置初始位置与朝向。
- 单点导航，多点顺序巡航，暂停、继续、取消。
- 路线保存、更新、加载、排序和移除路线点；多点执行使用独立执行路线，不覆盖用户默认路线。
- 官方运行状态、定位、实时点云、规划路径、轨迹和事件反馈。
- 官方完整 PCD 地图二维/三维预览、地图搜索、PCD 批量导入。
- 鼠标拖动标记或直接输入 X / Y / 朝向，支持手机布局。

右上角自动显示连接与导航状态。开始建图或加载地图时，官方 runtime 按需启动雷达与导航。点击「关闭服务」将导航切回空闲，待机和建图时该按钮置灰。“请求已提交”和实际完成状态分别显示。导航由官方规划器处理，不使用原页面所描述的直线行走逻辑，也没有另加 10 米路段限制。

开始建图会处理官方接口的 `waiting_for_pipeline` 响应，继续提交启动请求，并等待实际建图会话就绪后返回成功；沿用原有 90 秒启动等待时间。页面仅在有效会话存在时显示建图中，保存前需填写非空地图名称。

定位成功后页面会结束等待提示并清除提交时的初始位姿标记。重定位和地图切换会清除旧轨迹及旧实时数据；点云按采集时间查询坐标变换。实时连接发送网关支持的 `ping` 保持连接，不发送速度或动作指令。发起导航及恢复执行前会重新读取官方定位状态；建图时不显示上一张地图为已加载，多点路线需在保存、加载地图并定位有效后执行。

## 开发与发布

唯一源码仓库为 `/opt/bxi/navigation_web`，`~/code/bxi_navigation_web` 是它的软链接。用普通用户开发和提交。systemd 以 root 运行 `/opt/bxi/bin/navigation_web/start.sh`。运行目录由发布脚本生成，不在其中编辑代码或执行 Git 操作。重启服务只会重载已发布的版本。

在源码目录按[验证](#验证)一节运行 pytest，核对并提交本次修改。导航、建图和抓取空闲时发布。

```bash
cd /opt/bxi/navigation_web
./deploy.py --check
git log -1 --oneline
./deploy.py HEAD
./deploy.py --check
```

- `--check` 只读核对运行目录与 `.deployed-commit` 对应的 Git 归档，包括文件内容、权限和符号链接。用 `git log "$(cat /opt/bxi/bin/navigation_web/.deployed-commit)"..HEAD --oneline` 查看待发布提交。
- 发布只取指定提交。保留线上独立的 `.venv`，地图、配置和任务数据在运行目录外。发现现场差异时先备份、核对 Git 历史并将需要保留的修改合入源码，避免用同步命令直接覆盖。
- 发布后只重启 `bxi-navigation-web.service`，检查网页接口、网关连接和原定位地图。失败时尝试恢复上一版。手动回退时用 `./deploy.py <提交号>` 指定已验证的旧提交。
- 首次接管没有版本记录的现有服务时，先完整备份、复核差异。用 `./deploy.py --baseline <备份解压后的运行目录> HEAD`，脚本会比对原目录和备份。后续发布无需此选项。

## 运行环境

本机使用 ROS 2 Humble、官方 RC 网关和 SLAM 导航包。开发和运行分别使用带系统包的 Python 3.10 虚拟环境。运行依赖见 `requirements.txt`，Playwright 仅用于开发验证。ROS 使用 Domain 22、Cyclone DDS 和回环接口。

依赖或服务文件变更时，单独更新运行环境或安装已核对的服务文件。可用以下命令查看实际生效的路径和日志。

```bash
systemctl show bxi-navigation-web.service -p WorkingDirectory -p ExecStart
sudo journalctl -u bxi-navigation-web.service -n 50
```

网页和命令行工具 [client](client/README.md) 共用 `bxi_client.py`，各自保留原有 WebSocket 身份。抓取配置由现场单独提供，路径为 `/opt/bxi/config/grasp_web.json`，由 root 管理。抓取插件的 Python 依赖由环境提供，`constraints.txt` 记录了现场版本。

服务读取 `/var/lib/bxi/binding.json` 签名访问 `127.0.0.1:8082` 和 `127.0.0.1:8081`；密钥不发给浏览器。官方地图从 `/var/lib/bxi/maps` 只读加载。上述文件只允许 root 访问，因此服务以 root 运行。默认监听局域网 8090，不内置账号登录；写请求使用同源会话令牌。

导入的 PCD 存放在 `/var/lib/bxi/navigation-web/imports`，所选地图、临时执行路线 ID 和 Demo 搬运终点保存在 `/var/lib/bxi/navigation-web/settings.json`。搬运终点按地图 ID 存在 `demo_endpoints` 中，包含位置和朝向，独立于普通导航路线。

## 抓取与控制器接口

- Demo 地图左下角显示前方停车区俯视图，箭头朝前。红点为本帧落在 `FrontStop` 内的激光点，黄点为周边回波。距离从机器人 `base_link` 原点量起。地图按当前显示位姿投影，运动时可能与静态点云略有偏差。
- “避障停车”取自 `/nav/obstacle_state`，与激光落点分开显示。扫描或停车反馈过期后分别清空，过期时间沿用现场避障配置。Demo 记录同时保留 `/scan`，便于事后核对。

- Demo 仅向 Nav2 下发距桌沿约 1 米的对齐点。到达并落脚后，将导航前规划的桌面轮廓与桌心固定到 `odom` 坐标系，用首帧有效配准点云拟合地面、检查通道并建立避障参考。初始化结束后丢弃积压帧。地图上的 0.30 米目标表示 IMU 原点到最近桌沿的预期水平距离。
- 靠桌控制优先使用 200 毫秒内能匹配同一时刻里程计的最新点云。有效数据过期时发零速停车，等待数据恢复。恢复后重新获取避障反馈，按当前距离和朝向继续靠桌。等待期间仍可取消任务，原有任务超时和障碍停车规则继续生效。
- `plugins/bxi_table_grasp/approach.yaml` 中的 `alignment_tolerance_deg` 控制起步和停靠验收的桌心朝向容差，默认 ±15°。途中偏差超过 `heading_tolerance_deg`（默认 15°）时，先停稳再对准。一旦触发转向，仍以 ±3° 为修正目标，避免机身回摆后反复触发转向。若配置的桌心容差更小，修正目标随之收紧。
- 转向时前进指令为零，角速度指令幅值为 0.4 至 0.8 rad/s。每次根据实时角度和预计转向时长发零速，单次指令持续时间按最多 1 秒计算。归零后至少等待 0.8 秒，确认双脚落地和角度稳定后复测。同向重试时计入上一次测得的机身回摆。
- 靠桌先按高度检查整个直行路径，包括桌腿和桌前障碍。通过检查后，只从专用扫描中扣除目标桌面和匹配到的原有桌上物品、中心支柱回波。独立的避障进程保留 `FrontStop` 和 `NearStop`，沿用原速度网关。停车区面板在收到专用扫描时显示靠桌数据。记录包含原始 `/scan` 和 `/bxi/table_grasp/approach_` 前缀的扫描、速度与避障反馈。
- 靠桌和等待期间保持 normal 步态。靠桌通道按三维位置过滤孤立回波。通道内的点在本帧或上一帧 20 厘米内有另一个通道点时才判为障碍。此过滤不影响专用避障扫描。通道判定有障碍或专用避障要求停车时，持续发零速并检查新点云。障碍解除后自动继续，连续受阻 30 秒则结束靠桌。急停、接管和实时数据超时仍会中断任务。
- 直线接近指令为 0.27 m/s，网关归一化后为 0.225。按 ELF3 平地仿真的 9.6 厘米归零后位移，加上近期接近速度乘以帧龄和半个采样周期，提前发零速。目标距桌沿 30 厘米。
- 停稳且朝向合格后，若距离大于 35 厘米，向前补走一次。现场修改 `/opt/bxi/config/approach_step.yaml` 中的 `step_speed_mps: 0.28`（单位 m/s），每次开始补走时读取，无需重启，已开始的这一步保持原速度。现场文件不存在时使用 `plugins/bxi_table_grasp/approach.yaml` 中的默认值。检测到抬脚、距离达到 30 厘米或指令持续 0.85 秒时发零速，重新确认停稳和朝向。最终距离超出 20～35 厘米时，页面和事件记录提示超限，继续切换抓取姿态。仿真参数仍需实机校准。

- ELF3 的 `grasp_web.json` 只配置一个推理入口 `inference_url`，现场为 `http://192.168.2.124:18088`。数据平台通过 4090 本机的 `127.0.0.1:8088` 手动加载和释放模型。两个端口由同一个进程监听，共享常驻模型。ELF3 不查历史、不切换或装卸模型，也不主动预热千问。
- 点击「演示初始化」时，ELF3 并行启动地图加载与定位、推理服务器连接。连接复用 HTTP 客户端，每 2 秒读取 `GET /api/v1/status`，Demo 面板显示连接和模型状态。以 `model_ready` 和 `loaded_model_id` 确认常驻模型，必要时从 `GET /api/v1/models` 补全显示名。初始化与前往桌前期间只查询状态和接口信息，不推流。开始演示时重新核对，途中模型变化需重新开始。18088 提供 `grasp-prompt`、`grasp-wrist` 和搬运用的 `carry`。
- 到达桌前才建立运动控制会话。每次连接重新解析 `robot_ip`（例如 `elf3-49.local`，也可直接填 IPv4），用同一地址检查机器人状态并请求连接。连接就绪后，从头部、左腕、右腕各取一张新图交给 `POST /api/v1/grasp-prompt`。左腕话题默认是 `/hardware/left_wrist_camera/color/image_raw`，可用 `camera_topics.left` 指定。
- 4090 从该模型的 `task_options` 取候选，只有默认提示词时使用 `task`。千问只返回编号，后端按编号取原文。同一任务的所有 `start` 复用此提示词，下一任务重新选择。任务目录的 `result.json` 保存 `policy_task` 和 `prompt`，其中 `capture_ms` 是取帧和编码耗时，`total_ms` 是取帧到获得选择的总耗时，`qwen_ms` 包含 `load_ms`。
- 进入模型部署状态后，通过 `GET /info` 核对 `table_grasp_carry` 和 `table_grasp_carry_sequence`。VLA 首个动作被接受后，后台只从选中手的腕部相机取新帧，未指定手的现有单臂模型使用右腕。每次用 `POST /api/v1/grasp-wrist` 发送一张图，千问只判断指间有无物体。判空或看不清时清零，连续三次有物体才停止推理并确认保持会话。原有 `attempt_timeout_s` 到期仍未成功时，复用本轮提示词重新尝试，计数从零开始。成功帧保存在任务目录的 `left.jpg` 或 `right.jpg`。
- 验收成功后，收臂、切回正常步态、后退和导航重试期间持续保持夹持。确认到达终点或任务结束（包括取消和异常）时，向 `/bxi/gripper/stop_control` 发送本轮连接编号。控制器停止周期指令、退出夹爪电机模式，通过 `/bxi/gripper/status` 回复 `stopped`。此过程不发送打开指令，回执仅确认控制器已停发。
- `start.sh` 向 ROS 包索引加入主控和 SLAM 的安装前缀。运动学读取 `bxi_example_py_elf3` 的 `data/urdf/elf3.urdf` 与 `data/mujoco_simulation/elf3.xml`。导航监控程序和配置从 `nav` 包定位。更新主控后要确认 URDF 已随包安装。

## 本地接口

所有写接口都需 `X-CSRF-Token`，从 `GET /api/session` 取得；网页已自动处理。

| 本地接口 | 用途 / 官方接口 |
| --- | --- |
| `GET /api/state` | 聚合 runtime、mapping、tour、地图路线和 WebSocket 状态 |
| `GET /api/cloud` | 当前地图点云及实时点云 |
| `POST /api/command`：`start_services` | 检查官方接口连接 |
| `stop_services` | `PUT /api/v1/runtime/mode`：idle |
| `start_mapping` / `save_mapping` | 官方 mapping/start、mapping/save |
| `select_map` | 官方 maps/{id}/activate |
| `relocate` | 官方 nav/initial_pose |
| `save_route` | 官方 routes 创建、更新 |
| `navigate` | 一个目标调用 nav/goal；多个目标调用 tour/start |
| `pause` / `resume` / `cancel` | 根据当前任务调用 nav 或 tour 接口 |
| `GET /api/library/maps` | 官方地图和导入 PCD 目录 |
| `GET /api/library/cloud?id=...&quality=normal` | 预览点云；密度 thumbnail / low / normal / high |
| `POST /api/library/import` | 文件原始内容；`X-Filename` 为 URL 编码文件名 |

坐标单位为米，接口 yaw 为弧度；页面输入的角度会自动转换。导入支持 ASCII、binary、PCL binary_compressed（LZF）。显示点数按预览密度抽样，原文件不修改。

单独导入的 PCD **仅供预览**：它不包含导航需要的栅格、自由空间和完整地图清单，因此不会冒充可导航地图。官方建图生成的完整地图可以用于导航。三维视图只用于查看；位置标记在二维地图上进行。

## 验证

```bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
export AMENT_PREFIX_PATH=/opt/bxi/bxi_rl_controller_ros2_example:/opt/bxi/bxi_rc_slam/install:$AMENT_PREFIX_PATH
export PYTHONPATH=/opt/bxi/bxi_rl_controller_ros2_example/lib/python3.10/site-packages:$PYTHONPATH
PYTHONNOUSERSITE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -B -m pytest -q -p no:cacheprovider tests
.venv/bin/python tests/browser_flow_check.py
.venv/bin/python tests/browser_check.py
```

前两项使用隔离的模拟机器人，覆盖 PCD 解析、地图切换、单/多点指令、路线朝向、暂停继续以及页面操作流程。第三项只读验证已部署服务的真实地图预览及桌面/手机布局。浏览器验证需安装 `requirements-dev.txt` 和 `playwright install chromium`。

`tests/real_routes_check.py` 已在本机验证真实官方路线的创建、读取、更新和删除，只创建并清理自己的临时路线，未改变默认路线。迁移前的验证记录保存在 `~/archives/engineering_20261215/layout/before/bxi_navigation_web/validation/`。

本次没有下发真实导航目标或验证机器人行走。实机移动、避障效果和导航中的实时点云对齐仍需现场联调。


### 手柄接管与恢复导航（2026-11-24）

手柄、主控、RC 网关和本服务使用 Domain 22。主控侧配套修改位于
`/opt/bxi/bxi_rl_controller_ros2_example/lib/python3.10/site-packages/bxi_example_py_elf3/`；需安装并重新启动主控后生效。

- 推动手柄立即取得速度控制权；本服务通过原有单点/多点暂停接口请求暂停任务。
- 松杆或手柄断开后主控输出零速度，继续屏蔽网关速度，不自动恢复导航。
- 点击“恢复导航”先提交原任务恢复请求，再通过主控参数接口确认释放控制权。
  手柄尚未松开、恢复期间又操作手柄、或主控已重启，旧请求不能释放控制权。
- 开始新的导航任务也是明确释放操作；取消任务、刷新页面、松杆都不会释放。
- 主控只更换速度来源；这段逻辑不修改主控状态机、不退出进程，原按键事件继续传递。

新增 `/bxi/control/ownership`（可靠、瞬态本地）同步接管状态；
`/bxi_example_py_elf3_demo/set_parameters_atomically` 的 `navigation_release_token` 参数用于带版本的释放确认。
网页后台需要持续运行才能同步暂停导航任务；即使后台不可用，主控的手柄优先和松杆锁定仍生效。
现有 RC App 没有新增释放按钮，本次恢复入口是本网页。
暂停/恢复 REST 返回的是受理结果，`pause_confirmed` 仍以实际导航状态为准；
恢复沿用厂商导航接口，未修改规划器，也未在实机验证重新规划行为。

验证：`tests/test_ownership.py`、`tests/test_ownership_transport.py`、
`tests/ownership_ui_check.cjs` 及配套主控回归测试。安装和现场验证步骤见
`/home/bxi/archives/development/control_input_fix_20261124/DEPLOYMENT.txt`。
