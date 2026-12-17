# BXI 建图导航接入

本目录提供可直接调用的 Python HTTP/WebSocket 客户端，以及从已部署官方版本提取的导航接口目录。机器人后端负责雷达、建图、地图保存、重定位和路径规划；自己的应用通过这些接口组织流程。

## 本机部署

- Ubuntu 22.04，ROS 2 Humble，ROS_DOMAIN_ID=22。
- `bxi_rc_ros2 v261116-1`，`bxi_rc_slam v261031`。
- 雷达：`192.168.1.165`；接收地址：`192.168.1.5`。
- 网卡：`enx00e04c680002`；NetworkManager 连接：`BXI-Livox-MID360`，自动连接。
- 网卡使用 `/24` 地址及雷达 `/32` 专用路由，避免另一块 `192.168.1.101` 网卡抢占雷达路由；无默认网关。
- 持久雷达配置：`/etc/bxi/livox/MID360s_config.json`。
- 网关服务：`bxi_rc_ros2.service`；HTTP 8082，WebSocket 8081。
- `idle` 模式会停止雷达处理链，此时 `driver_healthy=false` 是预期状态。

部署中发现原 DDS XML 要求 64 MiB 接收缓冲，但发布包启动脚本设置的内核上限只有 16 MiB，导致所有 ROS 节点启动失败。已将 `/opt/bxi/bxi_rc_ros2/bxi_rc_ros2_start.sh` 中 `ensure_dds_udp_buffers` 的上限改为 67108864，并保留原有 DDS 配置。之后 OTA 若替换该脚本，需要复核这一兼容性修复。

## 客户端使用

HTTP 部分只依赖 Python 标准库；WebSocket 使用本目录 `.venv` 中的 `websocket-client`。

在机器人本机运行，直接读取现有绑定文件，密钥不写入代码，也不打印：

```bash
cd /opt/bxi/bin/navigation_web/client
sudo .venv/bin/python client.py status
sudo .venv/bin/python client.py maps
sudo .venv/bin/python client.py events --seconds 10
```

自己的应用可导入：

```python
from client import NavigationClient, decode_grid, decode_cloud

client = NavigationClient()
print(client.status())
print(client.maps())

# 所有目录中的 HTTP 接口均可通过 request 调用。
config = client.request("GET", "/api/v1/lidar/config")
```

异机应用使用 `NavigationClient(host="机器人IP", credentials="授权凭据文件")`。凭据文件需包含 `owner_user_id`、`sn`、`device_key_hex`，由自己的授权接入流程提供。代码自动实现官方 HTTP v2 HMAC 和 WS HMAC。

HTTP 请求不自动重试，以免重复启动任务或修改地图。遇到 `ApiError` 可读取 `status` 和 `payload`；HTTP 接受请求后，仍需读取运行状态或监听 WS 判断任务完成。

## 建图流程

```python
# 返回 waiting_for_pipeline 时，等待运行状态/点云就绪，再调用一次。
result = client.mapping_start()

# 地图与点云由 WebSocket 实时接收；移动采集环境由操作者执行。
status = client.request("GET", "/api/v1/mapping/status")

# 暂停／恢复采集
client.request("POST", "/api/v1/mapping/pause", {"data": True})
client.request("POST", "/api/v1/mapping/pause", {"data": False})

# 保存返回 map_id，并收回到 idle。
saved = client.mapping_save("我的地图")
map_id = saved["map_id"]

# 放弃未保存会话时调用 client.mapping_stop()。
```

## 地图加载、定位与导航

```python
client.request("POST", f"/api/v1/maps/{map_id}/activate", {})

# 等待 current_mode=localizing、driver_healthy=true 且点云开始更新。
# x/y 单位米，yaw 单位弧度，使用地图坐标中的实际机器人位置。
client.initial_pose(x, y, yaw)

# 读取 status，直到 current_mode=navigation 且 localized=true。
# 下面 navigate 会提交实际运动任务，按自己的应用交互触发。
client.navigate(goal_x, goal_y, goal_yaw)

client.request("POST", "/api/v1/nav/pause", {"data": True})
client.request("POST", "/api/v1/nav/pause", {"data": False})
client.cancel()

# 完成后释放导航处理链。
client.set_mode("idle")
```

刚加载地图时 HTTP `initial_pose` 可能已返回成功，但定位进程尚未准备好；应以 `localized` 和位姿反馈为准。本次验证在点云就绪后发送初始位姿，成功进入导航状态。

## 接口范围

`endpoints.json` 从发布包路由表提取，共 39 条 HTTP 路由记录（其中地图 sidecar 路由同时覆盖 waypoints、regions、topology），以及 13 类 WS 导航消息。

| 路径组 | 内容 |
|---|---|
| `/api/v1/lidar/*` | 读取／保存雷达地址、搜索雷达 |
| `/api/v1/runtime/*` | 运行状态、idle/new_mapping/navigation/extend_mapping 切换 |
| `/api/v1/mapping/*` | 开始、停止、暂停、保存、清理地形、状态 |
| `/api/v1/maps/*` | 列表、地图、缩略图、瓦片、删除、重命名、激活、航点、区域、拓扑、路线 |
| `/api/v1/nav/*` | 初始位姿、目标点、取消、暂停／恢复、重试 |
| `/api/v1/tour/*` | 启动、暂停、恢复、停止、跳点、重试、状态、动作目录 |

CLI 可调用任一接口，例如：

```bash
sudo .venv/bin/python client.py request GET /api/v1/lidar/config
sudo .venv/bin/python client.py request POST /api/v1/lidar/discover --json '{"host_ip":"192.168.1.5"}'
sudo .venv/bin/python client.py request PUT /api/v1/runtime/mode --json '{"mode":"idle"}'
```

WS 的 `nav.map` 使用 `decode_grid(payload)` 解压为有符号占据值；`nav.cloud` 使用 `decode_cloud(payload)` 解压为连续 xyz float32。两者均为 gzip+base64。`events()` 跳过同一连接上的二进制机器人遥测，返回 JSON 文本消息。

## 验证记录

- `validation.json`：HTTP 建图、保存、地图读取、缩略图和 WS 验证结果。
- `navigation-validation.json`：加载地图、手动重定位、导航就绪和 WS 验证结果。
- `validation-map.png`：静态测试地图缩略图。
- `validate_mapping.py`：通过 ROS 验证建图与三维地图保存；需先启动独立 ROS 域中的 SLAM 管理器，使用与服务相同的文件权限。

“静态部署验证_20261118”仅覆盖雷达原地观测范围，用于验证软件链路，不是完成环境采集的正式导航地图。本轮未发送行走目标，实机路径跟踪、到达与巡航尚待现场验证。

部署前备份位于 `/home/bxi/archives/development/bxi_nav_release_review/backup-before-deploy-20261118`，其中包含绑定信息，因此目录仅 root 可读。部署期间检测到另一次 App OTA 更新了官方组件，本次工作复用了更新后的文件；没有恢复或覆盖这次外部升级。

参考：[官方后端接口](https://wiki.bxirobotics.com/zh/software/new_backend_api/)、[导航教程](https://wiki.bxirobotics.com/zh/software/navigation/)。
