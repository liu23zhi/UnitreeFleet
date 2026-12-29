# 用 MCP 编舞和控制机群

## 连接

启动 Unitree Fleet，点主窗口右下角的 **MCP 设置**。应用启动时不监听网络。首次开启默认仅本机、要求访问令牌、关闭实机控制。

- 选择 **仅本机** 时，Streamable HTTP 默认地址为 `http://127.0.0.1:18765/mcp`。选择一张私网 IPv4 网卡后，同时监听本机和该网卡地址，只接受该网卡同一子网的远程连接。监听端口默认为 `18765`，可以直接修改，选 `0` 时由系统分配。把「复制局域网地址」得到的完整 URL 填入另一台电脑的 MCP 客户端。
- 勾选 **要求访问令牌** 后，客户端用请求头 `Authorization: Bearer <访问令牌>`。可以复制当前令牌，或填入 32 至 256 个字符的新令牌。留空会沿用已有令牌，首次开启时自动生成。关闭令牌时客户端不必传认证头。
- **HTTP 不加密**。只在可信的隔离网络开放。关闭令牌后，能连通服务的客户端都能读取状态和编排、保存或覆盖兼容编排。如果还勾选了实机控制，客户端也能让机器人动作和改写设备配置。
- 更改设置后点 **应用并重启 MCP**，会停止 MCP 任务，直接覆盖网卡、端口和认证设置。重启应用后需重新开启服务并授权实机控制。关闭设置窗口不停止服务，**关闭 MCP** 才停止监听。
- 使用原生 MCP 客户端和界面给出的 IP 地址。只支持 `POST /mcp`，请求体为 JSON，最多 64 KiB。带浏览器 Origin 或 Host 与监听地址不一致的请求会被拒绝。

同机也可用 stdio。以下配置适用于支持 `mcpServers` 的客户端，把路径替换成实际的 Python 和脚本路径。

```json
{
  "mcpServers": {
    "unitree-fleet": {
      "command": "python",
      "args": ["/absolute/path/to/UnitreeFleet/fleet_mcp.py"]
    }
  }
}
```

保留脚本旁的 `mcp_dance_schema.py`。stdio 适配器只依赖 Python 标准库，每次调用时从同一用户的 `~/.unitree_multicontrol/mcp-local.json` 读取本机端口和令牌。应用和适配器可以用同一个 `UNITREE_MCP_DIR` 指定 MCP 配置目录。不要分享该目录下的令牌或本机连接文件。

## 编一个 12 秒的双机舞

不需要连接机器人或开启实机权限。先调用 `dance_catalog` 查看机型支持的动作和时长，再把下面的参数传给 `dance_preview`。两台 Go2 同时开始计时，第二台晚两拍打招呼，随后错开两拍扭臀。

```json
{
  "name": "双机呼应",
  "bpm": 120,
  "tracks": [
    {
      "robot_type": "go2",
      "steps": [
        {"action": "Hello"},
        {"action": "wait", "beats": 2},
        {"action": "WiggleHips"},
        {"action": "wait", "beats": 2}
      ]
    },
    {
      "robot_type": "go2",
      "steps": [
        {"action": "wait", "beats": 2},
        {"action": "Hello"},
        {"action": "wait", "beats": 2},
        {"action": "WiggleHips"}
      ]
    }
  ]
}
```

预览返回两轨的 `start_ms` 分别为 `[0, 5000, 6000, 11000]` 和 `[0, 1000, 6000, 7000]`。把同一组参数交给 `dance_save` 即生成 [双机呼应.json](../examples/双机呼应.json)。应用的「编排库」从 `choreo_auto/` 读取文件，已打开的编排库可点刷新。保存不会启动播放，播放途中覆盖文件也不会改变正在执行的时间线。

| 工具 | 用法 |
| --- | --- |
| `dance_catalog` | 无参数。列出 Go2 舞蹈与互动、G1 手臂动作、方向、时长和限制。 |
| `dance_preview` | 检查编舞参数，返回原生剧本 `script`、各轨步骤开始时间 `start_ms` 和总时长 `duration_ms`，不写文件。 |
| `dance_save` | 与预览同参。文件名由 `name` 生成，返回 `filename`、`overwritten` 和时长。同名兼容编排直接原子替换。 |
| `dance_list` | 无参数。列出编排库中的候选 JSON 文件名。 |
| `dance_read` | 传 `{"filename":"双机呼应.json"}`。返回 `script` 和可再次提交的 `program`。修改 `program` 再预览、保存即可更新。 |
| `dance_play` | 实机操作。传 `filename` 和 `robot_ids`，ID 必须与当前完整设备列表顺序一致。 |
| `dance_status` | 无参数。读取 MCP 时间线状态、文件、设备、已过时间和时长。 |
| `stop` | 无参数。撤销 MCP 发起的播放、采集、保持和移动，保留设备连接。 |

### 编舞规则

- 轨道按设备顺序同时开始，同一轨道内依次执行。每轨可设 `repeat` 为 1 至 8。最多 8 轨，展开后合计最多 128 步，总时长最多 10 分钟。
- Go2 固定动作如 `{"action":"Dance1"}`，G1 手臂动作如 `{"action":"鼓掌"}`，时长由应用确定。固定动作不跟随 BPM 加速。
- 等待和移动可用 `duration_ms`，也可在顶层设置 `bpm`（30 至 240）后用 `beats`（0.5 至 64 拍）。二者只能选一个。等待 100 至 120000 毫秒，移动 100 至 2000 毫秒。移动还需指定摇杆比例 `speed`（0.1 至 0.3），例如 `{"action":"turn_left","beats":1,"speed":0.15}`。比例不代表实际速度或位移。
- 使用节拍或重复时，文件附带 `mcp_program`，原生编辑器按已展开的 `tracks` 运行。本机编辑后如果源程序缺失或与实际步骤不同，`dance_read` 按原生步骤返回毫秒版本，避免用旧程序覆盖新修改。
- 编排名可用 1 至 64 个文字、数字、空格、括号、井号、下划线和连字符，不含目录和扩展名。MCP 只读取、播放和替换支持的动作子集，无法通过编排传入任意指令、外部音频路径、特技或 G1 模式切换。其他编排请在本机编辑器使用。

## 设备配置和机群工具

| 工具 | 用法 |
| --- | --- |
| `fleet_status` | 查询按界面顺序排列的 `robots`、选中设备、连接、电量、避障、控制权、实机权限、保持、编排和最近任务结果。 |
| `list_presets` | 列出配置名、设备名称、类型及顺序。 |
| `save_preset` | 传 `name_in_app` 和当前列表中指定顺序的 `robot_ids`，新建或直接整组覆盖同名配置，不重连。 |
| `update_preset` | 传已有 `name_in_app`，以及 `new_name` 或按原位置排列的全部 `robot_names`。直接更新原配置，不需要设备在线，保留连接信息。 |
| `connect_preset` | 传 `name_in_app`，按已保存的 Go2 / G1 配置连接，复用已有设备。之后通过 `fleet_status` 核对连接和顺序。 |
| `select_pair` | 用 `reference_id` 和 `follower_id` 选中两台已连接的 Go2。以下双机工具也要传这两个 ID。 |
| `refresh_avoidance` | 请求读取双机避障状态，不切换开关。 |
| `calibrate_pair` | 静止采集两轮新增点云。若已确认同向横排，可传 `follower_side` 为 `left` 或 `right`（以基准机朝向为准）。此信息只复核结果，不参与拟合。 |
| `start_hold` | 启动静止保持，等待 `hold` 为 `ready`。有 MCP 校准记录时，首帧与校准位置差超过 5 cm 或偏航差超过 2° 会停止。 |
| `straighten_pair` | 仅对跟随机发转向指令。要求已就绪、中心距至少 80 cm、朝向差不超过 10°。摆正中发现间距不足或平移超过 5 cm 时停组。 |
| `adjust_formation` | MCP 保持中，给出相对基准机的**目标站位** `forward_m`、`left_m`、`yaw_deg`。每次相对当前位置最多变化 20 厘米和 10°，目标间距至少 80 厘米。 |
| `drive_hold` | MCP 保持中，给出 `forward_mps`、`left_mps`、`duration_ms`。合速度上限 0.12 米/秒，100 至 800 毫秒后撤销输入。 |

双机测试先用 `refresh_avoidance` 复核两机避障，再静止运行 `calibrate_pair`。等 `fleet_status.last_task.status` 为 `ok`，核对 `calibration` 中的参考机、侧别、距离、相对朝向和两轮差值。失败或取消后 MCP 会停用原标定，查看 `last_task.message` 和 `calibration_error`，重新校准。静止读数变化小只说明重复性，仍需对照现场检查方向和距离。

保持时 `slot` 是跟随机在基准机坐标系下的实时估算，`calibration.slot` 是校准时的快照。每次操作前核对两者与现场，只有 `hold=ready` 才可申请下一步。位姿失联、过期、不同步或避障失效会阻断运动。速度限制作用于控制指令，不能据此推算实际位移。客户端断开不会自动释放保持，结束时调用 `stop` 并核对两机控制权。

只读查询和编舞无需实机权限。连接、选择、双机操作、播放和写入设备配置需本机勾选 **允许实机控制和写入设备配置（仅本次）**。设备地址、SN、Token、AES 密钥和机型可在「配置连接 → 编辑配置」里离线修改。工具不会返回设备凭据。

播放前用 `dance_read` 与 `fleet_status` 核对动作、轨道、设备顺序和连接。先结束保持或其他控制任务。检查现场活动空间并安排人员看护后，再调用 `dance_play`。播放器提供本地停止按钮，主窗口也有「停止 MCP 任务」。MCP 使用无会话 HTTP，客户端断开不会自动停止已经启动的编排或保持。超时先查状态，勿盲目重发。时间线完成或停止请求返回都不能证明机器人已停稳，需在现场确认。
