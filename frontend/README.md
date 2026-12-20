# 灵巧手网页联动版｜安装与启动

这版是**网页 + 现有 Python RGB-D 手势映射程序**的联合界面，不再是浏览器独立调用摄像头。

- **Python**：独占 Gemini 2 相机，用 MediaPipe 检测，复用 `gesture_follow_3d.py` 的四指捏合、One Euro、死区与舵机映射逻辑，并负责串口通信。
- **网页**：接收 Python 的画面与同帧关键点，显示骨架、简单手势标签与设备状态，操作开启视觉、连接串口、启动跟随和停止下发。
- 仅监听 `127.0.0.1`，本机通信，不上传画面。不支持局域网远程运动控制。

> **运动风险**：默认禁止串口连接 / 运动。必须用 `--allow-motion` 启动，才能在网页进一步确认并开启。根 README 仍保留 PCB / 飞线故障的历史记录；没有确认当前硬件修复、有效标定与动力切断手段前，不要启用真机模式。
>
> **停止下发不是急停。** 不发 `stopall`、不回零、不改标定，也不会自动关断扭矩。舵机可能保持上一次目标继续运动 / 保持，必须准备独立的动力切断手段。软件保护未经安全认证。

## 1. 下载代码

项目分支：`feat/gesture-folloe-3d`。

```powershell
git clone --branch feat/gesture-folloe-3d --single-branch https://github.com/thirteencom/handjob.git
cd handjob
```

或在 GitHub 切到对应分支后 **Code → Download ZIP**，完整解压，在项目根目录打开终端。

**更新已有克隆：** 先提交或备份自己的改动，再切换并拉取本分支；更新后重新构建网页。

```powershell
git switch feat/gesture-folloe-3d
git pull --ff-only
```

这不会自动更新你之前单独下载的 ZIP 副本。ZIP 用户请重新下载本分支，保留自己的标定和实验记录，不要把旧副本误当成新版。

## 2. 首次构建网页

安装 [Node.js 22 LTS](https://nodejs.org/)，然后在项目根目录执行：

```powershell
cd frontend
npm.cmd ci
npm.cmd run build
cd ..
```

这会生成 `frontend/dist/`。之后由 Python 直接提供网页，**日常不用运行 `npm run dev`，也不用同时启动两个服务**。修改网页代码后需重新构建。

如果 PowerShell 禁止 `npm.ps1`，使用上面的 `npm.cmd`，无需修改系统执行策略。

## 3. 首次准备 Python 环境

### 已有原项目可用环境

使用原来能够运行 `gesture_follow_3d.py --dry-run` 的 **Python 3.12 环境**即可。先关闭旧跟随程序、网页独立摄像头、OrbbecViewer 等，避免占用相机 / 串口。

### 新电脑 / 原环境缺依赖（推荐隔离安装）

安装 Python 3.12，在项目根目录执行：

```powershell
py -3.12 -m venv .venv-web
.\.venv-web\Scripts\python.exe -m pip install -r gesture_follow\requirements-web.txt
.\.venv-web\Scripts\python.exe -m pip install --no-deps pyorbbecsdk2==2.1.3
```

说明：项目历史记录验证过 Orbbec SDK 2.1.3 在 `numpy==1.26.4` 下运行，但其包元数据声明要求 NumPy 2.x，与 MediaPipe 0.10.21 的约束冲突。因此仅 SDK 使用 `--no-deps`，不要对核心依赖使用 `--no-deps`，不要盲目升级 NumPy。`pip check` 可能报告此元数据冲突；这不替代相机实测。以上版本不是任意 SDK 版本的兼容保证。

验证导入，不打开硬件：

```powershell
.\.venv-web\Scripts\python.exe -c "import cv2, mediapipe, serial, pyorbbecsdk; print('依赖导入成功')"
```

如果你按上面创建了 `.venv-web`，**优先使用下文的显式解释器路径**，无需激活环境。不要直接点 VSCode 运行按钮而误用 Python 3.14；也可以在 VSCode「Python: Select Interpreter」选择 `.venv-web\Scripts\python.exe`。只有全局 Python 3.12 已具备全部依赖时，才把下文替换为 `py -3.12`。

## 4. 启动联合界面（先只看画面）

在项目根目录执行：

```powershell
.\.venv-web\Scripts\python.exe gesture_follow\web_server.py
```

用 Chrome / Edge 打开：

**http://127.0.0.1:8765/**

然后点击 **「开启视觉」**：Python 启动 Gemini 2 相机和识别，网页显示真实画面。此模式串口入口禁用，不会驱动灵巧手。

- 「骨架：开 / 关」只影响显示，不影响 Python 识别。
- 手势标签支持张开、握拳、剪刀手和捏合，保持约 300ms 才显示；其判断仍为前端基于 **Python 回传关键点** 的轻量规则，不是浏览器第二次运行 MediaPipe。
- 「全屏」放大识别区域；按 Esc 或点击退出全屏返回。
- 摄像头就在运行 Python 的电脑上；这版不再提供浏览器摄像头选择。
- 「关闭视觉」会释放相机，并先停止继续下发运动命令。

保持 Python 终端打开，退出服务按 `Ctrl+C`。退出服务也不等于硬件急停。

## 5. 确认硬件后开启真实跟随

### 必须先核对

- 当前主控为 **GPIO4 飞线版 `angle_test` ASCII 固件**，不是官方 SDK 二进制协议。
- 当前硬件、供电、线缆和标定已在原程序中验证；舵机 ID 为 0–6。
- 断电后的多圈参考已人工核对，不能盲用旧坐标。
- 手周围无人夹持、无悬挂负载，能立即切断动力电源。
- 已有适用于当前实物的 `tor` / `spd` 参数。网页从原脚本配置自动填入 **tor=300、spd=800**（仍可修改），不是为网页降低的另一套数值；默认值本身不代表所有硬件都已验证安全。

先在终端按 `Ctrl+C` 停止仅视觉服务，再执行：

```powershell
.\.venv-web\Scripts\python.exe gesture_follow\web_server.py --allow-motion --port 8766
```

打开 **http://127.0.0.1:8766/**。`8766` 是这条命令显式指定的网页端口，**仅在地址栏换端口不会自动启动服务**；服务需保持运行。不要让 8765、8766 两个服务同时开启同一台相机。

网页中依次操作：

1. **开启视觉**，确认画面正常，手部能被识别。
2. 在串口输入框选择或填写实际主控端口，例如 `COM19`，不要直接照抄历史端口。
3. 点击 **连接灵巧手**，阅读并确认风险。开串口可能导致主控复位。
4. 服务只发送 `list`、`scan`、`pos 0`…`pos 6` 检查：必须读到完整有效标定、恰好 ID0–6 在线，实测位置在各自标定行程内。拒绝 -1、assumed、读失败等值。**连接成功不自动开始跟随。**
5. 核对自动填入的 `tor=300`、`spd=800` 是否与原来实测配置一致，需要时修改。它们是固件原始参数，不是牛顿、mA 或已标定转矩，数值范围合法也不代表安全。
6. 把手放入画面，点击 **启动跟随**，再次确认。程序先读取并检查当前位置，然后直接发送原脚本映射层已经过 One Euro / 目标死区处理的目标，**不再额外限制每次只能改变 20 counts**。发送间隔沿用原脚本的 30ms，实际频率取决于相机、识别、串口和固件；启动后可能直接向当前手势目标运动，而不是慢慢小步追赶。标定行程检查保留。
7. 点击 **停止下发** 停止继续发送位置目标；**扭矩和最近的目标可能仍有效**，必要时直接切断动力电源。

### 运行时的退出条件

- 丢手、画面超时、识别异常、越界目标、串口读取 / 写入异常时撤销跟随，不自动恢复。
- 浏览器每约 700ms 发心跳；约 3 秒未收到当前操作页面心跳时撤销跟随。
- 网页关闭时尝试发停止请求；若请求丢失，依靠后端心跳超时。**不保证硬实时，也不能撤回已经进入固件的指令。**
- 真实位置轮询用于通信有效性检查，每次轮询一个通道；不是连续全通道遥测，更不是力闭环。读取到完整且匹配的回复立即结束，不再固定空等 0.35 秒；分包回复必须等到换行完整后才解析，超时和失败值检查保留。异常设备无回复时仍会等待超时，不承诺无延迟。
- 只允许一个网页持有操作权，其他页面可显示画面。切换标签页 / 浏览器后台节流可能触发心跳超时，需要人工重新启用跟随。

## 6. 没接硬件时检查网页

```powershell
.\.venv-web\Scripts\python.exe gesture_follow\web_server.py --demo
```

默认仍是 **http://127.0.0.1:8765/**。先停止其他占用同端口的服务；也可用 `--port` 显式选择其他端口。

演示模式生成明确标注 `DEMO - NO CAMERA / NO MOTION` 的测试画面，只用 OpenCV / NumPy，不连接相机和串口。即使与 `--allow-motion` 同时使用也禁止真机连接。**演示测试通过不代表真机验收通过。**

## 7. 常见问题

| 现象 | 处理 |
| --- | --- |
| 页面提示 Python 服务未连接 | 用 Python 终端显示的 8765 地址打开，不是单独的 5173 Vite 页面 |
| 网页 404 / 提示先构建 | 在 frontend 执行 `npm.cmd ci`、`npm.cmd run build`，完整保留 dist |
| 提示缺少 mediapipe / pyorbbecsdk | 使用原项目可用的 Python 3.12，或按第 3 节安装隔离环境 |
| 相机打开失败 / 深度对齐失败 / 0xc00d3704 | 检查 Gemini 2 USB 连接，停止其他占用相机的程序，尤其不要同时在 8765 和 8766 开启视觉；排除占用后仍失败，再检查 USB 带宽、驱动与设备配置，错误码本身不能证明唯一原因 |
| 串口连接失败 | 检查实际 COM 号、驱动、占用；关闭串口助手与旧跟随脚本 |
| 真机按钮禁用 | 默认仅视觉；确认硬件后用 --allow-motion 重启。演示模式永远禁用 |
| 标定 / 位置检查失败 | `list` 查看现场 start/end，`pos <ID>` 查看当前实测位置，两者不是同一个值。断电后多圈参考可能改变；先核对机械姿态和标定，不要通过改网页阈值、硬编码旧 counts 或盲目重设起点绕过检查 |
| ModuleNotFoundError: serial / mediapipe | 确认使用项目 `.venv-web\Scripts\python.exe`，不是 VSCode 自动选择的其他 Python |
| 8765 被占用 | 使用 `--port 8766`，按终端显示的新地址访问；这是网页端口，不是串口 |
| 手机 / 别人电脑无法访问 | 设计上只允许本机，不提供网络远程运动控制 |
| 手势名称不准确 | 调整光线、距离、角度；该规则分类没有真人准确率量化 |

## 8. 测试与代码位置

不打开真实硬件的后端测试：

```powershell
cd gesture_follow
..\.venv-web\Scripts\python.exe -m unittest discover -s tests -v
cd ..
```

前端规则测试：

```powershell
cd frontend
node docs/gestures-test.mjs
```

浏览器联合测试（先在另一终端启动 `--demo` 服务，需 Chrome）：

```powershell
npm.cmd install --no-save --package-lock=false playwright
node docs/smoke-test.mjs
```

测试中的串口和手部关节点为替身数据，只能验证适配逻辑、接口、启停与界面，不能证明真实相机和机械手稳定可靠。

### 本次更新：恢复原脚本目标下发

- 移除网页后端额外添加的持续 `20 counts/次` 限步，不修改固件和设备 NVS 标定。
- 沿用原脚本多指捏合、One Euro、死区处理和 `SEND_INTERVAL=0.03`，不再人为用小步追赶；不是实时性或准确率保证。
- `pos` 收到完整、匹配 ID、换行结尾的回复就返回，不固定空等 0.35 秒；`list` 等到全部 ID0–6、`scan` 等到结束标志，分包、超时、失败值检查仍在。
- 视觉开启时去掉控制任务队列额外的 10ms 空等。
- 网页首次加载从 Python 原脚本取 `tor=300`、`spd=800`；用户修改后不会被状态轮询覆盖。
- 保留标定行程、显式启停、单页面操作权、心跳 / 丢手 / 异常停发。重新启动服务后不会恢复之前的运动。
- 自动化已覆盖目标直发、发送间隔、完整回复提前返回、分包不误读及异常停发；未据此宣称真机安全验收或已测得提速倍数。

### 文件入口

- `gesture_follow/web_server.py`：本机 HTTP 服务、单线程硬件所有权、控制白名单、心跳、串口检查及下发闸门。
- `gesture_follow/web_vision.py`：Gemini 2 + MediaPipe 采集与既有映射算法的适配；演示源单独标注。
- `gesture_follow/gesture_follow_3d.py`：既有跟随算法；CLI 仍保留，网页复用函数，不同时运行旧 CLI。
- `frontend/src/main.js`：联合界面、Python 画面 / 同帧关键点显示与控制请求。
- `frontend/src/gestures.js`：简单标签分类与稳定延时，不发送运动命令。

模型由 Python 环境中的 MediaPipe 使用；旧版浏览器模型资源保留在仓库中，但联合页面不会加载，也不会调用 `getUserMedia`。
