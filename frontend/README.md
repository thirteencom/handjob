# 手部识别网页｜安装与启动

一个最基础的手部识别页面：**打开摄像头 → 将手放进画面 → 网页叠加手部 21 点骨架**。

支持开启、关闭和选择摄像头，并显示是否识别到手部。画面只在本机处理，不录制、不上传。

> 这是独立运行的纯前端页面，不需要 Python、后端、串口或机械手，也不会驱动硬件。浏览器使用 RGB 画面识别，并非仓库中 Python RGB-D 程序的深度测量结果。

## 1. 准备环境

- **Node.js**：推荐安装 [Node.js 22 LTS](https://nodejs.org/)，自带 npm。
- **浏览器**：推荐较新版 Chrome 或 Edge。
- **摄像头**：笔记本内置摄像头，或浏览器能够读取的 USB RGB 摄像头。
- **Git（可选）**：用于克隆代码，也可以直接下载 ZIP。

安装 Node.js 后重新打开终端，确认安装成功：

```bash
node -v
npm -v
```

首次安装 npm 依赖需要联网。模型和 WASM 已随代码提供，安装完成后，页面运行不需要访问外部模型 CDN。

## 2. 下载正确的分支

**当前网页代码位于 `feat/gesture-folloe-3d` 分支，不是 `main`。**

### 方式 A：使用 Git（推荐）

在你想保存项目的目录打开终端，逐行执行：

```bash
git clone --branch feat/gesture-folloe-3d --single-branch https://github.com/thirteencom/handjob.git
cd handjob/frontend
npm ci
npm run dev
```

`npm ci` 根据仓库中的 `package-lock.json` 安装依赖。首次运行要等安装结束，再执行 `npm run dev`。

### 方式 B：不使用 Git，下载 ZIP

1. 打开 [当前分支](https://github.com/thirteencom/handjob/tree/feat/gesture-folloe-3d)。
2. 确认左上角分支是 `feat/gesture-folloe-3d`，点击 **Code → Download ZIP**。
3. 将 ZIP **完整解压**，不要只解压某个 HTML 文件。
4. 进入解压后项目中的 **`frontend` 文件夹**，在这里打开终端。
5. 逐行执行：

```bash
npm ci
npm run dev
```

> ZIP 解压后的目录名称可能不同。关键是进入同时包含 `package.json` 和 `package-lock.json` 的 `frontend` 文件夹。

## 3. 打开网页并识别

启动成功后，终端会显示类似：

```text
Local: http://localhost:5173/
```

1. 在**运行服务的这台电脑**上，用 Chrome / Edge 打开这个地址。
2. 点击 **「开启摄像头」**。
3. 浏览器询问权限时选择 **允许使用摄像头**。
4. 将一只手完整放入画面，尽量保证光线充足。
5. 首次开启需等待本地识别模型加载，完成后会叠加骨架，并显示 **「已识别手部 · 21 个关键点」**。
6. 如果画面来自错误的设备，在下拉框中切换摄像头。
7. 点击 **「关闭摄像头」** 可以释放设备。

**终端需要保持打开。** 停止服务时，在终端按 `Ctrl + C`。

后续启动不必重新安装依赖：进入 `frontend`，执行 `npm run dev` 即可。依赖文件发生变化时，再执行一次 `npm ci`。

## 4. 常见问题

### 提示找不到 node 或 npm

安装 Node.js 后关闭并重新打开终端，再执行 `node -v`、`npm -v`。仍失败时，检查 Node.js 是否正确加入 PATH。

### Windows PowerShell 提示无法加载 npm.ps1 / 禁止运行脚本

无需修改系统执行策略。改用 CMD，或者在 PowerShell 中执行：

```powershell
npm.cmd ci
npm.cmd run dev
```

### 提示找不到 package.json

终端所在目录不对。进入项目中的 `frontend` 文件夹后再执行命令。

### npm ci 下载失败

检查网络能否访问 npm 包仓库，网络恢复后重新执行 `npm ci`。不要删除 `package-lock.json`；它用于保证依赖版本一致。

### 5173 端口被占用

Vite 可能自动选择 5174 等端口，**以终端实际显示的 Local 地址为准**。也可以指定端口：

```bash
npm run dev -- --port 5174
```

### 摄像头权限被拒绝

点击浏览器地址栏左侧的网站权限设置，允许该网站使用摄像头，刷新页面后重新开启。必要时检查操作系统是否允许桌面浏览器访问摄像头。

### 没有摄像头 / 摄像头被占用 / 画面黑屏

- 确认摄像头已经连接，系统相机程序能读取画面。
- 关闭相机、视频会议、Python/OpenCV、OrbbecViewer 等可能占用摄像头的程序。
- 在网页下拉框中切换到正确的 RGB 设备。部分深度相机的深度或红外端点不能作为普通 RGB 摄像头使用。

### 已有画面，但没有手部骨架

先等模型加载完成，再将一只手完整放入画面，调整距离和光线。该页面只做手部关键点检测，不会识别任意物体，也没有手势名称分类功能。

### 提示模型加载失败

检查以下文件是否完整，不能只复制 `index.html`：

- `public/models/hand_landmarker.task`
- `public/vendor/wasm/vision_wasm_internal.js`
- `public/vendor/wasm/vision_wasm_internal.wasm`
- `public/vendor/wasm/vision_wasm_nosimd_internal.js`
- `public/vendor/wasm/vision_wasm_nosimd_internal.wasm`
- `src/vendor/vision_bundle.mjs`

浏览器会优先使用 GPU，初始化失败会尝试 CPU。模型加载失败后可以重新点击开启重试。

### 双击 HTML，或用手机打开局域网地址，摄像头不可用

摄像头接口要求**安全上下文**：

- 本机开发：使用 `http://localhost:端口/`。
- 正式部署或跨设备访问：使用 **HTTPS**。

不要双击 `index.html` 使用 `file://`。`http://192.168.x.x:5173/` 等普通局域网 HTTP 地址通常不能调用摄像头，不能简单把终端中的 Network 地址发给别人就要求摄像头可用。

浏览器调用的是**访问网页那台设备的摄像头**，不是服务器电脑的摄像头。

## 5. 构建与部署（可选）

在 `frontend` 中执行：

```bash
npm ci
npm run build
npm run preview
```

`npm run build` 会生成 `dist/`。`npm run preview` 用于在本机检查打包后的页面，默认地址通常为 `http://localhost:4173/`，以终端输出为准。

要让别人不安装 Node.js、直接通过链接打开，需要另行将**完整 `dist/`** 部署到支持 HTTPS 的静态托管服务；不要遗漏 `models/` 和 `vendor/wasm/`。**提交到 GitHub 不等于已经部署网页，本仓库没有自动部署承诺。**

## 6. 代码位置

| 文件 / 目录 | 作用 |
| --- | --- |
| `src/main.js` | 页面、摄像头启停与选择、逐帧识别、骨架叠加 |
| `src/camera.js` | 加载本地模型、GPU / CPU 回退、失败后重试 |
| `src/style.css` | 页面样式和手机适配 |
| `src/vendor/vision_bundle.mjs` | 本地 MediaPipe 前端运行库 |
| `public/models/` | 手部识别模型 |
| `public/vendor/wasm/` | WASM 推理资源 |
| `docs/smoke-test.mjs` | 可选浏览器检查脚本 |

## 7. 可选开发测试

普通使用者不需要执行本节。

先保持开发服务器运行在 `http://localhost:5173/`，确保本机已安装 Chrome，再另开终端，进入 `frontend`：

```bash
npm install --no-save --package-lock=false playwright
node docs/smoke-test.mjs
```

也可以通过 `CHROME_PATH` 环境变量指定 Chromium 可执行文件。

测试覆盖模拟视频流启停、设备切换、权限拒绝、移动端布局，以及本地模型加载。识别成功的 UI 分支使用固定关键点验证骨架绘制和对齐，**不等同于真实摄像头下的真人手势实测**。测试产生的 `_check-*.png` 截图仅用于本地检查，用完可删除，不提交版本库。
