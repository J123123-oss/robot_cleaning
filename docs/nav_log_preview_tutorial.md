# 运行日志轨迹与故障点预览教程

## 1. 用途

现场把机器人运行日志（`run*.log`）拉取到电脑后，用 `tools/plot_nav_log.py` 生成交互式 HTML，查看：

- 实车行驶轨迹、路线航点和电子围栏
- PAUSE 进入位置、原因和持续时长
- 故障码 1024 和“新可信定位在允许区域外”的越界样本

页面按 UTM 米制坐标绘制，**不需要 SVG 布置图，也不需要仿射标定文件**，只依赖日志本身和仓库内的路线/围栏文件。

页面完全自包含：所有轨迹数据内联在 HTML 中（无 `fetch` 请求），Leaflet 已本地化到 `tools/nav_preview/vendor/leaflet/`，**离线也能打开**。

## 2. 两种使用方式

| 方式 | 适用场景 | 需要电脑开机 |
|------|----------|--------------|
| **本地预览**（第 3 节） | 现场调试、临时查看、改代码即时验证 | 是 |
| **在线部署**（第 4 节） | 发给别人看、手机随时查看、长期留存 | 否 |

---

## 3. 本地预览

### 3.1 一键启动

仓库根目录提供两个入口：

- `启动运行日志预览.bat`：双击即可，默认读取 `rtklog` 下最近 7 天的 `run*.log`
- `start_nav_log_preview.bat`：实际执行脚本，便于命令行调用

脚本会：

1. 执行 `python tools/plot_nav_log.py --output tools\nav_preview\nav_track.html`
2. 启动本地 HTTP 服务（端口 `8767`，绑定 `0.0.0.0`）
3. 用默认浏览器打开 `http://localhost:8767/tools/nav_preview/nav_track.html`
4. 打印本机 / 同一 WiFi / Tailscale 三个可访问地址

关闭标题为“运行日志预览服务 - 8767”的窗口即可停止服务。

### 3.2 指定日志启动

把日志文件直接拖到 `启动运行日志预览.bat` 上，或在命令行传入日志路径：

```bat
启动运行日志预览.bat D:\logs\run20261206.log

:: 多个日志可一起传入
启动运行日志预览.bat D:\logs\run20261205.log D:\logs\run20261206.log
```

PowerShell 中运行时需要加 `.\`：

```powershell
.\启动运行日志预览.bat "D:\现场日志\run20261206.log"
```

### 3.3 日志文件路径说明

- **不传路径**：默认读取仓库 `rtklog` 目录下日期最新的 7 天内 `run*.log`。
- **绝对路径（推荐）**：日志可以放在任意目录，例如 U 盘、下载目录或 `D:\logs\`；脚本只读取该文件，不要求日志位于仓库内。
- **相对路径**：脚本启动时会先切换到仓库根目录，因此相对路径按仓库根目录解析。例如
  `rtklog\run20261205.log` 等价于 `<仓库>\rtklog\run20261205.log`。
- **拖拽启动**：把文件拖到 bat 上时，Windows 会自动传入绝对路径；路径含空格或中文也能处理。
- **含空格的路径**：命令行传入时必须加引号，例如
  `.\启动运行日志预览.bat "D:\现场日志\run 20261206.log"`。
- **多个日志**：多个路径之间用空格分隔，页面会把它们叠加显示，并按日期和路线生成筛选。
- **路径不存在**：脚本会提示生成失败并暂停窗口；先检查文件名、盘符和引号是否完整。

### 3.4 手机 / 其他设备访问

脚本启动后会把监听地址设为 `0.0.0.0`，因此其他设备可以直接访问。窗口里会打印三个地址：

| 场景 | 地址形式 |
|------|----------|
| 本机 | `http://localhost:8767/tools/nav_preview/nav_track.html` |
| 同一 WiFi | `http://<本机局域网IP>:8767/tools/nav_preview/nav_track.html` |
| Tailscale | `http://<Tailscale IP>:8767/tools/nav_preview/nav_track.html` |

**同一 WiFi 打不开时的排查：**

1. Windows 网络配置文件必须是**专用网络**（设置 → 网络和 Internet → WLAN → 当前网络 → 网络配置文件 → 专用）。公用网络会拦截入站连接。
2. 仍不通时，用**管理员 PowerShell** 放行端口：

   ```powershell
   New-NetFirewallRule -DisplayName "Nav Preview 8767" -Direction Inbound -Protocol TCP -LocalPort 8767 -Action Allow -Profile Any
   ```

3. 确认手机和电脑在同一网段（部分路由器开启了 AP 隔离，会阻止设备互访）。

**Tailscale 访问**（跨网络、无需公网 IP）：手机安装 Tailscale 并登录同一账号，直接用脚本打印的 `100.x.x.x` 地址访问。

### 3.5 手动生成

不经过脚本时，在仓库根目录执行：

```powershell
python tools\plot_nav_log.py `
  --log D:\logs\run20261206.log `
  --output tools\nav_preview\nav_track.html
```

然后启动本地服务：

```powershell
python -m http.server 8767 --bind 0.0.0.0 --directory .
```

浏览器打开 `http://localhost:8767/tools/nav_preview/nav_track.html`。

> 页面引用的 Leaflet 已本地化，生成时会按输出文件位置自动计算相对路径（如 `vendor/leaflet/leaflet.js`），因此**直接双击 HTML 也能正常显示**，不再需要联网从 `unpkg.com` 加载。

常用参数：

| 参数 | 说明 |
|------|------|
| `--log` | 一个或多个运行日志；不传时读取 `rtklog/run*.log` 中日期最新 7 天 |
| `--from` / `--to` | 只保留指定时间段，支持 epoch 或 `"2026-12-06 09:00:00"` |
| `--output` | 输出 HTML，默认 `tools/nav_preview/nav_track.html` |
| `--fence` / `--route` | 单路线时覆盖日志自动识别的围栏/路线文件（一般不需要） |

### 3.6 Linux / macOS

```bash
bash tools/serve_nav_preview.sh                        # 用 rtklog 下最近 7 天
bash tools/serve_nav_preview.sh rtklog/run20261207.log # 指定日志
PORT=9000 bash tools/serve_nav_preview.sh              # 换端口
```

---

## 4. 在线部署（GitHub Pages）

### 4.1 访问地址

```
https://j123123-oss.github.io/robot_cleaning/
```

| 路径 | 内容 |
|------|------|
| `/` 或 `/nav_track.html` | 主预览页（每次推送自动重新生成） |
| `/rtklog/run20261205_track.html` | 历史单次轨迹页 |
| `/vendor/leaflet/leaflet.js` | 本地 Leaflet 资源 |

任何设备用浏览器直接打开即可，**无需安装软件、无需电脑开机**。

### 4.2 自动部署流程

```mermaid
flowchart LR
    A["本地生成或改代码"] --> B["git commit"]
    B --> C["git push origin AIMotor"]
    C --> D["GitHub Actions 触发"]
    D --> E["build: 用 rtklog 重新生成页面"]
    E --> F["deploy: 发布到 Pages"]
    F --> G["CDN 生效 1-2 分钟"]
    G --> H["其他设备访问"]
```

工作流文件：[`.github/workflows/pages.yml`](../.github/workflows/pages.yml)

触发条件（`on.push`）：

- 分支：**仅 `AIMotor`**
- 路径：`tools/plot_nav_log.py`、`tools/nav_preview/**`、`rtklog/**`、工作流自身
- 也支持手动触发（`workflow_dispatch`）

`build` 阶段实际做的事：

1. `actions/checkout@v5` 拉取代码
2. `actions/setup-python@v6` 装 Python 3.12
3. 运行 `python tools/plot_nav_log.py --output tools/nav_preview/nav_track.html`
4. 组装站点目录：页面复制为 `index.html` 与 `nav_track.html`，`vendor/leaflet` 放到站点根目录；`rtklog/*_track.html` 里的 CDN 引用改写为本地 `../vendor/leaflet/`
5. 写入 `.nojekyll`（避免下划线目录被 Jekyll 忽略）
6. `actions/upload-pages-artifact@v5` + `actions/deploy-pages@v5` 发布

### 4.3 更新页面内容

**新增日志后更新线上页面：**

```powershell
# 1. 把新日志放到 rtklog/
Copy-Item D:\logs\run20261208.log rtklog\

# 2. 提交并推送
git add rtklog/run20261208.log
git commit -m "chore(rtklog): add run20261208 log"
git push origin AIMotor

# 3. 等 1-2 分钟，Actions 自动重新生成并部署
```

> **注意**：`.gitignore` 原本用 `*.log` 忽略所有日志，现已为 `rtklog/` 加了例外（`!rtklog/`、`!rtklog/**`），但其他目录（`tmp/`、`outputs/`、`logs/`）的 `*.log` 仍被忽略。

**只改了页面样式或生成逻辑：**

```powershell
git add tools/plot_nav_log.py
git commit -m "feat(nav-preview): ..."
git push origin AIMotor
```

### 4.4 首次启用 Pages（仅需一次）

若换仓库或重新配置，需要：

1. 打开 `Settings → Pages`
2. **Source** 选 **`GitHub Actions`**（不是 “Deploy from a branch”）
3. 打开 `Settings → Environments → github-pages`
4. **Deployment branches and tags** 改为 `All branches`（或添加 `AIMotor` 规则）
   —— 否则会报 `Branch "AIMotor" is not allowed to deploy to github-pages`
5. 到 `Actions` 页面手动 Run workflow 一次

### 4.5 缓存

GitHub Pages 走 CDN，更新后约 **10 分钟**内可能仍返回旧内容：

- 浏览器强制刷新：`Ctrl+Shift+R`
- 或访问时加查询参数：`?v=2`

### 4.6 数据公开性

> **仓库是公开的**，`rtklog` 里的日志、坐标、路线信息所有人可见。

如果日志涉及客户现场敏感数据，需要改用私有方案：

| 方案 | 私有仓库免费 | 说明 |
|------|--------------|------|
| **Cloudflare Pages** | 是 | 连 Git 仓库，私有仓库也可免费部署，国内速度尚可 |
| **Netlify** | 是 | 私有仓库支持，免费额度足够 |
| **Vercel** | 是 | 私有仓库支持，前端项目友好 |

切换步骤基本一致：把 `.github/workflows/pages.yml` 换成对应平台的配置文件（如 Cloudflare 的 `wrangler.toml`），或直接在平台网页上连仓库并指定构建命令：

```
构建命令：python tools/plot_nav_log.py --output tools/nav_preview/nav_track.html
输出目录：tools/nav_preview
```

---

## 5. 页面功能

- **筛选**：按日期、路线勾选，支持全选/清空，轨迹和故障标记同步显隐
- **数据概览**：当前筛选下的时间范围、样本数、PAUSE 次数、路线点数和围栏数量
- **图例**：完整轨迹为深色实线（含心跳采样），期望轨迹为彩色虚线，PAUSE 为编号标记，桥架走廊和转向垫单独标注
- **PAUSE 记录**：支持关键词搜索和按原因筛选，点击列表项可定位到对应位置并打开详情
- **故障点**：红色 `1024` 标记越界故障，`×` 标记允许区域外样本
- **定位到完整轨迹**：一键缩放到当前筛选的轨迹范围
- **手机访问**：宽度 ≤`760px` 时地图全屏、侧栏默认收起，点右上角 `☰` 展开；地图最大缩放 12 级

## 6. 日志与文件识别

- 定位样本来自 `[状态快照]`、`[底盘心跳]` 和 `[导航心跳]` 中的 `pos=lon,lat`
- 路线标识来自状态快照的 `route=`、路径切换指令、“已发布当前路径ID”和“成功加载路径文件”
- 路线和围栏优先使用日志中的实际路径；设备路径不存在时回退到
  `src/rtk_nav/rtk_nav/cleaning_path/{route_id}.txt` 和 `.fence.json`
- 仓库中没有对应文件的路线仍保留轨迹和筛选项，只是不显示路线航点和围栏

## 7. 常见问题

### 本地预览

- **页面一直显示“加载中”**：确认通过 `http://localhost:8767/...` 访问，而不是 `file://`；若确认已本地化 Leaflet，检查 `tools/nav_preview/vendor/leaflet/` 是否存在。
- **手机同一 WiFi 打不开**：见 3.4 节，先确认是**专用网络**，再检查防火墙规则。
- **提示日志不存在**：路径含空格时加引号；拖拽启动可避免手工输入路径。
- **没有生成轨迹**：日志中没有可解析的定位样本，检查是否包含状态快照或心跳行。
- **路线/围栏缺失**：日志中的路线 ID 在 `cleaning_path` 没有对应文件；轨迹和故障点仍会显示。
- **端口被占用**：关闭旧的“运行日志预览服务 - 8767”窗口，或修改脚本顶部的 `PORT` 变量。
- **想只在本机访问**：把脚本顶部的 `BIND` 从 `0.0.0.0` 改成 `127.0.0.1`。

### 在线部署

- **Actions 报 `Branch "AIMotor" is not allowed to deploy to github-pages`**：见 4.4 节第 4 步，放行分支。
- **页面 404**：确认 `Settings → Pages` 的 Source 已设为 `GitHub Actions`，并确认 Actions 里 `deploy` 任务成功。
- **推送后页面没变**：CDN 缓存，等 10 分钟或强制刷新；也可去 Actions 确认 workflow 是否真的触发了（只认 `AIMotor` 分支和指定路径）。
- **页面能打开但地图空白**：打开浏览器控制台看是否有 `leaflet.js` 404。若 404，检查站点里是否存在 `/vendor/leaflet/leaflet.js`。
- **历史轨迹页样式丢失**：`rtklog/*_track.html` 在部署时会被改写 CDN 引用为 `../vendor/leaflet/`，若手工添加了新轨迹页，需要保证站点根目录有 `vendor/leaflet/`。
