# Windows 工作台与本地重建

[返回项目首页](../README.md)　/　[板端和标定](device.md)

## 三种入口

| 想做的事 | 从这里开始 |
| --- | --- |
| 评审样例 | 解压后打开 [离线导览](sample/index.html)，无需安装 |
| 已有录像 | 用桌面端导入一整个采集目录或多段有重叠的目录 |
| 自己搭建样机 | 先看 [硬件分工](hardware.md)，再准备 [原生运行环境](device.md) |

### 先跑离线样例

```powershell
python -B tools/check_demo.py
```

这个脚本只读脱敏的统计、判读结果和摘要。它会核对触发记录、验证巡检回执和提示的对应关系，回放部分目标的选择结果。由摘要复算的数值不等同于重新测量房间。

## 本地开发

在源码根目录执行。使用 Windows x64、Python 3.14，在独立虚拟环境里安装依赖。PowerShell 无需更改脚本执行策略。

```powershell
py -3.14 -m venv .venv
$python = (Resolve-Path .\.venv\Scripts\python.exe).Path
& $python -m pip install -r .\docs\requirements-windows.txt
& $python -B .\tools\smoke.py
```

`smoke.py` 在临时目录中隔离工作台设置，并从 `Survey/engine/core` 生成 `staging`。使用现成的 Python 3.14 环境时可直接运行 `python -B tools/smoke.py`。脚本调用本地自检、运行单元测试并生成应用 ZIP。它不会自动部署、访问设备或请求云端模型。仓库中的 Python 依赖按本次开发机记录，不包含板端交叉编译环境。

### 工作台

```powershell
Set-Location .\Survey
& $python -B .\desk\app.py
```

首次使用选「采集库」，将一个采集文件夹拖入，确认帧数和传感器信息。工作台默认写入当前用户的 `Documents\PineaSurvey`。也可在启动前设置环境变量 `PINEA_JOBS` 指向可写的数据盘。请将数据目录设在仓库外。桌面软件本身不启动硬件录像或测距。

· 每段记录要完整保留 `session.pvio`、`cam0.csv`、`imu0.csv`、`laser0.csv` 和同目录采集备注。保留原来的 `rec_YYYYMMDD_HHMMSS` 文件夹名。手机 MP4 只用作花絮，不含同步传感器数据。

· 同一次任务可以处理 1 至 8 段。相邻房间留出共同门框，走廊独立成段，尽量在两边看见同一入口。缺少有效激光时保留相对轮廓或现场手记，不能将它当作已定尺的平面图。分开的片段如果没有足够证据配准，需保留为独立结果。

· 「项目成果」可回看图纸、手记和提示。布置方案中的家具、色彩和视角仅供讨论。渲染需要电脑另装 Blender，未装时先查看网页方案。

### 命令行

当前目录为 `Survey`。路径变量应指向已有采集目录。先以本地模式检查一段数据。

```powershell
& $python -B .\engine\build.py --stage
& $python -B .\engine\cli.py --self-test
& $python -B .\engine\cli.py $recordingFolder
```

脚本不会随仓库提供私人录像。要核对已有结果请使用首页的离线样例。独立项目的工作目录按输入和处理模式生成。`survey.html` 为该次运行的报告入口，可能含现场照片、场地名和私人位置，请只在本机查看。

### 可选联网功能

本仓库副本第一次打开默认关闭自动接收和面壁辅助。连接设备需要在可信局域网预先完成 OpenSSH 密钥配对和主机指纹核验，并将已核对的机身主机名设为环境变量 `PINEA_HOSTNAME`。依赖相同的标定。不能确认设备身份时先用手动导入，禁止跳过主机校验。

桌面端通过 Windows 凭据管理器读取当前用户的普通凭据，目标名为 `RoomMeter/ModelBest/api.modelbest.cn/v1`，详见 [凭据读取模块](../Survey/engine/core/map_store.py)。使用自己的 MAP 账号，切勿把口令放进代码、命令行、截图或项目目录。开启面壁辅助或显式使用 `--assist` 时，选出的图像和任务提示会送至面壁服务。调用可能消耗个人额度。只使用有权处理的素材，关闭功能可先走本地几何流程。

## 编译桌面版

仍在 `Survey` 目录时执行。先构建处理器，再生成含处理器的工作台目录。保留输出内的 `_internal` 和 `PineaEngine` 兄弟目录。

```powershell
& $python -B .\engine\build.py
& $python -B .\desk\build.py rebuilt
& .\release\rebuilt\PineaSurvey\PineaEngine\PineaEngine.exe --self-test
& .\release\rebuilt\PineaSurvey\PineaSurvey.exe --check
```

如 `release\rebuilt` 已存在，使用新输出名并同步更新后两行。编译出的程序未签名。

## 验证范围

本机完成了 Windows 桌面端构建、Qt 离屏启动检查、引擎依赖自检以及 216 项设备侧逻辑测试和 12 项桌面处理测试。设备侧逻辑测试在电脑上执行。Windows 构建、实际机身录制和 ARM 交叉编译是不同的验证范围。源码分发包不含系统固件、私有凭据、原始房间数据、SDK 二进制或完整编译工具链。

