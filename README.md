# 松果智能量房仪 · Pinea Survey

**离开现场前，先知道哪一处还得补拍。**

[![松果智能量房仪演示片封面。点这里打开影片和硬件下载页](docs/cover.png)](https://github.com/gaorong1317045220/PineaSurvey/releases/tag/showcase-20261230)

[下载完整演示 · 1080p，3 分 45 秒](https://github.com/gaorong1317045220/PineaSurvey/releases/download/showcase-20261230/PineaSurvey.mp4)　/　[手机小文件 · 720p](https://github.com/gaorong1317045220/PineaSurvey/releases/download/showcase-20261230/PineaSurvey-720p.mp4)　/　[作品介绍与实测](docs/project.pdf)　/　[安装与构建](docs/setup.md)

回到电脑前画图，才发现门框的上沿没有拍进去。这时再好的图纸软件，也省不下重跑现场的时间。

我们把松果 CAM、激光测距模块和两块自制电路板装进了单手握持的机身。松果在本地记录画面、惯性和距离。面壁 MiniCPM-V 查看选出的关键帧，在人还站在门口时提示补拍。回到电脑，点开一条提醒，就能回看模型当时看到了什么。

## 跟着镜头走一遍

| 片中时间 | 建议留意的细节 |
| --- | --- |
| 00:00 | 纸箱挡住了墙，量房仪提醒换个角度。 |
| 00:21 | 为什么接激光，为什么还要自己画机头板和手柄板。 |
| 01:05 | 长按五向中键问面壁，检查窗框。片中使用合成提问与真机联网回放。 |
| 01:18 | 穿过玻璃门去第二间房，再到楼外的半开放长廊。 |
| 02:07 | Windows 工作台导入采集记录，回看提示、激光落点与反光判断。 |
| 02:34 | 看室内点云、两房草图和同一扇门的双向实拍。 |
| 02:54 | 独立单件核验。柜体侧宽尺量 400 mm，多视角计算 399.83 mm。此结果仅对应这一个样本。 |
| 03:05 | 另一组工作室实拍。03:12 进入桌面应用，03:19 切换三种家具布局。 |

### 门框漏拍时，提醒从哪里来

![设备在第一间房检查门框上沿。右侧为面壁看到的关键帧和返回结果](docs/media/inspection.jpg)

两房及长廊连续采集 **14,956 帧**，首末帧相隔 498.20 秒，平均 **30.02 帧/秒**，保存 7,740 条激光记录。41 次视觉巡检取得 38 次回执。50 条现场提示里，**18 条由面壁直接触发**，其余来自本地状态、朝向、复查与清单。记录条数不能直接当成测量合格数或识别准确率。

在室内选段中，我们用 953 个视角重建了 35,771 个稀疏点，人工核对了三处门、四组窗。下面这扇玻璃门，来回两次分别从不同方向拍到。草图用于核对房间关系，未作整屋实尺验收。长廊只用于展示采集过程。

![室内两房工作草图与同一扇玻璃门两侧的实拍](docs/media/doors.jpg)

### 桌面应用里怎样从现场走到设计提案

12 月 27 日的两段松果录像记录了工作室的设备区和办公区。面对两侧摆满工具的工作台，我们的问题是，怎样腾出一张能让几个人一起看图的桌子？

![同一工作室设备区和办公区的原始取景](docs/media/studio.jpg)

在 **采集库 → 项目成果 → 设计提案** 打开这个已完成的项目。面壁依据现场照片提出通行、收纳和配色建议。电脑按门窗位置排布家具并渲染，保留三种选择。中央长桌方便共创，双排工位留出中间通道，会客展廊分开洽谈与办公。

![本机应用和本地报告的点击回放，依次选择项目、设计提案和三种布局](docs/media/workspace.gif)

上图由真实 Qt 界面和本地项目报告回放制成。鼠标轨迹按点击坐标绘制，略去等待时间。画面中的效果图是设计示意，未实装。现场照片和三种布置属于同一工作室，独立于前面的长廊采集。

## 下载后离线体验

1. [下载源码和脱敏样例](https://github.com/gaorong1317045220/PineaSurvey/archive/refs/heads/main.zip)，解压后双击 [docs/sample/index.html](docs/sample/index.html)。GitHub 网页只显示 HTML 源码，请从本地用 Edge 或 Chrome 打开。
2. 点「看一套两房图纸」切换布置。点「听现场的七次提醒」核对另一次设备间采集。这个独立样例含 9,065 帧的统计，25 条已播报提示中 7 条由面壁直接触发。
3. 如需复核，使用 Python 3.10 或更高版本，在仓库根目录运行下面两条命令。只读取随附的脱敏摘录，无需连接设备或云服务。

```powershell
python -B tools/check_demo.py
python -B tools/check_field.py
```

[现场统计口径](docs/field-check/README.md)　/　[视频与文字介绍](docs/story.md)　/　[全部发布附件](https://github.com/gaorong1317045220/PineaSurvey/releases/tag/showcase-20261230)

## 自制机身与软件

![手柄板独立供电，机头板负责串口电平转换的实物和电路](docs/media/boards.jpg)

- [板端应用包](https://github.com/gaorong1317045220/PineaSurvey/releases/download/showcase-20261230/PineaSurvey-CAM-app.zip) 配合 [原生采集代码](native/board/) 与 [设备运行说明](docs/device.md) 使用。需要板上已有对应运行环境。样机标定参数仅作开发参考，换设备需重新标定。
- [PCB 与外壳工程](https://github.com/gaorong1317045220/PineaSurvey/releases/download/showcase-20261230/PineaSurvey-Hardware.zip) 包含 EPro、接线和装配说明、STL 与 3MF。请先读 [硬件装配地图](docs/hardware.md) 核对实际版本和接口。
- [Windows 桌面端](Survey/desk/) 和 [重建处理器](Survey/engine/) 提供源代码与 [构建步骤](docs/setup.md)。本次发布不含 Windows 安装包。云端识别需自行配置服务凭据。

## 从电路到图纸

| 现场问题 | 解决办法 | 可检查的实现 |
| --- | --- | --- |
| 拍到墙角，却不知道真实距离 | 对齐相机、IMU 和激光的时间轴，在候选光点里筛出能建立尺度约束的观测 | [时钟处理](Survey/engine/core/trajectory_clock.py)、[几何与尺度](Survey/engine/core/p70_metric.py) |
| 电池模式下，机身 5 V 排针曾实测仅约 4.2 V | 将激光供电和手柄操作集中到手柄板，机头板接串口和电平转换 | [两块板及端子表](docs/hardware.md)、[手柄输入](Survey/device/handle69.py) |
| 一边走一边盯小屏，很难发现窗角缺失 | 板端保持采集和提示队列，MiniCPM-V 在开启巡检时看选出的画面，按需使用 MiniCPM-o 问答 | [视觉巡检](Survey/device/p63_map.py)、[按键问答](Survey/device/omni.py)、[现场状态](Survey/device/main.py) |
| 玻璃反射也会出现红点 | 桌面模型复核落点、反光和遮挡，几何链路决定观测能否采用 | [面壁复核](Survey/engine/assist.py)、[开口复核](Survey/engine/opening_review.py) |
| 几段录像分散，回去还得重抄 | 导入已保存录像，按内容校验，计算空间图纸、现场手记、复核页与布置提案 | [桌面端](Survey/desk/app.py)、[处理入口](Survey/engine/cli.py)、[布局](Survey/engine/arrange.py) |

按键短按触发本机动作，长按中键发起问答。现场提示中的稳定性检查由本机运行，云端负责理解选出的画面或用户主动发起的问题。语音播报可以使用预制音频。AI 不在相机帧循环里逐帧推理，也不直接操控激光或填写尺寸。关闭联网功能后仍可保留现场数据。合成问句已在板端链路验证，真人握持时的麦克风拾音仍需实听。

## 继续开发

- [Windows 工作台、构建和测试](docs/setup.md) 包括本地模式、记录目录和手动导入。
- [设备运行环境与数据边界](docs/device.md) 列出采集进程、原生依赖、标定与授权。
- [实拍速查卡](docs/field.pdf) 供两人配合拍摄。
- [第三方组件与使用说明](NOTICE.md) 标明模型服务、字体和 OpenVINS 的来源。仓库里未提供云服务凭据、私人录音、房间原片、预编译的系统镜像或通用设备标定保证。

这是工程样机的可复核资料。估计尺寸需要现场复尺。激光、锂电充电与结构强度不在软件测试的验证范围内。
