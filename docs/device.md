# 设备运行环境与数据边界

[项目首页](../README.md)　/　[电路与外壳](hardware.md)　/　[桌面工作台](setup.md)

## 采集端

本项目使用松果 CAM 和直插机头转接板，手柄提供五向键、测量键、唤醒键及独立电源通路。激光接机头 J103，应用按样机的 UART2 线路设计。旧样机的串口接法可能不同。未接外设时先看离线样例或在电脑上跑测试。

| 层次 | 仓库位置 | 作用 |
| --- | --- | --- |
| 采集应用 | [device](../Survey/device/) | 现场状态、按键、触控、语音、录像与质量提示 |
| 设备依赖 | [board](../native/board/) | 激光数据格式和驱动、IMU FIFO 采集、VIO 后端 |
| 定位 | [OpenVINS 源码选集](../native/openvins/open_vins_src/) | 三个模块的源文件及原许可。裁剪和适配仅供本项目构建 |
| 标定 | [工具](../native/calib/) 与 [样机参数](../p70_calibration.json) | 相机内参、畸变、相机与 IMU 关系、激光原点与方向 |
| 数据流转 | [接收](../Survey/desk/paired.py) · [导入](../Survey/desk/transfer.py) | 核验主机、标定、录像状态与文件摘要 |

### 应用与系统的边界

```powershell
Set-Location Survey
python -B pack.py
```

将生成 `release/PineaSurvey_CAM.zip`。压缩包内是 `pinea_survey` 目录和文件清单。它是应用层快照，不能直接作为整机刷机文件。没有系统写入脚本。不要在未核对硬件、标定和运行环境时覆盖在用应用。

样机预先具备厂商系统、MaixPy 相机和触控运行环境、中文字体、NumPy、系统证书库以及问答功能需要的 `websockets.asyncio.client`。入口信息见 [app.yaml](../Survey/device/app.yaml)，运行时约定如下。

```text
/maixapp/apps/pinea_survey/              应用入口、图标与脚本资源
/maixapp/share/font/SourceHanSansCN-Regular.otf
/root/vio_capture/
  l1_laser.py                            激光与记录格式
  imu_fifo_reader                        本机 ARM64 可执行文件
  board_calib.json                       与实际装配一致的标定
  local_vio/pinecam_vio_node             本机 ARM64 可执行文件
  local_vio/estimator_config_board.yaml
  data/rec_YYYYMMDD_HHMMSS/              每段采集的本机文件
```

应用还会搜索 `/root/vio_capture/pinea_survey`。迁移时避免同名旧脚本抢先加载。相机 IMU 标定配置见应用目录中的两个 kalibr YAML，具体加载路径以部署脚本与 VIO 配置为准。板端 MAP 凭据依赖设备本地的 `/root/vio_capture/map_api_key.txt`，该文件未分发。联网、麦克风或音频运行环境不完整时，先走本地采集和按键路径。

### 从源码检查原生依赖

[IMU 读取器](../native/board/imu_fifo_reader.cpp) 使用设备适配的 C++17 编译器和 Linux I²C 头文件。定位进程的 [构建脚本](../native/board/local_vio/build_with_zig.py) 从 `PATH` 查找 Zig。需另备与目标机匹配的 ARM64 sysroot、OpenCV、Eigen 和对应系统库。把 `PINEA_TOOLCHAIN` 指向工具链目录，脚本查找其下的 `pinecam_sysroot/root/usr/include/eigen3`。不要使用来历不明的系统镜像。编译器和设备库不随此包附送。

源码包校验了 36 个定位编译输入的存在性。本次分发没有重新交叉编译，也没有在空白系统上一键部署验证。既有真机的录制数据用于验证现场行为。

## 三种工作状态

1. **本机记录**。相机、IMU、激光记录和本地提示不需要手机或电脑实时中转。激光未接或未启用时，不能仅凭图像给出可信的绝对尺度。
2. **面壁视觉巡检**。开启后根据状态选帧送 MiniCPM-V，返回可见性、反光、遮挡等判断。设备选择适合当前阶段的提示音，过期或冲突的判断不应直接触发动作。
3. **按需问答**。在取景页开启 AI，长按五向中键约一秒松开，看到「请说话」再提问。问答入口使用 MiniCPM-o，静音可降级为看图处理。用户主动发起的语音和画面可能发送到面壁。不要把预制提示音、静音测试或合成语音回放标作现场真人问答。

走廊无固定无线网络时，先完成上一段并确认停止采集。手机开启个人热点，在松果 CAM 系统设置里连接，返回应用检查网络。热点仍需要移动网络才能访问云服务。信号不足时关闭联网功能，完整保留本地数据，回到办公室连回同一局域网再导入。不要在录制中切网或假设离线时存在云端判断。

## 试装注意

应用测试默认不驱动真实硬件。实物调试请先断电检查接线和按钮回弹，保持激光断开测试手柄。避免对准人眼、人员和强反射表面。不要把视觉识别当成光路安全联锁。手柄供电、补电与温度保护需要各自验收。

更多硬件接口说明见 [PineaCam 开发手册](https://github.com/TheNight-Watch/pineacam-docs)，模型接口见 [面壁 MAP](https://platform.modelbest.cn/console/docs)。本项目为独立创作，接口服务是否可用取决于自己的设备与账号。

