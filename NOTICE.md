# 项目来源与使用说明

本资料用于松果智能量房仪的技术展示、复核和开发交流。项目作者的代码、硬件、媒体及文档没有在这里另行授予统一的开源许可。发布者可在确认权利范围后为自己的部分选择许可。保留以下组件的独立授权和署名。

- OpenVINS 源码选集位于 `native/openvins/open_vins_src`。包含 ov_core、ov_init 和 ov_msckf 的源码部分，配套适配和构建文件在 `native/board/local_vio`。保留 [上游许可证](native/openvins/open_vins_src/LICENSE) 及文件头。参见 [OpenVINS 项目](https://github.com/rpng/open_vins)。相应组件按其原有 GPL 条款使用。
- Noto Sans SC 可变字体和 [SIL Open Font License](Survey/engine/core/NotoSansSC-OFL.txt) 一并保留，供报告中文字显示。
- Windows 开发环境按 [依赖清单](docs/requirements-windows.txt) 安装。PyQt5、Qt、pycolmap、OpenCV、NumPy、SciPy、Pillow、Matplotlib、ezdxf、PyInstaller 等有各自许可。发布者应根据实际构建产物核对再分发要求。本仓库不附带 Windows 可执行程序或操作系统镜像。
- 松果 CAM、MaixPy、OpenBMB、MiniCPM、面壁 MAP、嘉立创 EDA、拓竹和各元件型号均用于描述适配关系。云端模型通过服务调用，未打包模型权重。电子元件库、制造资料与产品商标由各方分别持有。
- 现场短片使用项目制作者的装机和量房素材，旁白有合成配音。实录、语音回放和概念布置按实际来源区分。离线演示仅保留经整理的样例和回执摘录。请勿把在用设备的凭据、Wi-Fi 信息、用户语音、原始室内录像或未脱敏的工作台报告提交到仓库。

需要报告与自身项目有关的数据误用，请通过仓库维护者提供的私密联系渠道告知文件名和所在位置，请勿在公开问题中再次粘贴敏感信息。

