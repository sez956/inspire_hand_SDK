# Inspire Hand SDK Reference Mirror

用于灵巧手接入手册的可追溯资料镜像，主要对应因时 RH56DFTP 四代手，也保留交付包中的其他系列资料。

**本仓库由 sez956 维护，不是因时机器人官方 GitHub 仓库，也不代表厂商认可或最新固件协议。** 资料基线为标识日期 2025-09-12 的 SDK 交付包；日期不是所有软件、固件和文档共享的版本号。整理日期为 2026-11-27。

## 四代手入口

| 内容 | 对应文件或目录 |
| --- | --- |
| Python 四代手示例 | [python/四代手控制程序](python/四代手控制程序) |
| Modbus TCP 示例 | [demo_modbus.py](python/四代手控制程序/demo_modbus.py) |
| 压阻式触觉 | [touch_data.py](python/四代手控制程序/touch_data.py) |
| 电容 TS 触觉 | [touch_data_ts.py](python/四代手控制程序/touch_data_ts.py) |
| RS485 示例 | [demo_485.py](python/四代手控制程序/demo_485.py) |
| CAN 示例 | [demo_can.py](python/四代手控制程序/demo_can.py) |
| C++ 三四代通用示例 | [C++/三、四代手通用控制程序](C++/三、四代手通用控制程序) |
| ROS1 Modbus | [ROS1 四代 Modbus 分支](ROS1/四代手控制程序/inspire_hand_modbus) |
| ROS2 Modbus | [ROS2 四代 Modbus 分支](ROS2/四代手控制程序/inspire_hand_modbus_ros2/src) |
| 厂家手册 | [用户手册/四代手用户手册](用户手册/四代手用户手册) |
| 官方上位机交付文件 | [InspireHand_7_03.exe](上位机/四代手上位机/InspireHand_7_03.exe) |
| 左手模型压缩包 | [urdf_left_with_force_sensor.zip](URDF/RH56DFTP/urdf_left_with_force_sensor.zip) |
| 手册补充工具，非厂商原版 | [手册配套工具](手册配套工具) |
| 历史测量数据公开副本 | [实测记录_20261127](实测记录_20261127) |

## 下载与只读起步

```bash
git clone --branch codex/sdk-links https://github.com/sez956/inspire_hand_SDK.git
cd inspire_hand_SDK
python3 "手册配套工具/hand_linux.py" --help
```

上面的帮助命令不连接硬件。默认网口状态读取和动作许可条件见 [工具说明](手册配套工具/工具说明.txt)。厂家示例主函数可能直接发送整手动作，首次接入不要直接运行。RS485、CAN、TCP 与不同代手不能混用地址、量程或初始化步骤。

## Linux 最小接入 2026-11-30

[Linux 使用说明](手册配套工具/Linux使用说明.txt)提供 Ubuntu / Debian 安装、网卡配置、串口权限、只读状态、单指动作和触觉读取步骤。入口为 [hand_linux.py](手册配套工具/hand_linux.py)，同时支持 TCP 与 USB-RS485，串口使用 [pyserial 3.5](手册配套工具/requirements-linux.txt)，不依赖 Windows DLL。

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r "手册配套工具/requirements-linux.txt"
# 默认只读，不触发动作
python3 "手册配套工具/hand_linux.py" --transport tcp --ip 192.168.11.210
# 将端口替换为实际路径，不能沿用 Windows COM18
python3 "手册配套工具/hand_linux.py" --transport rs485 --device /dev/ttyUSB0 --id 1
```

动作测试必须显式同时指定 `--move --confirm-safe`，先完成供电、固定、周边空闲和外部断电检查。程序不自动回程、不恢复参数，不是安全认证急停程序。Linux 离线测试覆盖模拟 TCP 和真实 pyserial 的 POSIX 虚拟串口；没有进行 Linux 实机动作或性能测试，历史 Windows 测量数据不变。

```bash
python3 -B -m unittest discover -s "手册配套工具" -p 'test_*.py' -v
```

## 本次公开范围

上传内容为原厂 SDK 源码、模型、用户资料、上位机交付程序、手册补充工具，以及历史测量数据的公开副本。编译缓存、个人序列号记录、网卡原有配置、原始桌面截图、当地编辑的手册与备份不上传。

测量公开副本保留 CSV 数值及试验结论，包括失败或中断记录；仅脱敏适配器序列号等识别信息。界面截图只采用已裁剪的上位机窗口，位于 [界面截图](实测记录_20261127/界面截图)。[manifest_sha256.json](实测记录_20261127/manifest_sha256.json) 重新生成并仅校验这个公开副本，不声称与保存在原电脑上的完整档案逐文件相同。详见 [PUBLICATION_MANIFEST.json](PUBLICATION_MANIFEST.json)。

串口工具中的原适配器序列号已改为占位符。使用 COM 路径时显式指定 --transport com --port COMx；若选用按序列号打开的适配器接口，须传入当前适配器的真实序列号，不能沿用脱敏占位符。

本次资料上传与链接整理没有重新连接、控制或测试灵巧手。历史测量只对应当时登记的 RH56DFTP-2L、固件及条件，不是通用性能保证；主机有效响应率也不等于设备新样本率。

## 资料来源与权利说明

厂家官网：[因时机器人](https://www.inspire-robots.com/)，[官方资料下载](https://www.inspire-robots.com/support/download/dexterous%20hands/)。

原厂文件和第三方依赖的版权、商标及已有许可仍归各自权利人。上传或可下载不代表本仓库能够重新授予所有文件的开源或商业使用许可；应以各文件及原厂条款为准。本仓库没有为整个交付包擅自添加统一开源许可证。
