# 单臂 Piper + G1-WS 绿幕采集工程

**当前场景已加入双臂同款 9mm 底板与桌边固定器。** 请先看 [底座更新与本版验证范围](validation/mount_v1/README.md)。下文加底板前的完整四路验证属于历史版本，新版已完成 CPU 物理验证，尚未重新完成四路采集。

首次使用请阅读 [完整中文使用指南](使用指南.md)，包含 Slurm 四卡采集、独立 CPU 触觉、进度查看与恢复流程。

本目录合并了单臂最终外观和已跑过历史 50 点的采集修复。使用标准 Piper 六轴、双指 G1-WS、银灰/黑色 L515、修正后的相机孔位和避让支架、白桌、绿色背景。这里没有双臂实验台。

支持 Linux x86_64、Isaac Sim 4.5.0 独立安装版及其 Python 3.10。场景打开与 RGB/光学深度采集使用 Isaac 自带依赖。FEM 另使用已有的 Xense Sim 4.5 SDK、G1-WS 资源和兼容 Python 环境。硬件 xensesdk 不提供 FemSensor。本机已用版本为 isaac_xensesim_dist_v1.1.0。

## 打开场景与采集

在本目录运行，安装目录可任意更改。

```bash
export ISAAC_ROOT=/你的路径/isaacsim45
python3 scripts/piper.py check
python3 scripts/piper.py view
python3 scripts/piper.py capture --cell 27 --output "$PWD/outputs/test"
```

也可以在 Isaac Sim 4.5 的 File / Open 中打开 `generated/piper_g1ws_scene.usda`。场景的机器人和物体网格已内嵌，贴图为相对路径，复制整个目录即可。采集需要上面的 capture 命令，GUI 中播放场景不会自动生成数据。

50 点沿用 `config/cells50_rectangle_v1.json`，在 X/Y 各 ±5cm 的正方形内采样，重试不重抽。

```bash
python3 scripts/piper.py batch --output /你的数据盘/greenscreen50
# 仅指定几个点
python3 scripts/piper.py batch --cells 27 0 1 --output /你的数据盘/test3
# SSH 断开后继续运行，并写实时日志
nohup python3 -u scripts/piper.py batch --output /你的数据盘/greenscreen50 > batch.log 2>&1 < /dev/null &
tail -f batch.log
```

每个 cell 写独立目录，已有完整回执会逐文件核对后跳过。失败或部分目录保留并停止，不会静默覆盖。排查后用新输出目录重试相同 cell。批次有目录级互斥锁，两个采集任务不要使用同一 GPU 同时启动。

## 使用已有 Xense Sim

`XENSE_ROOT` 指向含 `pip_prebundle` 子目录的 `xense-sim4.5` 目录。`TACTILE_PYTHON` 指向已能使用该 SDK 的 Python 3.10。SDK 通过 PYTHONPATH 加载，不需要复制进 Git 仓库。

```bash
export XENSE_ROOT=/你的路径/xense-sim4.5
export TACTILE_PYTHON=/你的路径/触觉环境/bin/python
python3 scripts/piper.py check
python3 scripts/piper.py fem --episode "$PWD/outputs/test/cell27/episode"
```

依赖基准为 NumPy 1.26.4、SciPy 1.14.1、Pillow 11.2.1、PySide6 6.8.1.1，以及 SDK 随附的 glfw、PyOpenGL、cypack 等。系统需要 OSMesa/libglapi，GLFW 需支持 null platform。复用已调通环境时不用重新安装。若图形库不在系统搜索路径，可以设置 `OSMESA_LIBRARY_DIR=/包含libOSMesa.so.8和libglapi.so.0的目录`。不覆盖 Isaac 自带依赖。

已有 SDK 的实际资源和 Python ABI 仍由 check 检查。`evidence/tactile_requirements.txt` 是旧环境记录，部分包与采集无关，不作为自动安装清单。SDK 获取入口为 https://www.xenserobotics.com/about/371 ，厂商许可禁止未经许可再分发，因此本库不包含其二进制。

FEM 使用左右两个持久实例，按帧逐侧处理，每侧每观测保持 10 次 step(nstep=3)+update。完整输出包括 RGB、marker、force，接触与释放检查后生成并逐文件回读 tar.gz。四路预览可在触觉完成后用 `preview_episode.py --episode ...` 生成，需要 PATH 中有 FFmpeg。

## 数据契约

每条 26.5 秒，物理 240Hz、观测 30Hz，6361 状态点、6360 条实际命令、796 帧含 t0。关节为 6 臂加 2 指。保留真实状态、请求 TCP、命令 FK、实际相机/物体变换、物理步回调及 float32 dt 时钟验证。

抓取 TCP 高度 41.5mm，闭合目标间距 10.4mm，刚度 9000N/m，每指驱动上限 10N。t12 根据真实抓持关系修正 TCP，12–15 秒平滑融合，23.5–25.5 秒撤离逐步释放抓持姿态修正。

完成插入、开爪、撤离即按任务检查记成功。滑动、额外壳架余量等诊断单独保存。缺帧、时钟错误、数据损坏不会被改成成功。capture 完成时仍为 captured_pending_fem。触觉仍带 experimental_virtual_gel、uncalibrated，production_accepted=False，不能把仿真资格当真实硬件标定。

## 发布与验证范围

`release_manifest.json` 固定代码、配置、网格和运行证据哈希。CLI 启动先校验。自己改动源码或场景后需运行 `python3 scripts/freeze.py` 生成新的清单，并重新验证。

最新单臂场景来自 piper_greenscreen_l515_materials_v1。相机安装位置与 180 度孔位调转、局部 CAD 避让均保留。腕部相机光心是工程估计，尚未实机标定。源场景的整体碰撞扫掠未完整认证。旧 50 条是房间背景数据，不能视为本绿幕版本已生成的 50 条。

实际运行记录见 `validation/`。cell27 已在 Isaac Sim 4.5.0 完成完整物理及 RGB/光学深度采集，6360 命令、796 帧、任务与采集检查通过。左右 FemSensor 已完成独立合成输入接触/释放探测，此项只验证 SDK。完整新场景 FEM 回放的状态以 validation 中新增的结果为准。验证机器以外的驱动、系统库和 SDK 版本仍需通过 check 和一条完整采集测试。本项目不承诺任意装有 Isaac 的电脑都无需配置即可运行。

![新场景的全局观测，转运结束](validation/global_t15.png)

![修正安装后的腕部观测](validation/wrist_t15.png)

## 四卡采集与后续 CPU 触觉

只需先设置 ISAAC_ROOT、XENSE_ROOT、TACTILE_PYTHON，路径写法见上文。两个阶段分别启动。四卡需均支持 Isaac RTX，编号按 nvidia-smi 的物理编号。本机仅一张 4090，四卡同时运行尚未实测。50 点固定分成 13/13/12/12 条，每卡一个串行 worker，物理继续用 CPU。请为四个进程预留足够 CPU、内存、显存和约 100GB 数据空间。

```bash
# 第一阶段，仅 GPU 场景渲染、物理状态、RGB 和左右光学深度
nohup python3 -u scripts/batch.py capture --gpus 0 1 2 3 --output /你的数据盘/green50 > capture.log 2>&1 < /dev/null &
# 查看各卡进度
python3 scripts/batch.py status --output /你的数据盘/green50
# 第二阶段，采集完成后另行启动 CPU FEM，4 个独立 episode 并行
nohup python3 -u scripts/batch.py fem --workers 4 --output /你的数据盘/green50 > fem.log 2>&1 < /dev/null &
```

第一阶段绝不自动调用 FEM。每卡日志为 gpu0.log 至 gpu3.log。第二阶段日志在各 cell/fem.log。每条仍为左右两个持久传感器，保持完整 796 帧和计算参数。四路归档回执写 fem_receipt.json。断点恢复仅跳过哈希核对通过的完整结果，部分失败结果保留供排查。四卡编号不会改变固定采样清单。

本次实测 cell27 和 cell00 完整采集成功。cell27 左右 FEM 全 796 帧、接触、释放、四路检查及 6415 文件归档回读通过，见 validation/four_stream_review.json。归档验证不代表物理触觉已标定。四卡调度已检查 50 个 cell 无重复遗漏，尚未四卡硬件实测。

## Slurm 集群

使用 [Slurm 提交说明](slurm/README.md)，包含四个单卡数组采集任务和独立 CPU FEM 作业。集群 partition/account 与路径由目标环境指定。

48GB显存机器的可选生产画质设置见 [高画质采集](高画质采集.md)。配置为候选，尚未在48GB GPU实测。
