# Slurm 两阶段提交

采集采用 4 个数组任务，每任务申请 1 GPU、8 CPU、32GB、12h，总计最多 4 GPU 同时运行，可由调度器分布到不同节点。cell 按编号模 4 分配，输出 gpu0..gpu3 是逻辑分片号。机器必须支持 RTX 渲染。CPU FEM 后续单独申请 16 CPU、64GB、24h，不请求 GPU。资源值为初始建议，可用 sbatch 参数覆盖。

进入共享存储上的 single_arm_isaac45 目录，先配置真实路径。

```bash
export PROJECT_ROOT="$PWD"
export ISAAC_ROOT=/实际路径/isaacsim45
export OUTPUT_ROOT=/共享数据盘/greenscreen50
export XENSE_ROOT=/实际路径/xense-sim4.5
export TACTILE_PYTHON=/实际路径/触觉环境/bin/python
mkdir -p logs
# 改成集群真实分区，若需要账户可加 --account=账户
sbatch --partition=GPU分区 slurm/capture.sbatch
# 待采集完成后手动提交 CPU 阶段
sbatch --partition=CPU分区 slurm/fem.sbatch
# 状态查询
python3 scripts/batch.py status --output "$OUTPUT_ROOT"
```

从本目录提交，Slurm 在作业启动前打开 logs 中的日志。节点名、partition、account 和 Modules 按目标集群配置，脚本未写死旧节点。工程、数据和依赖需在任务所在节点可访问。四卡无需在同一节点。Slurm 任务不受提交端 SSH 断开影响。

如果希望 CPU 阶段在所有采集成功后自动排队，可以单独提交带依赖的作业。

```bash
capture_job=$(sbatch --parsable --partition=GPU分区 slurm/capture.sbatch)
sbatch --dependency="afterok:${capture_job%%;*}" --partition=CPU分区 slurm/fem.sbatch
```

CUDA_VISIBLE_DEVICES 并不能单独保证 Vulkan/RTX 设备隔离。脚本在启动 Kit 前实际枚举 Vulkan 设备，要求任务仅能看到其分配的单张 NVIDIA GPU，然后使用局部索引 0。若仍可见多张卡，会明确报设备隔离问题，需要管理员配置 GPU device cgroup 或集群容器隔离。不会自行使用未分配的卡，也不改写调度器的 CUDA mask。此入口尚未在真实 Slurm 集群实测。

FEM 已完成的归档可核验后跳过。采集或 FEM 的部分失败目录不自动覆盖，需要排查并在新输出位置重跑对应点。CPU 阶段只处理已捕获数据，GPU 采集不会自动触发触觉计算。
