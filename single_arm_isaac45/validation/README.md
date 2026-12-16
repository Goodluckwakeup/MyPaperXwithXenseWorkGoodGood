# 新发布版验证

本目录为 2026-12-16 本机实测摘要。capture_runtime.json、capture_review.json、clock.json 和 physics_steps.json 来自新绿幕场景 cell27 的完整 26.5 秒采集。所有图像均由实际 USD 通过 Isaac Sim RTX 渲染。

历史说明 CAMERA_WARMUP_TIMING、IK_WITHDRAWAL_RECOVERY、USER_SUCCESS_POLICY 记录修复来源，其中的服务器路径仅用于追溯。SDK 合成接触探测位于 ../evidence/fem_probe，不能当成完整场景触觉验收。

完整新场景触觉与第二采样点验证完成后另附对应 JSON。未测试 Windows，也未在另一台机器验证 GPU 驱动与系统库组合。

完整 FEM 已通过，见 fem_result.json、four_stream_review.json。第二点见 cell00_runtime.json 和 cell00_capture_review.json。四卡调度未有四卡实测记录。

当前带底板版本请看 [mount_v1](mount_v1/README.md)。本目录原四路结果对应此前无底板版本。
