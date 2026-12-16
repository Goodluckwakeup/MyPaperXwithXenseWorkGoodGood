# 新发布版验证

本目录为 2026-12-16 本机实测摘要。capture_runtime.json、capture_review.json、clock.json 和 physics_steps.json 来自新绿幕场景 cell27 的完整 26.5 秒采集。所有图像均由实际 USD 通过 Isaac Sim RTX 渲染。

历史说明 CAMERA_WARMUP_TIMING、IK_WITHDRAWAL_RECOVERY、USER_SUCCESS_POLICY 记录修复来源，其中的服务器路径仅用于追溯。SDK 合成接触探测位于 ../evidence/fem_probe，不能当成完整场景触觉验收。

完整新场景触觉与第二采样点验证完成后另附对应 JSON。未测试 Windows，也未在另一台机器验证 GPU 驱动与系统库组合。
