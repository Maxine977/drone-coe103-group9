# 飞控版本管理

每个飞控小版本单独创建一次 Git 提交，提交标题写明完整版本号。将本版源码、相关测试和文档一并提交，记录构建与验证结果。切换到下一版本前，核对提交中的 `FirmwareVersion` 与版本号一致。

每轮交付飞控版本时，先同步 Keil 工程并用 `build/keil/Drone.uvprojx` 的 Drone 目标重建 `Objects/Drone/Drone.axf`。构建通过后，若 ST-Link 已连接，默认只下载飞控并核对 Verify 结果。用户当轮明确要求跳过下载时只构建。记录构建和下载状态。
