# Scout + Mid‑360 实验部署

本分支提供 Mid‑360 消息适配、原版 FAST‑LIO2 启动配置、共享观测器与资源采样。部署与评分流程见 [真机操作指南](FIELD_GUIDE.md)。

当前部署是 **原版 FAST‑LIO2 定位与进程外观测**。论文研究构建 `d4f2ccd0` 依赖原生检查点、地图写锁和私有重放接口。Mid‑360 上的事务修复和 Jetson Nano 的持续吞吐待验证。当前分支只订阅和适配传感器话题，不接车辆控制。

```bash
git clone --single-branch --branch deploy/scout-mid360-20261206 \
  https://github.com/Evenstar-E/slam_recovery.git scout-field
cd scout-field
```

适配器核对 Driver 2 与旧 CustomMsg 的 MD5，保留源时间、每点时间偏移和其余负载。共享观测器使用设备原始 line 投影成独立几何话题。没有第二套门控实现，也不需要宿主补丁。

共享模块按 2026-12-06 项目工作树快照导出，来源基础提交为
`738cc90e`。工作树含后续观测模块，具体身份以
[`SHARED_SOURCES.sha256`](SHARED_SOURCES.sha256) 为准。可用
`sha256sum -c SHARED_SOURCES.sha256` 校验。

- [原版 FAST‑LIO2 固定提交](https://github.com/hku-mars/FAST_LIO/tree/7cc4175de6f8ba2edf34bab02a42195b141027e9)
- [ROS 1 Mid‑360 驱动说明](https://github.com/Livox-SDK/livox_ros_driver2)
- [Jetson Nano 官方支持矩阵](https://developer.nvidia.com/embedded/faq)
