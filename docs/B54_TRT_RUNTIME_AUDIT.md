# B54 实时 TensorRT 验收

生产路径只使用 `nvwa_br_tensorrt` 的 C++ Engine，不启动旧 ORT / cv::dnn 节点，也没有 CPU fallback。原 A/TR 工具保留，不修改其它分支。

```bash
bash scripts/b54_all_vision.sh build
bash scripts/b54_all_vision.sh
# 另一个终端，在同一个仓库：
bash scripts/b54_all_vision.sh verify
# 普通 RGB 相机模式：
bash scripts/b54_all_vision.sh verify-rgb
```

启动阶段校验本地 workspace、engine 格式和实际 TRT 冒烟推理；ROS graph 检查只针对配置域，已存在的辅助发布者或已知旧节点名称会阻止启动，不会杀进程。每个启动会话独立，合并窗口仅消费本会话 TensorRT 元数据。

运行验收要求辅助话题只有预期的一个发布端点、同一会话，并且每个启用模型的真实 GPU 推理计数递增、engine 路径匹配、GPU stream 耗时有效。输出预处理、TRT 调用、GPU stream、锁等待、解码 p50/p95 以及实际计数速率。GPU stream 含拷贝，不等同纯 kernel 耗时。低帧率不等于 CPU fallback，需结合速率和降载状态判断。

Box 独立窗口；Stone/Logo/AprilTag 共用一个画布、一次 imshow。显示调用耗时含 waitKey，不等于显示器实际呈现延迟。仍保留现有每模型锁路径，不改系统、依赖、模型权重和 PnP/球面回退算法。

无 ROS/GPU 的纯 Python 检查：`python3 scripts/test_b54_verify_runtime.py`。实际 ROS/GPU 联合验收必须在部署电脑上执行。
