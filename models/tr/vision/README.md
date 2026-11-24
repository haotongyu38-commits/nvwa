# Intel TR ONLY — OpenVINO
Export your TR visual-assist DETECT checkpoint as OpenVINO IR, not BR's 8-keypoint Pose engine.
Use model.xml + model.bin from Ultralytics <checkpoint>_openvino_model/.
The C++ ROS node supports raw YOLO11 Detect [1,4+nc,N], float32 I/O, static NCHW, nms=False.
Default class count=1, device CPU. Set class_count to the REAL exported class count.
No TR-BR ROS bridge, no physical motion, no MEIC LOGO PnP on TR.
