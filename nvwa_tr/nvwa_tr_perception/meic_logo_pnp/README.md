# meic_logo_pnp：9点 logo 推理、ROI 与 PnP 测距

C++17 / OpenCV；支持独立命令行和 ROS 2。训练/导出仍在 YOLO 的 conda 环境中完成，运行时不导入 Python、torch、Ultralytics，也不发送底盘/串口命令。请使用你训练出的 **单类别、9点、每点3通道的 Pose 模型**，不是 detect 模型。

流程：整图 letterbox → ONNX/OpenCV 或 TensorRT engine → bbox + 9点 → 可选 bbox ROI 二次推理 → 点坐标恢复到原图 → 平面 PnP → 距离。bbox只用于裁剪ROI，**绝不用bbox四角代替物理关键点**。

## 物理点与距离含义

用户给定的坐标（厘米）已写入 `src/geometry.cpp::measured_points_m()`，内部只转换一次为米：

| 编号（训练顺序） | X/cm | Y/cm | Z/cm |
|---|---:|---:|---:|
| 1 | -5 | 7 | 0 |
| 2 | 4.8 | 7 | 0 |
| 3 | -8.95 | -1.5 | 0 |
| 4 | 9.3 | -1.2 | 0 |
| 5 | -7.4 | -3.7 | 0 |
| 6 | 7 | -3.6 | 0 |
| 7 | -3.2 | -8.3 | 0 |
| 8 | 3.5 | -8 | 0 |
| 9 | 1.2 | 0.7 | 0 |

物体系原点是你定义的 logo 中心，X向右、Y向上，Z按右手系。相机光学系X向右、Y向下、Z向前。PnP负责两系旋转，不手工翻转Y，也不随画面旋转重新排序点。不是以第9点作为测距中心，第9点实际在 `(1.2,0.7)` cm。

输出 `camera_from_logo`，满足 `X_camera = R * X_logo + t`：

- `distance_m = norm(t)`、`distance_cm = norm(t)*100`：**相机光心到 logo 原点的直线距离**。
- `depth_m = t.z`、`depth_cm = t.z*100`：沿相机光轴的深度。
- `translation_m/cm`：logo原点在相机光学系的位置，不是机器人/base_link距离。转换到机器人系需要另外标定外参。
- `rvec_rad`：Rodrigues旋转向量，不是欧拉角；存在平面倾角二义性时输出null，`tilt_ambiguous=true`。

距离不等于深度。例如 `t=(0.35,-0.10,1.20)m`：直线距离约 `125.399 cm / 1.25399 m`，深度 `120 cm / 1.2 m`。

低置信度点不参与求解。默认至少6个有效点和6个RANSAC内点；先去畸变进行单应RANSAC筛点，再使用任意共面点的IPPE多解，不使用只适用于正方形的IPPE_SQUARE。检查正深度、点集覆盖、重投影RMS（默认≤3px）。失败时 `valid=false`，距离为JSON null，不沿用上一帧、不返回0。正视平面时可能出现倾角二义性；只有两个候选距离相差≤1cm才允许输出距离，并明确标记倾角不可靠。**低重投影误差不能证明错误内参/错误编号/错误物理尺寸是对的。**

## 1. 编译（无需ROS也可以）

需要 CMake≥3.18、C++17、OpenCV≥4.8（含dnn/calib3d/videoio）、yaml-cpp。Ubuntu 22.04默认OpenCV 4.5不够，使用仓库部署说明中的新版OpenCV。

在仓库根目录：

```bash
PKG=src/custom/perception/meic_logo_pnp
cmake -S "$PKG" -B build/logo_pnp -DMEIC_LOGO_PNP_ROS=OFF -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/logo_pnp -j4
ctest --test-dir build/logo_pnp --output-on-failure
```

需要弹出窗口/采集标定照片时，在cmake命令末尾加 `-DMEIC_LOGO_PNP_HIGHGUI=ON`，需要OpenCV highgui与桌面。默认关闭窗口，支持无桌面服务器。离线结果用 `--output` 保存。

## 2. 先标定相机（你目前还没有内参）

`config/camera.yaml` 是待填模板，故意 `calibrated:false`，程序会拒绝它；绝不使用猜测焦距测距。

准备平整棋盘格，例：**10列×7行方格 → 9列×6行内角点**。实际测量每格边长；下例2.5cm必须替换成实测尺寸。锁定与推理一致的焦距/对焦/数字变焦和分辨率，拍20–30张，上下左右覆盖画面，改变倾角和距离，避免模糊、反光、棋盘弯曲、所有照片同一角度。不能拿本包合成logo图标定。

有GUI时用本包采图（空格保存，Q退出；新目录避免覆盖）：

```bash
build/logo_pnp/logo_calibrate --capture calib_photos --camera 0 --width 1280 --height 720 --cols 9 --rows 6
```

或用相机自己的采集工具保存原分辨率照片到同一个文件夹，然后：

```bash
build/logo_pnp/logo_calibrate --images 'calib_photos/*.png' --cols 9 --rows 6 --square-cm 2.5 --output camera_measured.yaml
```

至少12张可用图才解算，RMS>1.5px拒绝写文件；低RMS仍要用未参与标定的照片和已知距离检查。工具不会覆盖已存在的输出文件。生成文件可直接给 `--camera camera_measured.yaml`。

原始图像：用实测K、畸变D。若输入已经去畸变：用去畸变后的新K和显式全零D。鱼眼equidistant不直接支持，须先去畸变成针孔图像。**运行图像分辨率必须与标定一致**；裁剪、更改采集模式、数字变焦后不能直接用旧K。640是网络内部输入尺寸，不是相机标定分辨率，网络补边不会改变PnP用的原图内参。

## 3. 导出 best.pt → ONNX（只在YOLO环境）

```bash
conda activate yolo12
python src/custom/perception/meic_logo_pnp/tools/export_pose.py /你的路径/best.pt --imgsz 640
```

或用 `env/yolo_run.sh python ...` 隔离环境。脚本验证nc=1、kpt_shape=[9,3]，导出固定640、batch=1、FP32 I/O、`nms=False` 的ONNX，默认opset12，检查输入输出。输出在best.pt同目录，名字best.onnx。期望输出 `[1,32,N]`（通常N=8400）或 `[1,N,32]`；32=4框+1类分数+9×3点。此脚本不改已有detect模型导出脚本，不把训练模型放进git。

## 4. 独立运行 ONNX

回到干净的运行环境（退出conda；不要混用ROS/conda库）：

```bash
build/logo_pnp/logo_pnp --model /你的路径/best.onnx --camera camera_measured.yaml --source 0 --roi-refine --output output/logo_pnp
```

`--source` 可为USB相机编号、视频路径、图片路径或VideoCapture支持的流地址。带GUI编译后可加 `--show`，Q/ESC结束。键点置信度阈值用 `--kpt-conf 0.5`，检测阈值用 `--conf 0.25`；小目标点少于6个会拒绝测距。`--imgsz`必须与模型导出尺寸一致。

`--roi-refine` 把框四周各扩15%裁剪并再次推理，模型解码已去掉ROI内部letterbox，再加ROI偏移恢复原图坐标；使用原图K求PnP。通过与原框IoU匹配同一logo，多目标不按全图最高分乱配；ROI解算失败时退回本帧整图点位并记录 `roi_refinement`，不是使用旧帧结果。放大ROI不能恢复原图里没有的细节，而且增加一次推理成本，可先不加此选项做对照。

终端每帧输出JSON，`output/logo_pnp/results.jsonl`保存同样内容；`frame_*.jpg`是全幅框/点/距离/坐标轴效果图，`*_roi_*.jpg`是没有叠加文字的原图ROI裁剪。长视频每帧存图会占磁盘，不需要落盘就省略 `--output`。

```json
{"valid":true,"distance_cm":125.399,"distance_m":1.25399,"depth_cm":120,"depth_m":1.2}
```

实际每个目标还包含 bbox_xyxy_px、roi_xywh_px、9个带id的原图/ROI坐标与置信度、重投影RMS、内点数、相机系平移。上面只摘取距离字段，不是实测结果。没有检测到目标时为 `detections:[]`；消费者不能沿用上一条有效距离。

如果你已经有别的推理程序输出点位，可直接调用头文件中的 `solve_detection`，也可使用离线接口：

```bash
build/logo_pnp/logo_pnp --camera camera_measured.yaml --keypoints your_points.yaml
```

`your_points.yaml`：`bbox_xyxy_px: [x1,y1,x2,y2]`，`keypoints:`按1..9顺序放9行 `[u,v,confidence]`，全部是**原图像素**，不是YOLO归一化label、不是ROI坐标、不是640输入坐标。此模式无需模型，成功退出0，PnP拒绝退出2，输入错误退出1。

## 5. TensorRT engine（目标GPU上生成）

需要系统TensorRT **10** 和CUDA开发环境。C++原始engine，不带Ultralytics自定义metadata文件头；请用下列 `trtexec`，不要直接把带metadata头的Ultralytics engine交给原生反序列化器。

```bash
trtexec --onnx=/你的路径/best.onnx --saveEngine=/你的路径/best.engine --fp16
cmake -S src/custom/perception/meic_logo_pnp -B build/logo_pnp_gpu -DMEIC_LOGO_PNP_ROS=OFF -DMEIC_LOGO_PNP_TENSORRT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/logo_pnp_gpu -j4
build/logo_pnp_gpu/logo_pnp --model /你的路径/best.engine --camera camera_measured.yaml --source 0 --roi-refine
```

TRT安装在非标准位置时设 `TENSORRT_ROOT` / `CUDAToolkit_ROOT`。engine内部可FP16，但I/O保持FP32，不启用NMS插件、不用动态batch；换GPU/TRT版本须重建。`auto`按扩展名选择：onnx用OpenCV CPU，engine用TensorRT GPU；不静默回退。ROS/CLI共用同一解码与PnP。

## 6. ROS 2（可选）

在干净ROS环境编译，不激活conda：

```bash
colcon build --packages-select meic_logo_pnp --cmake-args -DCMAKE_BUILD_TYPE=Release -DMEIC_LOGO_PNP_ROS=ON
source install/setup.bash
ros2 launch meic_logo_pnp logo_pnp.launch.py model_path:=/你的路径/best.onnx image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info roi_refine:=true
```

TensorRT时构建加 `-DMEIC_LOGO_PNP_TENSORRT=ON` 并换engine路径。默认等待 `CameraInfo`，也可 `camera_file:=/绝对路径/camera_measured.yaml`。图像与内参须相同optical frame、同一分辨率；拒绝未折算的裁剪/binning、鱼眼K。输入支持bgr8/rgb8/mono8。标定内参是静态相机参数，不使用深度图，不需要TF；本包只输出相机光学系，不接入伺服/机器人运动。

| 话题 | 内容 |
|---|---|
| `/meic_logo_pnp/results` | std_msgs/String，图像时间戳+所有目标的JSON；失败/无目标不保留上一帧 |
| `/meic_logo_pnp/pose` | PoseStamped，最高置信度目标的相机系米制位姿；仅完整有效且无倾角二义性时发布 |
| `/meic_logo_pnp/roi` | 最高置信度目标ROI图，header保留原图；像素偏移见JSON |
| `/meic_logo_pnp/annotated` | 全幅效果图，仅有订阅者时生成 |

消费方必须用results和时间戳判断当前有效性，不把上次PoseStamped当成当前距离。ROI图不是全幅图，不可直接配原CameraInfo做反投影。

## 测试与当前验证边界

CMake/CTest覆盖实测9点映射、正面Y向上（近π旋转）、cm/m与光轴深度区别、畸变、噪声、外点、低分点、ROI偏移、非正方形画面letterbox、32通道Pose解码、拒绝假标定，以及20张合成棋盘照片→标定工具→恢复已知K。共享几何/解码/PnP的43项原回归测试通过。

可选真实OpenCV DNN前向冒烟（需要Python onnx/numpy，仅生成测试模型）：

```bash
python src/custom/perception/meic_logo_pnp/test/make_onnx_fixture.py /tmp/logo_pnp_fixture
build/logo_pnp/test_logo_pnp /tmp/logo_pnp_fixture/fixture.onnx
```

fixture是固定输出的假网络，只验证张量→解码→ROI→PnP链路，**不是识别精度测试**。没有用户best.pt/真实相机/标定，未测真实距离误差；当前云环境无ROS2、NVIDIA GPU/TensorRT运行库，ROS适配和TensorRT实机运行尚需目标机验证。极小目标、反光、模糊、平面不平整、物理尺寸量错都会影响距离。
