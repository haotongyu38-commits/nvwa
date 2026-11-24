"""Single-class raw YOLO ONNX inference, all returned boxes in source pixels."""
import ast
import hashlib
from pathlib import Path

import time

import cv2
import numpy as np

try:
    import onnxruntime as ort
except ImportError as exc:  # 运行期缺失要给出**可诊断**的原因，不是启动即崩溃
    ort = None
    _ORT_ERROR = str(exc)
else:
    _ORT_ERROR = ""


class StoneModelUnavailable(RuntimeError):
    """模型不可用，`args[0]` 就是原因码（MODEL_FILE_MISSING / ONNXRUNTIME_MISSING / ...）。

    这些原因码会一路带到 ROS 话题的 reason 字段：现场看到的必须是
    "ONNXRUNTIME_MISSING"，而不是"没有检测到五色石"——后者会让人以为目标不在场。
    """


class StoneModel:
    def __init__(self, path, digest, backend="cpu"):
        if ort is None:
            raise StoneModelUnavailable("ONNXRUNTIME_MISSING: " + _ORT_ERROR)
        if not path:
            raise StoneModelUnavailable("MODEL_FILE_MISSING: model_path 为空")
        if not Path(path).is_file():
            raise StoneModelUnavailable("MODEL_FILE_MISSING: " + str(path))
        started = time.perf_counter()
        model = Path(path).read_bytes()
        self.digest = hashlib.sha256(model).hexdigest()
        if digest and self.digest != digest:
            raise StoneModelUnavailable("MODEL_SHA_MISMATCH: 期望 " + digest + " 实际 " + self.digest)
        providers = {"cpu": "CPUExecutionProvider", "tensorrt": "TensorrtExecutionProvider"}
        provider = providers[backend]
        if provider not in ort.get_available_providers():
            raise StoneModelUnavailable("BACKEND_UNAVAILABLE: " + provider)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        self.session = ort.InferenceSession(model, options, providers=[provider])
        if self.session.get_providers()[0] != provider:
            raise StoneModelUnavailable("BACKEND_UNAVAILABLE: " + provider)
        meta = self.session.get_modelmeta().custom_metadata_map
        if meta.get("task") != "detect" or ast.literal_eval(meta.get("names", "{}")) != {0: "stone"}:
            raise StoneModelUnavailable("MODEL_CLASS_MISMATCH")
        self.input, = self.session.get_inputs()
        output, = self.session.get_outputs()
        batch, channels, self.height, self.width = self.input.shape
        if (batch, channels) != (1, 3) or self.input.type != "tensor(float)" or not all(
                isinstance(n, int) and n > 0 for n in [self.height, self.width]):
            raise StoneModelUnavailable("MODEL_LAYOUT_UNSUPPORTED: input")
        if len(output.shape) != 3 or output.shape[:2] != [1, 5] or output.type != "tensor(float)":
            raise StoneModelUnavailable("MODEL_LAYOUT_UNSUPPORTED: output")
        self.output = output
        self.provider = provider
        # 加载耗时单独记：模型加载慢会让启动看起来"卡住"，真实原因要能看出来。
        self.load_ms = (time.perf_counter() - started) * 1000.0

    def detect(self, bgr, confidence=0.5, roi=None):
        h, w = bgr.shape[:2]
        x, y, right, bottom = roi or (0, 0, w, h)
        x, y, right, bottom = max(0, x), max(0, y), min(w, right), min(h, bottom)
        if right <= x or bottom <= y:
            raise ValueError("EMPTY_ROI")
        crop = bgr[y:bottom, x:right]
        scale = min(self.width / crop.shape[1], self.height / crop.shape[0])
        cw, ch = max(1, round(crop.shape[1]*scale)), max(1, round(crop.shape[0]*scale))
        left, top = (self.width-cw)//2, (self.height-ch)//2
        canvas = np.full((self.height, self.width, 3), 114, dtype=np.uint8)
        canvas[top:top+ch, left:left+cw] = cv2.resize(crop, (cw, ch))
        tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        tensor /= 255
        started = time.perf_counter()
        raw, = self.session.run([self.output.name], {self.input.name: tensor})
        self.last_infer_ms = (time.perf_counter() - started) * 1000.0
        rows = raw[0].T
        rows = rows[np.isfinite(rows).all(axis=1) & (rows[:, 4] >= confidence) &
                    (rows[:, 4] <= 1) & (rows[:, 2:4] > 0).all(axis=1)]
        if not len(rows):
            return []
        low = rows[:, :2] - rows[:, 2:4]/2
        high = low + rows[:, 2:4]
        def restore(points):
            return np.clip((points - [left, top]) * [(right-x)/cw, (bottom-y)/ch],
                           [0, 0], [right-x, bottom-y]) + [x, y]
        low, high = restore(low), restore(high)
        keep = (high > low).all(axis=1)
        boxes = np.column_stack((low, high-low))[keep]
        scores = rows[keep, 4]
        indices = cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), 0., .45)
        return [(float(scores[i]), np.r_[boxes[i,:2], boxes[i,:2]+boxes[i,2:]].tolist())
                for i in np.asarray(indices, dtype=int).ravel()[:32]]
