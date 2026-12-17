"""Verify the three files actually loaded by the B132 pipeline."""
import argparse
import hashlib
import re
from pathlib import Path

FILES = {
    "pose_engine": "r9_box_detect_cls_fp16.engine",
    "seg_engine": "r9_box_instance_seg_fp16.engine",
    "roi_pose_engine": "r9_cube_kpt8_roi_fp16.engine",
}


def verify(directory):
    entries = {}
    for line in (directory / "SHA256SUMS").read_text().splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        match = re.fullmatch(r"([a-fA-F0-9]{64})\s+\*?(\S+)", line)
        if not match or match[2] in entries or match[2] not in FILES.values():
            raise ValueError(f"invalid SHA256SUMS entry: {line}")
        entries[match[2]] = match[1].lower()
    for name in FILES.values():
        if name not in entries:
            raise ValueError(f"missing checksum: {name}")
        digest = hashlib.sha256()
        with (directory / name).open("rb") as stream:
            for chunk in iter(lambda: stream.read(1 << 20), b""):
                digest.update(chunk)
        if digest.hexdigest() != entries[name]:
            raise ValueError(f"checksum mismatch: {name}")


def inspect(directory):
    import tensorrt as trt

    logger = trt.Logger(trt.Logger.ERROR)
    runtime = trt.Runtime(logger)
    for role, filename in FILES.items():
        data = (directory / filename).read_bytes()
        # Only the full-frame readers accept a serialized Ultralytics header.
        length = int.from_bytes(data[:4], "little")
        if (role != "roi_pose_engine" and 2 <= length <= 1048576 and
                data[4:5] == b"{" and data[length+3:length+4] == b"}"):
            data = data[length+4:]
        engine = runtime.deserialize_cuda_engine(data)
        if engine is None:
            raise ValueError(f"{filename}: TensorRT deserialization failed")
        io = {}
        for i in range(engine.num_io_tensors):
            name = engine.get_tensor_name(i)
            if (engine.get_tensor_dtype(name) != trt.float32 or
                    engine.get_tensor_format(name) != trt.TensorFormat.LINEAR or
                    engine.get_tensor_location(name) != trt.TensorLocation.DEVICE):
                raise ValueError(f"{filename}: {name} requires FP32 linear device I/O")
            io[name] = tuple(engine.get_tensor_shape(name))
        inputs = [n for n in io if engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        outputs = [n for n in io if n not in inputs]
        if len(inputs) != 1 or not outputs:
            raise ValueError(f"{filename}: unexpected input/output roles")
        if role == "roi_pose_engine":
            sizes = [(b, 3, 384, 384) for b in (1, 4, 8)]
            valid = (inputs == ["images"] and len(outputs) == 1 and
                     engine.num_optimization_profiles == 1 and
                     [tuple(s) for s in engine.get_tensor_profile_shape("images", 0)] == sizes and
                     io[outputs[0]] == (-1, 29, 3024))
        elif role == "pose_engine":
            valid = (len(outputs) == 1 and io[inputs[0]] == (1, 3, 640, 640) and
                     io[outputs[0]] == (1, 31, 8400))
        else:
            valid = inputs == ["images"] and io == {
                "images": (1, 3, 640, 640), "output0": (1, 39, 8400),
                "output1": (1, 32, 160, 160)}
        if not valid:
            raise ValueError(f"{filename}: incompatible bindings/profile {io}")
        print(f"[B132] {filename} {io}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--inspect", action="store_true")
    args = parser.parse_args()
    try:
        if args.inspect:
            inspect(args.directory)
        else:
            verify(args.directory)
            print(f"[B132] 3 engine checksums verified in {args.directory}")
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(2, f"[B132] {exc}\n")
