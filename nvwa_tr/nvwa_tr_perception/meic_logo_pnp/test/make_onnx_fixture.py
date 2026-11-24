#!/usr/bin/env python3
"""Generate an untrained deterministic ONNX fixture for C++ inference smoke tests.
No torch, ROS or trained weights needed. Never deploy this fixture as a detector.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

def main():
    p = argparse.ArgumentParser()
    p.add_argument("directory", type=Path)
    args = p.parse_args()
    args.directory.mkdir(parents=True, exist_ok=True)
    world = np.array([[-5, 7], [4.8, 7], [-8.95, -1.5], [9.3, -1.2],
                      [-7.4, -3.7], [7, -3.6], [-3.2, -8.3], [3.5, -8], [1.2, .7]]) * .01
    world = np.column_stack([world, np.zeros(9)])
    r = np.array([2.9, .2, -.12]); angle = np.linalg.norm(r); axis = r / angle
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rotation = np.eye(3) + np.sin(angle)*skew + (1-np.cos(angle))*(skew@skew)
    camera = world@rotation.T + [.35, -.10, 1.20]
    x, y = (camera[:, :2]/camera[:, 2:]).T
    rr = x*x+y*y; radial = 1-.08*rr+.03*rr*rr
    u = 900*(x*radial+2*.001*x*y-.001*(rr+2*x*x))+640
    v = 910*(y*radial+.001*(rr+2*y*y)-2*.001*x*y)+360
    box = np.array([u.min()-5, v.min()-5, u.max()+5, v.max()+5])
    raw = np.zeros(32, dtype=np.float32)
    raw[:5] = [(box[0]+box[2])/4, (box[1]+box[3])/4+140,
               (box[2]-box[0])/2, (box[3]-box[1])/2, .95]
    raw[5:] = np.column_stack([u/2, v/2+140, np.full(9, .95)]).reshape(-1)
    nodes = [helper.make_node("GlobalAveragePool", ["images"], ["pool"]),
             helper.make_node("Conv", ["pool", "W", "B"], ["head"], kernel_shape=[1, 1]),
             helper.make_node("Reshape", ["head", "shape"], ["output0"])]
    graph = helper.make_graph(nodes, "TEST_ONLY_fixed_pose",
        [helper.make_tensor_value_info("images", TensorProto.FLOAT, [1, 3, 640, 640])],
        [helper.make_tensor_value_info("output0", TensorProto.FLOAT, [1, 32, 1])],
        [numpy_helper.from_array(np.zeros((32, 3, 1, 1), np.float32), "W"),
         numpy_helper.from_array(raw, "B"),
         numpy_helper.from_array(np.array([1, 32, 1], np.int64), "shape")])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 12)])
    model.ir_version = 7
    onnx.checker.check_model(model)
    onnx.save(model, args.directory/"fixture.onnx")
    calibration = dict(calibrated=True, image_width=1280, image_height=720,
        camera_matrix=[900, 0, 640, 0, 910, 360, 0, 0, 1],
        distortion_model="plumb_bob", dist_coeffs=[-.08, .03, .001, -.001, 0],
        frame_id="camera_optical_frame")
    (args.directory/"camera_fixture.json").write_text(json.dumps(calibration))
    (args.directory/"points_fixture.json").write_text(json.dumps(dict(
        bbox_xyxy_px=box.tolist(), keypoints=np.column_stack([u, v, np.full(9, .95)]).tolist())))
    print("TEST ONLY: fixture expects range=1.25399362 m, depth=1.2 m; not real camera calibration")
if __name__ == "__main__":
    main()
