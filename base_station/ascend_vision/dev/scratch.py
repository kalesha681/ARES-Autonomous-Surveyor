"""
scratch.py — quick TensorRT engine introspection utility.

Usage:
    python3 scratch.py [path/to/engine.trt]
"""
import os
import sys

# Resolve paths relative to this file's location
_VISION_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, _VISION_DIR)
from model.trt_engine import DINOv2FPNEngine

_DEFAULT_ENGINE = os.path.join(_VISION_DIR, 'model', 'mobilenet_fpn_fp16.trt')
engine_path = sys.argv[1] if len(sys.argv) > 1 else _DEFAULT_ENGINE
trt_engine = DINOv2FPNEngine(engine_path)

print("Num IO:", trt_engine.num_io)
for i in range(trt_engine.num_io):
    name = trt_engine.engine.get_tensor_name(i)
    mode = trt_engine.engine.get_tensor_mode(name)
    shape = trt_engine.engine.get_tensor_shape(name)
    dtype = trt_engine.engine.get_tensor_dtype(name)
    print(f"Tensor {i}: {name}, Mode: {mode}, Shape: {shape}, Dtype: {dtype}")
