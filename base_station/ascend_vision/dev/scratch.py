import sys
sys.path.insert(0, '/home/rgukt/ASCEND/ascend_vision')
from model.trt_engine import DINOv2FPNEngine

engine_path = '/home/rgukt/ASCEND/ascend_vision/model/mobilenet_fpn_fp16.trt'
trt_engine = DINOv2FPNEngine(engine_path)

print("Num IO:", trt_engine.num_io)
for i in range(trt_engine.num_io):
    name = trt_engine.engine.get_tensor_name(i)
    mode = trt_engine.engine.get_tensor_mode(name)
    shape = trt_engine.engine.get_tensor_shape(name)
    dtype = trt_engine.engine.get_tensor_dtype(name)
    print(f"Tensor {i}: {name}, Mode: {mode}, Shape: {shape}, Dtype: {dtype}")
