/usr/src/tensorrt/bin/trtexec --onnx=ascend_vision/model/dinov2_fpn.onnx \
  --saveEngine=ascend_vision/model/dino_fpn_fp16.trt \
  --fp16 \
  --shapes=input_image:1x3x714x1274

**2. Generate & Benchmark MobileNetV3:**
```bash
/usr/src/tensorrt/bin/trtexec --onnx=ascend_vision/model/mobilenet_fpn.onnx \
  --saveEngine=ascend_vision/model/mobilenet_fpn_fp16.trt \
  --fp16 \
  --shapes=input_image:1x3x714x1274

When those commands finish compiling, look at the terminal output. `trtexec` will print a massive block of performance metrics. Look for the line that says **"Throughput: XX qps"** (Queries Per Second). 
* If DINOv2 says `Throughput: 35.2 qps`, it means it runs at 35 FPS! You are safe to use DINOv2.
* If DINOv2 says `Throughput: 12.1 qps` (12 FPS), it is too slow. You check MobileNet, see `Throughput: 85.0 qps`, and you simply update `config.yaml` to point to the `mobilenet_fpn_fp16.trt` file.

This puts the benchmarking exactly where it belongs: on the physical hardware flying the drone.