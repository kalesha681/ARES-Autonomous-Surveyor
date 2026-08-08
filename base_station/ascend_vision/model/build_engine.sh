#!/bin/bash
# =============================================================
# ASCEND - Build MobileNet FPN FP16 TensorRT Engine (v2.1)
# =============================================================
# IMPORTANT: Run this script ON THE ORIN NANO ITSELF.
# TensorRT engines are device-specific and cannot be cross-compiled.
#
# v2.1: Dual-profile engine supports BOTH:
#   - 224x224 (reference seed images — no padding needed!)
#   - 714x1274 (live camera frames — micro-cropped from 720x1280)
#
# Usage:
#   cd ~/ASCEND/ascend_vision/model
#   bash build_engine.sh
# =============================================================

set -e

ONNX_FILE="mobilenet_fpn.onnx"
OUTPUT_FILE="mobilenet_fpn_fp16.trt"

echo "=============================================="
echo " ASCEND TensorRT Engine Builder v2.1"
echo "=============================================="
echo ""

# Check ONNX file exists
if [ ! -f "$ONNX_FILE" ]; then
    echo "[ERROR] $ONNX_FILE not found in $(pwd)"
    echo "        Make sure you're in the ascend_vision/model/ directory"
    exit 1
fi

echo "[1/3] ONNX file found: $ONNX_FILE ($(du -h $ONNX_FILE | cut -f1))"
echo "[2/3] Building FP16 engine with DUAL shape profile..."
echo "       MIN: 1x3x224x224   (reference seeds — zero padding)"
echo "       OPT: 1x3x714x1274  (live frames — optimized)"
echo "       MAX: 1x3x714x1274  (live frames — maximum)"
echo "       This takes 5-10 minutes on Orin Nano. Be patient."
echo ""

# Build the engine
# --fp16: Use FP16 precision (Orin Nano excels at this)
# Dynamic shapes: supports both 224x224 references and 714x1274 live frames
/usr/src/tensorrt/bin/trtexec \
    --onnx="$ONNX_FILE" \
    --saveEngine="$OUTPUT_FILE" \
    --fp16 \
    --memPoolSize=workspace:1024MiB \
    --minShapes=input_image:1x3x224x224 \
    --optShapes=input_image:1x3x714x1274 \
    --maxShapes=input_image:1x3x714x1274 \
    2>&1 | tee build_engine.log

echo ""
echo "[3/3] Engine built successfully!"
echo "       Output: $OUTPUT_FILE ($(du -h $OUTPUT_FILE | cut -f1))"
echo ""
echo " Next steps:"
echo "   1. Verify config.yaml points to: ascend_vision/model/$OUTPUT_FILE"
echo "   2. Run: cd ~/ASCEND && python3 ascend_vision/main.py"
echo "=============================================="
