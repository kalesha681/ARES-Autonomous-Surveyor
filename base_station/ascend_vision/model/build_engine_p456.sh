#!/bin/bash
# =============================================================
# ASCEND - Build MobileNet FPN P4+P5+P6 TensorRT Engine
# =============================================================
# Run ON THE ORIN NANO after copying mobilenet_fpn_p456.onnx from Kaggle.
#
# Usage:
#   cd ~/ASCEND/ascend_vision/model
#   bash build_engine_p456.sh
# =============================================================

set -e

ONNX_FILE="mobilenet_fpn_p456.onnx"
OUTPUT_FILE="mobilenet_fpn_p456_fp16.trt"

echo "=============================================="
echo " ASCEND TensorRT Engine Builder (P4+P5+P6)"
echo "=============================================="

if [ ! -f "$ONNX_FILE" ]; then
    echo "[ERROR] $ONNX_FILE not found in $(pwd)"
    echo "        Copy it from Kaggle first!"
    exit 1
fi

echo "[1/3] ONNX: $ONNX_FILE ($(du -h $ONNX_FILE | cut -f1))"
echo "[2/3] Building FP16 dual-profile engine..."
echo "       MIN: 1x3x224x224   (references)"
echo "       OPT: 1x3x714x1274  (live frames)"
echo ""

/usr/src/tensorrt/bin/trtexec \
    --onnx="$ONNX_FILE" \
    --saveEngine="$OUTPUT_FILE" \
    --fp16 \
    --memPoolSize=workspace:1024MiB \
    --minShapes=input_image:1x3x224x224 \
    --optShapes=input_image:1x3x714x1274 \
    --maxShapes=input_image:1x3x714x1274 \
    2>&1 | tee build_engine_p456.log

echo ""
echo "[3/3] Done! Output: $OUTPUT_FILE ($(du -h $OUTPUT_FILE | cut -f1))"
echo ""
echo " Update config.yaml:"
echo '   engine_path: "ascend_vision/model/mobilenet_fpn_p456_fp16.trt"'
echo "=============================================="
