"""
ASCEND - Export MobileNetV3-Small + FPN with P4+P5+P6 outputs
Run this on Kaggle (free GPU) to generate the ONNX file.

P4 = stride 16 (structural shapes)
P5 = stride 32 (large-scale patterns)  
P6 = stride 64 (whole-region context, from extra conv on P5)

Output: mobilenet_fpn_p456.onnx
Then transfer to Orin Nano and build TRT engine with build_engine.sh
"""

import torch
import torch.nn as nn
import torch.nn.functional as F
from torchvision.models import mobilenet_v3_small, MobileNet_V3_Small_Weights


class MobileNetV3FPN_P456(nn.Module):
    """
    MobileNetV3-Small backbone + Feature Pyramid Network outputting P4, P5, P6.
    
    Backbone feature extraction points:
      C4: after features[6]  → stride 16, channels vary
      C5: after features[12] → stride 32, channels vary
    
    FPN:
      P4: lateral(C4) + upsample(P5)  → 256 channels, stride 16
      P5: lateral(C5)                  → 256 channels, stride 32
      P6: extra_conv(C5)               → 256 channels, stride 64
    """
    
    FPN_CHANNELS = 256
    
    def __init__(self, pretrained=True):
        super().__init__()
        
        # Load pretrained MobileNetV3-Small backbone
        if pretrained:
            backbone = mobilenet_v3_small(weights=MobileNet_V3_Small_Weights.IMAGENET1K_V1)
        else:
            backbone = mobilenet_v3_small(weights=None)
        
        # Split backbone into stages based on stride changes
        # features[0]:  Conv2d stride 2        → 1/2
        # features[1]:  InvRes stride 2         → 1/4
        # features[2-3]: InvRes stride 2,1      → 1/8
        # features[4-6]: InvRes stride 2,1,1    → 1/16  (C4 output here)
        # features[7-12]: InvRes stride 2,1...  → 1/32  (C5 output here)
        
        self.stage_to_c4 = nn.Sequential(*backbone.features[:7])   # Up to stride 16
        self.stage_to_c5 = nn.Sequential(*backbone.features[7:])   # stride 16 → 32
        
        # Detect channel counts dynamically
        with torch.no_grad():
            dummy = torch.randn(1, 3, 224, 224)
            c4_out = self.stage_to_c4(dummy)
            c5_out = self.stage_to_c5(c4_out)
            c4_channels = c4_out.shape[1]
            c5_channels = c5_out.shape[1]
        
        print(f"Backbone channels: C4={c4_channels}, C5={c5_channels}")
        
        # FPN lateral connections (1x1 conv to reduce to FPN_CHANNELS)
        self.lateral_c4 = nn.Conv2d(c4_channels, self.FPN_CHANNELS, 1)
        self.lateral_c5 = nn.Conv2d(c5_channels, self.FPN_CHANNELS, 1)
        
        # FPN output smoothing (3x3 conv after merge)
        self.smooth_p4 = nn.Conv2d(self.FPN_CHANNELS, self.FPN_CHANNELS, 3, padding=1)
        self.smooth_p5 = nn.Conv2d(self.FPN_CHANNELS, self.FPN_CHANNELS, 3, padding=1)
        
        # P6: Extra convolution on C5 with stride 2 (creates stride-64 features)
        self.p6_conv = nn.Conv2d(c5_channels, self.FPN_CHANNELS, 3, stride=2, padding=1)
        
        # Initialize FPN weights
        for m in [self.lateral_c4, self.lateral_c5, self.smooth_p4, self.smooth_p5, self.p6_conv]:
            nn.init.kaiming_normal_(m.weight, mode='fan_out')
            if m.bias is not None:
                nn.init.constant_(m.bias, 0)
    
    def forward(self, input_image):
        # Backbone forward
        c4 = self.stage_to_c4(input_image)   # stride 16
        c5 = self.stage_to_c5(c4)            # stride 32
        
        # FPN top-down pathway
        lat_c5 = self.lateral_c5(c5)         # (B, 256, H/32, W/32)
        lat_c4 = self.lateral_c4(c4)         # (B, 256, H/16, W/16)
        
        # P5: just the lateral output, smoothed
        p5 = self.smooth_p5(lat_c5)
        
        # P4: lateral + upsampled P5, smoothed
        p5_up = F.interpolate(lat_c5, size=lat_c4.shape[2:], mode='nearest')
        p4 = self.smooth_p4(lat_c4 + p5_up)
        
        # P6: extra conv on C5 features (stride 32 → stride 64)
        p6 = self.p6_conv(c5)
        
        return p4, p5, p6


def export_onnx():
    # Create model
    model = MobileNetV3FPN_P456(pretrained=True)
    model.eval()
    
    # Test with both input sizes
    with torch.no_grad():
        # Reference size (224x224)
        dummy_ref = torch.randn(1, 3, 224, 224)
        p4_ref, p5_ref, p6_ref = model(dummy_ref)
        print(f"\n=== Reference Input (224x224) ===")
        print(f"  P4: {p4_ref.shape}  (stride 16 → {224//p4_ref.shape[2]})")
        print(f"  P5: {p5_ref.shape}  (stride 32 → {224//p5_ref.shape[2]})")
        print(f"  P6: {p6_ref.shape}  (stride 64 → {224//p6_ref.shape[2]})")
        
        # Live frame size (714x1274)
        dummy_live = torch.randn(1, 3, 714, 1274)
        p4_live, p5_live, p6_live = model(dummy_live)
        print(f"\n=== Live Input (714x1274) ===")
        print(f"  P4: {p4_live.shape}  (stride 16)")
        print(f"  P5: {p5_live.shape}  (stride 32)")
        print(f"  P6: {p6_live.shape}  (stride 64)")
    
    # Export ONNX with dynamic spatial dimensions
    dummy_input = torch.randn(1, 3, 714, 1274)
    output_path = "mobilenet_fpn_p456.onnx"
    
    torch.onnx.export(
        model,
        dummy_input,
        output_path,
        input_names=["input_image"],
        output_names=["p4", "p5", "p6"],
        dynamic_axes={
            "input_image": {2: "height", 3: "width"},
            "p4": {2: "p4_h", 3: "p4_w"},
            "p5": {2: "p5_h", 3: "p5_w"},
            "p6": {2: "p6_h", 3: "p6_w"},
        },
        opset_version=18,
        do_constant_folding=True,
    )
    
    print(f"\n✅ Exported: {output_path}")
    print(f"\nNext steps:")
    print(f"  1. Download {output_path} from Kaggle")
    print(f"  2. Copy to ~/ASCEND/ascend_vision/model/ on Orin Nano")
    print(f"  3. Run: cd ~/ASCEND/ascend_vision/model && bash build_engine_p456.sh")


if __name__ == "__main__":
    export_onnx()
