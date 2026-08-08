# ascend_vision/core/preprocessor.py

import cv2
import numpy as np
from typing import Tuple


class VisionPreprocessor:
    """
    Handles frame preprocessing for the MobileNet FPN pipeline.
    
    Two modes:
    - process_reference(): Full CLAHE + White Balance (runs once at startup, quality matters)
    - process_live(): Normalize only (runs every frame, speed matters — saves ~10ms per frame)
    """
    def __init__(self, patch_size: int = 14):
        self.patch_size = patch_size
        # Pre-compute normalization constants in CHW layout for fast broadcasting
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32).reshape(3, 1, 1)
        self.std  = np.array([0.229, 0.224, 0.225], dtype=np.float32).reshape(3, 1, 1)

    def _gray_world_white_balance(self, img: np.ndarray) -> np.ndarray:
        """
        Applies Gray World white balancing to normalize arena lighting colors.
        Assumes the average color of the scene should be neutral gray.
        """
        result = cv2.cvtColor(img, cv2.COLOR_RGB2LAB).astype(np.float32)
        avg_a = np.average(result[:, :, 1])
        avg_b = np.average(result[:, :, 2])
        result[:, :, 1] = result[:, :, 1] - ((avg_a - 128) * (result[:, :, 0] / 255.0) * 1.1)
        result[:, :, 2] = result[:, :, 2] - ((avg_b - 128) * (result[:, :, 0] / 255.0) * 1.1)
        result = np.clip(result, 0, 255).astype(np.uint8)
        return cv2.cvtColor(result, cv2.COLOR_LAB2RGB)

    def _micro_crop_to_patch(self, img: np.ndarray) -> np.ndarray:
        """
        Symmetrically crops the image to the nearest multiple of the patch size.
        Preserves 1:1 scale perfectly. Prevents edge-padding artifacts.
        """
        h, w = img.shape[:2]
        new_h = (h // self.patch_size) * self.patch_size
        new_w = (w // self.patch_size) * self.patch_size

        crop_y = (h - new_h) // 2
        crop_x = (w - new_w) // 2

        return img[crop_y:crop_y + new_h, crop_x:crop_x + new_w]

    def _to_tensor(self, img_rgb: np.ndarray) -> np.ndarray:
        """Convert HWC uint8 RGB image to CHW float32 ImageNet-normalized tensor."""
        # HWC → CHW, uint8 → float32, normalize
        tensor = np.transpose(img_rgb, (2, 0, 1)).astype(np.float32) / 255.0
        tensor = (tensor - self.mean) / self.std
        return tensor

    def process_reference(self, img_rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Full preprocessing for reference/seed images. Runs ONCE at startup.
        Applies white balance + CLAHE for maximum feature extraction quality.
        
        Returns:
            tensor: CHW float32 array ready for TensorRT
            viz_frame: The enhanced RGB frame for visualization
        """
        # 1. White Balance
        wb_img = self._gray_world_white_balance(img_rgb)
        
        # 2. LAB CLAHE for shadow handling
        lab = cv2.cvtColor(wb_img, cv2.COLOR_RGB2LAB)
        l, a, b = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        cl = clahe.apply(l)
        enhanced = cv2.cvtColor(cv2.merge((cl, a, b)), cv2.COLOR_LAB2RGB)
        
        # 3. Micro-crop to match TRT engine input
        cropped = self._micro_crop_to_patch(enhanced)
        
        # 4. To normalized tensor
        return self._to_tensor(cropped), cropped

    def process_live(self, img_rgb: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Lightweight preprocessing for live frames. Runs EVERY FRAME.
        Skips CLAHE + White Balance to save ~10ms per frame on Orin Nano ARM CPU.
        MobileNet is trained on diverse ImageNet data and handles lighting variation.
        
        Returns:
            tensor: CHW float32 array ready for TensorRT
            viz_frame: The cropped RGB frame for visualization
        """
        # 1. Micro-crop only (ensures dimensions match TRT engine input)
        cropped = self._micro_crop_to_patch(img_rgb)
        
        # 2. To normalized tensor
        return self._to_tensor(cropped), cropped
