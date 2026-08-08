#/matching/fusion_nms.py
import cv2
import numpy as np
import logging
from typing import Dict, Tuple, Any, List

class HeatmapFusionEngine:
    """
    Fuses multi-scale Feature Pyramid heatmaps, locates the absolute peak match,
    and generates colorful debug visualizations.
    
    Layer-agnostic: works with any FPN levels (p3+p4+p5 OR p4+p5+p6) via config.
    """
    def __init__(self, config: Dict[str, Any]):
        self.logger = logging.getLogger(__name__)
        
        # Load fusion weights dynamically from config — works with ANY layer names
        fpn_cfg = config['matching']['fpn_weights']
        self.layer_weights = {}  # e.g., {'p4': 0.50, 'p5': 0.30, 'p6': 0.20}
        for layer_name, weight in fpn_cfg.items():
            self.layer_weights[layer_name] = float(weight)
        
        # Stride of the FINEST (highest-res) layer — used for grid→pixel conversion
        # p3=8, p4=16, p5=32, p6=64
        stride_map = {'p3': 8, 'p4': 16, 'p5': 32, 'p6': 64}
        finest_layer = sorted(self.layer_weights.keys())[0]  # e.g., 'p3' or 'p4'
        self.finest_stride = stride_map.get(finest_layer, 16)
        
        self.logger.info(f"FPN Fusion: layers={list(self.layer_weights.keys())}, "
                        f"weights={list(self.layer_weights.values())}, "
                        f"finest_stride={self.finest_stride}")

    def _render_heatmap_blend(self, heatmap_2d: np.ndarray, original_bgr: np.ndarray) -> np.ndarray:
        """Renders a single heatmap as a JET colormap blended with the original BGR image."""
        h_orig, w_orig = original_bgr.shape[:2]
        vis = np.uint8(255 * np.clip(heatmap_2d, 0, 1))
        color = cv2.applyColorMap(vis, cv2.COLORMAP_JET)
        resized = cv2.resize(color, (w_orig, h_orig), interpolation=cv2.INTER_LINEAR)
        return cv2.addWeighted(original_bgr, 0.5, resized, 0.5, 0)

    def fuse_and_locate(self, heatmaps: List[np.ndarray], layer_names: List[str],
                        original_img: np.ndarray, feature_class: str) -> Tuple:
        """
        Fuses heatmaps from any FPN levels, finds the peak, renders debug images.
        
        Args:
            heatmaps: List of 2D heatmaps (one per FPN level), ordered finest→coarsest
            layer_names: Corresponding layer names (e.g., ['p4', 'p5', 'p6'])
            original_img: RGB visualization frame
            feature_class: Class name for labeling
            
        Returns:
            target_u, target_v, peak_score, heatmap_blend, bbox_img, level_heatmaps
        """
        # 1. Resize all heatmaps to match the finest layer's resolution
        finest_h, finest_w = heatmaps[0].shape
        resized_heatmaps = [heatmaps[0]]  # Finest is already at correct size
        for hm in heatmaps[1:]:
            resized_heatmaps.append(cv2.resize(hm, (finest_w, finest_h), interpolation=cv2.INTER_LINEAR))
        
        # 2. Weighted Master Fusion
        master_heatmap = np.zeros((finest_h, finest_w), dtype=np.float32)
        for i, name in enumerate(layer_names):
            weight = self.layer_weights.get(name, 0.0)
            master_heatmap += weight * resized_heatmaps[i]
        
        # 3. Smooth to suppress single-pixel noise spikes
        master_smooth = cv2.GaussianBlur(master_heatmap, (5, 5), 0)
        
        # 4. Peak Finding
        min_val, peak_score, min_loc, peak_loc = cv2.minMaxLoc(master_smooth)
        peak_x_grid, peak_y_grid = peak_loc
        
        # 5. Peak Sharpness Filter — reject diffuse/flat heatmaps
        mean_score = master_smooth.mean()
        sharpness = peak_score / (mean_score + 1e-8)
        
        if sharpness < 1.5:
            peak_score = peak_score * 0.5  # Penalize flat detections
        
        # 6. Convert Grid Coordinates to pixel coordinates
        target_u = float(peak_x_grid * self.finest_stride)
        target_v = float(peak_y_grid * self.finest_stride)
        
        # ==========================================
        # VISUALIZATION
        # ==========================================
        original_bgr = cv2.cvtColor(original_img, cv2.COLOR_RGB2BGR)
        
        # Fused heatmap blend
        heatmap_blend = self._render_heatmap_blend(master_heatmap, original_bgr)
        
        # Per-level heatmap blends for debugging
        level_heatmaps = {}
        for i, name in enumerate(layer_names):
            level_heatmaps[name] = self._render_heatmap_blend(resized_heatmaps[i], original_bgr)
        
        # BBox visualization
        bbox_img = original_bgr.copy()
        box_size = 250
        
        start_point = (max(0, int(target_u - box_size//2)), max(0, int(target_v - box_size//2)))
        end_point = (int(target_u + box_size//2), int(target_v + box_size//2))
        
        cv2.rectangle(bbox_img, start_point, end_point, (0, 255, 0), 4)
        label_y = max(25, start_point[1] - 15)
        label_x = max(0, start_point[0])
        cv2.putText(bbox_img, f"{feature_class} Peak: {peak_score:.2f} S:{sharpness:.1f}", 
                    (label_x, label_y), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)
                    
        return target_u, target_v, peak_score, heatmap_blend, bbox_img, level_heatmaps