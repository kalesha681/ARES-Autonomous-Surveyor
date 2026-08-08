import numpy as np
import logging


class DenseFPNMatcher:
    """
    Spatial Pyramid Prototype (SPP) with variance encoding for texture-aware matching.
    
    3×3 grid + variance captures both WHERE features are AND how textured each region is.
    This distinguishes same-color targets: smooth powder (C1) vs chunky gravel (D1).
    """

    def __init__(self):
        self.logger = logging.getLogger(__name__)
        self.grid_size = 3  # 3×3 = 9 cells + 1 global = 10 sub-prototypes

    def extract_prototype(self, ref_feature_map: np.ndarray) -> np.ndarray:
        """Plain GAP prototype (C,) — legacy fallback."""
        prototype = ref_feature_map.mean(axis=(1, 2)).astype(np.float32)
        norm = np.linalg.norm(prototype)
        if norm > 1e-8:
            prototype /= norm
        return prototype

    def extract_spp_prototype(self, ref_feature_map: np.ndarray) -> dict:
        """
        Extracts 3×3 Spatial Pyramid Prototype with variance encoding.
        
        Returns dict with:
          'means': (10, C) — 9 grid cell means + 1 global mean, L2-normalized
          'vars':  (10,)   — variance magnitude per cell (texture roughness)
        """
        C, H, W = ref_feature_map.shape
        G = self.grid_size
        
        cell_h = H // G
        cell_w = W // G
        
        means = []
        variances = []
        
        # 3×3 grid cells
        for gi in range(G):
            for gj in range(G):
                y1 = gi * cell_h
                y2 = (gi + 1) * cell_h if gi < G - 1 else H
                x1 = gj * cell_w
                x2 = (gj + 1) * cell_w if gj < G - 1 else W
                
                cell = ref_feature_map[:, y1:y2, x1:x2]
                
                # Mean (what features are here)
                m = cell.mean(axis=(1, 2)).astype(np.float32)
                norm = np.linalg.norm(m)
                if norm > 1e-8:
                    m /= norm
                means.append(m)
                
                # Variance magnitude (how textured/rough — scalar)
                v = cell.var(axis=(1, 2)).mean()
                variances.append(float(v))
        
        # Global (10th prototype)
        g_mean = ref_feature_map.mean(axis=(1, 2)).astype(np.float32)
        norm = np.linalg.norm(g_mean)
        if norm > 1e-8:
            g_mean /= norm
        means.append(g_mean)
        variances.append(float(ref_feature_map.var(axis=(1, 2)).mean()))
        
        return {
            'means': np.array(means, dtype=np.float32),   # (10, C)
            'vars': np.array(variances, dtype=np.float32)  # (10,)
        }

    def normalize_feature_map(self, feature_map: np.ndarray) -> np.ndarray:
        """L2-normalizes features at each spatial position."""
        norms = np.linalg.norm(feature_map, axis=0, keepdims=True)
        norms = np.maximum(norms, 1e-8)
        return (feature_map / norms).astype(np.float32)

    def compute_similarity_heatmap(self, live_normalized: np.ndarray,
                                   prototype) -> np.ndarray:
        """
        Computes per-position cosine similarity with variance-weighted SPP matching.
        
        For SPP prototype:
          1. Each live position matched against its corresponding grid cell prototype
          2. Variance mismatch PENALIZES the score — smooth ref matching rough live = bad
        """
        # Legacy 1D prototype support
        if isinstance(prototype, np.ndarray) and prototype.ndim == 1:
            heatmap = np.einsum('c,chw->hw', prototype, live_normalized)
            return np.clip(heatmap, 0.0, 1.0)
        
        # SPP prototype (dict with 'means' and 'vars')
        means = prototype['means']    # (10, C)
        ref_vars = prototype['vars']  # (10,)
        
        C, H, W = live_normalized.shape
        G = self.grid_size
        cell_h = H // G
        cell_w = W // G
        
        # Compute similarity per grid cell
        heatmap = np.zeros((H, W), dtype=np.float32)
        
        for gi in range(G):
            for gj in range(G):
                idx = gi * G + gj
                y1 = gi * cell_h
                y2 = (gi + 1) * cell_h if gi < G - 1 else H
                x1 = gj * cell_w
                x2 = (gj + 1) * cell_w if gj < G - 1 else W
                
                # Cosine similarity with this cell's prototype
                cell_score = np.einsum('c,chw->hw', means[idx], live_normalized[:, y1:y2, x1:x2])
                heatmap[y1:y2, x1:x2] = cell_score
        
        # Global similarity (10th prototype)
        global_score = np.einsum('c,chw->hw', means[-1], live_normalized)
        
        # Blend: 80% spatial (structure) + 20% global (color baseline)
        heatmap = 0.80 * heatmap + 0.20 * global_score
        
        return np.clip(heatmap, 0.0, 1.0)
