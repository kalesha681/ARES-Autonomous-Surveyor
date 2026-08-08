#core/io_handler.py
import os
# pyrefly: ignore [missing-import]
import cv2
import json
import yaml
import logging
from typing import Dict, Any, Optional
import numpy as np

class SystemIOHandler:
    """
    Manages all File I/O operations for the ASCEND Vision pipeline.
    Ensures atomic writes so communication.py never reads corrupted JSON files.
    """
    def __init__(self, config_path: str = "ascend_vision/configs/config.yaml"):
        self.logger = logging.getLogger(__name__)
        
        # Load YAML configuration
        with open(config_path, 'r') as file:
            self.config = yaml.safe_load(file)
            
        self.ram_dir = os.environ.get("ASCEND_SHM", "/dev/shm/ascend_data/")
        self.log_dir = os.environ.get("ASCEND_LOGS", "logs/")
        self.detected_dir = os.environ.get("ASCEND_DETECTED", "detected/")
        self.debug_dir = os.environ.get("ASCEND_DEBUG_VIS", "debug_vision/")
        
        self.frame_path = os.path.join(self.ram_dir, "latest_frame.jpg")
        self.meta_path = os.path.join(self.ram_dir, "latest_frame_meta.json")
        self.results_path = os.path.join(self.ram_dir, "ai_results.json")
        
        os.makedirs(self.ram_dir, exist_ok=True)
        os.makedirs(self.log_dir, exist_ok=True)
        os.makedirs(self.detected_dir, exist_ok=True)
        os.makedirs(self.debug_dir, exist_ok=True)
        for d in (self.ram_dir, self.log_dir, self.detected_dir, self.debug_dir):
            try:
                os.chmod(d, 0o777)
            except Exception:
                pass

    def get_config(self) -> Dict[str, Any]:
        """Returns the loaded YAML configuration dictionary."""
        return self.config

    def read_latest_frame(self) -> Optional[np.ndarray]:
        """Safely reads the latest image from the RAM disk."""
        if not os.path.exists(self.frame_path):
            return None
            
        frame = cv2.imread(self.frame_path)
        if frame is None:
            return None
            
        # Convert BGR (OpenCV default) to RGB for Neural Network math
        return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    def read_latest_frame_meta(self) -> Optional[Dict[str, Any]]:
        """Safely reads synchronized frame metadata and exact telemetry from RAM disk."""
        if not os.path.exists(self.meta_path):
            return None
        try:
            with open(self.meta_path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return None

    def write_ai_results(self, status: str, best_match: str, score: float, total_found: int):
        """
        Writes the JSON telemetry using a temporary file and an atomic rename.
        This prevents communication.py from crashing if it tries to read the file
        at the exact microsecond we are writing to it.
        """
        output_data = {
            "status": status,
            "best_match": best_match,
            "score": round(float(score), 3),
            "features_found": total_found
        }
        
        temp_json = self.results_path + ".tmp"
        try:
            with open(temp_json, 'w') as f:
                json.dump(output_data, f)
            os.rename(temp_json, self.results_path)
        except Exception as e:
            self.logger.error(f"Failed to write AI results: {e}")

    def save_mission_image(self, feature_class: str, image: np.ndarray) -> str:
        """
        Saves the verified HD image to the persistent SD card logs directory.
        Strict 1-to-1 rule: Overwrites the previous image so at the end of the 
        flight, there is exactly one image per feature (e.g. A.jpg).
        Returns the absolute path to the saved image.
        """
        # Ensure the filename precisely matches the seed feature class (e.g., A.jpg)
        file_name = f"{feature_class}.jpg"
        file_path = os.path.join(self.detected_dir, file_name)
        
        # Convert back to BGR for saving to disk
        bgr_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        
        # This will silently overwrite any previous, lower-scoring image of the same feature
        cv2.imwrite(file_path, bgr_image)
        
        return file_path

    def save_detected_images(self, feature_class: str, viz_frame: np.ndarray,
                              target_u: float, target_v: float, box_size: int = 250) -> str:
        """
        Saves two images to the detected/ directory:
        1. Tightly cropped region around the detection → {feature_class}.jpg
        2. Full 1280×720 frame → {feature_class}_full.jpg
        
        viz_frame is expected in RGB format; converted to BGR for disk write.
        """
        bgr_frame = cv2.cvtColor(viz_frame, cv2.COLOR_RGB2BGR)
        h, w = bgr_frame.shape[:2]
        
        # Compute tight crop bounds, clamped to image edges
        half = box_size // 2
        x1 = max(0, int(target_u - half))
        y1 = max(0, int(target_v - half))
        x2 = min(w, int(target_u + half))
        y2 = min(h, int(target_v + half))
        
        # Save tightly cropped detection (named same as seed, e.g. A1.jpg)
        cropped = bgr_frame[y1:y2, x1:x2]
        crop_path = os.path.join(self.detected_dir, f"{feature_class}.jpg")
        cv2.imwrite(crop_path, cropped)
        
        # Save full frame (e.g. A1_full.jpg)
        full_path = os.path.join(self.detected_dir, f"{feature_class}_full.jpg")
        cv2.imwrite(full_path, bgr_frame)
        
        self.logger.info(f"[SAVE] Detected images: {crop_path} (crop {x2-x1}x{y2-y1}) + {full_path} (full {w}x{h})")
        return crop_path

    def save_debug_visualizations(self, feature_class: str, heatmap_img: np.ndarray, 
                                    bbox_img: np.ndarray, level_heatmaps: dict = None):
        """
        Saves the generated heatmap and bounding box visualizations for debugging.
        Now also saves per-level FPN heatmaps (p3, p4, p5) when provided.
        All images are expected in BGR format (consistent with OpenCV).
        """
        heatmap_path = os.path.join(self.debug_dir, f"{feature_class}_heatmap.jpg")
        bbox_path = os.path.join(self.debug_dir, f"{feature_class}_bbox.jpg")
        
        # All images from fusion_nms are now BGR, write directly
        cv2.imwrite(heatmap_path, heatmap_img)
        cv2.imwrite(bbox_path, bbox_img)
        
        # Save per-level FPN heatmaps for debugging
        if level_heatmaps:
            for level_name, level_img in level_heatmaps.items():
                level_path = os.path.join(self.debug_dir, f"{feature_class}_{level_name}_heatmap.jpg")
                cv2.imwrite(level_path, level_img)