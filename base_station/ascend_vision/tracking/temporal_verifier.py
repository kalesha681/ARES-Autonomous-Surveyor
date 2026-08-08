#tracking/temporal_verifier.py
import csv
import time
import logging
import os
from typing import Dict, Any, Optional
import numpy as np

class TemporalVerifier:
    """
    State-Machine that tracks peak scores across multiple frames using a Patience Counter.
    Enforces the strict '1-to-1' rule: Only logs the all-time global highest score 
    for each feature class over the entire mission.
    
    CSV Dedup: Maintains a best-per-class memory bank and rewrites the CSV on every
    commit, ensuring exactly 1 row per feature class at all times.
    """
    def __init__(self, config: Dict[str, Any], log_dir: str):
        self.logger = logging.getLogger(__name__)
        
        self.threshold = config['matching'].get('similarity_threshold', 0.78)
        self.max_patience = config['tracking'].get('temporal_patience', 3)
        self.log_csv_path = os.path.join(log_dir, "mission_coordinates.csv")
        self.debug_csv_path = os.path.join(log_dir, "debug_coordinates.csv")
        
        # State Tracking Variables
        self.current_track_class = None
        self.patience_counter = 0
        
        # Holds the data for the current active flyover
        self.local_peak_score = 0.0
        self.held_payload = {}
        
        # Memory Bank: Tracks the all-time highest score AND full row data for each class
        self.global_bests = {}       # {cls: score}
        self.global_best_rows = {}   # {cls: [cls, score, tx, ty]}
        self.global_best_payloads = {} # {cls: full payload with raw inputs for recalculation}
        
        self._init_csv()
        self._init_debug_csv()

    def _init_csv(self):
        """Creates the CSV file with headers (always fresh start)."""
        with open(self.log_csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "class", "peak_score", 
                "target_ground_x", "target_ground_y"
            ])

    def _init_debug_csv(self):
        """Creates the debug CSV file with headers (always fresh start)."""
        with open(self.debug_csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "timestamp", "class", "peak_score", 
                "drone_json_x", "drone_json_y", "scale_x", "scale_y", 
                "unprojected_rel_x", "unprojected_rel_y", 
                "projected_ground_x", "projected_ground_y"
            ])

    def _rewrite_debug_csv(self):
        """
        Rewrites the debug CSV with all current global best payloads so that
        when dynamic scaling factors change, the debug log reflects updated coordinates.
        """
        with open(self.debug_csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "timestamp", "class", "peak_score", 
                "drone_json_x", "drone_json_y", "scale_x", "scale_y", 
                "unprojected_rel_x", "unprojected_rel_y", 
                "projected_ground_x", "projected_ground_y"
            ])
            for cls in sorted(self.global_best_payloads.keys()):
                payload = self.global_best_payloads[cls]
                score = payload.get("score", 0.0)
                d_ned = payload.get("drone_ned") or {}
                t_ned = payload.get("target_ned") or {}
                detection_ts = payload.get("detection_timestamp", time.time())
                ts_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(detection_ts))
                debug_row = [
                    ts_str, cls, f"{score:.3f}",
                    f"{d_ned.get('abs_x', 'NaN')}", f"{d_ned.get('abs_y', 'NaN')}",
                    f"{d_ned.get('scale_x', 'NaN')}", f"{d_ned.get('scale_y', 'NaN')}",
                    f"{d_ned.get('rel_x', 0.0):.2f}" if isinstance(d_ned.get('rel_x'), (int, float)) else "NaN",
                    f"{d_ned.get('rel_y', 0.0):.2f}" if isinstance(d_ned.get('rel_y'), (int, float)) else "NaN",
                    f"{t_ned.get('target_x', 0.0):.2f}" if isinstance(t_ned.get('target_x'), (int, float)) else "NaN",
                    f"{t_ned.get('target_y', 0.0):.2f}" if isinstance(t_ned.get('target_y'), (int, float)) else "NaN"
                ]
                writer.writerow(debug_row)

    def _rewrite_csv(self):
        """
        Rewrites the entire CSV with only the single best entry per class.
        Guarantees exactly 1 row per detected feature at all times.
        """
        with open(self.log_csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "class", "peak_score", 
                "target_ground_x", "target_ground_y"
            ])
            # Write rows sorted by class name for consistent ordering
            for cls in sorted(self.global_best_rows.keys()):
                writer.writerow(self.global_best_rows[cls])

    def verify_and_log(self, best_class: str, highest_score: float, 
                       target_u: float, target_v: float, 
                       viz_frame: np.ndarray, heatmap_blend: np.ndarray, bbox_img: np.ndarray, 
                       telemetry: Dict[str, Any], 
                       io_handler: Any, projector: Any,
                       level_heatmaps: dict = None) -> str:
        """
        Updates the state machine. Triggers I/O saves ONLY when patience runs out.
        Returns the current string status ("SCANNING" or "TRACKING").
        """
        status = "SCANNING"

        if highest_score > self.threshold:
            if self.current_track_class != best_class:
                self.logger.info(f"[*] >>> TARGET ACQUIRED: {best_class} (Score: {highest_score:.3f}) <<<")
            else:
                self.logger.info(f"[*] TRACKING ACTIVE: {best_class} (Score: {highest_score:.3f} | Peak: {max(self.local_peak_score, highest_score):.3f})")

            status = "TRACKING"
            self.patience_counter = 0 # Reset patience because we see a target!
            
            # Did we switch targets mid-flight?
            if self.current_track_class is not None and self.current_track_class != best_class:
                self.logger.info(f"[*] Target abruptly switched from {self.current_track_class} to {best_class}! Committing old data.")
                self._commit_held_data(io_handler) # Force save the old one
                self.current_track_class = best_class
                self.local_peak_score = 0.0
                
            self.current_track_class = best_class
            
            # Is this the best view we've seen of THIS specific flyover?
            if highest_score > self.local_peak_score:
                self.local_peak_score = highest_score
                
                # Capture the EXACT timestamp of the peak detection moment (prefer synchronized Jetson hardware timestamp)
                detection_timestamp = (telemetry.get("frame_timestamp", time.time()) if telemetry else time.time())
                
                # Pre-calculate the geometry right at the peak moment
                drone_ned = projector.calculate_relative_ned(telemetry)
                target_ned = {"target_x": 0.0, "target_y": 0.0}
                
                if drone_ned is not None:
                    h_orig, w_orig = viz_frame.shape[:2]
                    target_ned = projector.project_pixel_to_ground(
                        target_u, target_v, w_orig, h_orig, drone_ned
                    )
                
                # Hold all this perfect data in RAM
                self.held_payload = {
                    "class": best_class,
                    "score": highest_score,
                    "detection_timestamp": detection_timestamp,
                    "viz_frame": viz_frame.copy(),
                    "heatmap": heatmap_blend.copy(),
                    "bbox": bbox_img.copy(),
                    "drone_ned": drone_ned,
                    "target_ned": target_ned,
                    "target_u": target_u,
                    "target_v": target_v,
                    "telemetry": telemetry,
                    "level_heatmaps": {k: v.copy() for k, v in level_heatmaps.items()} if level_heatmaps else None
                }

        else:
            # Score dropped below threshold. Did we just fly past something?
            if self.current_track_class is not None:
                self.patience_counter += 1
                status = f"LOSING TARGET ({self.patience_counter}/{self.max_patience})"
                self.logger.info(f"[-] WARNING: Score dropped! {status}")
                
                if self.patience_counter >= self.max_patience:
                    # Flyover definitively complete. Execute Save Logic!
                    self._commit_held_data(io_handler)
                    
                    # Reset trackers
                    self.current_track_class = None
                    self.local_peak_score = 0.0
                    self.held_payload = {}
                    self.patience_counter = 0
                    status = "SCANNING"

        return status

    def _commit_held_data(self, io_handler: Any):
        """Checks if the held flyover data beats the global all-time high, and saves if it does."""
        if not self.held_payload:
            return
            
        cls = self.held_payload["class"]
        score = self.held_payload["score"]
        
        # Initialize global best memory if first time seeing this class
        if cls not in self.global_bests:
            self.global_bests[cls] = 0.0
            
        # STRICT 1-to-1 LOGIC: Only save if it beats the all-time mission high
        if score > self.global_bests[cls]:
            self.global_bests[cls] = score
            self.global_best_payloads[cls] = dict(self.held_payload)
            
            # Save detected images: tight crop + full frame to detected/ directory
            io_handler.save_detected_images(
                cls, self.held_payload["viz_frame"],
                self.held_payload.get("target_u", 0.0),
                self.held_payload.get("target_v", 0.0)
            )
            io_handler.save_debug_visualizations(cls, self.held_payload["heatmap"], self.held_payload["bbox"],
                                                  self.held_payload.get("level_heatmaps"))
            
            d_ned = self.held_payload.get("drone_ned") or {}
            t_ned = self.held_payload.get("target_ned") or {}
            
            # Build the concise 4-column CSV row for mission_coordinates.csv
            row = [
                cls, f"{score:.3f}",
                f"{t_ned.get('target_x', 0.0):.2f}" if t_ned and isinstance(t_ned.get('target_x'), (int, float)) else "NaN", 
                f"{t_ned.get('target_y', 0.0):.2f}" if t_ned and isinstance(t_ned.get('target_y'), (int, float)) else "NaN"
            ]
            
            # Store the best row for this class and rewrite CSV (dedup)
            self.global_best_rows[cls] = row
            self._rewrite_csv()
            self._rewrite_debug_csv()
                
            self.logger.info(f"[*] NEW GLOBAL BEST FOR {cls}: Score {score:.3f}. Coordinates Logged. "
                             f"(CSV now has {len(self.global_best_rows)} unique classes)")
            
    def recalculate_all_coordinates(self, projector: Any):
        """
        Called whenever dynamic scaling factors update from full_drone_status.json.
        Recomputes drone_ned and target_ned for all stored global best detections
        using the newly active projector scale factors, updates the CSV rows,
        and rewrites both mission_coordinates.csv and debug_coordinates.csv.
        """
        if not self.global_best_payloads:
            return
            
        for cls, payload in self.global_best_payloads.items():
            telemetry = payload.get("telemetry")
            target_u = payload.get("target_u", 0.0)
            target_v = payload.get("target_v", 0.0)
            viz_frame = payload.get("viz_frame")
            score = payload.get("score", 0.0)
            
            drone_ned = projector.calculate_relative_ned(telemetry)
            target_ned = {"target_x": 0.0, "target_y": 0.0}
            if drone_ned is not None and viz_frame is not None:
                h_orig, w_orig = viz_frame.shape[:2]
                target_ned = projector.project_pixel_to_ground(
                    target_u, target_v, w_orig, h_orig, drone_ned
                )
                
            payload["drone_ned"] = drone_ned
            payload["target_ned"] = target_ned
            
            row = [
                cls, f"{score:.3f}",
                f"{target_ned.get('target_x', 0.0):.2f}" if target_ned and isinstance(target_ned.get('target_x'), (int, float)) else "NaN", 
                f"{target_ned.get('target_y', 0.0):.2f}" if target_ned and isinstance(target_ned.get('target_y'), (int, float)) else "NaN"
            ]
            self.global_best_rows[cls] = row
            
        self._rewrite_csv()
        self._rewrite_debug_csv()
        self.logger.info(f"[*] Re-calculated coordinates for {len(self.global_best_payloads)} classes with updated scale (x={projector.scale_x:.3f}, y={projector.scale_y:.3f})")

    def get_total_found(self) -> int:
        """Returns how many unique classes have been successfully found so far."""
        return len(self.global_bests)