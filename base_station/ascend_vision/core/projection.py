# ascend_vision/core/projection.py

import math
import logging
import json
import os
from typing import Dict, Optional, Any, Tuple, Union

class CoordinateProjector:
    """
    Handles conversion between drone MAVLink telemetry and physical 
    ground-plane coordinates using camera FOV trigonometry.
    
    Supports per-axis optical flow scale factors for independent tuning
    of X/Y (optical flow sensor) and Z (barometer) axes, plus dynamic
    scaling when status in full_drone_status.json is 'boustrophedon'.
    """
    def __init__(self, fov_h_deg: float = 87.0, fov_v_deg: float = 58.0,
                 optical_flow_scale_factor=None, arena_size_m: Optional[Dict[str, float]] = None):
        self.logger = logging.getLogger(__name__)
        self.fov_h_rad = math.radians(fov_h_deg)
        self.fov_v_rad = math.radians(fov_v_deg)
        
        if isinstance(arena_size_m, dict):
            self.arena_size_x = float(arena_size_m.get('x', 35.0))
            self.arena_size_y = float(arena_size_m.get('y', 25.0))
        else:
            self.arena_size_x = 35.0
            self.arena_size_y = 25.0
        
        # Support both legacy scalar and new per-axis dict format
        if isinstance(optical_flow_scale_factor, dict):
            self.scale_x = float(optical_flow_scale_factor.get('x', 1.0))
            self.scale_y = float(optical_flow_scale_factor.get('y', 1.0))
            self.scale_z = float(optical_flow_scale_factor.get('z', 1.0))
        else:
            # Legacy scalar fallback
            s = float(optical_flow_scale_factor) if optical_flow_scale_factor else 1.0
            self.scale_x = s
            self.scale_y = s
            self.scale_z = s
            
        self.default_scale_x = self.scale_x
        self.default_scale_y = self.scale_y
        self.default_scale_z = self.scale_z
        
        self.logger.info(f"CoordinateProjector: scale_x={self.scale_x}, "
                         f"scale_y={self.scale_y}, scale_z={self.scale_z}, "
                         f"arena_size=({self.arena_size_x}x{self.arena_size_y}m)")

    def update_dynamic_scale(self, status_source: Union[str, Dict[str, Any]] = "full_drone_status.json") -> bool:
        """
        Continuously checks status and updates scaling factors.
        When status string is like 'boustrophedon', reads x, y from full_drone_status.json
        and divides by real arena size. Otherwise falls back to config.yaml values.
        Returns True if scale_x or scale_y changed from previous values.
        """
        old_sx, old_sy = self.scale_x, self.scale_y
        data = None
        if isinstance(status_source, str):
            if os.path.exists(status_source):
                try:
                    with open(status_source, "r", encoding="utf-8") as f:
                        data = json.load(f)
                except Exception:
                    pass
        elif isinstance(status_source, dict):
            data = status_source
            
        if isinstance(data, dict):
            status_str = str(data.get("status", "")).lower()
            x_val = data.get("x")
            y_val = data.get("y")
            if "bouophedon" in status_str and x_val is not None and y_val is not None:
                try:
                    fx = float(x_val)
                    fy = float(y_val)
                    # Dynamic axis-aware scaling:
                    # Arena is 35m × 25m. The larger drone axis maps to 35m,
                    # the smaller drone axis maps to 25m.
                    arena_max = max(self.arena_size_x, self.arena_size_y)  # 35
                    arena_min = min(self.arena_size_x, self.arena_size_y)  # 25
                    if fx >= fy:
                        # x is the larger axis → divide by 35; y by 25
                        self.scale_x = fx / arena_max if arena_max > 0 else 1.0
                        self.scale_y = fy / arena_min if arena_min > 0 else 1.0
                    else:
                        # y is the larger axis → divide by 35; x by 25
                        self.scale_x = fx / arena_min if arena_min > 0 else 1.0
                        self.scale_y = fy / arena_max if arena_max > 0 else 1.0
                    self.logger.info(f"[BTROPHEDON] Dynamic scale: x_val={fx}, y_val={fy} → "
                                     f"scale_x={self.scale_x:.4f}, scale_y={self.scale_y:.4f}")
                    return (abs(self.scale_x - old_sx) > 1e-6 or abs(self.scale_y - old_sy) > 1e-6)
                except (TypeError, ValueError, ZeroDivisionError):
                    pass
                    
        # Fallback to default scale factors if not in boustrophedon or invalid values
        self.scale_x = self.default_scale_x
        self.scale_y = self.default_scale_y
        return (abs(self.scale_x - old_sx) > 1e-6 or abs(self.scale_y - old_sy) > 1e-6)

    def calculate_relative_ned(self, telemetry: Dict[str, Any]) -> Optional[Dict[str, float]]:
        """
        Calculates the drone's current (X, Y, Z) relative to the arming origin,
        applying per-axis physical scaling factors.
        
        Resilient armed check:
        - If telemetry is missing entirely → None
        - If armed=True and armed_origin exists → use origin (ideal path)
        - If armed=True but armed_origin is None → fallback to (0,0,0) origin
          (arm event may have been missed by co.py's heartbeat poll)
        - If armed=False but drone has altitude (abs(z) > 0.3) → still compute
          (armed flag can lag behind actual flight state)
        """
        if not telemetry:
            return None
        
        is_armed = telemetry.get("armed", False)
        has_altitude = abs(telemetry.get("z", 0.0)) > 0.3  # Drone is airborne
        
        # Reject only if clearly on the ground AND not armed
        if not is_armed and not has_altitude:
            return None
        
        # Get origin — fallback to (0,0,0) if arm event was missed
        origin = telemetry.get("armed_origin")
        if origin is None:
            if is_armed or has_altitude:
                self.logger.warning("[PROJECTION] armed_origin is None but drone is active! "
                                    "Using (0,0,0) as fallback origin.")
                origin = {"x": 0.0, "y": 0.0, "z": 0.0}
            else:
                return None
            
        # Extract and scale the relative drone position (per-axis)
        rel_x = (telemetry.get("x", 0.0) - origin.get("x", 0.0)) * self.scale_x
        rel_y = (telemetry.get("y", 0.0) - origin.get("y", 0.0)) * self.scale_y
        rel_z = (telemetry.get("z", 0.0) - origin.get("z", 0.0)) * self.scale_z
        
        return {
            "rel_x": rel_x, 
            "rel_y": rel_y, 
            "rel_z": rel_z,
            "abs_x": telemetry.get("x", 0.0), 
            "abs_y": telemetry.get("y", 0.0), 
            "abs_z": telemetry.get("z", 0.0),
            "scale_x": self.scale_x,
            "scale_y": self.scale_y
        }

    def project_pixel_to_ground(self, target_u: float, target_v: float, 
                                img_width: int, img_height: int, 
                                drone_rel_ned: Dict[str, float]) -> Dict[str, float]:
        """
        Executes camera projection trigonometry where height of the frame (v)
        maps to ground X axis and width of the frame (u) maps to ground Y axis.
        Projects a 2D image pixel (u, v) to a 3D ground coordinate relative to the launch pad.
        """
        altitude_z = abs(drone_rel_ned["rel_z"])
        
        # Avoid division by zero if drone is on the ground
        if altitude_z < 0.1:
            altitude_z = 0.1 

        # Step 1: Calculate the Total Ground Footprint along X (vertical FOV, frame height v)
        # and Y (horizontal FOV, frame width u)
        l_ground_x = 2 * altitude_z * math.tan(self.fov_v_rad / 2)
        l_ground_y = 2 * altitude_z * math.tan(self.fov_h_rad / 2)

        # Step 2: Calculate Meters Per Pixel (MPP) along each axis
        mpp_x = l_ground_x / img_height
        mpp_y = l_ground_y / img_width

        # Step 3: Apply the Pixel Offset relative to frame center
        c_x = img_width / 2.0
        c_y = img_height / 2.0
        
        # Height of frame (v) corresponds to X, width of frame (u) corresponds to Y
        physical_offset_x = (target_v - c_y) * mpp_x
        physical_offset_y = (target_u - c_x) * mpp_y

        # Calculate final physical target coordinate
        # (Drone Position + Physical Pixel Offset)
        target_ground_x = drone_rel_ned["rel_x"] + physical_offset_x
        target_ground_y = drone_rel_ned["rel_y"] + physical_offset_y

        return {
            "target_x": target_ground_x,
            "target_y": target_ground_y,
            "drone_z": altitude_z,
            "mpp_x": mpp_x,
            "mpp_y": mpp_y,
            "scale_x": self.scale_x,
            "scale_y": self.scale_y
        }
