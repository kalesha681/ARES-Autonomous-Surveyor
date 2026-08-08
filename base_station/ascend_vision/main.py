#ascend_vision/main.py
import os
import time
import glob
import json
import logging
from typing import Dict, Any

# pyrefly: ignore [missing-import]
import cv2
import numpy as np

# Import our custom Ascend Modules
from core.io_handler import SystemIOHandler
from core.preprocessor import VisionPreprocessor
from core.projection import CoordinateProjector
from model.trt_engine import DINOv2FPNEngine
from matching.dense_matcher import DenseFPNMatcher
from matching.fusion_nms import HeatmapFusionEngine
from tracking.temporal_verifier import TemporalVerifier

logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
logger = logging.getLogger("AscendMaster")


def main():
    logger.info("=========================================")
    logger.info(" ASCEND UAV - MobileNet FPN VISION v3.0  ")
    logger.info("  Zero-Padding | Dual-Profile TRT Engine ")
    logger.info("=========================================")
    
    # 1. Initialize Infrastructure
    io_handler = SystemIOHandler()
    config = io_handler.get_config()
    
    TARGET_AI_FPS = 30.0
    AI_INTERVAL = 1.0 / TARGET_AI_FPS
    
    preprocessor = VisionPreprocessor(patch_size=config['model']['patch_size'])
    projector = CoordinateProjector(
        fov_h_deg=config['camera']['fov_horizontal_deg'],
        fov_v_deg=config['camera']['fov_vertical_deg'],
        optical_flow_scale_factor=config['telemetry'].get('optical_flow_scale_factor', 1.0),
        arena_size_m=config['telemetry'].get('arena_size_m')
    )
    
    # 2. Initialize AI Engines
    trt_engine = DINOv2FPNEngine(config['model']['engine_path'])
    dense_matcher = DenseFPNMatcher()
    fusion_engine = HeatmapFusionEngine(config)
    temporal_verifier = TemporalVerifier(config, io_handler.log_dir)
    
    # Matching thresholds
    SIMILARITY_THRESHOLD = config['matching'].get('similarity_threshold', 0.30)
    MARGIN_THRESHOLD = config['matching'].get('margin_threshold', 0.05)
    
    # Reference config
    ref_cfg = config.get('reference', {})
    UPSCALE_SIZE = ref_cfg.get('upscale_size', 224)
    NUM_AUGMENTATIONS = ref_cfg.get('num_augmentations', 4)
    
    # ---------------------------------------------------------
    # PHASE 1: PRE-FLIGHT REFERENCE PROCESSING (ZERO PADDING)
    # ---------------------------------------------------------
    # v3.1: References run at NATIVE 224x224 through dual-profile TRT engine.
    # No padding — 100% target signal. 4 augmentations for robust prototypes:
    #   1. Original
    #   2. Horizontal flip (handles left-right orientation)
    #   3. Vertical flip (handles up-down orientation)
    #   4. 180° rotation (handles inverted orientation)
    # ---------------------------------------------------------
    logger.info("[*] Phase 1: Processing Reference Seed Images...")
    logger.info(f"    Strategy: Native {UPSCALE_SIZE}x{UPSCALE_SIZE}, ZERO padding, {NUM_AUGMENTATIONS} augmentations")
    reference_db = {}
    
    seed_images = sorted(glob.glob("seed/*.*"))
    for img_path in seed_images:
        basename = os.path.basename(img_path)
        cls_name = os.path.splitext(basename)[0]  # e.g., "A1"
        
        ref_img_bgr = cv2.imread(img_path)
        if ref_img_bgr is None:
            logger.warning(f"    SKIP: Could not read {img_path}")
            continue
        
        ref_img_rgb = cv2.cvtColor(ref_img_bgr, cv2.COLOR_BGR2RGB)
        
        # Step 1: Upscale to inference size (224x224 is divisible by patch_size=14)
        ref_upscaled = cv2.resize(ref_img_rgb, (UPSCALE_SIZE, UPSCALE_SIZE),
                                  interpolation=cv2.INTER_CUBIC)
        
        # Step 2: Build augmentation set (4 rotations for heading-invariant matching)
        # Drone can approach from any direction, so targets appear at any orientation
        augmented_images = [ref_upscaled]                                          # 1. Original (0°)
        if NUM_AUGMENTATIONS >= 2:
            augmented_images.append(cv2.rotate(ref_upscaled, cv2.ROTATE_90_CLOCKWISE))       # 2. 90°
        if NUM_AUGMENTATIONS >= 4:
            augmented_images.append(cv2.rotate(ref_upscaled, cv2.ROTATE_180))                # 3. 180°
            augmented_images.append(cv2.rotate(ref_upscaled, cv2.ROTATE_90_COUNTERCLOCKWISE)) # 4. 270°
        
        # Step 3: Run each augmentation through TRT at native 224x224
        all_protos = {}  # {layer_name: [spp_dict_aug1, spp_dict_aug2, ...]}
        
        for aug_img in augmented_images:
            # NO PADDING! Direct 224x224 inference via dual-profile engine
            tensor_ready, _ = preprocessor.process_live(aug_img)
            feature_maps = trt_engine.infer(tensor_ready)
            
            for layer_name, f_map in feature_maps.items():
                if layer_name not in all_protos:
                    all_protos[layer_name] = []
                # SPP: 3×3 grid + global → dict{'means': (10,C), 'vars': (10,)}
                proto = dense_matcher.extract_spp_prototype(f_map)
                all_protos[layer_name].append(proto)
        
        # Step 4: Average SPP prototypes across augmentations
        prototypes = {}
        for layer_name, proto_list in all_protos.items():
            # Stack and average means: list of (10,C) → avg (10,C)
            all_means = np.array([p['means'] for p in proto_list])
            avg_means = all_means.mean(axis=0).astype(np.float32)
            # Re-normalize each sub-prototype
            for i in range(avg_means.shape[0]):
                norm = np.linalg.norm(avg_means[i])
                if norm > 1e-8:
                    avg_means[i] /= norm
            
            # Average variances
            all_vars = np.array([p['vars'] for p in proto_list])
            avg_vars = all_vars.mean(axis=0).astype(np.float32)
            
            prototypes[layer_name] = {'means': avg_means, 'vars': avg_vars}
            logger.info(f"    -> {cls_name}/{layer_name}: SPP 3x3 proto, "
                        f"var_range=[{avg_vars.min():.4f}, {avg_vars.max():.4f}]")
        
        reference_db[cls_name] = prototypes
        logger.info(f"    -> Class {cls_name}: PURE prototype from {UPSCALE_SIZE}x{UPSCALE_SIZE} "
                     f"({len(augmented_images)} augmentations, ZERO padding)")
    
    logger.info(f"[*] Reference DB ready: {len(reference_db)} classes")
    
    # ---------------------------------------------------------
    # PHASE 2: CONTINUOUS FLIGHT LOOP
    # ---------------------------------------------------------
    logger.info(f"[*] Phase 2: Commencing Aerial Search at {TARGET_AI_FPS} FPS...")
    last_ai_time = 0.0
    frame_count = 0
    fps_timer = time.time()
    
    while True:
        current_time = time.time()
        if (current_time - last_ai_time) < AI_INTERVAL:
            time.sleep(0.005)
            continue
            
        # Attempt to grab data safely
        live_frame = io_handler.read_latest_frame()
        if live_frame is None:
            time.sleep(0.01)
            continue
            
        # Read synchronized frame metadata (if available) to get exact Jetson hardware timestamp and telemetry
        meta = io_handler.read_latest_frame_meta()
        telemetry = None
        if meta and "x" in meta:
            telemetry = meta
        else:
            try:
                tel_path = io_handler.results_path.replace("ai_results.json", "latest_telemetry.json")
                with open(tel_path, "r") as f:
                    telemetry = json.load(f)
            except Exception:
                pass

        # Update dynamic scale factors before computing coordinates
        projector.update_dynamic_scale("full_drone_status.json")

        # =============================================
        # 1. LIGHTWEIGHT PREPROCESS & GPU INFERENCE
        # =============================================
        tensor_ready, viz_frame = preprocessor.process_live(live_frame)
        live_features = trt_engine.infer(tensor_ready)
        
        # =============================================
        # 2. PRE-NORMALIZE LIVE FEATURES (once, reused for all classes)
        # =============================================
        live_normalized = {}
        for layer_name, f_map in live_features.items():
            live_normalized[layer_name] = dense_matcher.normalize_feature_map(f_map)
        
        # =============================================
        # 3. COSINE SIMILARITY SWEEP (all classes)
        # =============================================
        global_highest_score = 0.0
        global_best_class = "None"
        best_u, best_v = 0.0, 0.0
        best_heat_vis, best_bbox_vis = None, None
        best_level_heats = None
        score_board = {}
        
        for cls_name, ref_prototypes in reference_db.items():
            # Generate similarity heatmaps for all FPN levels
            layer_heatmaps = []
            layer_names = []
            
            for layer_name in sorted(ref_prototypes.keys()):
                if layer_name in live_normalized:
                    heat = dense_matcher.compute_similarity_heatmap(
                        live_normalized[layer_name], ref_prototypes[layer_name]
                    )
                    layer_heatmaps.append(heat)
                    layer_names.append(layer_name)
                    
            # Fuse pyramid levels and find peak (works with any number of levels)
            if len(layer_heatmaps) >= 2:
                u, v, score, heat_vis, bbox_vis, level_heats = fusion_engine.fuse_and_locate(
                    layer_heatmaps, layer_names, viz_frame, cls_name
                )
                
                score_board[cls_name] = score
                if score > global_highest_score:
                    global_highest_score = score
                    global_best_class = cls_name
                    best_u, best_v = u, v
                    best_heat_vis, best_bbox_vis = heat_vis, bbox_vis
                    best_level_heats = level_heats

        # =============================================
        # 4. MARGIN-BASED REJECTION
        # =============================================
        sorted_scores = sorted(score_board.values(), reverse=True)
        
        is_valid_match = False
        if len(sorted_scores) >= 2:
            margin = sorted_scores[0] - sorted_scores[1]
            is_valid_match = (global_highest_score >= SIMILARITY_THRESHOLD and 
                              margin >= MARGIN_THRESHOLD)
        elif len(sorted_scores) == 1:
            is_valid_match = global_highest_score >= SIMILARITY_THRESHOLD
        
        if not is_valid_match:
            effective_score = 0.0
            effective_class = "None"
        else:
            effective_score = global_highest_score
            effective_class = global_best_class

        # =============================================
        # 5. STATE MACHINE & VERIFICATION
        # =============================================
        status = temporal_verifier.verify_and_log(
            best_class=effective_class,
            highest_score=effective_score,
            target_u=best_u, target_v=best_v,
            viz_frame=viz_frame,
            heatmap_blend=best_heat_vis,
            bbox_img=best_bbox_vis,
            telemetry=telemetry,
            io_handler=io_handler,
            projector=projector,
            level_heatmaps=best_level_heats
        )
        
        # LOG: All class scores + margin info
        scores_str = " | ".join(f"{c}:{s:.4f}" for c, s in sorted(score_board.items(), key=lambda x: -x[1]))
        margin_str = f"margin={sorted_scores[0]-sorted_scores[1]:.4f}" if len(sorted_scores) >= 2 else "N/A"
        
        # FPS counter
        frame_count += 1
        elapsed = current_time - fps_timer
        if elapsed > 3.0:
            actual_fps = frame_count / elapsed
            logger.info(f"[PERF] {actual_fps:.1f} FPS (target: {TARGET_AI_FPS})")
            frame_count = 0
            fps_timer = current_time
        
        logger.info(f"[SCORES] {scores_str} | {margin_str} | valid={is_valid_match}")
        
        # 6. Atomic Telemetry Write for Web Dashboard
        total_found = temporal_verifier.get_total_found()
        io_handler.write_ai_results(status, effective_class, effective_score, total_found)
        
        # ==========================================
        # 7. DEBUG VISUALIZATION (only if display available)
        # ==========================================
        try:
            debug_frame = cv2.cvtColor(viz_frame, cv2.COLOR_RGB2BGR)
            
            y_text = 30
            cv2.putText(debug_frame, f"Status: {status}", (10, y_text),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            y_text += 30
            cv2.putText(debug_frame, f"Best: {effective_class} ({effective_score:.4f})", (10, y_text),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            y_text += 30
            
            for cls, scr in sorted(score_board.items(), key=lambda x: -x[1]):
                color = (0, 255, 0) if cls == effective_class else (200, 200, 200)
                cv2.putText(debug_frame, f"  {cls}: {scr:.4f}", (10, y_text),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
                y_text += 22
            
            if best_heat_vis is not None:
                heat_panel = best_heat_vis  # Already BGR from fusion_nms
            else:
                heat_panel = np.zeros_like(debug_frame)
                cv2.putText(heat_panel, "No Detection", (50, debug_frame.shape[0] // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            
            h1, w1 = debug_frame.shape[:2]
            h2, w2 = heat_panel.shape[:2]
            if (h1, w1) != (h2, w2):
                heat_panel = cv2.resize(heat_panel, (w1, h1))
            
            combined = np.hstack([debug_frame, heat_panel])
            
            max_width = 1280
            if combined.shape[1] > max_width:
                scale = max_width / combined.shape[1]
                combined = cv2.resize(combined, None, fx=scale, fy=scale)
            
            cv2.imshow("ASCEND AI Debug", combined)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                logger.info("[*] User pressed 'q'. Shutting down.")
                break
        except Exception:
            # No display available (headless mode) — silently skip visualization
            pass
        
        last_ai_time = current_time
    
    cv2.destroyAllWindows()

if __name__ == "__main__":
    # Ensure working directory is the parent directory of ascend_vision
    if not os.path.exists("ascend_vision") and os.path.basename(os.getcwd()) == "ascend_vision":
        os.chdir("..")
    main()
