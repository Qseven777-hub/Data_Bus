"""Per-episode vehicle & sensor calibration snapshot builder (`calibration.json`).

Captures camera intrinsics (native resolution and scaled MP4 output resolution),
LiDAR rig extrinsics, vehicle geometry, map origin / INS localization parameters,
and SHA256 fingerprints of calibration YAML files read from the vehicle.
"""

from __future__ import annotations

import hashlib
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

from ..config import AppConfig, find_project_root
from .video_writer import is_image_sequence_backend


def _file_fingerprint(path: Path) -> Dict[str, Any]:
    raw = path.read_bytes()
    st = path.stat()
    return {
        "path": str(path),
        "sha256": hashlib.sha256(raw).hexdigest()[:16],
        "mtime": round(float(st.st_mtime), 3),
        "size_bytes": int(st.st_size),
    }


def _scale_intrinsics(
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    src_w: int,
    src_h: int,
    dst_w: int,
    dst_h: int,
) -> Dict[str, Any]:
    sx = float(dst_w) / float(max(1, src_w))
    sy = float(dst_h) / float(max(1, src_h))
    fx_s = round(fx * sx, 6)
    fy_s = round(fy * sy, 6)
    cx_s = round(cx * sx, 6)
    cy_s = round(cy * sy, 6)
    return {
        "width": int(dst_w),
        "height": int(dst_h),
        "scale_xy": [round(sx, 6), round(sy, 6)],
        "fx": fx_s,
        "fy": fy_s,
        "cx": cx_s,
        "cy": cy_s,
        "K": [
            [fx_s, 0.0, cx_s],
            [0.0, fy_s, cy_s],
            [0.0, 0.0, 1.0],
        ],
    }


def _load_calibration_yaml(cfg: AppConfig, root: Path) -> Dict[str, Any]:
    candidates: List[Path] = [
        root / "configs" / "calibration" / f"{cfg.profile_name}_calibration.yaml"
    ]
    if cfg.alignment.calibration_path:
        p = Path(cfg.alignment.calibration_path).expanduser()
        if not p.is_absolute():
            p = (root / p).resolve()
        candidates.append(p)

    seen: set[str] = set()
    merged: Dict[str, Any] = {}
    for cand in candidates:
        try:
            key = str(cand.resolve())
            if key in seen or not cand.is_file():
                continue
            seen.add(key)
            data = yaml.safe_load(cand.read_text(encoding="utf-8")) or {}
            if isinstance(data, dict):
                merged.update(data)
                merged.setdefault("_source_files", []).append(_file_fingerprint(cand))
        except Exception:
            continue
    return merged


def build_calibration_snapshot(cfg: AppConfig, base_dir: Optional[Path] = None) -> Dict[str, Any]:
    """Assemble a self-contained `calibration.json` dictionary for the current episode."""
    root = (base_dir or find_project_root()).resolve()
    calib = _load_calibration_yaml(cfg, root)
    source_files: List[Dict[str, Any]] = list(calib.pop("_source_files", []))

    bundled_cam_int = calib.get("camera_intrinsics") or {}
    cam_extrinsics = calib.get("camera_extrinsics") or {}
    use_raw_seq = is_image_sequence_backend(cfg.alignment.video_backend)

    cameras_calib: Dict[str, Any] = {}
    for cam in cfg.enabled_cameras():
        nat_w = int(cam.width)
        nat_h = int(cam.height)
        vid_w = nat_w if use_raw_seq else (int(cfg.alignment.video_width) or nat_w)
        vid_h = nat_h if use_raw_seq else (int(cfg.alignment.video_height) or nat_h)

        fx, fy, cx, cy = 0.0, 0.0, nat_w * 0.5, nat_h * 0.5
        dist = list(cam.dist_coeffs) if cam.dist_coeffs else [0.0, 0.0, 0.0, 0.0, 0.0]

        if len(cam.intrinsics) >= 4:
            fx, fy, cx, cy = (
                float(cam.intrinsics[0]),
                float(cam.intrinsics[1]),
                float(cam.intrinsics[2]),
                float(cam.intrinsics[3]),
            )
        elif cam.name in bundled_cam_int:
            bc = bundled_cam_int[cam.name]
            fx = float(bc.get("fx", fx))
            fy = float(bc.get("fy", fy))
            cx = float(bc.get("cx", cx))
            cy = float(bc.get("cy", cy))
            if bc.get("dist_coeffs"):
                dist = [float(x) for x in bc["dist_coeffs"]]

        cam_entry: Dict[str, Any] = {
            "topic": cam.topic,
            "source": cam.source,
            "device": cam.device,
            "undistorted_by_driver": bool(
                calib.get("images_undistorted_by_driver", cam.source == "ros2")
            ),
            "raw_dist_coeffs": dist,
            "native_intrinsics": _scale_intrinsics(fx, fy, cx, cy, nat_w, nat_h, nat_w, nat_h),
            "video_intrinsics": _scale_intrinsics(fx, fy, cx, cy, nat_w, nat_h, vid_w, vid_h),
        }
        if isinstance(cam_extrinsics, dict) and cam.name in cam_extrinsics:
            cam_entry["extrinsic_to_vehicle"] = cam_extrinsics[cam.name]
        cameras_calib[cam.name] = cam_entry

    lidar_rig: Dict[str, Any] = {}
    bundled_rig = calib.get("lidar_rig") or {}
    if isinstance(bundled_rig, dict):
        lidar_rig.update(bundled_rig)
    for key, val in calib.items():
        if isinstance(val, dict) and (key.endswith("_to_ppc") or key.endswith("_to_vehicle")):
            lidar_rig.setdefault(key, val)
    lidar_rig["enabled_lidars"] = [{"name": l.name, "topic": l.topic} for l in cfg.active_lidars()]

    return {
        "schema_version": "agv_calibration_v1",
        "captured_at": round(time.time(), 3),
        "vehicle_id": cfg.vehicle_id,
        "profile_name": cfg.profile_name,
        "record_mode": cfg.alignment.record_mode,
        "chassis_protocol": cfg.can_chassis.protocol,
        "source_files": source_files,
        "cameras": cameras_calib,
        "lidar_rig": lidar_rig,
        "vehicle_geometry": dict(calib.get("vehicle_geometry") or {}),
        "camera_extrinsics": dict(cam_extrinsics) if isinstance(cam_extrinsics, dict) else {},
        "extrinsics_notes": str(calib.get("extrinsics_notes") or ""),
        "ins_localization": {
            "world_origin_utm": list(cfg.can_ins.world_origin_utm),
            "lever_arm_offset_m": list(cfg.can_ins.lever_arm_offset_m),
            "leap_seconds": float(cfg.can_ins.leap_seconds),
        },
    }
