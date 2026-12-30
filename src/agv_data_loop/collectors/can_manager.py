"""Linux SocketCAN interface status inspection and safe non-disruptive bring-up helper.

Safety guarantees on real vehicles:
1. Read-only inspection via `/sys/class/net/<iface>` and `ip -details link show`.
2. Never brings DOWN or resets an interface that is already `UP` (unless `force_reset=True` on CLI).
3. Supports non-interactive passwordless `sudo -n` from Web UI; if a password TTY is required,
   returns a clear actionable command (`bash deploy/can_up.sh --profile <name>`).
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from ..config import AppConfig

_SAFE_IFACE_RE = re.compile(r"^[a-zA-Z0-9_.-]{1,16}$")
_BITRATE_CACHE_LOCK = threading.Lock()
# channel -> (mono_ts, bitrate, up)
_BITRATE_CACHE: Dict[str, Tuple[float, Optional[int], bool]] = {}


def clear_can_status_cache(channel: Optional[str] = None) -> None:
    with _BITRATE_CACHE_LOCK:
        if channel is None:
            _BITRATE_CACHE.clear()
        else:
            _BITRATE_CACHE.pop(channel, None)


def required_can_channels(cfg: AppConfig) -> List[Dict[str, Any]]:
    """Return deduplicated list of CAN channels & bitrates required by `cfg`."""
    seen: Dict[str, Dict[str, Any]] = {}
    if cfg.can_chassis.enabled and cfg.can_chassis.channel:
        ch = cfg.can_chassis.channel.strip()
        if _SAFE_IFACE_RE.match(ch):
            seen[ch] = {
                "channel": ch,
                "bitrate": int(cfg.can_chassis.bitrate),
                "roles": ["chassis"],
            }
    if cfg.can_ins.enabled and cfg.can_ins.channel:
        ch = cfg.can_ins.channel.strip()
        if _SAFE_IFACE_RE.match(ch):
            if ch in seen:
                seen[ch]["roles"].append("ins")
            else:
                seen[ch] = {
                    "channel": ch,
                    "bitrate": int(cfg.can_ins.bitrate),
                    "roles": ["ins"],
                }
    return list(seen.values())


def _read_sysfs_iface_up(sysfs_dir: Path, operstate: str) -> Optional[bool]:
    """Read Linux `IFF_UP` (bit 0) directly from `/sys/class/net/<iface>/flags` without spawning a subprocess."""
    try:
        raw = (sysfs_dir / "flags").read_text(encoding="utf-8").strip()
        return bool(int(raw, 0) & 0x1)
    except (OSError, ValueError):
        if operstate in ("up", "unknown"):
            return operstate == "up"
        return None


def inspect_single_can_interface(
    channel: str,
    allow_subprocess: bool = True,
    bitrate_cache_ttl_s: float = 60.0,
) -> Dict[str, Any]:
    """Inspect a single Linux SocketCAN network interface without elevated privileges.

    Reads `IFF_UP` directly from sysfs and caches `ip -details` bitrate queries so
    1 Hz UI polling never spawns a subprocess for the multi-GB Python/OpenCV/DDS process during capture.
    """
    if not _SAFE_IFACE_RE.match(channel):
        return {"channel": channel, "exists": False, "up": False, "operstate": "invalid", "bitrate": None}
    if os.name == "nt":
        return {"channel": channel, "exists": False, "up": False, "operstate": "unsupported_os", "bitrate": None}

    sysfs_dir = Path("/sys/class/net") / channel
    exists = sysfs_dir.exists()
    operstate = "missing"
    if exists:
        try:
            operstate = (sysfs_dir / "operstate").read_text(encoding="utf-8").strip().lower()
        except OSError:
            operstate = "unknown"

    sysfs_up = _read_sysfs_iface_up(sysfs_dir, operstate) if exists else False
    up = bool(sysfs_up) if sysfs_up is not None else False
    bitrate: Optional[int] = None

    now_mono = time.monotonic()
    need_ip_probe = False
    if exists:
        with _BITRATE_CACHE_LOCK:
            cached = _BITRATE_CACHE.get(channel)
        if cached is not None and cached[2] == up:
            bitrate = cached[1]
            if (now_mono - cached[0]) >= max(1.0, float(bitrate_cache_ttl_s)):
                need_ip_probe = True
        else:
            need_ip_probe = True
    else:
        clear_can_status_cache(channel)

    if exists and allow_subprocess and (need_ip_probe or sysfs_up is None) and shutil.which("ip"):
        try:
            out = subprocess.check_output(
                ["ip", "-details", "link", "show", channel],
                text=True,
                stderr=subprocess.DEVNULL,
                timeout=2.0,
            )
            first_line = out.splitlines()[0] if out else ""
            if "<" in first_line and ">" in first_line:
                flags = first_line.split("<", 1)[1].split(">", 1)[0].split(",")
                up = "UP" in flags
            m_rate = re.search(r"\bbitrate\s+(\d+)", out)
            bitrate = int(m_rate.group(1)) if m_rate else None
            with _BITRATE_CACHE_LOCK:
                _BITRATE_CACHE[channel] = (now_mono, bitrate, up)
        except Exception:
            if sysfs_up is None:
                up = operstate == "up"

    return {
        "channel": channel,
        "exists": exists,
        "up": up,
        "operstate": operstate,
        "bitrate": bitrate,
    }


def inspect_can_status(cfg: AppConfig, allow_subprocess: bool = True) -> Dict[str, Any]:
    reqs = required_can_channels(cfg)
    supported = os.name != "nt" and not cfg.simulation_mode
    interfaces: List[Dict[str, Any]] = []
    for item in reqs:
        info = inspect_single_can_interface(
            item["channel"], allow_subprocess=allow_subprocess
        )
        info["target_bitrate"] = item["bitrate"]
        info["roles"] = item["roles"]
        interfaces.append(info)
    all_up = bool(interfaces) and all(i["up"] for i in interfaces)
    return {
        "supported": supported,
        "all_up": all_up,
        "interfaces": interfaces,
    }


def _resolve_sudo_prefix(non_interactive: bool = True) -> Optional[List[str]]:
    if os.name == "nt" or not hasattr(os, "geteuid"):
        return None
    if os.geteuid() == 0:
        return []
    if not shutil.which("sudo"):
        return None
    if non_interactive:
        rc = subprocess.call(
            ["sudo", "-n", "true"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return ["sudo", "-n"] if rc == 0 else None
    return ["sudo"]


def bring_up_can_interfaces(
    cfg: AppConfig,
    non_interactive: bool = True,
    force_reset: bool = False,
) -> Dict[str, Any]:
    """Bring up required SocketCAN interfaces safely without resetting already-UP channels."""
    if cfg.simulation_mode:
        return {"ok": False, "message": "当前处于仿真模式 (--sim)，无需配置物理 CAN 网卡。"}
    if os.name == "nt":
        return {"ok": False, "message": "Windows 环境不支持配置 Linux SocketCAN 网卡。"}

    reqs = required_can_channels(cfg)
    if not reqs:
        return {"ok": True, "started": [], "skipped": [], "message": "当前配置未启用任何 CAN 通道。"}

    to_bring_up: List[Dict[str, Any]] = []
    skipped_up: List[str] = []
    for item in reqs:
        st = inspect_single_can_interface(item["channel"])
        if st["up"] and not force_reset:
            skipped_up.append(f"{item['channel']}(已就绪)")
        else:
            to_bring_up.append(item)

    if not to_bring_up:
        return {
            "ok": True,
            "started": [],
            "skipped": skipped_up,
            "message": f"所需 CAN 网卡均已处于 UP 状态: {', '.join(skipped_up)}",
        }

    sudo_prefix = _resolve_sudo_prefix(non_interactive=non_interactive)
    cli_hint = f"bash deploy/can_up.sh --profile {cfg.profile_name}"
    if sudo_prefix is None:
        return {
            "ok": False,
            "needs_tty_sudo": True,
            "command": cli_hint,
            "message": f"拉起 CAN 网卡需要 sudo 权限，请在终端执行: {cli_hint}",
        }

    if shutil.which("modprobe"):
        for mod in ("can", "can_raw", "mttcan"):
            subprocess.call(
                [*sudo_prefix, "modprobe", mod],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

    started: List[str] = []
    errors: List[str] = []
    for item in to_bring_up:
        ch = item["channel"]
        bitrate = int(item["bitrate"])
        if force_reset:
            subprocess.call(
                [*sudo_prefix, "ip", "link", "set", ch, "down"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        proc = subprocess.run(
            [*sudo_prefix, "ip", "link", "set", ch, "up", "type", "can", "bitrate", str(bitrate)],
            capture_output=True,
            text=True,
        )
        clear_can_status_cache(ch)
        if proc.returncode == 0 or inspect_single_can_interface(ch, bitrate_cache_ttl_s=0.0)["up"]:
            started.append(f"{ch}@{bitrate // 1000}kbps")
        else:
            err_txt = (proc.stderr or proc.stdout or f"exit={proc.returncode}").strip()
            errors.append(f"{ch}: {err_txt}")

    if errors:
        return {
            "ok": False,
            "started": started,
            "skipped": skipped_up,
            "errors": errors,
            "command": cli_hint,
            "message": f"部分 CAN 网卡拉起失败 ({'; '.join(errors)})，可在终端检查: {cli_hint}",
        }

    parts = []
    if started:
        parts.append(f"已拉起: {', '.join(started)}")
    if skipped_up:
        parts.append(f"保持已在线: {', '.join(skipped_up)}")
    return {
        "ok": True,
        "started": started,
        "skipped": skipped_up,
        "message": "；".join(parts),
    }
