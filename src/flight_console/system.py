"""Drone computer health: CPU, GPU, memory, temperatures, input power, power mode, disk, Wi-Fi,
Tailscale. Everything is read from /proc and /sys (no root); slow commands are cached."""
from __future__ import annotations

import glob
import shutil
import subprocess
import time
from pathlib import Path

import psutil

RECORD_MB_S = 71.0     # 30 Hz recording, four streams, zstd_fast (flight_recorder ADR 0002), dark scene


def _read(path: str) -> str | None:
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


class System:
    def __init__(self, cfg):
        self.cfg = cfg
        self._cache: dict = {}
        psutil.cpu_percent(None)
        gpus = glob.glob("/sys/devices/platform/bus@0/*.gpu/load") + glob.glob("/sys/devices/platform/*gpu*/load")
        self.gpu_load = gpus[0] if gpus else None
        self.power_dir = None
        for d in glob.glob("/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*"):
            for lab in glob.glob(f"{d}/in*_label"):
                if _read(lab) == "VDD_IN":
                    self.power_dir = (d, Path(lab).name.split("_")[0][2:])

    def _cached(self, key: str, ttl: float, fn):
        hit = self._cache.get(key)
        if hit and time.time() - hit[0] < ttl:
            return hit[1]
        try:
            val = fn()
        except Exception:   # noqa: BLE001
            val = None
        self._cache[key] = (time.time(), val)
        return val

    @staticmethod
    def _cmd(*argv: str) -> str | None:
        if not shutil.which(argv[0]):
            return None
        r = subprocess.run(argv, capture_output=True, text=True, timeout=3)
        return r.stdout.strip() if r.returncode == 0 else None

    def wifi(self) -> dict:
        out: dict = {}
        for line in (_read("/proc/net/wireless") or "").splitlines()[2:]:
            parts = line.split()
            if len(parts) >= 4:
                out = {"iface": parts[0].rstrip(":"), "quality": float(parts[2].rstrip(".")),
                       "signal_dbm": float(parts[3].rstrip("."))}
                break
        out["ssid"] = self._cached("ssid", 20, lambda: self._cmd("iwgetid", "-r"))
        return out

    def snapshot(self) -> dict:
        vm = psutil.virtual_memory()
        temps = {}
        for z in glob.glob("/sys/class/thermal/thermal_zone*"):
            name, val = _read(f"{z}/type"), _read(f"{z}/temp")
            if name and val and name.endswith("-thermal"):
                temps[name.replace("-thermal", "")] = round(int(val) / 1000, 1)
        power_w = None
        if self.power_dir:
            d, ch = self.power_dir
            mv, ma = _read(f"{d}/in{ch}_input"), _read(f"{d}/curr{ch}_input")
            if mv and ma:
                power_w = round(int(mv) * int(ma) / 1e6, 1)
        data = self.cfg.flight_data
        du = shutil.disk_usage(data if data.exists() else Path.home())
        gpu = _read(self.gpu_load) if self.gpu_load else None
        return {
            "cpu_pct": psutil.cpu_percent(None),
            "cpu_per_core": psutil.cpu_percent(None, percpu=True),
            "mem_pct": vm.percent, "mem_used_gb": round((vm.total - vm.available) / 1e9, 1),
            "mem_total_gb": round(vm.total / 1e9, 1),
            "gpu_pct": round(int(gpu) / 10, 1) if gpu else None,
            "temps": temps, "temp_max": max(temps.values()) if temps else None,
            "power_w": power_w,
            "power_mode": self._cached("nvp", 60, lambda: (self._cmd("nvpmodel", "-q") or "").splitlines()[0]
                                       .replace("NV Power Mode:", "").strip() or None),
            "disk_free_gb": round(du.free / 1e9, 1), "disk_total_gb": round(du.total / 1e9, 1),
            "record_minutes_left": round(du.free / 1e6 / RECORD_MB_S / 60, 1),
            "wifi": self._cached("wifi", 2, self.wifi),
            "tailscale_ip": self._cached("ts", 60, lambda: (self._cmd("tailscale", "ip", "-4") or "").split("\n")[0] or None),
            "hostname": self._cached("host", 3600, lambda: Path("/etc/hostname").read_text().strip()),
            "uptime_s": round(time.time() - psutil.boot_time()),
            "load": [round(x, 2) for x in psutil.getloadavg()],
        }
