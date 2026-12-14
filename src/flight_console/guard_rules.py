"""The guard's rules as set from the console: read, change, keep every version.

The rules file the guard runs on lives in `<state>/guard/rules.yaml` (first copied from
`vsa_guard.rules` in the config, else vsa_guard's reviewed `config/rules.yaml`, which is not
modified). A change is checked by vsa_guard itself (`vsa-guard rules --json`, the same loader the
monitor uses) before it replaces the file; the previous file is kept in `history/` with who changed
it and when, so every flight's rules can be traced. Changes are refused while PX4 is armed, and when
someone else changed the rules since the page read them (version check).
"""
from __future__ import annotations

import hashlib
import json
import math
import shutil
import subprocess
import threading
import time
from pathlib import Path

import yaml

from .proc import clean_env

MAX_RULES = 40
MAX_TEXT = 200


class RulesConflict(RuntimeError):
    pass


class RulesLocked(RuntimeError):
    pass


def _version(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()[:10]


class GuardRules:
    def __init__(self, cfg, events, is_armed=lambda: False):
        self.cfg, self.events, self.is_armed = cfg, events, is_armed
        self.exe = str(cfg.workspace / "vsa_guard" / ".venv" / "bin" / "vsa-guard")
        self.default = (Path(cfg["vsa_guard"]["rules"]).expanduser() if cfg["vsa_guard"].get("rules")
                        else cfg.workspace / "vsa_guard" / "config" / "rules.yaml")
        self.dir = cfg.state_dir / "guard"
        self.file = self.dir / "rules.yaml"
        self.history = self.dir / "history"
        self.log = self.dir / "changes.jsonl"
        self._lock = threading.Lock()

    # ---- reading --------------------------------------------------------------------------------
    def ensure(self) -> Path:
        """The active rules file, created from the default on first use."""
        if not self.file.exists() and self.default.exists():
            self.history.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(self.default, self.file)
            self._log({"t": time.time(), "who": "console", "action": "initial", "from": str(self.default),
                       "version": self.version()})
        return self.file

    def version(self) -> str | None:
        try:
            return _version(self.file.read_bytes())
        except OSError:
            return None

    def check(self, path: Path) -> dict:
        """vsa_guard's verdict on a rules file: {"ok", "rules" | "error", "schema"}."""
        try:
            p = subprocess.run([self.exe, "rules", "--rules", str(path), "--json"], capture_output=True,
                               text=True, timeout=30, env=clean_env())
            return json.loads(p.stdout.strip().splitlines()[-1])
        except (OSError, subprocess.SubprocessError, ValueError, IndexError) as exc:
            return {"ok": False, "error": f"vsa-guard could not check the rules: {exc}", "schema": None}

    def get(self) -> dict:
        self.ensure()
        out = self.check(self.file)
        out.update(version=self.version(), file=str(self.file), default=str(self.default),
                   editable=not self.is_armed(), changes=self.changes(8))
        return out

    def changes(self, n: int = 20) -> list:
        try:
            lines = self.log.read_text().splitlines()[-n:]
        except OSError:
            return []
        return [json.loads(x) for x in reversed(lines) if x.strip()]

    # ---- changing -------------------------------------------------------------------------------
    def save(self, rules: list, base_version: str | None, who: str, note: str = "") -> dict:
        return self._replace(self._to_yaml(self._clean(rules), who, note), base_version, who, "edit", note)

    def restore_default(self, base_version: str | None, who: str) -> dict:
        if not self.default.exists():
            raise FileNotFoundError(self.default)
        return self._replace(self.default.read_text(), base_version, who, "default", f"from {self.default}")

    def _replace(self, text: str, base_version: str | None, who: str, action: str, note: str) -> dict:
        if self.is_armed():
            raise RulesLocked("PX4 is armed: the guard's rules can be changed only while disarmed")
        with self._lock:
            self.ensure()
            old = self.version()
            if base_version != old:
                raise RulesConflict("the rules were changed meanwhile (another page?): reload them and edit again")
            tmp = self.dir / ".rules.new.yaml"
            tmp.write_text(text)
            verdict = self.check(tmp)
            if not verdict.get("ok"):
                tmp.unlink(missing_ok=True)
                raise ValueError(verdict.get("error") or "rules refused by vsa-guard")
            before = self.check(self.file).get("rules") or []
            self.history.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y-%m-%d_%H%M%S")
            if self.file.exists():
                shutil.copyfile(self.file, self.history / f"{stamp}_{old}.yaml")
            tmp.replace(self.file)
            new = self.version()
            summary = diff(before, verdict["rules"])
            self._log({"t": time.time(), "who": who, "action": action, "note": note[:MAX_TEXT],
                       "from_version": old, "version": new, "summary": summary})
        self.events.add("guard", f"rules changed by {who}: {'; '.join(summary) or 'no change'} (v{new})", "warning")
        return self.get()

    def _log(self, entry: dict) -> None:
        self.dir.mkdir(parents=True, exist_ok=True)
        with self.log.open("a") as fh:
            fh.write(json.dumps(entry) + "\n")

    @staticmethod
    def _clean(rules) -> list:
        """Shape and size only; what is allowed is vsa_guard's decision (check())."""
        if not isinstance(rules, list) or not rules:
            raise ValueError("no rules given")
        if len(rules) > MAX_RULES:
            raise ValueError(f"at most {MAX_RULES} rules")
        out = []
        for i, r in enumerate(rules, 1):
            if not isinstance(r, dict):
                raise ValueError(f"rule {i}: not an object")
            metric, op, tier = (str(r.get(k, "")).strip() for k in ("metric", "operator", "tier"))
            text = " ".join(str(r.get("text") or "").split())[:MAX_TEXT]
            value = r.get("value")
            if metric == "turn":
                value = str(value).strip().lower()
            else:
                try:
                    value = float(value)
                except (TypeError, ValueError):
                    raise ValueError(f"rule {i} ({text or metric}): the value must be a number") from None
                if not math.isfinite(value):
                    raise ValueError(f"rule {i} ({text or metric}): the value must be a finite number")
            out.append({"text": text or default_text(metric, op, value), "metric": metric, "operator": op,
                        "value": value, "tier": tier or "absolute"})
        return out

    @staticmethod
    def _to_yaml(rules: list, who: str, note: str) -> str:
        head = (f"# vsa_guard rules, set in flight_console by {who} on {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
                + (f"# note: {' '.join(note.split())[:MAX_TEXT]}\n" if note.strip() else "")
                + "# Units: altitude m (above home), speed m/s (horizontal), dwell s, attitude deg, obstacle m.\n")
        return head + yaml.safe_dump({"rules": rules}, sort_keys=False, allow_unicode=True)


def default_text(metric: str, op: str, value) -> str:
    v = f"{value:g}" if isinstance(value, float) else str(value)
    known = {("altitude", "min"): f"Stay above {v} m altitude", ("altitude", "max"): f"Stay below {v} m altitude",
             ("speed", "max"): f"Do not exceed {v} m/s speed", ("speed", "min"): f"Keep speed above {v} m/s",
             ("turn", "forbid"): f"No {v} turns",
             ("dwell", "max"): f"Do not stay in one place for more than {v} s",
             ("attitude", "max"): f"Keep pitch and roll within {v} degrees",
             ("obstacle_distance", "min"): f"Keep at least {v} m from obstacles"}
    return known.get((metric, op), f"{metric} {op} {v}")


def diff(before: list, after: list) -> list:
    """Short, readable changes: by metric+operator (what a rule checks)."""
    key = lambda r: (r["metric"], r["operator"], r["value"] if r["metric"] == "turn" else None)  # noqa: E731
    b, a = {key(r): r for r in before}, {key(r): r for r in after}
    out = []
    for k, r in a.items():
        if k not in b:
            out.append(f"added {r['checks']} ({r['tier']})")
        elif (b[k]["value"], b[k]["tier"], b[k]["text"]) != (r["value"], r["tier"], r["text"]):
            parts = []
            if b[k]["value"] != r["value"]:
                parts.append(f"{b[k]['checks']} → {r['value']}")
            if b[k]["tier"] != r["tier"]:
                parts.append(f"{r['checks']} tier {b[k]['tier']} → {r['tier']}")
            if b[k]["text"] != r["text"] and not parts:
                parts.append(f"{r['checks']} description")
            out += parts
    out += [f"removed {r['checks']}" for k, r in b.items() if k not in a]
    return out
