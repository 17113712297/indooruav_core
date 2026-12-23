"""Persistent indoor inspection settings; no ROS parameters or hardware operations."""
import fcntl
import os
import re
import stat
import tempfile
from decimal import Decimal
from pathlib import Path
import yaml

FIELDS = {"xy_speed_mps": ("0.1", "2", "0.1"), "z_speed_mps": ("0.05", "1", "0.05"),
          "yaw_speed_dps": ("2", "40", "2")}
PREFIX = ("indooruav_waypoint", "waypoint_tracker", "parameters")
NUM = re.compile(r"(?:0|[1-9][0-9]{0,2})(?:\.[0-9]{1,6})?")

def _value(key, text):
    if key not in FIELDS or not NUM.fullmatch(text):
        raise ValueError("invalid numeric field")
    value = Decimal(text)
    lo, hi, step = map(Decimal, FIELDS[key])
    if not lo <= value <= hi or (value - lo) % step:
        raise ValueError("value outside supported slider grid")
    return format(value.normalize(), "f")

def _child(node, key):
    if not isinstance(node, yaml.MappingNode):
        raise ValueError("mapping required")
    matches = [val for name, val in node.value if isinstance(name, yaml.ScalarNode) and name.value == key]
    if len(matches) != 1:
        raise ValueError("missing or duplicate setting")
    return matches[0]

def _parse(text):
    node = yaml.compose(text, Loader=yaml.SafeLoader)
    for name in PREFIX:
        node = _child(node, name)
    values, spans = {}, {}
    for key in FIELDS:
        val = _child(node, key)
        if not isinstance(val, yaml.ScalarNode) or val.tag not in (
                "tag:yaml.org,2002:float","tag:yaml.org,2002:int"):
            raise ValueError("numeric scalar required")
        a, b = val.start_mark.index, val.end_mark.index
        if text[a:b] != val.value:
            raise ValueError("ambiguous scalar")
        values[key] = _value(key, val.value)
        spans[key] = (a, b)
    return values, spans

def _read(path):
    if path.is_symlink() or not stat.S_ISREG(path.stat().st_mode) or path.stat().st_size > 1024 * 1024:
        raise ValueError("unexpected configuration file")
    return path.read_bytes().decode("utf-8")

def edit_text(path, transform):
    """Serialize cooperating writers (including existing route-filename edits), preserve mode and CRLF."""
    path = Path(path)
    flags = os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW
    with os.fdopen(os.open(str(path) + ".edit.lock", flags, 0o600), "r+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        old = _read(path)
        updated = transform(old)
        if updated != old:
            tmp = None
            try:
                with tempfile.NamedTemporaryFile(dir=str(path.parent), delete=False) as stream:
                    tmp = Path(stream.name)
                    os.fchmod(stream.fileno(), stat.S_IMODE(path.stat().st_mode))
                    stream.write(updated.encode("utf-8")); stream.flush(); os.fsync(stream.fileno())
                if _read(tmp) != updated or _read(path) != old:
                    raise ValueError("concurrent change or temporary verification failed")
                os.replace(tmp, path)
            finally:
                if tmp is not None and tmp.exists():
                    tmp.unlink()
        actual = _read(path)
        if actual != updated:
            raise ValueError("saved data not confirmed")
        return actual

def handle(path, payload):
    """Fixed path is supplied by the server, never by the wire request."""
    path = Path(path)
    parts = payload.split("|") if isinstance(payload, str) and len(payload) <= 96 else []
    token = parts[0] if parts and re.fullmatch(r"[0-9a-f]{16}", parts[0]) else None
    prefix = "cruise_speeds=" + (token or "invalid") + "|"
    try:
        if token is None: raise ValueError("request id required")
        if parts[1:] == ["read"]:
            actual = _read(path)
        elif len(parts) == 4 and parts[1] == "set":
            key, requested = parts[2], _value(parts[2], parts[3])
            def update(old):
                current, spans = _parse(old)
                if current[key] == requested: return old
                a, b = spans[key]
                candidate = old[:a] + requested + old[b:]
                # Prove that the single scalar edit has the desired parsed meaning.
                # Reject aliases on the edited branch, which could update a second mapping.
                original = yaml.safe_load(old)
                expected = dict(original)
                parent, source = expected, original
                for name in PREFIX:
                    parent[name] = dict(source[name])
                    parent, source = parent[name], source[name]
                parent[key] = float(requested)
                if yaml.safe_load(candidate) != expected:
                    raise ValueError("ambiguous or unintended settings change")
                _parse(candidate)
                return candidate
            actual = edit_text(path, update)
        else:
            raise ValueError("unexpected operation")
        values, _ = _parse(actual)
        if parts[1] == "set" and values[parts[2]] != _value(parts[2], parts[3]):
            raise ValueError("readback mismatch")
        return True, prefix + "ok|" + "|".join(values[k] for k in FIELDS)
    except (OSError, UnicodeError, ValueError, TypeError, KeyError, yaml.YAMLError):
        return False, prefix + "error"
