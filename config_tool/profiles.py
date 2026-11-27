"""Motor profiles: load, validate, compare, import and export.

A profile is data only. See motor_profiles/builtin/ for the format.
"""
from __future__ import annotations

import json
import math
import pathlib
import re
from dataclasses import dataclass

from config_tool.registry import BUS_MAX_LIMIT_V, BUS_MIN_LIMIT_V, BY_KEY, GROUPS, cross_check
from config_tool.safety.limits import MAX_PRESET_SPEED_DPS, kt_nm_per_amp

SCHEMA = 1
MAX_BYTES = 64 * 1024
REQUIRED_GROUPS = ("motor", "calibration", "motor_encoder", "dc_bus", "startup")
TOP_KEYS = {"schema", "name", "driver", "firmware", "notes", "supply", "settings", "motion"}
# The optional "motion" block: limits for the Motion tab.
MOTION_REQUIRED = {"max_speed_dps", "max_torque_nm"}
MOTION_OPTIONAL = {"velocity_integrator"}
DRIVER_NAME = "NDrive Z1"
PROFILE_DIR = pathlib.Path(__file__).resolve().parent / "motor_profiles"
BUILTIN_DIR, USER_DIR = PROFILE_DIR / "builtin", PROFILE_DIR / "user"
DEFAULT_ID = "ndrive_z1_5010_360kv"
ID_RE = re.compile(r"^[a-z0-9_]{1,60}$")


class ProfileError(ValueError):
    def __init__(self, errors: list[str]):
        super().__init__("; ".join(errors))
        self.errors = errors


@dataclass(frozen=True)
class Profile:
    id: str
    data: dict  # validated and normalised
    builtin: bool = False

    @property
    def name(self) -> str:
        return self.data["name"]

    @property
    def settings(self) -> dict:
        return self.data["settings"]

    @property
    def supply(self) -> tuple[float, float]:
        return self.data["supply"]["min_v"], self.data["supply"]["max_v"]

    @property
    def motion(self) -> dict | None:
        """The preset's motion limits, or None to use the defaults."""
        return self.data.get("motion")


def _no_duplicates(pairs):
    keys = [k for k, _ in pairs]
    dup = sorted({k for k in keys if keys.count(k) > 1})
    if dup:
        raise ProfileError([f"duplicate keys: {dup}"])
    return dict(pairs)


def _reject_constant(name):
    raise ProfileError([f"{name} is not allowed"])


def parse(text: str) -> dict:
    if len(text.encode("utf-8")) > MAX_BYTES:
        raise ProfileError([f"file is larger than {MAX_BYTES} bytes"])
    try:
        data = json.loads(text, object_pairs_hook=_no_duplicates, parse_constant=_reject_constant)
    except ProfileError:
        raise
    except (json.JSONDecodeError, RecursionError) as e:
        raise ProfileError([f"not valid JSON: {e}"]) from e
    return validate(data)


def validate_values(settings: dict) -> tuple[dict, list[str]]:
    """Check {group: {field: value}}; every group given must be complete."""
    errors: list[str] = []
    out: dict = {}
    if not isinstance(settings, dict):
        return {}, ["settings must be an object"]
    for key in settings:
        if key not in BY_KEY:
            errors.append(f"unknown setting group '{str(key)[:40]}'")
    for g in GROUPS:  # registry order = apply order
        if g.key not in settings:
            continue
        values = settings[g.key]
        if not isinstance(values, dict):
            errors.append(f"{g.key} must be an object")
            continue
        wanted = [f.key for f in g.fields]
        for k in values:
            if k not in wanted:
                errors.append(f"{g.key}: unknown field '{str(k)[:40]}'")
        group_out = {}
        for f in g.fields:
            if f.key not in values:
                errors.append(f"{g.key}.{f.key} is missing")
                continue
            try:
                group_out[f.key] = f.check(values[f.key])
            except (ValueError, OverflowError) as e:
                errors.append(f"{g.key}.{f.key} {e}")
        if len(group_out) == len(g.fields):
            out[g.key] = group_out
    return out, errors


def _number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and -1e12 < v < 1e12 and math.isfinite(v)


def max_torque_nm(motor: dict) -> float:
    """The torque the motor settings' current limit can produce."""
    return motor["current_limit_a"] * kt_nm_per_amp(motor["kv"])


def validate_motion(motion, settings: dict) -> list[str]:
    if not (isinstance(motion, dict) and MOTION_REQUIRED <= set(motion) <= MOTION_REQUIRED | MOTION_OPTIONAL):
        return [f"motion must have {', '.join(sorted(MOTION_REQUIRED))} and optionally "
                f"{', '.join(sorted(MOTION_OPTIONAL))}"]
    bad = [f"motion.{k} must be a number" for k, v in motion.items() if not _number(v)]
    if bad:
        return bad
    errors = []
    if not 1.0 <= motion["max_speed_dps"] <= MAX_PRESET_SPEED_DPS:
        errors.append(f"motion.max_speed_dps must be from 1 to {MAX_PRESET_SPEED_DPS:g}")
    if not motion["max_torque_nm"] > 0:
        errors.append("motion.max_torque_nm must be above 0")
    elif "motor" in settings and motion["max_torque_nm"] > max_torque_nm(settings["motor"]) + 1e-9:
        errors.append(f"motion.max_torque_nm is more than the current limit can produce "
                      f"({max_torque_nm(settings['motor']):.4g} Nm)")
    integrator = BY_KEY["velocity_gains"].fields[1]
    if "velocity_integrator" in motion and not integrator.min <= motion["velocity_integrator"] <= integrator.max:
        errors.append(f"motion.velocity_integrator must be from {integrator.min:g} to {integrator.max:g}")
    return errors


def validate(data) -> dict:
    if not isinstance(data, dict):
        raise ProfileError(["profile must be a JSON object"])
    errors = [f"unknown key '{str(k)[:40]}'" for k in data if k not in TOP_KEYS]
    if data.get("schema") != SCHEMA or isinstance(data.get("schema"), bool):
        errors.append(f"schema must be {SCHEMA}")
    name = data.get("name")
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80:
        errors.append("name must be 1 to 80 characters")
    if data.get("driver") != DRIVER_NAME:
        errors.append(f"driver must be '{DRIVER_NAME}'")
    fw = data.get("firmware")
    if not (isinstance(fw, list) and fw and all(isinstance(x, str) and len(x) <= 20 for x in fw)):
        errors.append("firmware must be a non-empty list of version strings")
    notes = data.get("notes", "")
    if not isinstance(notes, str) or len(notes) > 2000:
        errors.append("notes must be text of at most 2000 characters")

    settings, setting_errors = validate_values(data.get("settings"))
    errors += setting_errors
    if isinstance(data.get("settings"), dict):
        errors += [f"setting group '{k}' is required" for k in REQUIRED_GROUPS if k not in data["settings"]]
    errors += cross_check(settings)
    if "motion" in data:
        errors += validate_motion(data["motion"], settings)

    supply = data.get("supply")
    if not (isinstance(supply, dict) and set(supply) == {"min_v", "max_v"}
            and _number(supply["min_v"]) and _number(supply["max_v"])):
        errors.append("supply must be {min_v, max_v}")
    else:
        lo, hi = supply["min_v"], supply["max_v"]
        if not BUS_MIN_LIMIT_V <= lo < hi <= BUS_MAX_LIMIT_V:
            errors.append(f"supply window must satisfy {BUS_MIN_LIMIT_V} <= min_v < max_v <= {BUS_MAX_LIMIT_V}")
        elif "dc_bus" in settings:
            bus = settings["dc_bus"]
            if lo < bus["undervoltage_v"] or hi > bus["overvoltage_v"]:
                errors.append("supply window must lie inside the bus voltage trip levels")
    if errors:
        raise ProfileError(errors)
    out = {"schema": SCHEMA, "name": name.strip(), "driver": DRIVER_NAME, "firmware": list(fw), "notes": notes,
           "supply": {"min_v": float(supply["min_v"]), "max_v": float(supply["max_v"])}, "settings": settings}
    if "motion" in data:
        out["motion"] = {k: float(v) for k, v in data["motion"].items()}
    return out


def load_file(path: pathlib.Path, builtin: bool = False) -> Profile:
    if not ID_RE.match(path.stem):
        raise ProfileError([f"file name '{path.name}' must use a-z, 0-9 and _"])
    if path.stat().st_size > MAX_BYTES:
        raise ProfileError([f"file is larger than {MAX_BYTES} bytes"])
    return Profile(path.stem, parse(path.read_text(encoding="utf-8")), builtin)


def load_all(builtin_dir=BUILTIN_DIR, user_dir=USER_DIR) -> tuple[dict[str, Profile], list[str]]:
    """All valid profiles by id, plus a message for each file that was skipped."""
    found: dict[str, Profile] = {}
    problems: list[str] = []
    for directory, builtin in ((builtin_dir, True), (user_dir, False)):
        for path in sorted(pathlib.Path(directory).glob("*.json")):
            try:
                p = load_file(path, builtin)
            except (ProfileError, OSError, UnicodeDecodeError) as e:
                problems.append(f"{path.name}: {e}")
                continue
            if p.id in found:
                problems.append(f"{path.name}: id already used by a built-in profile")
                continue
            found[p.id] = p
    return found, problems


def load_builtin(profile_id: str = DEFAULT_ID) -> Profile:
    return load_file(BUILTIN_DIR / f"{profile_id}.json", builtin=True)


def slug(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")[:60] or "profile"


def dumps(data: dict) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def import_profile(text: str, builtin_dir=BUILTIN_DIR, user_dir=USER_DIR) -> Profile:
    """Validate and store a profile under the user folder. Never overwrites."""
    data = parse(text)
    pid = slug(data["name"])
    user_dir = pathlib.Path(user_dir)
    if (pathlib.Path(builtin_dir) / f"{pid}.json").exists() or (user_dir / f"{pid}.json").exists():
        raise ProfileError([f"a profile named '{pid}' already exists; change \"name\" in the file"])
    user_dir.mkdir(parents=True, exist_ok=True)
    with (user_dir / f"{pid}.json").open("x", encoding="utf-8") as f:
        f.write(dumps(data))
    return Profile(pid, data, builtin=False)


def export(current: dict, name: str, supply: tuple[float, float], firmware: str, notes: str = "",
           motion: dict | None = None) -> dict:
    """Build a validated profile from settings read off the driver."""
    return validate({**({} if motion is None else {"motion": dict(motion)}),
        "schema": SCHEMA, "name": name, "driver": DRIVER_NAME, "firmware": [firmware], "notes": notes,
        "supply": {"min_v": supply[0], "max_v": supply[1]},
        "settings": {k: dict(v) for k, v in current.items()},
    })


def to_settings(profile: Profile) -> list[dict]:
    """The set/args/get/expect rows that config_tool/driver/setup_driver.py applies and checks."""
    rows = []
    for g in GROUPS:
        if g.key not in profile.settings:
            continue
        values = profile.settings[g.key]
        setter, args = g.call(values)
        rows.append({"group": g.key, "set": setter, "args": args, "get": g.getter,
                     "expect": g.expect(values), "abs_tol": g.abs_tol})
    return rows


def values_match(group_key: str, want: dict, got: dict) -> bool:
    g = BY_KEY[group_key]
    expect = g.expect(want)
    actual = [got[f.key] for f in g.fields]
    for w, a in zip(expect, actual):
        if isinstance(w, bool) or isinstance(a, bool):
            if bool(w) != bool(a):
                return False
        elif not math.isclose(w, a, rel_tol=1e-3, abs_tol=g.abs_tol):
            return False
    return True


def diff(wanted: dict, current: dict) -> list[str]:
    """Group keys in `wanted` whose driver values differ (or could not be read)."""
    return [g.key for g in GROUPS
            if g.key in wanted and (g.key not in current or not values_match(g.key, wanted[g.key], current[g.key]))]
