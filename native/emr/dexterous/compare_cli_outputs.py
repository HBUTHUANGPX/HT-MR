"""Test-only stock/native dexterous differential report; never used by production.

Checks every array, JSON key and value type, then trajectories in physical units
and metric values at 1e-4. Runtime measurements and source fingerprints are
reported separately. Unicode storage width follows the actual serialized JSON.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np


def maxabs(a):
    return float(np.max(np.abs(a))) if a.size else 0.0


def volatile(path):
    key = path[-1] if path else ""
    derived_fps = (path and path[0] == "fps") or (key == "fps" and ("methods" in path or "timing" in path))
    return (derived_fps or "timing" in path and (key.endswith("_s") or key in {"fps", "seconds_per_frame", "solve_s_last_round"})
            or key in {"seconds", "solve_seconds", "anchor_seconds", "load_seconds",
                       "clip_seconds", "score_seconds", "anchor_cache_hit", "code", "settings_key"})


def compare_json(a, b, path=()):
    schema, values, runtime = [], [], []

    def visit(x, y, p):
        where = ".".join(p)
        if isinstance(x, dict) and isinstance(y, dict):
            if x.keys() != y.keys():
                schema.append({"path": where, "missing": sorted(x.keys()-y.keys()),
                               "extra": sorted(y.keys()-x.keys())})
            for k in x.keys() & y.keys():
                visit(x[k], y[k], p+(k,))
        elif isinstance(x, list) and isinstance(y, list):
            if len(x) != len(y):
                schema.append({"path": where, "lengths": [len(x), len(y)]})
            for i, (u, v) in enumerate(zip(x, y)):
                visit(u, v, p+(str(i),))
        else:
            num = (isinstance(x, (int, float)) and not isinstance(x, bool)
                   and isinstance(y, (int, float)) and not isinstance(y, bool))
            if not num and type(x) is not type(y):
                schema.append({"path": where, "types": [type(x).__name__, type(y).__name__]})
            elif volatile(p):
                runtime.append({"path": where, "reference": x, "native": y})
            elif num:
                if not ((math.isnan(x) and math.isnan(y)) or x == y or math.isclose(x, y, rel_tol=1e-8, abs_tol=1e-4)):
                    values.append({"path": where, "reference": x, "native": y, "error": abs(x-y)})
            elif x != y:
                values.append({"path": where, "reference": x, "native": y})
    visit(a, b, path)
    return {"schema_equal": not schema, "values_within_tolerance": not values,
            "schema_differences": schema, "value_differences": values,
            "runtime_and_source_fields": runtime}


def compare_clip(reference, native):
    reference, native = Path(reference), Path(native)
    result = {"clip": reference.stem, "arrays": {}, "dtype_exceptions": []}
    with np.load(reference, allow_pickle=False) as a, np.load(native, allow_pickle=False) as b:
        result["keys_equal"] = set(a.files) == set(b.files)
        result["missing"] = sorted(set(a.files)-set(b.files))
        result["extra"] = sorted(set(b.files)-set(a.files))
        for key in sorted(set(a.files) & set(b.files)):
            x, y = a[key], b[key]
            r = {"reference_shape": list(x.shape), "native_shape": list(y.shape),
                 "reference_dtype": str(x.dtype), "native_dtype": str(y.dtype),
                 "shape_equal": x.shape == y.shape, "dtype_equal": x.dtype == y.dtype}
            result["arrays"][key] = r
            if not r["shape_equal"]:
                continue
            if key == "meta" or key.endswith(("_meta", "_info", "_lists")):
                r["decoded_json"] = compare_json(json.loads(str(x)), json.loads(str(y)), (key,))
                if not r["dtype_equal"] and x.dtype.kind == y.dtype.kind == "U":
                    result["dtype_exceptions"].append({"key": key, "reason": "JSON string width reflects runtime metadata"})
                continue
            if x.dtype.kind in "fiu" and y.dtype.kind in "fiu":
                r["finite"] = bool(np.isfinite(x).all() and np.isfinite(y).all())
                r["max_absolute_error"] = maxabs(x.astype(float)-y.astype(float))
                r["mean_absolute_error"] = float(np.mean(np.abs(x.astype(float)-y.astype(float)))) if x.size else 0.0
                r["bit_exact_ratio"] = (float(np.mean(np.all(x.reshape(-1).view(np.uint8).reshape(-1, x.dtype.itemsize) == y.reshape(-1).view(np.uint8).reshape(-1, y.dtype.itemsize), axis=1)))
                                        if x.size and x.dtype == y.dtype else 1.0 if not x.size else 0.0)
                if key.startswith("q_"):
                    r["position_mm"] = maxabs(x[:, :3]-y[:, :3])*1000
                    r["angle_deg"] = maxabs(x[:, 3:]-y[:, 3:])*180/np.pi
                    r["position_mm_mean"] = float(np.mean(np.abs(x[:, :3]-y[:, :3])))*1000
                    r["angle_deg_mean"] = float(np.mean(np.abs(x[:, 3:]-y[:, 3:])))*180/np.pi
                    r["within_tolerance"] = r["position_mm"] <= .01 and r["angle_deg"] <= .001
                elif key.startswith("metrics_"):
                    r["within_tolerance"] = r["max_absolute_error"] <= 1e-4
                else:
                    r["within_tolerance"] = r["max_absolute_error"] <= 1e-8
            else:
                r["equal"] = bool(np.array_equal(x, y))
    result["row"] = compare_json(json.loads(reference.with_suffix(".json").read_text()),
                                 json.loads(native.with_suffix(".json").read_text()))
    result["passed"] = result["keys_equal"] and result["row"]["schema_equal"] and result["row"]["values_within_tolerance"]
    exceptions = {e["key"] for e in result["dtype_exceptions"]}
    for key, r in result["arrays"].items():
        result["passed"] &= (r["shape_equal"] and (r["dtype_equal"] or key in exceptions)
                             and r.get("finite", True) and r.get("within_tolerance", True) and r.get("equal", True))
        if "decoded_json" in r:
            result["passed"] &= r["decoded_json"]["schema_equal"] and r["decoded_json"]["values_within_tolerance"]
    return result


def main():
    p = argparse.ArgumentParser(__doc__)
    p.add_argument("reference", type=Path)
    p.add_argument("native", type=Path)
    p.add_argument("--report", required=True, type=Path)
    a = p.parse_args()
    report = compare_clip(a.reference, a.native)
    a.report.write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps({"clip": report["clip"], "passed": report["passed"]}))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
