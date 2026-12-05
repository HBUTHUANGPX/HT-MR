"""Compare native/stock EMR outputs, including schemas and physical error units.

Usage: python compare_cli_outputs.py ORIGINAL.npz NATIVE.npz --report comparison.json
The only storage dtype exception is variable-width Unicode containing serialized
JSON: runtime measurements change the string length even between two Python runs.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np

ANGLE_DEG = 0.001
POSITION_MM = 0.01


def compare_json(reference, native, path=()):
    differences, runtime, numeric_differences = [], [], []
    def visit(a, b, p):
        if isinstance(a, dict) and isinstance(b, dict):
            if a.keys() != b.keys():
                differences.append({"path": ".".join(p), "missing": sorted(a.keys()-b.keys()),
                                    "extra": sorted(b.keys()-a.keys())})
            for key in a.keys() & b.keys():
                visit(a[key], b[key], p+(key,))
        elif isinstance(a, list) and isinstance(b, list):
            if len(a) != len(b):
                differences.append({"path": ".".join(p), "lengths": [len(a), len(b)]})
            for i, (x, y) in enumerate(zip(a, b)):
                visit(x, y, p+(str(i),))
        else:
            key = p[-1] if p else ""
            volatile = (("timing" in p and (key.endswith("_s") or key.endswith("_fps") or key == "fps")) or
                        ("diagnostics" in p and (key.endswith("_s") or key == "peak_rss_gb")) or
                        (len(p) == 1 and key in {"load_s", "build_s", "retarget_wall_s", "solve_s", "compile_s", "solve_fps"}))
            numeric = isinstance(a, (int, float)) and not isinstance(a, bool) and isinstance(b, (int, float)) and not isinstance(b, bool)
            same_type = numeric or type(a) is type(b)
            if not same_type:
                differences.append({"path": ".".join(p), "types": [type(a).__name__, type(b).__name__]})
            elif volatile:
                if numeric and not (math.isfinite(a) and math.isfinite(b)):
                    differences.append({"path": ".".join(p), "error": "nonfinite runtime measurement"})
                runtime.append(".".join(p))
            elif numeric:
                if a != b:
                    numeric_differences.append({"path": ".".join(p), "reference": a, "native": b, "absolute_error": abs(a-b)})
                diagnostic = "diagnostics" in p
                atol = POSITION_MM if diagnostic and "_mm" in key else ANGLE_DEG if diagnostic and "_deg" in key else 1e-8
                if not math.isclose(a, b, rel_tol=1e-8 if diagnostic else 1e-10, abs_tol=atol):
                    differences.append({"path": ".".join(p), "reference": a, "native": b})
            elif a != b:
                differences.append({"path": ".".join(p), "reference": a, "native": b})
    visit(reference, native, path)
    return {"keys_and_value_types_equal": not any("missing" in d or "types" in d or "lengths" in d for d in differences),
            "non_runtime_values_within_tolerance": not differences, "differences": differences,
            "numeric_differences": numeric_differences,
            "runtime_measurement_fields": sorted(runtime)}


def max_abs(x):
    return float(np.max(np.abs(x))) if x.size else 0.


def quaternion_error(a, b):
    a = a / np.linalg.norm(a, axis=-1, keepdims=True)
    b = b / np.linalg.norm(b, axis=-1, keepdims=True)
    b = b * np.where(np.sum(a*b, axis=-1, keepdims=True) < 0, -1., 1.)
    return float(np.max(4*np.arctan2(np.linalg.norm(a-b, axis=-1), np.linalg.norm(a+b, axis=-1)))*180/np.pi)


def pose_errors(a, b):
    delta = a[..., :3, :3] @ np.swapaxes(b[..., :3, :3], -1, -2)
    skew = np.stack((delta[..., 2, 1]-delta[..., 1, 2], delta[..., 0, 2]-delta[..., 2, 0],
                     delta[..., 1, 0]-delta[..., 0, 1]), axis=-1)
    sine = np.linalg.norm(skew, axis=-1)/2
    cosine = np.clip((np.trace(delta, axis1=-2, axis2=-1)-1)/2, -1., 1.)
    return {"position_mm": max_abs(a[..., :3, 3]-b[..., :3, 3])*1000,
            "rotation_deg": float(np.max(np.arctan2(sine, cosine)))*180/np.pi}


def check_relative(value):
    if isinstance(value, dict):
        return all(check_relative(v) for v in value.values())
    if isinstance(value, list):
        return all(check_relative(v) for v in value)
    return not isinstance(value, str) or not (value.startswith("/") or
            (len(value)>2 and value[1] == ":" and value[2] in "/\\"))


def compare_result(reference, native):
    reference, native = Path(reference), Path(native)
    arrays, dtype_exceptions = {}, []
    result = {"reference": str(reference), "native": str(native),
              "thresholds": {"angle_deg": ANGLE_DEG, "position_mm": POSITION_MM}}
    with np.load(reference, allow_pickle=False) as a, np.load(native, allow_pickle=False) as b:
        result["npz_keys_equal"] = set(a.files) == set(b.files)
        if not result["npz_keys_equal"]:
            raise AssertionError((a.files, b.files))
        for key in a.files:
            x, y = a[key], b[key]
            info = {"shape": list(x.shape), "native_shape": list(y.shape),
                    "dtype": str(x.dtype), "native_dtype": str(y.dtype),
                    "shape_equal": x.shape == y.shape, "storage_dtype_equal": x.dtype == y.dtype}
            arrays[key] = info
            assert info["shape_equal"], (key, info)
            if key == "meta_json":
                assert x.dtype.kind == y.dtype.kind == "U"
                info["decoded_json"] = compare_json(json.loads(str(x)), json.loads(str(y)))
                assert info["decoded_json"]["non_runtime_values_within_tolerance"], info
                if x.dtype != y.dtype:
                    dtype_exceptions.append({"key": key, "reason": "Unicode width follows serialized runtime timing values; logical dtype is Unicode in both outputs."})
                continue
            assert info["storage_dtype_equal"], (key, info)
            info["array_equal"] = bool(np.array_equal(x, y))
            if x.dtype.kind not in "fiu":
                assert info["array_equal"], key
                continue
            info["finite"] = bool(np.isfinite(x).all() and np.isfinite(y).all())
            assert info["finite"], key
            info["max_absolute_error"] = max_abs(x-y)
            errors = {}
            if key == "q":
                errors = {"position_mm": max_abs(x[:, :3]-y[:, :3])*1000,
                          "joint_deg": max_abs(x[:, 7:]-y[:, 7:])*180/np.pi,
                          "rotation_deg": quaternion_error(x[:, 3:7], y[:, 3:7])}
            elif key.startswith("extra_floating_q"):
                errors = {"position_mm": max_abs(x[:, :3]-y[:, :3])*1000,
                          "rotvec_component_deg": max_abs(x[:, 3:6]-y[:, 3:6])*180/np.pi,
                          "joint_deg": max_abs(x[:, 6:]-y[:, 6:])*180/np.pi}
            elif x.ndim >= 3 and x.shape[-2:] == (4, 4):
                errors = pose_errors(x, y)
            elif key in {"extra_object_offset", "root_pos"}:
                errors = {"position_mm": max_abs(x-y)*1000}
            elif key == "dof_pos":
                errors = {"joint_deg": max_abs(x-y)*180/np.pi}
            elif key == "root_quat_wxyz":
                errors = {"rotation_deg": quaternion_error(x, y)}
            else:
                assert np.allclose(x, y, rtol=0, atol=1e-12), (key, info)
            for metric, error in errors.items():
                assert error <= (POSITION_MM if metric.endswith("_mm") else ANGLE_DEG), (key, metric, error)
            info["physical_errors"] = errors
    result["arrays"] = arrays
    result["all_storage_dtypes_equal"] = not dtype_exceptions
    result["dtype_exceptions"] = dtype_exceptions
    result["all_non_metadata_dtypes_equal"] = True
    if reference.with_suffix(".json").is_file():
        a = json.loads(reference.with_suffix(".json").read_text())
        b = json.loads(native.with_suffix(".json").read_text())
        result["json"] = compare_json(a, b)
        assert result["json"]["non_runtime_values_within_tolerance"], result["json"]
        result["metadata_paths_relative"] = check_relative(b["meta"]) and check_relative(b["diagnostics"])
        assert result["metadata_paths_relative"]
    result["numerical_tolerances_passed"] = True
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("native", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    report = compare_result(args.reference, args.native)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("Numerical tolerances, keys, shapes and non-metadata dtypes passed.")
    if report["dtype_exceptions"]:
        print("Variable-width JSON Unicode storage:", report["dtype_exceptions"])
