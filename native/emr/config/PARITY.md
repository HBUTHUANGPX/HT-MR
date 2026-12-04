# Configuration parity

The native parser uses the existing ordered `umr::Value`; Python dictionary insertion order is retained without introducing a second JSON library.

Implemented: locomotion base resolution (top-level replacement, depth guard, root-relative base paths), recursive human joint maps including defaults, all locomotion dataclass fields/defaults, source validation, and source-compatible filtering of documentation-only keys. `joint_map` without `base` is deliberately not applied, matching upstream.

Validation on 2026-12-03: all four shipped locomotion configs compare equal field-by-field with `dataclasses.asdict` of the pinned upstream implementation, including SOMA inheritance and disabled rest calibration. External oracle script: `/tmp/htmr-config-oracle.py`; native replay: `replay.cpp`. Native semantic test covers remapping defaults, rest bone keys, ignored note fields, and the no-base edge case.

Not yet implemented here: hand RobotConfig parsing and registered `(human, robot)` name lookup. Numeric JSON inputs are preserved as integer/float values rather than forcibly converting every typed field; consumers must use numeric conversion. Arbitrary malformed-type exception identity and Python float/int coercion are not yet reference-tested. These limits prevent claiming universal parser parity from the four shipped config cases.
