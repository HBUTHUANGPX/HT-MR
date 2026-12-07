# Savitzky-Golay trajectory oracle fixture

Frozen outside the repository by `/home/ubuntu/HPX_LOCO_2/htmr-oracle/dexterous-filter/freeze.py`, using original EMR commit 67ad41c and its `savgol_trajectory`, SciPy `Rotation`, and `scipy.signal.savgol_filter` on Ubuntu x86_64. No Python source/runtime is needed by the native test. Fixture format: `HTSGF001`, u32 case count, then per case six u32 fields (T, columns, window, order, mode id, frame flag), followed by little-endian float64 row-major q, optional T×3×3 R and T×3 p, then T×columns expected output. Mode ids 0..4: interp, mirror, nearest, constant, wrap.

{
  "oracle": "original EMR 67ad41c; SciPy Rotation + scipy.signal.savgol_filter; NumPy float64",
  "cases": [
    {
      "name": "empty",
      "frames": 0,
      "columns": 8,
      "window": 15,
      "order": 3,
      "mode": "interp",
      "frame": false,
      "input_shape": [
        0,
        8
      ],
      "output_shape": [
        0,
        8
      ]
    },
    {
      "name": "short_noop",
      "frames": 4,
      "columns": 8,
      "window": 15,
      "order": 3,
      "mode": "interp",
      "frame": false,
      "input_shape": [
        4,
        8
      ],
      "output_shape": [
        4,
        8
      ]
    },
    {
      "name": "single_noop",
      "frames": 1,
      "columns": 8,
      "window": 1,
      "order": 0,
      "mode": "interp",
      "frame": false,
      "input_shape": [
        1,
        8
      ],
      "output_shape": [
        1,
        8
      ]
    },
    {
      "name": "modes_interp",
      "frames": 19,
      "columns": 8,
      "window": 7,
      "order": 2,
      "mode": "interp",
      "frame": false,
      "input_shape": [
        19,
        8
      ],
      "output_shape": [
        19,
        8
      ]
    },
    {
      "name": "modes_mirror",
      "frames": 19,
      "columns": 8,
      "window": 7,
      "order": 2,
      "mode": "mirror",
      "frame": false,
      "input_shape": [
        19,
        8
      ],
      "output_shape": [
        19,
        8
      ]
    },
    {
      "name": "modes_nearest",
      "frames": 19,
      "columns": 8,
      "window": 7,
      "order": 2,
      "mode": "nearest",
      "frame": false,
      "input_shape": [
        19,
        8
      ],
      "output_shape": [
        19,
        8
      ]
    },
    {
      "name": "modes_constant",
      "frames": 19,
      "columns": 8,
      "window": 7,
      "order": 2,
      "mode": "constant",
      "frame": false,
      "input_shape": [
        19,
        8
      ],
      "output_shape": [
        19,
        8
      ]
    },
    {
      "name": "modes_wrap",
      "frames": 19,
      "columns": 8,
      "window": 7,
      "order": 2,
      "mode": "wrap",
      "frame": false,
      "input_shape": [
        19,
        8
      ],
      "output_shape": [
        19,
        8
      ]
    },
    {
      "name": "moving_object",
      "frames": 31,
      "columns": 9,
      "window": 9,
      "order": 3,
      "mode": "interp",
      "frame": true,
      "input_shape": [
        31,
        9
      ],
      "output_shape": [
        31,
        9
      ]
    },
    {
      "name": "axis_angle_turns",
      "frames": 27,
      "columns": 8,
      "window": 9,
      "order": 3,
      "mode": "interp",
      "frame": false,
      "input_shape": [
        27,
        8
      ],
      "output_shape": [
        27,
        8
      ]
    }
  ],
  "fixture": "savgol-trajectory-original-linux.bin",
  "bytes": 23948,
  "sha256": "da7d7ee0d8297b81753a37131e5a36401718f0aeb49540a347e405dd070b75ca",
  "scipy": "1.18.1",
  "numpy": "2.5.5"
}
