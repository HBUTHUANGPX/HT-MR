# Sphere/links numerical evidence

See `../../design/ubuntu-sphere-numerics.md`. `rows-final.json` is the explicit compiled 43-case pass; `rows-final-eager.json` is the retained eager failure. `zero-red.json` demonstrates the additional full-QP regression fails without the offset accumulator fix. `full-qp-native-final.json` is an independent 16-state check. Trajectory comparisons remain non-exact.

All Python generators/probes are external; their absolute paths, sizes and SHA256 are in `external-artifacts.json`. No Python source is embedded or renamed here. `source-final.json` and `snapshot-verification.json` identify the frozen tested source and separately recorded main dependency updates.
