`hand_first.json` preserves all 124 defaults and their order from the original
EMR commit 67ad41c3997b810b0a6b779155f7d9dd57928074,
`extreme_motion_retargeting/tasks/hoi/config.py::HOIConfig`.
The native loader resolves null `hand` and `body_config` from the combined robot
configuration and rejects unknown override keys or conflicting hand identity.

Source SHA256: 0342263ada8f7460cddeeaa64229294da646035b22aa6f90aa9c139de6c71aa7.
JSON SHA256: dd26852917efae4a1d8bb896c7cab818acaf569dbd42079163ea1bfa376d191e.
