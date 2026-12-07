# Native visualization completion

Port the original dexterous, bimanual and HOI comparison scripts onto the existing deterministic CPU renderer. Keep the existing arithmetic profile and stream video encoding.

1. Add CLI validation tests for all five commands and aliases; demonstrate the missing commands fail before integration.
2. Implement shared dexterous episode/mesh/anchor rendering and bimanual world-space mirroring. Implement HOI comparison panels, evaluation overlays, tracked close-ups and contact sheets separately.
3. Remove visualization forwarding and link the three entrypoints into emr-native. Extend the test-only raw frame observer.
4. Run identical Python/native short-fixture commands, compare raw and decoded pixels, metadata, dimensions, frame counts, concatenation, stills and sheets. Record actual errors and fixture limitations.
5. Run parallel regression without retries, update the parity map, review the diff and create one local commit.

No goal mode, recurring tasks, remote push or changes to unrelated workflows.
