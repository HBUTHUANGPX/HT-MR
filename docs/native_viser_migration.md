# Native Viser migration — component checkpoint

This checkpoint implements C++ server-side components; it does **not** enable the public Viser viewer or complete the full workflow migration. The browser's existing JavaScript remains unchanged. Python scripts under `scripts/benchmarks/native_workflow` are offline differential oracles/code generators, not runtime components.

Reference: the frozen UMR checkout on the RTX 4060 host, installed Viser 1.1.1, NumPy 1.26.4, trimesh 5.2.2, MuJoCo 3.3.7. Numerical targets disable contraction/fast math. Evidence is in `docs/native_full_evidence/viser/`.

| Component | Implemented behavior | Verified boundary |
|---|---|---|
| Wire codec | MessagePack, hybrid zstd/raw-array windows, UTF-8 and malformed-input checks | 67 metadata byte comparisons, 5 hybrid windows, 3 inbound binary cases, 11 rejects. Compressed zstd stream bytes are not required equal across library versions; decoded metadata and raw bytes are equal. Outgoing inline bytes remain pending. |
| Transport | Native Boost.Beast HTTP/static gzip and WebSocket version negotiation, binary receive/send, shutdown | 16 HTTP responses, 5 exchanges, 3 version rejects, 3 malformed/text rejects against original. 26 shutdown cases include callback destruction and racing idle connections. Generic transport still needs application validation and backpressure integration. |
| Capsule meshes | Original trimesh revolve/filter/merge order | 14 size/degenerate cases, vertex and face bytes equal. Pinned latitude/longitude constants are API math codegen, not preconverted user assets. |
| MuJoCo scene | Body frames and primitive/mesh geometry creation, pose updates and original allclose suppression | G1, PiPlus and primitive fixture; each has 6 dynamic updates. All message fields and array bytes equal. One compiled model per scene instance. Same-name replacement is pending. |
| Overlay frames | Source, robot-surface and ground-contact points/colors | 12 cases with 6 fields byte equal; 6 RGB input dtypes. |
| Playback clock | Rate-limited/unlimited/recording branches, 60 Hz cap, clock reset, loop/end | Original loop AST executed for 12 configurations × 200 events. States, timing and frame decisions equal. |
| Message buffer | Redundancy keys, entity purges, client exclusions, 128-message windows, explicit replay boundary, nested atomic blocking | 236 mutation steps equal; 14 original async-generator comparisons cover persistent/nonpersistent buffers, empty backlog, overwritten history and live messages. GC and delivery scheduling remain integration work. |
| GUI | Playback/view/capture controls and unchanged hotkey iframe, setters, global order, live create props | 32 cases compare fields after random UUID normalization, half through the actual persistent buffer. Creation props retain shared ownership across enqueue and update. Owning viewer must serialize access to these live props. |
| Camera | Initial position, target smoothing, root/nonroot follow, lock toggles, float32 world position | 24 configurations × 120 events compare original functions exactly. This verifies states, not yet actual browser camera requests. |

GUI tests caught global order counting and deferred create-props mutation. Initial camera-button color must remain the RGB tuple on the wire, not a visually equivalent CSS hex string. Shared props are carried by `ViserEnvelope::live_props` so moving a create message into the persistent buffer does not freeze it prematurely. `flatten_viser_window()` takes the current props snapshot under the owner's state lock.

Still required: public viewer integration; bootstrap/static browser asset deployment; inbound GUI/camera dispatch; coordinated persistent/per-client delivery, replay and backpressure; full overlay update lifecycle; result-directory clip browser; browser snapshot/render requests, exact image resizing, downloads and recording; standalone deployment audit and end-to-end original comparison. Existing EGL reference self-variation and the full-workflow acceptance gaps remain open. No speedup is claimed by this checkpoint.
