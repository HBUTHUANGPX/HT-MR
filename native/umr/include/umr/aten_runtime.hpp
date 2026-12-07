#pragma once

namespace umr {
// Call before exposing a newly loaded ATen runtime to worker threads. Normal
// native executables receive this through umr-aten-initialized before main.
// No thread count or process-global VML accuracy mode is changed.
void initialize_aten_runtime();
}
