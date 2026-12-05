#pragma once
#include "body_stage.hpp"
#include "umr/value.hpp"
namespace htmr::emr::hoi {
// Prefixes the original BodyStage info keys; absent phases remain absent.
umr::Value hoi_body_diagnostics(const BodyStageDiagnostics&, int floor_rows);
// Original HOIPipeline.again copies only these fields, not init/cost/broad pairs.
void update_hoi_head_resolve_diagnostics(BodyStageDiagnostics&, const BodyStageDiagnostics&, bool moved_targets);
}
