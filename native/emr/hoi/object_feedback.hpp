#pragma once
#include "object_motion.hpp"
namespace htmr::emr::hoi {
enum class FeedbackMode { None, Shift };
struct ObjectFeedback {
 std::vector<Pose> transforms;
 double shift_mm_max=0,shift_mm_median_held=0;
 int held_frames=0;
};
struct ObjectFeedbackInput {
 FeedbackMode mode=FeedbackMode::None;
 std::array<std::vector<Pose>,2> achieved_palms; // body solver's actual right/left palms
 bool use_contact_blend=true;
};
std::optional<ObjectFeedback> object_feedback(const ObjectClip&,const SceneMap&,
 FeedbackMode,const std::array<std::vector<Pose>,2>& achieved,
 const std::array<std::vector<Pose>,2>& near,const Matrix& blend,
 std::span<const Vec3> delta,const std::optional<Matrix>& other={});
}
