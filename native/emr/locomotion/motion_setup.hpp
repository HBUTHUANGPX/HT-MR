#pragma once
#include "human_frames.hpp"
#include "configure.hpp"
namespace htmr::emr {
HumanFrameOptions configure_human_frames(const HumanMotion&,const RobotKinematics&,const umr::Value&normalized,const umr::Value&robot,const EngineSettings&);
}
