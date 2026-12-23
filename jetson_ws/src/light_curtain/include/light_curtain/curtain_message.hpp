// Shared by the drivers, so healthy and faulty samples look the same on every axis.
#pragma once

#include <string>
#include <vector>

#include "light_curtain/msg/beam_status.hpp"
#include "light_curtain/msg/curtain_status.hpp"

namespace light_curtain
{
using BeamStatus = msg::BeamStatus;
using CurtainStatus = msg::CurtainStatus;

inline CurtainStatus healthy_status(const std::string & frame, const std::vector<bool> & blocked)
{
  CurtainStatus out;
  out.header.frame_id = frame;
  out.beam_count = static_cast<uint16_t>(blocked.size());
  out.beams.resize(blocked.size());
  for (size_t i = 0; i < blocked.size(); ++i) {
    out.beams[i].index = static_cast<uint16_t>(i);
    out.beams[i].blocked = blocked[i];
    out.beams[i].health = BeamStatus::HEALTH_OK;
    out.blocked_count = static_cast<uint16_t>(out.blocked_count + blocked[i]);
  }
  out.any_blocked = out.blocked_count > 0;
  return out;
}

// Never reports beams as clear and healthy when the data is missing.
inline CurtainStatus unavailable_status(const std::string & frame, int beam_count, uint8_t health)
{
  CurtainStatus out = healthy_status(frame, std::vector<bool>(static_cast<size_t>(beam_count)));
  for (auto & beam : out.beams) {beam.health = health;}
  return out;
}
}  // namespace light_curtain
