#include "nvwa_facts/observation_time.hpp"

namespace nvwa::facts
{
ObservationTime make_observation_time(
  double observed_at_s, double received_at_s, double processed_at_s,
  const std::string & frame_id)
{
  ObservationTime time;
  time.observed_at_s = observed_at_s;
  time.received_at_s = received_at_s;
  time.processed_at_s = processed_at_s;
  time.frame_id = frame_id;
  return time;
}
}  // namespace nvwa::facts
