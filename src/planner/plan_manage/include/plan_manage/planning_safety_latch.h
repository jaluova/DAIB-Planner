#ifndef PLAN_MANAGE_PLANNING_SAFETY_LATCH_H_
#define PLAN_MANAGE_PLANNING_SAFETY_LATCH_H_

namespace ego_planner
{

// A planning-input fault is intentionally irreversible for the lifetime of
// the planner process. Restarting EGO is the explicit operator acknowledgement.
class PlanningSafetyLatch
{
public:
  void observeInput(const bool valid)
  {
    if (valid)
    {
      valid_input_seen_ = true;
      return;
    }
    if (valid_input_seen_)
      latched_ = true;
  }

  void latch() { latched_ = true; }

  bool claimEmergencyStopPublication()
  {
    if (!latched_ || emergency_stop_published_)
      return false;
    emergency_stop_published_ = true;
    return true;
  }

  bool hasSeenValidInput() const { return valid_input_seen_; }
  bool isLatched() const { return latched_; }
  bool isReady() const { return valid_input_seen_ && !latched_; }

private:
  bool valid_input_seen_ = false;
  bool latched_ = false;
  bool emergency_stop_published_ = false;
};

}  // namespace ego_planner

#endif
