#pragma once

#include <moveit/collision_detection/collision_detector_allocator.hpp>
#include <moveit/collision_detection_fcl/collision_env_fcl.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <utility>

namespace lekiwi_rmf
{

// FCL with the arm's mechanical resting interfaces held open wherever the arm rests.
//
// The arm has no actuator holding it off its travel stops: when it is not driven it
// settles onto the forearm pads (the forearm against the shoulder servo corner) and
// onto the wrist guide against the shoulder. Which joint values that happens at is
// not knowable in advance: the arm's own weight slides it along the corner and the
// recorded settles already span 0.24 rad of lift, so bounding the contact by
// recorded placements kept rejecting rests the arm actually holds. The four SRDF
// MechanicalRest pairs are therefore exempt by contact instead of by pose.
//
// The wrist guide has to be exempt unconditionally: its proxies cannot measure
// contact at all. At a fold where the operator saw a gap the model reports 24.9 mm
// of overlap, and rolling the wrist 0.15 rad into the guide reports 25.0 mm, so no
// depth separates a rest from a press there.
// DEBT: the guide pair therefore accepts a press as well as a rest; tighten it when
// the CAD matches the printed guide (docs/evidence/rest-band-20261129.json).
//
// Self-contacts are also ignored up to the proxies' noise. At the recorded rests the
// model reports no contact outside the four rest interfaces, but a settle moves pan,
// lift and wrist within the range the arm holds, and there it reports 0.2-2.3 mm
// between the wrist roll holder and the arm pedestal, the base and the gripper, and
// the gripper and the electronics stack. Rejecting those disarmed the arm on its own
// support. Measured interference is larger (the wrist folded into the shoulder
// 5.3-14.9 mm, the forearm body into the servo 6.1 mm), so the band stays below it.
// Two things keep zero tolerance: the forearm body against the servo, which is the
// end stop that ends a press into the support, and all world (lidar, depth, floor)
// checking, which this env does not touch.
class RestCollisionEnv : public collision_detection::CollisionEnvFCL
{
public:
  using CollisionEnvFCL::CollisionEnvFCL;

  collision_detection::AllowedCollisionMatrix guardedMatrix(
      const moveit::core::RobotState& state,
      const collision_detection::AllowedCollisionMatrix& original) const
  {
    static const std::array<std::pair<const char*, const char*>, 4> rest_pairs = {{
      {"shoulder_motor_collision_proxy", "forearm_link_collision_proxy"},
      {"shoulder_motor_collision_proxy", "forearm_holder_collision_proxy"},
      {"shoulder_holder_collision_proxy", "roll_holder_collision_proxy"},
      {"shoulder_collision_proxy", "roll_holder_collision_proxy"},
    }};
    auto guarded = original;
    for (const auto& pair : rest_pairs)
      guarded.setEntry(pair.first, pair.second, collision_detection::AllowedCollision::ALWAYS);
    return guarded;
  }

  void checkSelfCollision(const collision_detection::CollisionRequest& req,
                          collision_detection::CollisionResult& res,
                          const moveit::core::RobotState& state,
                          const collision_detection::AllowedCollisionMatrix& acm) const override
  {
    const auto guarded = guardedMatrix(state, acm);
    collision_detection::CollisionResult self;
    CollisionEnvFCL::checkSelfCollision(req, self, state, guarded);
    if (!self.collision) return;

    collision_detection::CollisionRequest probe = req;
    probe.contacts = true;
    // FCL stops collecting contact points at the limit rather than keeping the
    // deepest, so a small limit under-reports the overlap (0.8 mm sampled against
    // 2.3 mm of real model overlap at the same pose). Only the collision path pays
    // for the extra points.
    probe.max_contacts = std::max<std::size_t>(probe.max_contacts, 500);
    probe.max_contacts_per_pair = std::max<std::size_t>(probe.max_contacts_per_pair, 50);
    collision_detection::CollisionResult detailed;
    CollisionEnvFCL::checkSelfCollision(probe, detailed, state, guarded);

    for (const auto& entry : detailed.contacts)
      for (const auto& contact : entry.second)
        if (contact.depth > contact_noise_m || is_body_stop(entry.first))
        {
          // Never clear the caller's result: it may already hold world collisions.
          res.contacts[entry.first].push_back(contact);
          ++res.contact_count;
          res.collision = true;
        }
  }

  void checkSelfCollision(const collision_detection::CollisionRequest& req,
                          collision_detection::CollisionResult& res,
                          const moveit::core::RobotState& state) const override
  {
    checkSelfCollision(req, res, state,
                       collision_detection::AllowedCollisionMatrix(*state.getRobotModel()->getSRDF()));
  }

  void distanceSelf(const collision_detection::DistanceRequest& req,
                    collision_detection::DistanceResult& res,
                    const moveit::core::RobotState& state) const override
  {
    auto acm = guardedMatrix(state, req.acm ? *req.acm :
        collision_detection::AllowedCollisionMatrix(*state.getRobotModel()->getSRDF()));
    auto guarded = req;
    guarded.acm = &acm;
    CollisionEnvFCL::distanceSelf(guarded, res, state);
  }

private:
  static constexpr double contact_noise_m = 0.003;

  static bool is_body_stop(const std::pair<std::string, std::string>& pair)
  {
    return (pair.first == "shoulder_motor_collision_proxy" &&
            pair.second == "forearm_collision_proxy") ||
           (pair.second == "shoulder_motor_collision_proxy" &&
            pair.first == "forearm_collision_proxy");
  }
};

class RestCollisionAllocator : public collision_detection::CollisionDetectorAllocatorTemplate<
    RestCollisionEnv, RestCollisionAllocator>
{
public:
  inline static const std::string NAME = "LeKiwiRestFCL";
};

}  // namespace lekiwi_rmf
