#pragma once

#include <moveit/collision_detection/collision_detector_allocator.hpp>
#include <moveit/collision_detection_fcl/collision_env_fcl.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <array>
#include <cmath>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace lekiwi_rmf
{

// One accepted relative placement per pair of a support, with the bounds that
// placement was qualified under.
struct SupportReference
{
  std::vector<Eigen::Isometry3d> expected;
  std::vector<double> trans_tol_m;
  std::vector<double> rot_tol_rad;
};

// The pairs that rest on one physical support. The support is exempt only while
// every one of its pairs is within a reference, so an unrelated pair moving
// cannot revoke it.
struct Support
{
  std::vector<int> pair_indices;
  std::vector<SupportReference> refs;
};

class RestCollisionEnv : public collision_detection::CollisionEnvFCL
{
public:
  using CollisionEnvFCL::CollisionEnvFCL;

  collision_detection::AllowedCollisionMatrix guardedMatrix(
      const moveit::core::RobotState& state,
      const collision_detection::AllowedCollisionMatrix& original) const
  {
    // The four MechanicalRest pairs in fixed order
    static const std::array<std::pair<std::string, std::string>, 4> rest_pairs = {{
      {"shoulder_motor_collision_proxy", "forearm_link_collision_proxy"},
      {"shoulder_motor_collision_proxy", "forearm_holder_collision_proxy"},
      {"shoulder_holder_collision_proxy", "roll_holder_collision_proxy"},
      {"shoulder_collision_proxy", "roll_holder_collision_proxy"},
    }};

    std::call_once(supports_once_, [&] {
      const auto* arm = state.getRobotModel()->getJointModelGroup("arm");
      if (!arm) throw std::runtime_error("No arm joint model group");

      auto make_ref = [&](std::function<void(moveit::core::RobotState&)> set_pose,
                          const std::vector<int>& pair_indices,
                          const std::vector<double>& trans_tol,
                          const std::vector<double>& rot_tol) -> SupportReference
      {
        moveit::core::RobotState ref_state(state.getRobotModel());
        set_pose(ref_state);
        ref_state.update();
        SupportReference r;
        r.trans_tol_m = trans_tol;
        r.rot_tol_rad = rot_tol;
        r.expected.reserve(pair_indices.size());
        for (int idx : pair_indices)
        {
          const auto& p = rest_pairs[idx];
          r.expected.push_back(ref_state.getGlobalLinkTransform(p.first).inverse() *
                               ref_state.getGlobalLinkTransform(p.second));
        }
        return r;
      };

      // Support A: forearm on the shoulder servo corner. Referenced at both SRDF
      // poses and at every measured fold. The folds keep a 1 mm translation
      // bound, and only a lift or elbow change moves the forearm relative to the
      // servo, so that bound leaves about 8 mrad of lift and stops the forearm
      // sliding along the corner. The rotation bound is 0.06 rad because the
      // elbow unpivot clears every modeled support 0.057 rad below the fold: the
      // 0.006 rad reproduction bound ended the exemption long before the proxies
      // separated, which trapped every fold. Pivoting the other way moves the
      // main forearm body -- never exempt -- into the servo.
      Support servo_corner;
      servo_corner.pair_indices = {0, 1};
      servo_corner.refs = {
        // travel_stow
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "travel_stow"); },
          {0, 1}, {0.025, 0.025}, {0.10, 0.10}),
        // supported_rest
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "supported_rest"); },
          {0, 1}, {0.025, 0.025}, {0.10, 0.10}),
        // shoulder_corner_fold, docs/evidence/shoulder-servo-support-20261127.json
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8975979010256552);
            s.setVariablePosition("arm_shoulder_lift", -1.0172776211624093);
            s.setVariablePosition("arm_elbow_flex", 1.6141418664598108);
            s.setVariablePosition("arm_wrist_flex", 0.808605288616274);
            s.setVariablePosition("arm_wrist_roll", -0.016877909250054834);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {0, 1}, {0.001, 0.001}, {0.06, 0.06}),
        // supported_fold, docs/evidence/supported-fold-20261128.json
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8991322564120239);
            s.setVariablePosition("arm_shoulder_lift", -0.9789187365031932);
            s.setVariablePosition("arm_elbow_flex", 1.6126075110734421);
            s.setVariablePosition("arm_wrist_flex", 0.7825212470480071);
            s.setVariablePosition("arm_wrist_roll", -0.015343553863686354);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {0, 1}, {0.001, 0.001}, {0.06, 0.06}),
        // Operator-repositioned fold from the same record. Only the forearm
        // holder stays in modeled contact here, and it is the pose the arm
        // actually rests in after a hand repositioning, so the start state must
        // be accepted for any plan to be requested at all.
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8975979010256552);
            s.setVariablePosition("arm_shoulder_lift", -0.9651095380258754);
            s.setVariablePosition("arm_elbow_flex", 1.5727142710278574);
            s.setVariablePosition("arm_wrist_flex", 0.4955967897970711);
            s.setVariablePosition("arm_wrist_roll", -0.016877909250054834);
            s.setVariablePosition("arm_gripper", 0.17788710020590257);
          },
          {0, 1}, {0.001, 0.001}, {0.06, 0.06}),
      };
      supports_.push_back(std::move(servo_corner));

      // Support B: wrist holder on the shoulder. Only the two SRDF poses are
      // references; the operator confirmed no contact at either folded placement.
      Support shoulder_holder;
      shoulder_holder.pair_indices = {2};
      shoulder_holder.refs = {
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "travel_stow"); },
          {2}, {0.025}, {0.10}),
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "supported_rest"); },
          {2}, {0.025}, {0.10}),
      };
      supports_.push_back(std::move(shoulder_holder));

      // Support C: gripper-support guide on the shoulder. The operator confirmed
      // contact at the supported fold and a visible gap at the corner fold, so the
      // model's overlap at the corner fold is a proxy error and both are references.
      Support shoulder_collision;
      shoulder_collision.pair_indices = {3};
      shoulder_collision.refs = {
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "travel_stow"); },
          {3}, {0.025}, {0.10}),
        make_ref([&](moveit::core::RobotState& s) { s.setToDefaultValues(arm, "supported_rest"); },
          {3}, {0.025}, {0.10}),
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8975979010256552);
            s.setVariablePosition("arm_shoulder_lift", -1.0172776211624093);
            s.setVariablePosition("arm_elbow_flex", 1.6141418664598108);
            s.setVariablePosition("arm_wrist_flex", 0.808605288616274);
            s.setVariablePosition("arm_wrist_roll", -0.016877909250054834);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {3}, {0.001}, {0.006}),
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8991322564120239);
            s.setVariablePosition("arm_shoulder_lift", -0.9789187365031932);
            s.setVariablePosition("arm_elbow_flex", 1.6126075110734421);
            s.setVariablePosition("arm_wrist_flex", 0.7825212470480071);
            s.setVariablePosition("arm_wrist_roll", -0.015343553863686354);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {3}, {0.001}, {0.006}),
      };
      supports_.push_back(std::move(shoulder_collision));
    });

    std::array<Eigen::Isometry3d, 4> actual;
    for (int i = 0; i < 4; ++i)
    {
      const auto& p = rest_pairs[i];
      actual[i] = state.getGlobalLinkTransform(p.first).inverse() *
                  state.getGlobalLinkTransform(p.second);
    }

    // A pair is exempt when any reference of its support matches; otherwise it
    // keeps its ordinary check.
    std::array<bool, 4> allowed{};
    for (const auto& support : supports_)
    {
      for (const auto& ref : support.refs)
      {
        bool match = true;
        for (size_t k = 0; k < support.pair_indices.size(); ++k)
        {
          const Eigen::Isometry3d& current = actual[support.pair_indices[k]];
          const double dist = (current.translation() - ref.expected[k].translation()).norm();
          const double ang = Eigen::AngleAxisd(ref.expected[k].linear().transpose() *
                                                current.linear()).angle();
          if (dist > ref.trans_tol_m[k] || ang > ref.rot_tol_rad[k])
          {
            match = false;
            break;
          }
        }
        if (match)
        {
          for (int pair_idx : support.pair_indices)
            allowed[pair_idx] = true;
          break;
        }
      }
    }

    auto guarded = original;
    for (int i = 0; i < 4; ++i)
    {
      const auto& p = rest_pairs[i];
      guarded.setEntry(p.first, p.second, allowed[i] ?
          collision_detection::AllowedCollision::ALWAYS :
          collision_detection::AllowedCollision::NEVER);
    }
    return guarded;
  }

  void checkSelfCollision(const collision_detection::CollisionRequest& req,
                          collision_detection::CollisionResult& res,
                          const moveit::core::RobotState& state,
                          const collision_detection::AllowedCollisionMatrix& acm) const override
  {
    CollisionEnvFCL::checkSelfCollision(req, res, state, guardedMatrix(state, acm));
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
  mutable std::once_flag supports_once_;
  mutable std::vector<Support> supports_;
};

class RestCollisionAllocator : public collision_detection::CollisionDetectorAllocatorTemplate<
    RestCollisionEnv, RestCollisionAllocator>
{
public:
  inline static const std::string NAME = "LeKiwiRestFCL";
};

}  // namespace lekiwi_rmf