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
// placement was qualified under. A reference with a zero axis uses the
// symmetric trans_tol_m bound; a reference with an axis is a corridor: travel
// away from the support is allowed up to along_max_m, travel into it up to
// along_min_m, and lateral offset up to perp_tol_m.
struct SupportReference
{
  std::vector<Eigen::Isometry3d> expected;
  std::vector<double> trans_tol_m;
  std::vector<double> rot_tol_rad;
  std::vector<Eigen::Vector3d> axis{};
  double along_min_m{0.0};
  double along_max_m{0.0};
  double perp_tol_m{0.0};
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

      // A folded reference is a corridor along the direction the forearm moves
      // when the shoulder lift raises it off the support. Across the measured rest
      // family the travel into the support stays under 0.4 mm while the forearm
      // slides up to 7 mm along the corner, so a corridor admits the family a
      // symmetric translation box rejects without unbounded travel or lateral
      // slide. The axis is measured at the reference, not fitted to the family.
      auto make_corridor_ref = [&](std::function<void(moveit::core::RobotState&)> set_pose,
                                   const std::vector<int>& pair_indices,
                                   double along_min_m, double along_max_m,
                                   double perp_tol_m, double rot_tol) -> SupportReference
      {
        moveit::core::RobotState ref_state(state.getRobotModel());
        set_pose(ref_state);
        ref_state.update();
        SupportReference r;
        r.along_min_m = along_min_m;
        r.along_max_m = along_max_m;
        r.perp_tol_m = perp_tol_m;
        r.expected.reserve(pair_indices.size());
        for (int idx : pair_indices)
        {
          const auto& p = rest_pairs[idx];
          r.expected.push_back(ref_state.getGlobalLinkTransform(p.first).inverse() *
                               ref_state.getGlobalLinkTransform(p.second));
          moveit::core::RobotState raised(ref_state);
          raised.setVariablePosition(
              "arm_shoulder_lift", raised.getVariablePosition("arm_shoulder_lift") + 0.004);
          raised.update();
          Eigen::Vector3d tangent = (raised.getGlobalLinkTransform(p.first).inverse() *
                                     raised.getGlobalLinkTransform(p.second)).translation() -
                                    r.expected.back().translation();
          r.axis.push_back(tangent.normalized());
          r.trans_tol_m.push_back(0.0);
          r.rot_tol_rad.push_back(rot_tol);
        }
        return r;
      };

      constexpr double release_rot_rad = 0.06;
      constexpr double into_support_m = -0.004;
      constexpr double away_from_support_m = 0.015;
      constexpr double lateral_m = 0.002;

      // Support A: forearm on the shoulder servo corner. travel_stow and
      // supported_rest are free poses with the symmetric bound. Each measured
      // fold is a corridor along the direction the forearm travels when the lift
      // raises it off the support. Across the measured rest family the forearm
      // slides up to 7 mm along the corner while the normal component stays under
      // 0.4 mm, so a symmetric 1 mm box rejected the arm's own settling and left
      // it trapped. The corridor admits a settle of a few millimetres either way
      // and the whole release along the measured direction, while still bounding
      // lateral slide and the elbow placement. Pressing further into the support
      // is bounded by the never-exempt main forearm body, which meets the servo at
      // elbow +0.01 rad.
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
        make_corridor_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8975979010256552);
            s.setVariablePosition("arm_shoulder_lift", -1.0172776211624093);
            s.setVariablePosition("arm_elbow_flex", 1.6141418664598108);
            s.setVariablePosition("arm_wrist_flex", 0.808605288616274);
            s.setVariablePosition("arm_wrist_roll", -0.016877909250054834);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {0, 1}, into_support_m, away_from_support_m, lateral_m, release_rot_rad),
        // supported_fold, docs/evidence/supported-fold-20261128.json
        make_corridor_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8991322564120239);
            s.setVariablePosition("arm_shoulder_lift", -0.9789187365031932);
            s.setVariablePosition("arm_elbow_flex", 1.6126075110734421);
            s.setVariablePosition("arm_wrist_flex", 0.7825212470480071);
            s.setVariablePosition("arm_wrist_roll", -0.015343553863686354);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {0, 1}, into_support_m, away_from_support_m, lateral_m, release_rot_rad),
        // Loaded settle measured on the robot after the arm was driven to the
        // corner fold and the servos gave way under its own weight
        // (docs/evidence/loaded-settle-20261129.json). It rests on the same
        // support but 6-8 mm further along the corridor and up to 0.10 rad from
        // every earlier record, with 1.0 mm of modeled overlap on the forearm
        // holder alone, and the never-exempt forearm body is still clear. The
        // earlier references alone rejected it, which withdrew arm permission
        // and left the arm unable to stow.
        make_corridor_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.015343553863686438);
            s.setVariablePosition("arm_shoulder_lift", -1.0341555304124643);
            s.setVariablePosition("arm_elbow_flex", 1.56964556025512);
            s.setVariablePosition("arm_wrist_flex", 0.7441623623887911);
            s.setVariablePosition("arm_wrist_roll", -0.11507665397764821);
            s.setVariablePosition("arm_gripper", 0.17788710020590257);
          },
          {0, 1}, into_support_m, away_from_support_m, lateral_m, release_rot_rad),
        // The settle the arm bottoms out in once its own weight has slid it past
        // the loaded settle, 0.24 rad below travel_stow and 28 mm short of it
        // (docs/evidence/settled-rest-20261129.json). Nothing overlaps in the
        // model here: the pose is a rest the arm holds, and without this reference
        // the gate closed on it, permission stayed withdrawn and the arm could
        // neither be stowed nor have its torque cut safely.
        make_corridor_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", -0.06444292622748293);
            s.setVariablePosition("arm_shoulder_lift", -1.5558363617778024);
            s.setVariablePosition("arm_elbow_flex", 1.5005995678685313);
            s.setVariablePosition("arm_wrist_flex", 1.1921941352084344);
            s.setVariablePosition("arm_wrist_roll", 0.06137421545474586);
            s.setVariablePosition("arm_gripper", 0.17920478242965);
          },
          {0, 1}, into_support_m, away_from_support_m, lateral_m, release_rot_rad),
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
        // The settle above sits 0.10 rad from travel_stow with no modeled overlap,
        // so it is measured with the same settle bound as the folded placements.
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", -0.06444292622748293);
            s.setVariablePosition("arm_shoulder_lift", -1.5558363617778024);
            s.setVariablePosition("arm_elbow_flex", 1.5005995678685313);
            s.setVariablePosition("arm_wrist_flex", 1.1921941352084344);
            s.setVariablePosition("arm_wrist_roll", 0.06137421545474586);
            s.setVariablePosition("arm_gripper", 0.17920478242965);
          },
          {2}, {0.020}, {0.10}),
      };
      supports_.push_back(std::move(shoulder_holder));

      // Support C: gripper-support guide on the shoulder. The operator confirmed
      // contact at the supported fold and a visible gap at the corner fold, so the
      // model's overlap at the corner fold (24.9 mm) is a proxy error and both are
      // references. Because the model cannot separate those placements, the folded
      // references use the same settle bound as the free poses instead of a
      // reproduction box: a 1 mm box rejected the same calming settlement the
      // forearm support now admits. The never-exempt body pairs still bound real
      // interference; the guide is not load bearing.
      // DEBT: replace the proxy with measured guide clearance when the CAD matches
      // the printed guide.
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
          {3}, {0.020}, {0.10}),
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", 0.8991322564120239);
            s.setVariablePosition("arm_shoulder_lift", -0.9789187365031932);
            s.setVariablePosition("arm_elbow_flex", 1.6126075110734421);
            s.setVariablePosition("arm_wrist_flex", 0.7825212470480071);
            s.setVariablePosition("arm_wrist_roll", -0.015343553863686354);
            s.setVariablePosition("arm_gripper", 0.1805224646533974);
          },
          {3}, {0.020}, {0.10}),
        // Same measured settle, for the second guide pair.
        make_ref([&](moveit::core::RobotState& s) {
            s.setToDefaultValues(arm, "travel_stow");
            s.setVariablePosition("arm_shoulder_pan", -0.06444292622748293);
            s.setVariablePosition("arm_shoulder_lift", -1.5558363617778024);
            s.setVariablePosition("arm_elbow_flex", 1.5005995678685313);
            s.setVariablePosition("arm_wrist_flex", 1.1921941352084344);
            s.setVariablePosition("arm_wrist_roll", 0.06137421545474586);
            s.setVariablePosition("arm_gripper", 0.17920478242965);
          },
          {3}, {0.020}, {0.10}),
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
          const Eigen::Vector3d offset = current.translation() - ref.expected[k].translation();
          const double ang = Eigen::AngleAxisd(ref.expected[k].linear().transpose() *
                                                current.linear()).angle();
          if (ang > ref.rot_tol_rad[k])
          {
            match = false;
            break;
          }
          if (ref.axis.empty())
          {
            if (offset.norm() > ref.trans_tol_m[k])
            {
              match = false;
              break;
            }
            continue;
          }
          const double along = offset.dot(ref.axis[k]);
          const double lateral = (offset - along * ref.axis[k]).norm();
          if (along < ref.along_min_m || along > ref.along_max_m ||
              lateral > ref.perp_tol_m)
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