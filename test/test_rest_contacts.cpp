#include "../src/rest_collision_env.hpp"
#include <urdf_parser/urdf_parser.h>
#include <array>
#include <fstream>
#include <iostream>
#include <set>
#include <utility>

namespace
{
// This checks an offline recovery candidate. The default motion permission
// must still reject it while its physical departure from the supports is unqualified.
void check_elbow_release(const lekiwi_rmf::RestCollisionEnv& detector,
                         moveit::core::RobotState state,
                         const collision_detection::AllowedCollisionMatrix& normal)
{
  using Pair = std::pair<std::string, std::string>;
  const std::set<Pair> supports{
    {"forearm_holder_collision_proxy", "shoulder_motor_collision_proxy"},
    {"forearm_link_collision_proxy", "shoulder_motor_collision_proxy"},
    {"roll_holder_collision_proxy", "shoulder_collision_proxy"},
  };
  auto checked = normal;
  for (const auto& pair : state.getRobotModel()->getSRDF()->getDisabledCollisionPairs())
    if (pair.reason_ == "MechanicalRest")
      checked.setEntry(pair.link1_, pair.link2_, false);

  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 100;
  request.max_contacts_per_pair = 1;
  collision_detection::CollisionResult result;
  const double start = state.getVariablePosition("arm_elbow_flex");
  std::set<Pair> previous = supports;
  int first_clear = 0;
  int first_rejected = 0;
  constexpr int steps = 80;
  constexpr double step_rad = 0.001;
  for (int step = 0; step <= steps; ++step)
  {
    state.setVariablePosition("arm_elbow_flex", start - step * step_rad);
    state.update();
    if (!state.satisfiesBounds())
      throw std::runtime_error("elbow release exceeded the model's joint limits");

    result.clear();
    detector.CollisionEnvFCL::checkSelfCollision(request, result, state, checked);
    std::set<Pair> contacts;
    for (const auto& entry : result.contacts)
    {
      if (!previous.count(entry.first))
        throw std::runtime_error("elbow release made or re-entered a modeled contact");
      contacts.insert(entry.first);
    }
    if (step == 0 && contacts != supports)
      throw std::runtime_error("elbow release fixture has different modeled supports");
    if (!result.collision && first_clear == 0)
      first_clear = step;
    previous = std::move(contacts);

    result.clear();
    detector.checkSelfCollision(request, result, state, normal);
    if (result.collision && first_rejected == 0)
      first_rejected = step;
    if (result.collision && (step == 0 || step == steps))
      throw std::runtime_error("elbow release start or end was rejected by the default checks");
  }
  if (first_clear == 0 || first_rejected == 0 || first_rejected >= first_clear)
    throw std::runtime_error("expected guarded elbow release to be blocked before modeled clearance");
  std::cout << "elbow release first rejected at " << first_rejected * step_rad
            << " rad, modeled supports clear at " << first_clear * step_rad << " rad\n";
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc != 3) return 2;
  std::ifstream input(argv[1]);
  std::string xml((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  auto urdf = urdf::parseURDF(xml);
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initFile(*urdf, argv[2])) return 3;
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  lekiwi_rmf::RestCollisionEnv detector(model);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  if (!state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow")) return 4;
  state.update();
  collision_detection::AllowedCollisionMatrix only_rest(model->getLinkModelNames(), true);
  collision_detection::CollisionRequest request;
  collision_detection::CollisionResult result;
  detector.checkSelfCollision(request, result, state, only_rest);
  if (result.collision) throw std::runtime_error("folded resting contact was rejected");
  // Roll cannot change forearm/shoulder contact. Only pairs containing the
  // rolling part leave their permitted relative orientation.
  state.setVariablePosition("arm_wrist_roll", state.getVariablePosition("arm_wrist_roll") + 0.15);
  state.update();
  auto guarded = detector.guardedMatrix(state, only_rest);
  collision_detection::AllowedCollision::Type type;
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::ALWAYS)
    throw std::runtime_error("unrelated wrist roll revoked forearm resting contact");
  if (!guarded.getEntry("shoulder_holder_collision_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("excessive relative roll retained resting permission");
  // Both observed loaded poses are physically valid. Joint-space gating
  // rejected them despite the parts remaining near their resting placement.
  for (const auto& pose : {std::array<double, 3>{-1.672447371141819, 1.4944621463230567, 1.2336217306403876},
                          std::array<double, 3>{-1.6709130157554506, 1.5466302294595906, 1.2336217306403876}})
  {
    state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    state.setVariablePosition("arm_shoulder_lift", pose[0]);
    state.setVariablePosition("arm_elbow_flex", pose[1]);
    state.setVariablePosition("arm_wrist_flex", pose[2]);
    state.setVariablePosition("arm_wrist_roll", -0.013809198477317652);
    state.setVariablePosition("arm_gripper", 0.21214683802333567);
    state.update();
    result.clear();
    detector.checkSelfCollision(request, result, state, only_rest);
    if (result.collision) throw std::runtime_error("confirmed loaded release pose was rejected");
    result.clear();
    detector.checkSelfCollision(request, result, state,
        collision_detection::AllowedCollisionMatrix(*srdf));
    if (result.collision) throw std::runtime_error("loaded pose failed complete self-collision check");
  }
  state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
  state.setVariablePosition("arm_shoulder_lift", state.getVariablePosition("arm_shoulder_lift") + 0.8);
  state.update();
  guarded = detector.guardedMatrix(state, only_rest);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("distant contact retained resting permission");
  collision_detection::AllowedCollisionMatrix forbidden(model->getLinkModelNames(), false);
  guarded = detector.guardedMatrix(state, forbidden);
  if (!guarded.getEntry("arm_ground_keepout_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("floor collision permission changed");
  if (!state.setToDefaultValues(model->getJointModelGroup("arm"), "supported_rest")) return 5;
  state.update();
  result.clear();
  detector.checkSelfCollision(request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision) throw std::runtime_error("measured gravity-supported posture was rejected");
  // Moving the wrist cannot revoke forearm support, but it must revoke roll support.
  state.setVariablePosition("arm_wrist_roll", state.getVariablePosition("arm_wrist_roll") + 0.15);
  state.update();
  guarded = detector.guardedMatrix(state, only_rest);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::ALWAYS)
    throw std::runtime_error("unrelated roll revoked measured forearm support");
  if (!guarded.getEntry("shoulder_collision_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("rotated roll holder retained measured resting permission");
  state.setToDefaultValues(model->getJointModelGroup("arm"), "supported_rest");
  state.setVariablePosition("arm_shoulder_lift", state.getVariablePosition("arm_shoulder_lift") + 0.8);
  state.update();
  guarded = detector.guardedMatrix(state, only_rest);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("distant pose retained measured resting permission");
  state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
  state.setVariablePosition("arm_shoulder_lift", state.getVariablePosition("arm_shoulder_lift") + 0.185);
  state.update();
  guarded = detector.guardedMatrix(state, only_rest);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("separate support references admitted an unmeasured intermediate contact");

  // The operator verified the shoulder-servo support in this measured pose and
  // reported a visible gap at the wrist holder, so the proxy overlap there is
  // accepted too.
  state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
  state.setVariablePosition("arm_shoulder_pan", 0.8975979010256552);
  state.setVariablePosition("arm_shoulder_lift", -1.0172776211624093);
  state.setVariablePosition("arm_elbow_flex", 1.6141418664598108);
  state.setVariablePosition("arm_wrist_flex", 0.808605288616274);
  state.setVariablePosition("arm_wrist_roll", -0.016877909250054834);
  state.setVariablePosition("arm_gripper", 0.1805224646533974);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::ALWAYS)
      throw std::runtime_error("measured shoulder corner support was rejected");
  if (!guarded.getEntry("shoulder_collision_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::ALWAYS)
    throw std::runtime_error("the operator-confirmed wrist gap was not accepted");
  collision_detection::CollisionRequest contact_request;
  contact_request.contacts = true;
  contact_request.max_contacts = 100;
  contact_request.max_contacts_per_pair = 1;
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("measured shoulder corner support failed the complete collision check");
  state.setVariablePosition("arm_shoulder_lift", state.getVariablePosition("arm_shoulder_lift") + 0.02);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::NEVER)
      throw std::runtime_error("shoulder corner support accepted a pose outside the measured placement");

  // The operator-repositioned fold from the same record is the pose the arm
  // actually rested in after a hand correction. Only the forearm holder stays
  // in modeled contact, so that pair is the support and nothing else is exempt.
  const std::array<double, 6> repositioned{0.8975979010256552, -0.9651095380258754, 1.5727142710278574,
                                           0.4955967897970711, -0.016877909250054834, 0.17788710020590257};
  auto set_repositioned = [&](moveit::core::RobotState& s) {
    s.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    s.setVariablePosition("arm_shoulder_pan", repositioned[0]);
    s.setVariablePosition("arm_shoulder_lift", repositioned[1]);
    s.setVariablePosition("arm_elbow_flex", repositioned[2]);
    s.setVariablePosition("arm_wrist_flex", repositioned[3]);
    s.setVariablePosition("arm_wrist_roll", repositioned[4]);
    s.setVariablePosition("arm_gripper", repositioned[5]);
    s.update();
  };
  set_repositioned(state);
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("the measured repositioned fold was rejected");
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::ALWAYS)
      throw std::runtime_error("the measured repositioned support was rejected");
  if (!guarded.getEntry("shoulder_collision_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("the repositioned fold exempted a pair that is not in contact");

  // A fold must also be able to leave its support. The elbow unpivot clears
  // every modeled support 0.020 rad below this placement, so the forearm pairs
  // stay exempt across the whole release instead of expiring while the proxies
  // still overlap, which is what trapped the fold.
  for (int step = 0; step <= 30; ++step)
  {
    set_repositioned(state);
    state.setVariablePosition("arm_elbow_flex", repositioned[2] - step * 0.001);
    state.update();
    result.clear();
    detector.checkSelfCollision(contact_request, result, state,
        collision_detection::AllowedCollisionMatrix(*srdf));
    if (result.collision)
      throw std::runtime_error("the measured elbow release from the repositioned fold was blocked");
  }
  // The exemption is still bounded: past the measured release the forearm pair
  // returns to its ordinary check, and a shoulder lift of 2.3 mm revokes it.
  set_repositioned(state);
  state.setVariablePosition("arm_elbow_flex", repositioned[2] + 0.07);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("the repositioned support exempted an unbounded elbow pivot");
  set_repositioned(state);
  state.setVariablePosition("arm_shoulder_lift", repositioned[1] + 0.02);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::NEVER)
      throw std::runtime_error("the repositioned support admitted a shoulder lift slide");

  // The second measurement has visual confirmation for all three contacts.
  state.setVariablePosition("arm_shoulder_pan", 0.8991322564120239);
  state.setVariablePosition("arm_shoulder_lift", -0.9789187365031932);
  state.setVariablePosition("arm_elbow_flex", 1.6126075110734421);
  state.setVariablePosition("arm_wrist_flex", 0.7825212470480071);
  state.setVariablePosition("arm_wrist_roll", -0.015343553863686354);
  state.update();
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("the second measured folded support failed the complete collision check");
  check_elbow_release(detector, state, collision_detection::AllowedCollisionMatrix(*srdf));
  state.setVariablePosition("arm_wrist_roll", state.getVariablePosition("arm_wrist_roll") + 0.02);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  if (!guarded.getEntry("shoulder_collision_proxy", "roll_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("the wrist-holder support accepted a pose outside its measured placement");
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::ALWAYS)
    throw std::runtime_error("an unrelated wrist roll revoked shoulder servo support");

  state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
  const double lift = state.getVariablePosition("arm_shoulder_lift");
  const double elbow = state.getVariablePosition("arm_elbow_flex");
  const double wrist = state.getVariablePosition("arm_wrist_flex");
  for (int i = 1; i <= 20; ++i)
  {
    const double t = i / 20.0;
    state.setVariablePosition("arm_shoulder_lift", lift + t * (-1.73 - lift));
    state.setVariablePosition("arm_elbow_flex", elbow + t * (1.52 - elbow));
    state.setVariablePosition("arm_wrist_flex", wrist + t * (1.12 - wrist));
    state.update();
    result.clear();
    detector.checkSelfCollision(request, result, state, only_rest);
    if (result.collision) throw std::runtime_error("measured short release path was blocked");
  }
  std::cout << "fold/release accepted; unrelated roll isolated; distant contact and floor checked\n";
}
