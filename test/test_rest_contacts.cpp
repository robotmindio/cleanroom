#include "../src/rest_collision_env.hpp"
#include <urdf_parser/urdf_parser.h>
#include <array>
#include <fstream>
#include <iostream>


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
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("a small settle on the shoulder corner support was rejected");
  state.setVariablePosition("arm_shoulder_lift", state.getVariablePosition("arm_shoulder_lift") + 0.25);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::NEVER)
      throw std::runtime_error("shoulder corner support accepted a pose outside the measured placement");

  // The loaded settle measured on the robot (docs/evidence/loaded-settle-20261129.json)
  // rests on the same support 6-8 mm further along the corridor and up to 0.10 rad
  // from every earlier record. It is a placement of its own, so it is a reference of
  // its own: without it the arm's own weight revoked its permission and it could not
  // stow. Only the holder overlaps, by 1.0 mm; the never-exempt forearm body is clear.
  const std::array<double, 6> loaded{0.015343553863686438, -1.0341555304124643, 1.56964556025512,
                                     0.7441623623887911, -0.11507665397764821, 0.17788710020590257};
  auto set_loaded = [&](moveit::core::RobotState& s) {
    s.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    s.setVariablePosition("arm_shoulder_pan", loaded[0]);
    s.setVariablePosition("arm_shoulder_lift", loaded[1]);
    s.setVariablePosition("arm_elbow_flex", loaded[2]);
    s.setVariablePosition("arm_wrist_flex", loaded[3]);
    s.setVariablePosition("arm_wrist_roll", loaded[4]);
    s.setVariablePosition("arm_gripper", loaded[5]);
    s.update();
  };
  set_loaded(state);
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::ALWAYS)
      throw std::runtime_error("the measured loaded settle was rejected");
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("the measured loaded settle failed the complete collision check");
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      !guarded.getEntry("shoulder_motor_collision_proxy", "forearm_holder_collision_proxy", type))
    throw std::runtime_error("the loaded settle lost a support pair");
  // Pressing further into the support than the measured placement leaves the band.
  set_loaded(state);
  state.setVariablePosition("arm_elbow_flex", loaded[2] - 0.06);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::NEVER)
      throw std::runtime_error("the loaded settle exempted a pose pressed past the support");

  // The settle the arm bottoms out in after its own weight slid it past the loaded
  // settle (docs/evidence/settled-rest-20261129.json). It is 0.24 rad below
  // travel_stow and nothing overlaps in the model, but it is a rest the arm holds:
  // the gate closed on it and permission stayed withdrawn. It is accepted as its
  // own measured placement, and the lift-out and fold to travel_stow stay accepted.
  const std::array<double, 6> settled{-0.06444292622748293, -1.5558363617778024,
                                      1.5005995678685313, 1.1921941352084344,
                                      0.06137421545474586, 0.17920478242965};
  auto set_settled = [&](moveit::core::RobotState& s) {
    s.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    s.setVariablePosition("arm_shoulder_pan", settled[0]);
    s.setVariablePosition("arm_shoulder_lift", settled[1]);
    s.setVariablePosition("arm_elbow_flex", settled[2]);
    s.setVariablePosition("arm_wrist_flex", settled[3]);
    s.setVariablePosition("arm_wrist_roll", settled[4]);
    s.setVariablePosition("arm_gripper", settled[5]);
    s.update();
  };
  set_settled(state);
  guarded = detector.guardedMatrix(state, forbidden);
  for (const auto* part : {"forearm_link_collision_proxy", "forearm_holder_collision_proxy"})
    if (!guarded.getEntry("shoulder_motor_collision_proxy", part, type) ||
        type != collision_detection::AllowedCollision::ALWAYS)
      throw std::runtime_error("the settle the arm bottoms out in was rejected");
  for (const auto& pair : {std::make_pair("shoulder_holder_collision_proxy", "roll_holder_collision_proxy"),
                           std::make_pair("shoulder_collision_proxy", "roll_holder_collision_proxy")})
    if (!guarded.getEntry(pair.first, pair.second, type) ||
        type != collision_detection::AllowedCollision::ALWAYS)
      throw std::runtime_error("the settled rest lost a guide pair");
  result.clear();
  detector.checkSelfCollision(contact_request, result, state,
      collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("the settled rest failed the complete collision check");
  // The recovery plans straight to travel_stow, so every state of that motion must
  // keep all four pairs exempt; the first tenth of it leaves the stow ball.
  {
    moveit::core::RobotState stow_state(model);
    stow_state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    stow_state.update();
    for (int i = 0; i <= 20; ++i)
    {
      const double t = i / 20.0;
      state = stow_state;
      state.setVariablePosition("arm_shoulder_pan", settled[0] + t * (0.0092 - settled[0]));
      state.setVariablePosition("arm_shoulder_lift", settled[1] + t * (-1.7967 - settled[1]));
      state.setVariablePosition("arm_elbow_flex", settled[2] + t * (1.6249 - settled[2]));
      state.setVariablePosition("arm_wrist_flex", settled[3] + t * (1.2306 - settled[3]));
      state.setVariablePosition("arm_wrist_roll", settled[4] + t * (-0.0077 - settled[4]));
      state.update();
      guarded = detector.guardedMatrix(state, forbidden);
      for (const auto& pair : {std::make_pair("shoulder_motor_collision_proxy", "forearm_link_collision_proxy"),
                               std::make_pair("shoulder_motor_collision_proxy", "forearm_holder_collision_proxy"),
                               std::make_pair("shoulder_holder_collision_proxy", "roll_holder_collision_proxy"),
                               std::make_pair("shoulder_collision_proxy", "roll_holder_collision_proxy")})
        if (!guarded.getEntry(pair.first, pair.second, type) ||
            type != collision_detection::AllowedCollision::ALWAYS)
          throw std::runtime_error("the stow motion from the settled rest was blocked");
    }
  }
  // Lifted well above the settled placement it is neither this rest nor travel_stow.
  set_settled(state);
  state.setVariablePosition("arm_shoulder_lift", settled[1] + 0.12);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_link_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("the settled rest accepted a pose lifted off it");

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
  state.setVariablePosition("arm_elbow_flex", repositioned[2] + 0.12);
  state.update();
  guarded = detector.guardedMatrix(state, forbidden);
  if (!guarded.getEntry("shoulder_motor_collision_proxy", "forearm_holder_collision_proxy", type) ||
      type != collision_detection::AllowedCollision::NEVER)
    throw std::runtime_error("the repositioned support exempted an unbounded elbow pivot");
  // A settle of a few millimetres along the support is the same resting contact,
  // so it stays accepted; a lift well past the measured travel is not.
  set_repositioned(state);
  state.setVariablePosition("arm_shoulder_lift", repositioned[1] + 0.02);
  state.update();
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("a small settle on the repositioned fold was rejected");
  state.setVariablePosition("arm_shoulder_lift", repositioned[1] - 0.02);
  state.update();
  result.clear();
  detector.checkSelfCollision(contact_request, result, state, collision_detection::AllowedCollisionMatrix(*srdf));
  if (result.collision)
    throw std::runtime_error("a small settle below the repositioned fold was rejected");
  state.setVariablePosition("arm_shoulder_lift", repositioned[1] + 0.15);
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
  state.setVariablePosition("arm_wrist_roll", state.getVariablePosition("arm_wrist_roll") + 0.15);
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
  // The measured rests are a family, not single placements. Around every
  // recorded rest, a small settle must leave nothing blocked except the support
  // pairs themselves: otherwise the arm deadlocks again the next time it calms a
  // few millimetres from the pose that was recorded.
  request.contacts = true;
  request.max_contacts = 200;
  request.max_contacts_per_pair = 3;
  collision_detection::AllowedCollisionMatrix rest_allowed(*srdf);
  for (const auto& pair : srdf->getDisabledCollisionPairs())
    if (pair.reason_ == "MechanicalRest")
      rest_allowed.setEntry(pair.link1_, pair.link2_, true);
  // Only the folds are settle measurements; the two SRDF free poses are exact
  // qualified placements.
  const std::array<std::array<double, 6>, 5> rests{{
    {0.8975979010256552, -1.0172776211624093, 1.6141418664598108, 0.808605288616274, -0.016877909250054834, 0.1805224646533974},
    {0.8991322564120239, -0.9789187365031932, 1.6126075110734421, 0.7825212470480071, -0.015343553863686354, 0.1805224646533974},
    {0.8975979010256552, -0.9651095380258754, 1.5727142710278574, 0.4955967897970711, -0.016877909250054834, 0.17788710020590257},
    {0.015343553863686438, -1.0341555304124643, 1.56964556025512, 0.7441623623887911, -0.11507665397764821, 0.17788710020590257},
    {-0.06444292622748293, -1.5558363617778024, 1.5005995678685313, 1.1921941352084344, 0.06137421545474586, 0.17920478242965},
  }};
  for (const auto& rest : rests)
  {
    for (double lift : {-0.02, 0.0, 0.02})
      for (double elbow : {-0.04, -0.02, 0.0})
        for (double pan : {-0.15, 0.0, 0.15})
          for (double wrist : {-0.03, 0.0, 0.03})
          {
            state.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
            state.setVariablePosition("arm_shoulder_pan", rest[0] + pan);
            state.setVariablePosition("arm_shoulder_lift", rest[1] + lift);
            state.setVariablePosition("arm_elbow_flex", rest[2] + elbow);
            state.setVariablePosition("arm_wrist_flex", rest[3] + wrist);
            state.setVariablePosition("arm_wrist_roll", rest[4]);
            state.setVariablePosition("arm_gripper", rest[5]);
            state.update();
            result.clear();
            detector.CollisionEnvFCL::checkSelfCollision(request, result, state, rest_allowed);
            if (result.collision)
            {
              std::cerr << "blocked settle: lift " << rest[1] + lift << " elbow " << rest[2] + elbow
                        << " pan " << rest[0] + pan << " wrist " << rest[3] + wrist << "\n";
              for (const auto& entry : result.contacts)
                for (const auto& contact : entry.second)
                  std::cerr << "  " << entry.first.first << " x " << entry.first.second
                            << " depth " << contact.depth * 1000 << " mm\n";
              throw std::runtime_error("a settle inside the measured support family was blocked");
            }
          }
  }

  std::cout << "fold/release accepted; unrelated roll isolated; distant contact and floor checked\n"
               "measured rest family accepted across pan, lift, elbow and wrist settle\n";
}
