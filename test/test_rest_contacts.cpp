#include "../src/rest_collision_env.hpp"
#include <urdf_parser/urdf_parser.h>
#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

using Type = collision_detection::AllowedCollision::Type;

struct Pose
{
  const char* name;
  double pan, lift, elbow, flex, roll, gripper;
};

// Every rest measured on the robot. The forearm pads are on the same support in all
// of them; they differ by up to 0.24 rad of lift and 0.13 rad of elbow, which is why
// no pose list can cover the family.
const std::array<Pose, 7> rests{{
  {"travel_stow", 0.0092, -1.7967, 1.6249, 1.2306, -0.0077, 0.2161},
  {"supported_rest", 1.3978, -1.4223, 1.6203, 1.0342, -0.0061, 0.2161},
  {"shoulder_corner_fold", 0.8975979010256552, -1.0172776211624093,
   1.6141418664598108, 0.808605288616274, -0.016877909250054834, 0.1805224646533974},
  {"supported_fold", 0.8991322564120239, -0.9789187365031932,
   1.6126075110734421, 0.7825212470480071, -0.015343553863686354, 0.1805224646533974},
  {"operator_repositioned_fold", 0.8975979010256552, -0.9651095380258754,
   1.5727142710278574, 0.4955967897970711, -0.016877909250054834, 0.17788710020590257},
  {"loaded_settle", 0.015343553863686438, -1.0341555304124643, 1.56964556025512,
   0.7441623623887911, -0.11507665397764821, 0.17788710020590257},
  {"settled_rest", -0.06444292622748293, -1.5558363617778024, 1.5005995678685313,
   1.1921941352084344, 0.06137421545474586, 0.17920478242965},
}};

void set_pose(moveit::core::RobotState& state, const Pose& pose, double pan = 0.0,
              double lift = 0.0, double elbow = 0.0, double flex = 0.0, double roll = 0.0)
{
  state.setToDefaultValues(state.getRobotModel()->getJointModelGroup("arm"), "travel_stow");
  state.setVariablePosition("arm_shoulder_pan", pose.pan + pan);
  state.setVariablePosition("arm_shoulder_lift", pose.lift + lift);
  state.setVariablePosition("arm_elbow_flex", pose.elbow + elbow);
  state.setVariablePosition("arm_wrist_flex", pose.flex + flex);
  state.setVariablePosition("arm_wrist_roll", pose.roll + roll);
  state.setVariablePosition("arm_gripper", pose.gripper);
  state.update();
}

void expect(collision_detection::AllowedCollisionMatrix& guarded, const std::string& first,
            const std::string& second, Type wanted, const std::string& what)
{
  Type actual;
  if (!guarded.getEntry(first, second, actual) || actual != wanted)
    throw std::runtime_error(what);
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

  const collision_detection::AllowedCollisionMatrix srdf_acm(*srdf);
  // A caller that forbids everything: what the gate leaves open is the gate's own
  // decision, not the SRDF's.
  const collision_detection::AllowedCollisionMatrix forbidden(model->getLinkModelNames(), false);
  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 40;
  request.max_contacts_per_pair = 2;
  collision_detection::CollisionResult result;

  const char* pad_pairs[2][2] = {
    {"shoulder_motor_collision_proxy", "forearm_link_collision_proxy"},
    {"shoulder_motor_collision_proxy", "forearm_holder_collision_proxy"},
  };

  // Every measured rest, and every pan, wrist and settle around it, is a place the
  // arm can physically rest, so none of them may be reported as a collision. Pan and
  // the wrist cannot move the forearm pads, so they must stay free across the whole
  // joint range instead of only near a recorded value.
  for (const auto& pose : rests)
  {
    // Pan and the wrist do not move the forearm pads, so the rest must not depend on
    // them. The sweep stops where the arm genuinely runs into the robot: within a few
    // tenths of a radian of 1.6 rad of pan the folded gripper reaches the front
    // camera, and past about 1.30 rad of wrist flex the wrist reaches the shoulder.
    // Those are fold contacts, not supports, and the gate still reports them.
    for (double pan : {-0.3, 0.0, 0.3})
      for (double lift : {-0.02, 0.0, 0.02})
        // Gravity settles the elbow toward the pads, never past the body stop above
        // the stow pose; lifting the elbow is the press case below.
        for (double elbow : {-0.04, -0.02, 0.0})
          for (double flex : {-0.08, 0.0, 0.05})
            for (double roll : {-0.3, 0.0, 0.3})
            {
              set_pose(state, pose, pan, lift, elbow, flex, roll);
              result.clear();
              detector.checkSelfCollision(request, result, state, srdf_acm);
              if (result.collision)
              {
                std::cerr << "blocked rest: " << pose.name << " pan " << pose.pan + pan
                          << " lift " << pose.lift + lift << " elbow " << pose.elbow + elbow
                          << " flex " << pose.flex + flex << " roll " << pose.roll + roll << "\n";
                for (const auto& entry : result.contacts)
                  for (const auto& contact : entry.second)
                    std::cerr << "  " << entry.first.first << " x " << entry.first.second
                              << " depth " << contact.depth * 1000 << " mm\n";
                throw std::runtime_error("a rest the arm holds was reported as a collision");
              }
            }

    // The gate's own decision at the measured pose: the pads carry the arm and are
    // exempt, and nothing else is.
    set_pose(state, pose);
    auto guarded = detector.guardedMatrix(state, forbidden);
    for (const auto& pair : pad_pairs)
      expect(guarded, pair[0], pair[1], collision_detection::AllowedCollision::ALWAYS,
             std::string("the forearm pad was not accepted at ") + pose.name);
    expect(guarded, "shoulder_motor_collision_proxy", "forearm_collision_proxy",
           collision_detection::AllowedCollision::NEVER,
           "the forearm body was exempted against the servo");
    expect(guarded, "arm_ground_keepout_proxy", "roll_holder_collision_proxy",
           collision_detection::AllowedCollision::NEVER, "floor collision permission changed");
  }

  // Leaving the support is the same contact: unfolding the elbow lifts the pads off
  // the corner, and the whole release must stay accepted or the arm is trapped.
  for (const auto& pose : rests)
    for (int step = 0; step <= 40; ++step)
    {
      set_pose(state, pose, 0.0, 0.0, -0.001 * step);
      result.clear();
      detector.checkSelfCollision(request, result, state, srdf_acm);
      if (result.collision)
        throw std::runtime_error(std::string("the release from ") + pose.name + " was blocked");
    }

  // A settle does not have to be a recorded one: the arm sliding 0.185 rad up the
  // corner with the pads still on it is on the same support.
  set_pose(state, rests[0], 0.0, 0.185);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (result.collision)
    throw std::runtime_error("a settle along the support was rejected");

  // The wrist guide is exempt because its proxies cannot measure it: the fold the
  // operator saw a gap in models 24.9 mm of overlap, and rolling the wrist into it
  // models 25.0 mm. The forearm pads stay exempt regardless of the roll.
  set_pose(state, rests[3], 0.0, 0.0, 0.0, 0.0, 0.5);
  auto guarded = detector.guardedMatrix(state, forbidden);
  expect(guarded, "shoulder_collision_proxy", "roll_holder_collision_proxy",
         collision_detection::AllowedCollision::ALWAYS, "the modeled guide rest was rejected");
  expect(guarded, "shoulder_motor_collision_proxy", "forearm_link_collision_proxy",
         collision_detection::AllowedCollision::ALWAYS,
         "an unrelated wrist roll revoked the forearm support");

  // A press is not a rest: held 0.8 rad above its support the forearm body meets the
  // servo, folded into the servo it overlaps by 6 mm, and driven 0.017 rad past the
  // stow pose the body stop is already 0.3 mm in. All are reported so planning cannot
  // drive through them.
  set_pose(state, rests[1], 0.0, 0.8);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (!result.collision) throw std::runtime_error("an arm held off its support was accepted");
  set_pose(state, rests[0], 0.0, 0.0, 0.2);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (!result.collision) throw std::runtime_error("a forearm folded into the servo was accepted");
  {
    moveit::core::RobotState jam(model);
    jam.setToDefaultValues(model->getJointModelGroup("arm"), "travel_stow");
    jam.setVariablePosition("arm_shoulder_lift", -1.86);
    jam.setVariablePosition("arm_elbow_flex", 1.72);
    jam.setVariablePosition("arm_wrist_flex", 0.3);
    jam.setVariablePosition("arm_wrist_roll", 0.0);
    jam.update();
    result.clear();
    detector.checkSelfCollision(request, result, jam, srdf_acm);
    if (!result.collision) throw std::runtime_error("a deep pad press was accepted");
  }

  // The body stop keeps zero tolerance: 0.017 rad of elbow past the stow pose puts it
  // 0.3 mm into the servo and that must be reported, shallow overlap or not.
  set_pose(state, rests[0], 0.0, 0.0, 0.02);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (!result.collision) throw std::runtime_error("the forearm body stop was exempted");

  // The proxies report up to 2.3 mm between the wrist roll holder and the arm
  // pedestal on a folded pose the arm holds, so the self-contact band has to absorb
  // it; otherwise that rest disarms the arm exactly like the support poses did.
  set_pose(state, rests[3], 0.3, 0.02, 0.0, 0.05, 0.0);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (result.collision)
    throw std::runtime_error("proxy grazing between the wrist and the pedestal was rejected");

  // A real fold contact is deeper and must stay reported: folding the wrist 1.40 rad
  // puts it 5.3 mm into the shoulder, which the real arm cannot hold.
  set_pose(state, rests[0], 0.0, 0.0, 0.0, 1.40 - rests[0].flex, 0.0);
  result.clear();
  detector.checkSelfCollision(request, result, state, srdf_acm);
  if (!result.collision) throw std::runtime_error("a wrist folded into the shoulder was accepted");

  std::cout << "every measured rest and settle accepted at any pan and wrist; release accepted\n"
               "rest interfaces exempt by contact, self-contact noise absorbed, "
               "forearm body stop and world checks strict\n";
  return 0;
}
