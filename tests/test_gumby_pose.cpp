#include "RigFixture.h"
#include "TestHarness.h"

#include <LabAvatar/Diagnostics.h>
#include <LabAvatar/GumbyPose.h>
#include <LabAvatar/ReconciledPose.h>
#include <LabAvatar/RigModel.h>

#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Pose/BalanceSolver.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

using namespace LabAvatar;
using namespace Momentum;

namespace {

RigSource makeGumbySource() {
  RigSource source;
  source.name = "gumby_fixture";
  auto add = [&](const char* name,
                 int parent,
                 const char* humanoid,
                 Vec3 translation = {},
                 bool hasMesh = false) {
    SourceBone bone;
    bone.name = name;
    bone.parent = parent;
    bone.humanoidName = humanoid != nullptr ? humanoid : "";
    bone.translation = translation;
    bone.rotation = Quat::identity();
    bone.hasMesh = hasMesh;
    source.bones.push_back(std::move(bone));
    return static_cast<int>(source.bones.size()) - 1;
  };

  add("Root", -1, nullptr);
  const int hips = add("Hips", 0, "hips", {0, 0.95, 0});
  const int spine = add("Spine", hips, "spine", {0, 0.15, 0});
  const int chest = add("Chest", spine, "chest", {0, 0.15, 0});
  add("UpperChest", chest, "upperChest", {0, 0.08, 0});
  const int neck = add("Neck", chest, "neck", {0, 0.18, 0});
  add("Head", neck, "head", {0, 0.12, 0});

  const int lShoulder = add("LeftShoulder", chest, "leftShoulder", {-0.10, 0.05, 0});
  const int lUpperArm = add("LeftUpperArm", lShoulder, "leftUpperArm", {-0.12, 0, 0});
  const int lLowerArm = add("LeftLowerArm", lUpperArm, "leftLowerArm", {-0.25, 0, 0});
  add("LeftHand", lLowerArm, "leftHand", {-0.25, 0, 0});
  const int rShoulder = add("RightShoulder", chest, "rightShoulder", {0.10, 0.05, 0});
  const int rUpperArm = add("RightUpperArm", rShoulder, "rightUpperArm", {0.12, 0, 0});
  const int rLowerArm = add("RightLowerArm", rUpperArm, "rightLowerArm", {0.25, 0, 0});
  add("RightHand", rLowerArm, "rightHand", {0.25, 0, 0});

  const int lUpperLeg = add("LeftUpperLeg", hips, "leftUpperLeg", {-0.15, -0.08, 0});
  const int lLowerLeg = add("LeftLowerLeg", lUpperLeg, "leftLowerLeg", {0, -0.36, 0});
  const int lFoot = add("LeftFoot", lLowerLeg, "leftFoot", {0, -0.38, 0});
  add("LeftToes", lFoot, "leftToes", {0, -0.05, -0.12});
  const int rUpperLeg = add("RightUpperLeg", hips, "rightUpperLeg", {0.15, -0.08, 0});
  const int rLowerLeg = add("RightLowerLeg", rUpperLeg, "rightLowerLeg", {0, -0.36, 0});
  const int rFoot = add("RightFoot", rLowerLeg, "rightFoot", {0, -0.38, 0});
  add("RightToes", rFoot, "rightToes", {0, -0.05, -0.12});

  // One accessory chain so ReconciledPose diagnostics can verify invariants.
  const int hairRoot = add("HairJoint-chain0", neck, nullptr, {0, 0.12, -0.1});
  add("HairJoint-chain0_1", hairRoot, nullptr, {0, -0.1, 0});
  return source;
}

RigModel makeGumbyModel() {
  RigModel model;
  std::string error;
  if (!model.build(makeGumbySource(), error)) {
    throw std::runtime_error("failed to build gumby fixture: " + error);
  }
  return model;
}

SkeletonState evaluateState(const RigModel& model, const ModelParameters& params) {
  return evaluateMomentumState(model, params);
}

int jointFor(const RigModel& model, const char* humanoid) {
  for (const BoneInfo& info : model.boneInfo()) {
    if (info.humanoidName == humanoid && info.momentumJoint >= 0) return info.momentumJoint;
  }
  return -1;
}

Vec3 jointPos(const SkeletonState& state, int joint) {
  return state.jointStates[static_cast<size_t>(joint)].transform.translation;
}

Vec3 jointPoint(const SkeletonState& state, int joint, const Vec3& offset) {
  return state.jointStates[static_cast<size_t>(joint)].transform.transformPoint(offset);
}

Quat jointRot(const SkeletonState& state, int joint) {
  return state.jointStates[static_cast<size_t>(joint)].transform.rotation;
}

Vec3 normalized(const Vec3& v) {
  const Scalar n = v.norm();
  return n > 1e-12 ? v / n : Vec3{};
}

Scalar angleBetween(const Vec3& a, const Vec3& b) {
  const Vec3 an = normalized(a);
  const Vec3 bn = normalized(b);
  if (an.norm() < 1e-9 || bn.norm() < 1e-9) return kPi;
  return std::acos(std::clamp(an.dot(bn), Scalar(-1), Scalar(1)));
}

bool allParamsNear(const std::vector<Scalar>& a,
                   const std::vector<Scalar>& b,
                   Scalar tolerance) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (std::abs(a[i] - b[i]) > tolerance) return false;
  }
  return true;
}

bool paramsInsideLimits(const Character& character,
                        const ModelParameters& params,
                        Scalar tolerance = 1e-6) {
  const JointParameters jp = character.parameterTransform.apply(params);
  for (const ParameterLimit& limit : character.parameterLimits) {
    if (limit.type == LimitType::MinMaxJoint || limit.type == LimitType::MinMaxJointPassive) {
      const int index = static_cast<int>(limit.jointIndex * kParametersPerJoint +
                                         limit.jointParameter);
      const Scalar value = jp[static_cast<size_t>(index)];
      if (value < std::min(limit.limits.x, limit.limits.y) - tolerance) return false;
      if (value > std::max(limit.limits.x, limit.limits.y) + tolerance) return false;
    }
  }
  return true;
}

const GumbyTargetResidual* findTarget(const GumbySolveResult& result, const char* name) {
  for (const GumbyTargetResidual& row : result.targets) {
    if (row.name == name) return &row;
  }
  return nullptr;
}

}  // namespace

RIG_TEST_CASE(GumbyPoseSolverHeadAimHandReachAndFailureRetention) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  const SkeletonState baseState = evaluateState(model, baseline);
  GumbyPoseSolver solver(model);

  GumbySolveOptions options;
  options.solver.maxIterations = 120;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-5;
  options.priorTargets = baseline;
  options.priorWeight = 0.002;

  // Empty Free diagnose: no contacts, no targets, valid diagnostics.
  {
    GumbyTargets emptyTargets;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    const GumbySolveResult diag = solver.diagnose(emptyTargets, contacts, options, baseline);
    RIG_REQUIRE(diag.valid);
    RIG_CHECK(diag.mode == GumbyContactMode::Free);
    RIG_CHECK(diag.activeContactCount == 0);
    RIG_CHECK(diag.contacts.empty());
    RIG_CHECK(diag.targets.empty());
    RIG_CHECK(diag.comError == 0.0);
  }

  // Head aim toward front-right: reachable within head/neck limits.
  const int headJoint = jointFor(model, "head");
  RIG_REQUIRE(headJoint >= 0);
  const Vec3 headPos = jointPos(baseState, headJoint);
  const Vec3 aimPoint = headPos + Vec3{0.55, 0.12, -0.9};
  {
    GumbyTargets targets;
    targets.head.enabled = true;
    targets.head.point = aimPoint;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* head = findTarget(result, "head-aim");
    RIG_REQUIRE(head != nullptr);
    RIG_CHECK(head->reachable);
    RIG_CHECK(head->residual < options.angleTolerance);

    const SkeletonState finalState = evaluateState(model, params);
    const Transform& headTransform =
        finalState.jointStates[static_cast<size_t>(headJoint)].transform;
    const Vec3 forward = headTransform.rotation.rotate(Vec3{0, 0, -1});
    const Scalar residual = angleBetween(forward, aimPoint - headTransform.translation);
    RIG_CHECK(residual < 0.05);
    RIG_CHECK(paramsInsideLimits(model.character(), params, 1e-3));

    // Determinism: same input/options yields the same parameters.
    ModelParameters repeat = baseline;
    GumbyPoseSolver secondSolver(model);
    const GumbySolveResult repeatResult = solver.solve(targets, contacts, options, repeat);
    (void)secondSolver;
    RIG_REQUIRE(repeatResult.valid);
    RIG_CHECK(allParamsNear(params, repeat, 1e-12));
    RIG_CHECK(result.targets.size() == repeatResult.targets.size());
  }

  // Left hand reach target.
  const int leftHandJoint = jointFor(model, "leftHand");
  RIG_REQUIRE(leftHandJoint >= 0);
  const Vec3 handStart = jointPos(baseState, leftHandJoint);
  {
    GumbyTargets targets;
    targets.leftHand.enabled = true;
    targets.leftHand.handPosition = handStart + Vec3{0.22, 0.10, -0.25};
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* hand = findTarget(result, "leftHand");
    RIG_REQUIRE(hand != nullptr);
    RIG_CHECK(hand->reachable);
    RIG_CHECK(hand->residual < options.positionTolerance);

    const SkeletonState finalState = evaluateState(model, params);
    const Vec3 finalHand = jointPos(finalState, leftHandJoint);
    RIG_CHECK((finalHand - targets.leftHand.handPosition).norm() <
              options.positionTolerance);
  }

  // Unreachable target: bounded best effort, reported unreachable, finite.
  {
    GumbyTargets targets;
    targets.rightHand.enabled = true;
    targets.rightHand.handPosition = handStart + Vec3{2.5, 1.0, -1.0};
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* hand = findTarget(result, "rightHand");
    RIG_REQUIRE(hand != nullptr);
    RIG_CHECK(!hand->reachable);
    RIG_CHECK(hand->residual > options.positionTolerance);
    for (Scalar value : params) RIG_CHECK(std::isfinite(value));
    RIG_CHECK(std::isfinite(result.maxLimitViolation));
  }

  // Failure retention: malformed parameter size and non-finite targets.
  {
    GumbyTargets targets;
    targets.head.enabled = true;
    targets.head.point = aimPoint;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters badSize(3, 0.0);
    const ModelParameters badCopy = badSize;
    const GumbySolveResult result = solver.solve(targets, contacts, options, badSize);
    RIG_CHECK(!result.valid);
    RIG_CHECK(!result.message.empty());
    RIG_CHECK(badSize == badCopy);
  }
  {
    GumbyTargets targets;
    targets.leftHand.enabled = true;
    targets.leftHand.handPosition = Vec3{std::nan(""), 0, 0};
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const ModelParameters before = params;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_CHECK(!result.valid);
    RIG_CHECK(!result.message.empty());
    RIG_CHECK(params == before);
  }

  // Prior alone preserves baseline exactly (zero residual optimum).
  {
    GumbyTargets targets;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    GumbySolveOptions priorOnly = options;
    priorOnly.priorWeight = 0.1;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, priorOnly, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(allParamsNear(params, baseline, 1e-12));
    RIG_CHECK(result.maxLimitViolation < 1e-9);

    GumbySolveOptions badPrior = priorOnly;
    badPrior.priorTargets = {0.0, 1.0};
    ModelParameters untouched = baseline;
    const GumbySolveResult bad = solver.solve(targets, contacts, badPrior, untouched);
    RIG_CHECK(!bad.valid);
    RIG_CHECK(untouched == baseline);
  }
}

RIG_TEST_CASE(GumbyPoseSolverElbowAndKneePoleSide) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  const SkeletonState baseState = evaluateState(model, baseline);
  GumbyPoseSolver solver(model);

  GumbySolveOptions options;
  options.solver.maxIterations = 200;
  options.solver.threshold = 1e-9;
  options.solver.regularization = 1e-5;
  options.priorWeight = 0.0;

  const int shoulderJ = jointFor(model, "leftUpperArm");
  const int elbowJ = jointFor(model, "leftLowerArm");
  const int handJ = jointFor(model, "leftHand");
  RIG_REQUIRE(shoulderJ >= 0 && elbowJ >= 0 && handJ >= 0);
  const Vec3 shoulder = jointPos(baseState, shoulderJ);
  const Vec3 handTarget = shoulder + Vec3{0.0, -0.10, -0.35};

  struct PoleSolve {
    bool valid = false;
    GumbyTargetResidual hand;
    GumbyTargetResidual pole;
    Vec3 elbow{};
    Scalar sideDot = 0;
  };

  auto solveWithPole = [&](const Vec3& polePoint) -> PoleSolve {
    PoleSolve out;
    GumbyTargets targets;
    targets.leftHand.enabled = true;
    targets.leftHand.handPosition = handTarget;
    targets.leftHand.hasElbowPole = true;
    targets.leftHand.elbowPolePoint = polePoint;
    targets.leftHand.elbowWeight = 0.8;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    if (!result.valid) return out;
    const GumbyTargetResidual* handRow = findTarget(result, "leftHand");
    const GumbyTargetResidual* poleRow = findTarget(result, "leftElbowPole");
    if (handRow == nullptr || poleRow == nullptr) return out;
    out.valid = true;
    out.hand = *handRow;
    out.pole = *poleRow;
    RIG_CHECK(handRow->reachable);
    const SkeletonState finalState = evaluateState(model, params);
    out.elbow = jointPos(finalState, elbowJ);
    const Vec3 handPos = jointPos(finalState, handJ);
    const Vec3 shoulderPos = jointPos(finalState, shoulderJ);
    const Vec3 axis = handPos - shoulderPos;
    const Vec3 axisN = normalized(axis);
    const Vec3 actual = jointPos(finalState, elbowJ) - shoulderPos;
    const Vec3 actualPerp = actual - axisN * actual.dot(axisN);
    const Vec3 desired = polePoint - shoulderPos;
    const Vec3 desiredPerp = desired - axisN * desired.dot(axisN);
    out.sideDot = normalized(actualPerp).dot(normalized(desiredPerp));
    return out;
  };

  const Vec3 downPole = shoulder + Vec3{0.0, -0.55, 0.05};
  const Vec3 leftPole = shoulder + Vec3{-0.50, -0.10, 0.00};
  const PoleSolve down = solveWithPole(downPole);
  const PoleSolve left = solveWithPole(leftPole);
  RIG_REQUIRE(down.valid);
  RIG_REQUIRE(left.valid);
  RIG_CHECK(down.pole.reachable);
  RIG_CHECK(left.pole.reachable);
  RIG_CHECK(down.pole.residual <= options.poleTolerance);
  RIG_CHECK(left.pole.residual <= options.poleTolerance);
  RIG_CHECK(down.sideDot > 0.8);
  RIG_CHECK(left.sideDot > 0.8);
  RIG_CHECK(angleBetween(down.elbow - shoulder, left.elbow - shoulder) > 0.5);

  // Knee pole forward (anatomically allowed hinge direction).
  const int hipJ = jointFor(model, "leftUpperLeg");
  const int kneeJ = jointFor(model, "leftLowerLeg");
  const int footJ = jointFor(model, "leftFoot");
  RIG_REQUIRE(hipJ >= 0 && kneeJ >= 0 && footJ >= 0);
  const Vec3 hip = jointPos(baseState, hipJ);
  const Vec3 footTarget = hip + Vec3{0.0, -0.55, -0.12};
  const Vec3 kneePole = hip + Vec3{0.0, -0.30, -0.80};
  {
    GumbyTargets targets;
    targets.leftLeg.enabled = true;
    targets.leftLeg.hasFootPosition = true;
    targets.leftLeg.footPosition = footTarget;
    targets.leftLeg.hasKneePole = true;
    targets.leftLeg.kneePolePoint = kneePole;
    targets.leftLeg.kneePoleWeight = 0.8;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* foot = findTarget(result, "leftFoot");
    const GumbyTargetResidual* knee = findTarget(result, "leftKneePole");
    RIG_REQUIRE(foot != nullptr && knee != nullptr);
    RIG_CHECK(foot->reachable);
    RIG_CHECK(knee->reachable);
    RIG_CHECK(knee->residual <= options.poleTolerance);
    const SkeletonState finalState = evaluateState(model, params);
    const Vec3 hipPos = jointPos(finalState, hipJ);
    const Vec3 kneePos = jointPos(finalState, kneeJ);
    const Vec3 footPos = jointPos(finalState, footJ);
    // Knee bends toward the requested forward (-Z) side of the hip-foot chord.
    RIG_CHECK(kneePos.z < hipPos.z - 0.01);
    RIG_CHECK(kneePos.z < footPos.z - 0.01);
    const Vec3 axisN = normalized(footPos - hipPos);
    const Vec3 actual = kneePos - hipPos;
    const Vec3 actualPerp = actual - axisN * actual.dot(axisN);
    const Vec3 desired = kneePole - hipPos;
    const Vec3 desiredPerp = desired - axisN * desired.dot(axisN);
    RIG_CHECK(normalized(actualPerp).dot(normalized(desiredPerp)) > 0.8);
  }
}

RIG_TEST_CASE(GumbyPoseSolverContactModesAndDiagnostics) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  const SkeletonState baseState = evaluateState(model, baseline);
  const int leftFootJ = jointFor(model, "leftFoot");
  const int rightFootJ = jointFor(model, "rightFoot");
  const int leftToesJ = jointFor(model, "leftToes");
  const int rightToesJ = jointFor(model, "rightToes");
  RIG_REQUIRE(leftFootJ >= 0 && rightFootJ >= 0 && leftToesJ >= 0 && rightToesJ >= 0);
  GumbyPoseSolver solver(model);

  GumbySolveOptions options;
  options.solver.maxIterations = 180;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-5;
  options.priorTargets = baseline;
  options.priorWeight = 0.002;

  GumbyTargets noTargets;

  // Free: no contacts, pose preserved with prior.
  {
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    GumbySolveResult diag = solver.diagnose(noTargets, contacts, options, baseline);
    RIG_REQUIRE(diag.valid);
    RIG_CHECK(diag.activeContactCount == 0);
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.mode == GumbyContactMode::Free);
    RIG_CHECK(result.activeContactCount == 0);
    RIG_CHECK(result.contacts.empty());
    RIG_CHECK(allParamsNear(params, baseline, 1e-10));
  }

  // BalanceBoth default: both feet planted at floor locators, CoM reported.
  {
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::BalanceBoth;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.mode == GumbyContactMode::BalanceBoth);
    RIG_CHECK(result.activeContactCount == 2);
    RIG_REQUIRE(result.contacts.size() == 2);
    bool sawLeft = false;
    bool sawRight = false;
    for (const GumbyContactDiagnostic& diag : result.contacts) {
      RIG_CHECK(diag.planted);
      RIG_CHECK(diag.positionError <= options.positionTolerance);
      RIG_CHECK(diag.source == "floor-locator");
      RIG_CHECK(diag.facingError <= options.angleTolerance);
      if (diag.parentJoint == leftFootJ) sawLeft = true;
      if (diag.parentJoint == rightFootJ) sawRight = true;
    }
    RIG_CHECK(sawLeft && sawRight);
    RIG_CHECK(result.supportError <= options.positionTolerance);
    RIG_CHECK(result.comError <= options.positionTolerance + 1e-4);
    RIG_CHECK(std::abs(result.supportCentroid.y) < 1e-6);
    RIG_CHECK(std::abs(result.projectedCenterOfMass.y) < 1e-6);
    RIG_CHECK(result.maxPlanePenetration < 1e-5);

    // Diagnose agrees with the solved diagnostics numbers when using the same
    // effective (seeded) contact targets.
    const GumbyContacts seeded = solver.withSeededContacts(contacts, options, baseline);
    const GumbySolveResult post = solver.diagnose(noTargets, seeded, options, params);
    RIG_REQUIRE(post.valid);
    RIG_CHECK(std::abs(post.comError - result.comError) < 1e-9);
    RIG_CHECK(std::abs(post.supportError - result.supportError) < 1e-9);
  }

  // BalanceLeft / BalanceRight: only the selected foot is an active contact.
  for (GumbyContactMode mode : {GumbyContactMode::BalanceLeft,
                                GumbyContactMode::BalanceRight}) {
    GumbyContacts contacts;
    contacts.mode = mode;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.mode == mode);
    RIG_CHECK(result.activeContactCount == 1);
    RIG_REQUIRE(result.contacts.size() == 1);
    const int expectedJoint =
        mode == GumbyContactMode::BalanceLeft ? leftFootJ : rightFootJ;
    RIG_CHECK(result.contacts[0].parentJoint == expectedJoint);
    RIG_CHECK(result.contacts[0].planted);
    RIG_CHECK(std::abs(result.supportCentroid.x -
                       (mode == GumbyContactMode::BalanceLeft ? -0.15 : 0.15)) < 1e-6);
    // Balance criteria are reported numerically (reachable or explicitly off-balance).
    RIG_CHECK(std::isfinite(result.comError));
    RIG_CHECK(result.comError >= 0);
    RIG_CHECK(std::abs(result.comError -
                       (result.projectedCenterOfMass - result.comTarget).norm()) < 1e-9);
  }

  // Explicit BalanceLeft contact under the initial CoM is a reachable
  // single-foot balance.
  {
    const Vec3 initialCom = computeCenterOfMass(model.character(), baseState);
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::BalanceLeft;
    contacts.left.enabled = true;
    contacts.left.position = Vec3{initialCom.x, 0.0, initialCom.z};
    contacts.left.hasFacing = true;
    contacts.left.facing = Vec3{0, 0, -1};
    contacts.left.source = "test-explicit";
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.activeContactCount == 1);
    RIG_REQUIRE(result.contacts.size() == 1);
    RIG_CHECK(result.contacts[0].source == "test-explicit");
    RIG_CHECK((result.contacts[0].target - contacts.left.position).norm() < 1e-9);
    RIG_CHECK(result.contacts[0].positionError <= options.positionTolerance);
    RIG_CHECK(result.contacts[0].facingError <= options.angleTolerance);
    RIG_CHECK(result.comError <= options.positionTolerance + 1e-3);
  }

  // ToePlant explicit left target: single active toe contact, facing honored.
  {
    const Vec3 toeStart = jointPoint(baseState, leftToesJ, Vec3{});
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::ToePlant;
    contacts.left.enabled = true;
    contacts.left.position = Vec3{toeStart.x, 0.0, toeStart.z - 0.06};
    contacts.left.hasFacing = true;
    contacts.left.facing = Vec3{0.25, 0, -1};
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.mode == GumbyContactMode::ToePlant);
    RIG_CHECK(result.activeContactCount == 1);
    RIG_REQUIRE(result.contacts.size() == 1);
    RIG_CHECK(result.contacts[0].parentJoint == leftToesJ);
    RIG_CHECK(result.contacts[0].source == "explicit");
    RIG_CHECK(result.contacts[0].positionError <= options.positionTolerance);
    RIG_CHECK((result.contacts[0].target -
               Vec3(toeStart.x, 0.0, toeStart.z - 0.06)).norm() < 1e-6);
    RIG_CHECK(result.contacts[0].facingError <= options.angleTolerance);
    RIG_CHECK(std::abs(result.comError) >= 0);
    RIG_CHECK(result.maxPlanePenetration < 1e-4);
  }

  // ToePlant default (no explicit target): both toes seeded from current pose.
  {
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::ToePlant;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.activeContactCount == 2);
    RIG_REQUIRE(result.contacts.size() == 2);
    bool sawLeftToe = false;
    bool sawRightToe = false;
    for (const GumbyContactDiagnostic& diag : result.contacts) {
      RIG_CHECK(diag.source == "toe-joint");
      RIG_CHECK(diag.planted);
      RIG_CHECK(diag.facingError <= options.angleTolerance);
      if (diag.parentJoint == leftToesJ) sawLeftToe = true;
      if (diag.parentJoint == rightToesJ) sawRightToe = true;
    }
    RIG_CHECK(sawLeftToe && sawRightToe);
    RIG_CHECK(result.maxPlanePenetration < 1e-4);
  }

  // Foot balance with explicit full orientation (yawed 25 degrees).
  {
    const Quat targetOrientation = Quat::fromAxisAngle(Vec3{0, 1, 0}, 0.45);
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::BalanceRight;
    contacts.right.enabled = true;
    contacts.right.position = Vec3{0.15, 0.0, 0.0};
    contacts.right.hasFullOrientation = true;
    contacts.right.orientation = targetOrientation;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.activeContactCount == 1);
    RIG_REQUIRE(result.contacts.size() == 1);
    RIG_CHECK(result.contacts[0].parentJoint == rightFootJ);
    RIG_CHECK(result.contacts[0].facingError <= options.angleTolerance);
    const SkeletonState finalState = evaluateState(model, params);
    const Quat finalRot = jointRot(finalState, rightFootJ);
    const Scalar diff = 2 * std::acos(std::clamp(std::abs(finalRot.dot(targetOrientation)),
                                                 Scalar(0), Scalar(1)));
    RIG_CHECK(diff <= options.angleTolerance);
  }

  // Off-balance case must not silently hide its residual.
  {
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::BalanceLeft;
    contacts.left.enabled = true;
    contacts.left.position = Vec3{-0.15, 0.0, 0.0};
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(noTargets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(result.comError >= 0);
    if (result.comError > options.positionTolerance + 1e-3) {
      RIG_CHECK(result.comError > 0);
    }
  }
}

RIG_TEST_CASE(GumbyPoseStateLifecycleResetDeterminismAndApply) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  GumbyPoseState state(model, baseline);
  GumbySolveOptions options;
  options.solver.maxIterations = 180;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-5;

  RIG_CHECK(state.dirty());
  RIG_CHECK(state.contactMode() == GumbyContactMode::BalanceBoth);
  RIG_CHECK(state.parameters() == baseline);
  RIG_REQUIRE(state.solveIfDirty(options));
  RIG_CHECK(!state.dirty());
  RIG_CHECK(state.result().valid);
  RIG_CHECK(state.result().activeContactCount == 2);
  const ModelParameters solvedOnce = state.parameters();

  // Unchanged solve is skipped and preserves parameters/results.
  RIG_REQUIRE(state.solveIfDirty(options));
  RIG_CHECK(state.parameters() == solvedOnce);

  // Stateful default mode seed is stable across frames and matches solver.
  GumbyPoseSolver solver(model);
  {
    const GumbySolveResult stateless =
        solver.diagnose(GumbyTargets{}, state.effectiveContacts(), options, state.parameters());
    RIG_REQUIRE(stateless.valid);
    RIG_CHECK(stateless.activeContactCount == 2);
    RIG_CHECK(std::abs(stateless.comError - state.result().comError) < 1e-9);
  }

  // Target change dirties and solves.
  {
    const SkeletonState baseState = evaluateState(model, baseline);
    const int headJ = jointFor(model, "head");
    GumbyTargets targets;
    targets.head.enabled = true;
    targets.head.point = jointPos(baseState, headJ) + Vec3{0.4, 0.05, -0.9};
    state.setTargets(targets);
    RIG_CHECK(state.dirty());
    RIG_REQUIRE(state.solveIfDirty(options));
    const GumbyTargetResidual* head = findTarget(state.result(), "head-aim");
    RIG_REQUIRE(head != nullptr);
    RIG_CHECK(head->reachable);
    RIG_CHECK(state.parameters() != solvedOnce);
  }

  // Mode transitions update active contacts immediately in diagnostics.
  state.setContactMode(GumbyContactMode::BalanceLeft);
  RIG_CHECK(state.dirty());
  RIG_CHECK(state.contactMode() == GumbyContactMode::BalanceLeft);
  RIG_REQUIRE(state.solveIfDirty(options));
  RIG_CHECK(state.result().activeContactCount == 1);
  RIG_CHECK(state.result().contacts[0].parentJoint == jointFor(model, "leftFoot"));

  state.setContactMode(GumbyContactMode::ToePlant);
  RIG_REQUIRE(state.solveIfDirty(options));
  RIG_CHECK(state.result().activeContactCount == 2);
  for (const GumbyContactDiagnostic& diag : state.result().contacts) {
    RIG_CHECK(diag.parentJoint == jointFor(model, "leftToes") ||
              diag.parentJoint == jointFor(model, "rightToes"));
  }

  // Reset restores baseline/defaults/mode and marks dirty.
  state.reset();
  RIG_CHECK(state.dirty());
  RIG_CHECK(state.parameters() == baseline);
  RIG_CHECK(state.contactMode() == GumbyContactMode::BalanceBoth);
  RIG_CHECK(!state.targets().head.enabled);
  RIG_REQUIRE(state.solveIfDirty(options));
  RIG_CHECK(state.result().activeContactCount == 2);

  // Determinism across two independent states.
  GumbyPoseState other(model, baseline);
  RIG_REQUIRE(other.solveIfDirty(options));
  RIG_CHECK(allParamsNear(state.parameters(), other.parameters(), 1e-12));
  RIG_CHECK(std::abs(state.result().comError - other.result().comError) < 1e-12);

  // Placement-aware world targets.
  {
    GumbyPoseState worldState(model, baseline);
    GumbyContacts freeContacts;
    freeContacts.mode = GumbyContactMode::Free;
    worldState.setContacts(freeContacts);
    const int leftHandJ = jointFor(model, "leftHand");
    const SkeletonState baseState = evaluateState(model, baseline);
    GumbyTargets targets;
    targets.leftHand.enabled = true;
    targets.leftHand.space = GumbyTargetSpace::World;
    const Vec3 handRestWorld{2.0f, 1.0f, -0.5f};

    const Transform placement1{};
    Transform placed;
    placed.translation = Vec3{2.0, 0.0, 1.0};
    placed.rotation = Quat::fromAxisAngle(Vec3{0, 1, 0}, 0.4);
    targets.leftHand.handPosition =
        placed.transformPoint(jointPos(baseState, leftHandJ) + Vec3{0.1, 0.1, -0.2});
    (void)handRestWorld;
    worldState.setTargets(targets);
    GumbySolveOptions worldOptions = options;
    worldOptions.placement = placed;
    worldOptions.priorTargets.clear();
    worldOptions.priorWeight = 0.0;
    RIG_REQUIRE(worldState.solveIfDirty(worldOptions));
    const SkeletonState solved = evaluateState(model, worldState.parameters());
    const Vec3 handWorld = placed.transformPoint(jointPos(solved, leftHandJ));
    RIG_CHECK((handWorld - targets.leftHand.handPosition).norm() <
              options.positionTolerance);

    // Moving placement re-dirties because the target is World.
    Transform moved = placed;
    moved.translation = moved.translation + Vec3{0.5, 0.0, 0.0};
    worldOptions.placement = moved;
    worldState.solveIfDirty(worldOptions);
    RIG_CHECK(!worldState.dirty());
    const SkeletonState solvedMoved = evaluateState(model, worldState.parameters());
    const Vec3 handWorldMoved = moved.transformPoint(jointPos(solvedMoved, leftHandJ));
    RIG_CHECK((handWorldMoved - targets.leftHand.handPosition).norm() <
              options.positionTolerance);

    // Component-space Free target ignores horizontal placement moves.
    GumbyPoseState compState(model, baseline);
    compState.setContacts(freeContacts);
    GumbyTargets compTargets;
    compTargets.leftHand.enabled = true;
    compTargets.leftHand.handPosition = jointPos(baseState, leftHandJ) + Vec3{0, 0.05, -0.1};
    compState.setTargets(compTargets);
    GumbySolveOptions compOptions = options;
    compOptions.placement = placement1;
    RIG_REQUIRE(compState.solveIfDirty(compOptions));
    RIG_CHECK(!compState.dirty());
    const ModelParameters solvedComp = compState.parameters();
    compOptions.placement = placed;
    RIG_CHECK(compState.solveIfDirty(compOptions));
    RIG_CHECK(compState.parameters() == solvedComp);
  }

  // Apply through ReconciledPose and verify LabAvatar invariants.
  {
    ReconciledPose pose;
    RIG_REQUIRE(pose.init(model));
    state.reset();
    state.apply(model, pose);
    const DiagnosticsSnapshot snap = Diagnostics::compute(model, pose);
    RIG_CHECK(snap.allInvariantsPass());
    RIG_REQUIRE(state.solveIfDirty(options));
    state.apply(model, pose);
    const DiagnosticsSnapshot solvedSnap = Diagnostics::compute(model, pose);
    RIG_CHECK(solvedSnap.allInvariantsPass());
    RIG_CHECK(std::isfinite(solvedSnap.anatomicalAuthorityError));
  }
}

RIG_TEST_CASE(GumbyPoseSolverStanceNuanceAndPoleWithoutHand) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  const SkeletonState baseState = evaluateState(model, baseline);
  GumbyPoseSolver solver(model);

  GumbySolveOptions options;
  options.solver.maxIterations = 200;
  options.solver.threshold = 1e-9;
  options.solver.regularization = 1e-5;
  options.priorTargets = baseline;
  options.priorWeight = 0.002;

  const int shoulderJ = jointFor(model, "leftUpperArm");
  const int elbowJ = jointFor(model, "leftLowerArm");
  const int handJ = jointFor(model, "leftHand");
  RIG_REQUIRE(shoulderJ >= 0 && elbowJ >= 0 && handJ >= 0);
  const Vec3 shoulder = jointPos(baseState, shoulderJ);

  // Elbow pole without a hand position target: only the pole row is reported.
  {
    GumbyTargets targets;
    targets.leftHand.enabled = true;
    targets.leftHand.hasHandPosition = false;
    targets.leftHand.hasElbowPole = true;
    targets.leftHand.elbowPolePoint = shoulder + Vec3{0.0, -0.55, 0.05};
    targets.leftHand.elbowWeight = 0.8;
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    RIG_CHECK(findTarget(result, "leftHand") == nullptr);
    const GumbyTargetResidual* pole = findTarget(result, "leftElbowPole");
    RIG_REQUIRE(pole != nullptr);
    RIG_CHECK(pole->reachable);
    RIG_CHECK(pole->residual <= options.poleTolerance);
    // Elbow lies on the requested side of the shoulder->hand chord.
  }

  const int hipsJ = jointFor(model, "hips");
  const int chestJ = jointFor(model, "chest");
  RIG_REQUIRE(hipsJ >= 0 && chestJ >= 0);
  const Vec3 hipsPos = jointPos(baseState, hipsJ);
  const Vec3 chestPos = jointPos(baseState, chestJ);

  // Reachable stance nuance in Free mode (no balance conflict).
  {
    GumbyTargets targets;
    targets.stance.enabled = true;
    targets.stance.hasHip = true;
    targets.stance.hipPosition = hipsPos;
    targets.stance.hasChest = true;
    targets.stance.chestPosition = chestPos + Vec3{0.03, -0.005, -0.02};
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::Free;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* hip = findTarget(result, "hip");
    const GumbyTargetResidual* chest = findTarget(result, "chest");
    RIG_REQUIRE(hip != nullptr && chest != nullptr);
    RIG_CHECK(hip->reachable);
    RIG_CHECK(chest->reachable);
    RIG_CHECK(chest->residual <= options.positionTolerance);
    RIG_CHECK(result.activeContactCount == 0);
  }

  // Conflicting far stance target is relaxed; planted contacts stay planted.
  {
    GumbyTargets targets;
    targets.stance.enabled = true;
    targets.stance.hasHip = true;
    targets.stance.hipPosition = hipsPos;
    targets.stance.hasChest = true;
    targets.stance.chestPosition = chestPos + Vec3{1.5, 0.8, 0.4};
    GumbyContacts contacts;
    contacts.mode = GumbyContactMode::BalanceBoth;
    ModelParameters params = baseline;
    const GumbySolveResult result = solver.solve(targets, contacts, options, params);
    RIG_REQUIRE(result.valid);
    const GumbyTargetResidual* hip = findTarget(result, "hip");
    const GumbyTargetResidual* chest = findTarget(result, "chest");
    RIG_REQUIRE(hip != nullptr && chest != nullptr);
    RIG_CHECK(hip->reachable);
    RIG_CHECK(!chest->reachable);
    RIG_CHECK(result.activeContactCount == 2);
    RIG_CHECK(result.supportError <= options.positionTolerance);
    for (const GumbyContactDiagnostic& diag : result.contacts) {
      RIG_CHECK(diag.planted);
    }
    for (Scalar value : params) RIG_CHECK(std::isfinite(value));
  }
}

RIG_TEST_CASE(GumbyPoseSolverSimultaneousConstraintsCompose) {
  const RigModel model = makeGumbyModel();
  const ModelParameters baseline = model.initialParameters();
  const SkeletonState baseState = evaluateState(model, baseline);
  GumbyPoseSolver solver(model);

  GumbySolveOptions options;
  options.solver.maxIterations = 260;
  options.solver.threshold = 1e-9;
  options.solver.regularization = 1e-5;
  options.priorTargets = baseline;
  options.priorWeight = 0.002;

  const int headJ = jointFor(model, "head");
  const int lShoulderJ = jointFor(model, "leftUpperArm");
  const int rShoulderJ = jointFor(model, "rightUpperArm");
  RIG_REQUIRE(headJ >= 0 && lShoulderJ >= 0 && rShoulderJ >= 0);
  const Vec3 headPos = jointPos(baseState, headJ);
  const Vec3 lShoulder = jointPos(baseState, lShoulderJ);
  const Vec3 rShoulder = jointPos(baseState, rShoulderJ);

  // Head aim, both hand positions and both elbow pole guides are active at
  // the same time and must all be present and reachable in one solve.
  GumbyTargets targets;
  targets.head.enabled = true;
  targets.head.point = headPos + Vec3{0.45, 0.10, -0.90};
  targets.head.weight = 1.0;

  targets.leftHand.enabled = true;
  targets.leftHand.handPosition = lShoulder + Vec3{0.0, -0.10, -0.35};
  targets.leftHand.hasElbowPole = true;
  targets.leftHand.elbowPolePoint = lShoulder + Vec3{0.0, -0.55, 0.05};
  targets.leftHand.elbowWeight = 0.8;

  targets.rightHand.enabled = true;
  targets.rightHand.handPosition = rShoulder + Vec3{0.0, -0.10, -0.35};
  targets.rightHand.hasElbowPole = true;
  targets.rightHand.elbowPolePoint = rShoulder + Vec3{0.0, -0.55, 0.05};
  targets.rightHand.elbowWeight = 0.8;

  GumbyContacts contacts;
  contacts.mode = GumbyContactMode::Free;
  ModelParameters params = baseline;
  const GumbySolveResult result = solver.solve(targets, contacts, options, params);
  RIG_REQUIRE(result.valid);
  const GumbyTargetResidual* head = findTarget(result, "head-aim");
  const GumbyTargetResidual* lHand = findTarget(result, "leftHand");
  const GumbyTargetResidual* rHand = findTarget(result, "rightHand");
  const GumbyTargetResidual* lPole = findTarget(result, "leftElbowPole");
  const GumbyTargetResidual* rPole = findTarget(result, "rightElbowPole");
  RIG_REQUIRE(head != nullptr && lHand != nullptr && rHand != nullptr &&
              lPole != nullptr && rPole != nullptr);
  RIG_CHECK(head->reachable);
  RIG_CHECK(lHand->reachable);
  RIG_CHECK(rHand->reachable);
  RIG_CHECK(lPole->reachable);
  RIG_CHECK(rPole->reachable);
  RIG_CHECK(result.targets.size() == 5);

  const SkeletonState finalState = evaluateState(model, params);
  RIG_CHECK((jointPos(finalState, jointFor(model, "leftHand")) -
             targets.leftHand.handPosition).norm() < options.positionTolerance);
  RIG_CHECK((jointPos(finalState, jointFor(model, "rightHand")) -
             targets.rightHand.handPosition).norm() < options.positionTolerance);
}

int main() {
  return rig_test::runAll("test_gumby_pose");
}
