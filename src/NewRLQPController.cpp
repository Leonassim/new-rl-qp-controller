#include "NewRLQPController.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <filesystem>
#include <sstream>

#include <mc_rtc/io_utils.h>

#include <RBDyn/MultiBodyConfig.h>
#include <mc_joystick_plugin/joystick_inputs.h>
#include <mc_tvm/Robot.h>

NewRLQPController::NewRLQPController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM)
{
  config_ = config;
  currentPolicyIndex = size_t(config_("default_policy_index", 0));

  // Full module minimalSelfCollisions kept: the RL policy is trained to stay
  // out of the dampers' braking zones (proximity penalties in mjlab-rhps1),
  // so the QP acts as a pure safety net. One module value is corrected: the
  // thigh pair's iDist (0.06) exceeds the thighs' *standing* sch distance
  // (0.028), so its damper braked permanently and killed lateral stepping.
  // 0.025 turns it back into a protection (sDist stays 0.01). Edited in the
  // stored `cols`, the only handle the module gives on these pairs.
  for(auto & col : selfCollisionConstraint->cols)
  {
    // HRP5P body names (this branch is HRP5P-only): Lleg_Link2/Rleg_Link2 are
    // the thigh bodies (child of LCP/RCP, labelled "L/R Thigh" in
    // mc_hrp5_p.cpp's own selfCollision comments), unlike RHPS1's
    // L_CROTCH_P_LINK/R_CROTCH_P_LINK which don't exist on this robot and
    // left this correction a silent no-op.
    const bool thighPair = (col.body1 == "Lleg_Link2" && col.body2 == "Rleg_Link2")
                           || (col.body1 == "Rleg_Link2" && col.body2 == "Lleg_Link2");
    if(thighPair)
    {
      col.iDist = 0.025;
      mc_rtc::log::info("[NewRLQPController] Thigh self-collision iDist corrected to {} (sDist {})", col.iDist,
                        col.sDist);
    }
  }
  // setCollisionsDampers({zeta_selfCollision_, lambda_selfCollision_}) used to
  // be called here. Dropped for two independent reasons:
  //   - it only exists in bastien-muraccioli/mc_rtc. The robot PC builds
  //     against upstream jrl-umi3218 (superbuild be391d0 of 2026-07-08, mc_rtc
  //     ed8fd236), where the symbol is absent and this file does not compile.
  //   - it was already a no-op: selfCollisionConstraint is never handed to
  //     solver().addConstraintSet(), so nothing it configures reaches the QP.
  //     What actually installs a self-collision constraint is the `collisions`
  //     block of the yaml, via MCController's own CollisionsConstraint.
  // The iDist loop above is kept: `cols` is public in both versions, and it
  // documents the thigh-pair correction even though it shares the same fate.
  // use_torque_task needs the dynamics: TorqueTask minimises the error between
  // the requested torque and the one the dynamic model produces, so without
  // dynamicsConstraint there is no relation between alphaD and tau to solve
  // against. The kinematic (position-target) route does not want it.
  solver().removeConstraintSet(dynamicsConstraint);
  // Replace the base class's joint-limit constraint before adding it. Leaving
  // this line out does NOT disable anything -- MCController has already built a
  // kinematicsConstraint of its own, and the addConstraintSet below would then
  // install *that* one instead. The two are different constraints entirely:
  //
  //                     this one (CBF)        MCController's default
  //   constructor       5-element damper      3-element damper + timeStep
  //   level             acceleration          velocity
  //   gains             zeta=1.2, lambda=100  none
  //   velocityPercent   0.95                  0.50
  //
  // The CBF form is the point of this controller (see the class doc), and the
  // velocity ceiling is the operational difference: the default caps every
  // joint at half its maximum speed, which brakes exactly the fast lateral
  // corrections this policy relies on -- it already runs ANKLE_R near
  // saturation. Running the default was measured at ~1.6x the bypass roll.
  // The 5-element damper {di, ds, 0, zeta, lambda} is the CBF form, and it only
  // exists in bastien-muraccioli/mc_rtc. Upstream jrl-umi3218 -- what the robot
  // PC builds (superbuild be391d0, mc_rtc ed8fd236) -- offers only the classic
  // {di, ds, offset} + timeStep signature, which the fork also still carries.
  // Writing it this way therefore compiles against BOTH, and what runs in
  // simulation is what runs on the robot rather than a form the robot cannot
  // have.
  //
  // What is lost: the acceleration-level CBF and its zeta/lambda gains. What is
  // kept is the part that was actually measured to matter -- velPercent_ at
  // 0.95 instead of MCController's 0.50, the ceiling whose absence brakes the
  // fast lateral corrections this policy depends on (it runs ANKLE_R near
  // saturation; the default was measured at ~1.6x the bypass roll).
  kinematicsConstraint = mc_rtc::unique_ptr<mc_solver::KinematicsConstraint>(
    new mc_solver::KinematicsConstraint(robots(), 0, timeStep,
      // Third element = damping offset (xsiOff in tvm::task_dynamics::
      // VelocityDamper), 0.5 as in MCController's own default. It was 0.0 from
      // 430443f to 2026-09-30, carried over from the fork's 5-element CBF form
      // where that slot meant something else. At 0.0 the classic damper latches
      // a joint that enters its zone slowly: damping is set from the entry
      // velocity, so a joint armed inside the zone at rest (RSP/LSP at q0 =
      // 60 deg, RWRR/LWRR at +-40 deg) could never move toward the limit again
      // -- executed/commanded velocity 0.00 on all four in the 2026-09-30 10:15
      // log, arms frozen from arming on.
      {diPercent_, dsPercent_, 0.5}, velPercent_));
  solver().addConstraintSet(kinematicsConstraint);

  initializeRobot();

  datastore().make_call("KinematicAnchorFrame::" + robot().name(),
    [](const mc_rbdyn::Robot & robot) -> std::pair<sva::PTransformd, Eigen::Vector3d> {
      return {sva::interpolate(robot.surfacePose("RightFootCenter"),
                              robot.surfacePose("LeftFootCenter"), 0.5),
              Eigen::Vector3d::Zero()};
    });

  initializeRLPolicy();

  addGui();
  addLog();
  mc_rtc::log::success("NewRLQPController init done");
}

void NewRLQPController::restoreQPVelocity()
{
  // Undo the previous tick's zeroAlphaOut(). The solver's own OpenLoop
  // integration (TVMQPSolver::runOpenLoop -> updateRobot -> rbd::integration,
  // RBDyn/NumericalIntegration.cpp:358-370) reads robot().mbc().alpha as ITS
  // OWN integration state, not a separate copy: jointIntegration() advances q
  // using the alpha found there, then alpha += alphaD*step updates it in
  // place, both before the next solve even starts. Leaving it zeroed after
  // zeroAlphaOut() would make the QP forget its own commanded velocity every
  // tick -- not just hide it from mc_mujoco -- so this MUST run before
  // mc_control::fsm::Controller::run(), never after.
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int jIdx = robot().jointIndexByName(jointNames[i]);
    if(!robot().mbc().alpha[jIdx].empty()) { robot().mbc().alpha[jIdx][0] = alphaOutShadow_(i); }
  }
}

void NewRLQPController::syncTvmVelocity()
{
  // mc_tvm::PostureFunction (upstream mc_rtc) computes its velocity from the
  // TVM robot's dq variable, but only declares an input dependency on
  // mc_tvm::Robot::Output::FK. dq is copied from mbc().alpha by
  // mc_tvm::Robot::updateFV, which runs only when some other node of the
  // graph asks for FV, and in an order that depends on pointer addresses.
  // With the dynamics constraint removed (constructor), the PostureTask law
  // a = K (q* - q) - Kv v therefore used, depending on the process launch:
  //   - no collision constraint: v = 0 always (dq never refreshed), i.e. no
  //     damping at all -- policy 2026-12-01_13-16-26 fell 0.48 s after arming
  //     in mc_mujoco;
  //   - with collisions: the current v (the training law, robot calm) or v
  //     one tick stale (Kv term delayed 5 ms: 25 Hz roll oscillation, then a
  //     fall), drawn by ASLR -- `setarch -R mc_mujoco ...` made it repeatable.
  // Measured on mc_mujoco logs by fitting alphaD against K e - Kv v with the
  // current / previous / zero velocity: residual exactly 0 for one of the
  // three, never for a mix. Writing dq here makes it the current velocity on
  // every run, i.e. the PostureTask filter mjlab trained with. Robot::updateFV
  // may still run later in the graph: it copies the same mbc().alpha.
  robot().tvmRobot().alpha()->set(rbd::dofToVector(robot().mb(), robot().mbc().alpha));
}

void NewRLQPController::zeroAlphaOut()
{
  // Stash the QP's true just-solved velocity (restoreQPVelocity() puts it
  // back next tick, before the solve), then zero what actually reaches
  // mc_mujoco: MjRobot::updateControl() (mc_mujoco/src/mj_sim.cpp:778) reads
  // controller->robots().robot(name) DIRECTLY, not outputRobots() -- unlike
  // grippers, there is no separate output copy to zero on for this, so this
  // has to touch the same robot() the solver itself uses. alpha_ref then
  // reaches MjRobot::sendControl()'s PD (mj_sim.cpp:30-36) as zero, i.e. pure
  // position tracking with no velocity feedforward from the QP.
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int jIdx = robot().jointIndexByName(jointNames[i]);
    if(robot().mbc().alpha[jIdx].empty()) { continue; }
    alphaOutShadow_(i) = robot().mbc().alpha[jIdx][0];
    robot().mbc().alpha[jIdx][0] = 0.0;
  }
}

bool NewRLQPController::run()
{
  // Must run before anything that could trigger a solve this tick -- see
  // restoreQPVelocity()'s own comment for why the ordering matters.
  if(useQP_ && qpZeroVelOut_) { restoreQPVelocity(); }

  updateVelocityCommand();
  if(printLimits_) computeLimits();
  if(logImpactVel_) updateImpactVelocity();
  applyVelCmdReplay();  // no-op unless vel_cmd_replay is set; overrides the joystick

  // Runaway guard. The feedforward/servo instability grows ~1.38 per tick and
  // saturates in under 400 ms, so no operator can catch it; disarm on the
  // measured velocity, which is the quantity that actually breaks the hardware.
  if(policyArmed_ && runawayDisarmVel_ > 0.0)
  {
    const auto & rr = realRobot(robots()[0].name());
    double vmax = 0.0;
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const int k = rr.jointIndexByName(jointNames[i]);
      if(!rr.mbc().alpha[k].empty()) { vmax = std::max(vmax, std::abs(rr.mbc().alpha[k][0])); }
    }
    if(vmax > runawayDisarmVel_)
    {
      policyArmed_ = false;
      mc_rtc::log::error("[NewRLQPController] RUNAWAY: |alpha| {:.2f} > {:.2f} rad/s, policy DISARMED",
                         vmax, runawayDisarmVel_);
    }
  }

  // Disarmed: never write the target. Whichever task is driving then keeps
  // whatever mc_rtc captured at reset, so the robot holds its stance under the
  // QP until the operator arms the policy from the GUI.
  if(useQP_ && policyArmed_)
  {
    auto pt = getPostureTask(robot().name());
    // Fixed actuation (servo transport) delay, when configured -- see the
    // class-level comment on qDelayBuf_/actuationDelaySteps_. Applied here,
    // between q_rl and the PostureTask target mc_mujoco's own PD tracks, to
    // mirror where mjlab's actuation_delay_min_lag/max_lag sits in training.
    const Eigen::VectorXd & qDelayed = delayedQRl_();
    std::map<std::string, std::vector<double>> q_target;
    for(int i = 0; i < nbActuatedJoints; ++i)
      q_target[jointNames[i]] = {qDelayed(i)};
    pt->target(q_target);
    // Give the QP the velocity target alongside the position target, always
    // -- not just under posture_feedforward. qdTarget_ already holds it
    // (exactly, for velocity_action; EMA-filtered, for position_action), and
    // the plain path used to leave refVel untouched, relying only on
    // "critically damped tracks a ramp with zero steady-state velocity
    // error" (utils.cpp run_rl_state) to get qdot right -- true in steady
    // state, but at the cost of the position lag documented on
    // postureFeedforward_ above. Setting refVel here removes that lag without
    // the finite-difference noise postureFeedforward_ risks: qdTarget_ is the
    // network's own action for velocity_action, not a derivative of q_rl.
    if(postureRefVel_) { setPostureRefVel(pt); }
    else if(zeroVelRef_ && !postureFeedforward_)
    {
      pt->refVel(Eigen::VectorXd::Zero(robot().mb().nrDof() - postureDofOffset()));
    }
    if(posturePassthrough_) { setPostureRefAccel(pt); }
    else if(postureFeedforward_)
    {
      updatePostureFeedforward();
      setPostureFeedforward(pt);
    }
  }
  else if(postureRefAccelWritten_)
  {
    // Holding must mean zero. At zero gains refAccel IS the objective; with
    // gains it is a feedforward that would keep pushing a target nobody updates.
    auto pt = getPostureTask(robot().name());
    if(pt)
    {
      const Eigen::VectorXd z = Eigen::VectorXd::Zero(robot().mb().nrDof() - postureDofOffset());
      pt->refAccel(z);
      pt->refVel(z);
      postureRefAccelWritten_ = false;
      ffInit_ = false;
    }
  }

  // Last thing before the solve: everything above may have touched
  // robot().mbc().alpha (restoreQPVelocity() in particular).
  syncTvmVelocity();
  bool ret = mc_control::fsm::Controller::run(mc_solver::FeedbackType::OpenLoop);
  // Same gate on the bypass path: disarmed means no policy output reaches the
  // robot, whichever mode is configured.
  if(!useQP_ && policyArmed_) byPassQPControl();

  // After the solve: robot().mbc().alpha now holds this tick's true
  // QP-computed velocity. Stash it and zero what mc_mujoco reads -- see
  // zeroAlphaOut()'s own comment.
  if(useQP_ && qpZeroVelOut_) { zeroAlphaOut(); }

  return ret;
}

double NewRLQPController::postureStiffness() const
{
  // posture_stiffness is read from the GLOBAL configuration, not from this
  // controller's yaml: load_config() uses the global one as the base and lets
  // the controller yaml override it, so leaving the key out of
  // NewRLQPController.yaml is what allows mc_rtc_superbuild.yaml (real robot)
  // and mc_rtc_superbuild_mujoco.yaml (simulation) to carry different values.
  //
  // Without it, the fallback is the historical 0.2/(policyDt*timeStep). That
  // formula scales with the control rate, so it yields 8000 on the robot at
  // 200 Hz and 40000 in mc_mujoco at 1 kHz -- two very different plants.
  // Typed into the GUI: wins over everything, including applyPostureMode()'s
  // own re-apply, which would otherwise wipe it on the next mode toggle.
  if(postureStiffnessOverride_ > 0.0) { return postureStiffnessOverride_; }

  const auto & pol = config_("policies")[currentPolicyIndex];
  const double policyDt = pol("policy_step_size", 0.005);

  // Per-policy override, checked first (2026-08-13). Training now reproduces
  // this very filter (FiniteDifferencePdActuator's posture_task_stiffness), so
  // the stiffness stopped being a property of the environment and became a
  // property of the policy: it is part of the plant the network learned on, and
  // running it under a different one is a sim-to-real gap we put there
  // ourselves.
  //
  // Why this matters concretely, and why the older reasoning was incomplete:
  // 1600 at 200 Hz and 40000 at 1 kHz were called "the same setting" because
  // both give sqrt(K)*dt = 0.20. That equality is about NUMERICAL STABILITY
  // MARGIN, not about the physical response. The lag is 1/sqrt(K), independent
  // of dt: 25 ms at K=1600, 5 ms at K=40000. Five times apart. A policy trained
  // against a 25 ms lag must see 25 ms in mc_mujoco too, so it needs K=1600
  // there -- which is perfectly stable at 1 kHz (sqrt(K)*dt = 0.04).
  //
  // The global value stays the fallback so the older indices, trained with no
  // filter at all, keep whatever their environment yaml says.
  if(pol.has("posture_stiffness"))
  {
    return pol("posture_stiffness");
  }
  return config_("posture_stiffness", 0.2 / (policyDt * timeStep));
}

void NewRLQPController::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);

  applyPostureMode();

  q_rl       = q_zero;
  q_rl_prev_ = q_zero;
  // Drop the projection's history rather than guessing it: the next call seeds
  // qTargetPrev_ with the first real target, so the first finite difference is
  // zero. Seeding with q_zero here would be a guess, and a wrong one whenever
  // the go-to-init ramp has not finished.
  projInitialized_ = false;
  qTargetPrev_ = q_zero;
  qdTarget_.setZero();
  currentVelCmd_.setZero();
  histInitialized_ = false;
  ffInit_ = false;
  // Never resume armed across a reset: a controller switch or a re-reset must
  // put the robot back in the held state and require a deliberate re-arm.
  policyArmed_ = false;

  checkFloatingBaseObserver();

  mc_rtc::log::success("NewRLQPController reset completed");
}

void NewRLQPController::checkFloatingBaseObserver()
{
  // Why this exists: running without a floating-base observer is silent and
  // fatal. realRobot's base pose and velocity are then never updated, so
  // projected_gravity is a constant (the policy believes itself perfectly
  // upright forever) and base_lin_vel / base_ang_vel are dead -- no balance
  // feedback at all. In simulation that is a fall; on hardware it is a fall
  // with nothing to catch it. Nothing in mc_rtc warns about it.
  //
  // Read pipelineObservers_, not mc_rtc's printed pipeline description. That
  // description is what produced the 2026-07-29 "MCWaiko silently dropped"
  // diagnosis, and it was wrong: ObserverPipeline::reset() never removes an
  // observer, it only concatenates observer.desc(), and MCWaiko never assigns
  // desc_ -- so a present, updating MCWaiko renders as "Encoder (...) -> "
  // with nothing after the arrow. The observer was there the whole time.
  std::vector<std::string> found;
  for(const auto & pipeline : observerPipelines())
    for(const auto & obs : pipeline.observers()) found.push_back(obs.observer().name());

  mc_rtc::log::info("[NewRLQPController] observer pipeline: [{}]", mc_rtc::io::to_string(found));

  const bool hasFloatingBase =
      std::any_of(found.begin(), found.end(),
                  [](const std::string & n) { return n == "MCWaiko" || n == "BodySensor" || n == "KinematicInertial"; });
  if(!hasFloatingBase)
    mc_rtc::log::error_and_throw(
        "[NewRLQPController] no floating-base observer in the pipeline (found: [{}]). The policy would run on a "
        "constant projected_gravity and zero base velocity, and fall. Check ObserverPipelines in the controller yaml.",
        mc_rtc::io::to_string(found));
}

void NewRLQPController::initializeRobot()
{
  useQP_    = config_("policies")[currentPolicyIndex]("use_QP", true);
  velocityAction_ = config_("policies")[currentPolicyIndex]("velocity_action", false);
  applyOnnxMetadata();
  obsFormat_      = size_t(int(config_("policies")[currentPolicyIndex]("obs_format", int(currentPolicyIndex))));
  robotName_ = robot().name();
  jointNames = robot().refJointOrder();
  // refJointOrder may name joints this robot does not actually carry, and
  // multi-DoF ones we cannot drive with a scalar PD. The RHPS1 module is the
  // case in point: its non-mujoco branch lists L_HAND/R_HAND (plus 16 finger
  // joints per hand for the leap end effector), so MainRobot: RHPS1 threw
  // std::out_of_range on kp_map.at(jointNames[i]) below, while MainRobot:
  // RHPS1_MuJoCo, whose branch lists 30, was fine. Filtering here also fixes
  // the q0-size check in configRL(): nbActuatedJoints becomes 30, matching
  // the 30-key q0 already in the yaml.
  jointNames.erase(std::remove_if(jointNames.begin(), jointNames.end(),
                                  [this](const std::string & j) {
                                    return !robot().hasJoint(j)
                                           || robot().mb().joint(robot().jointIndexByName(j)).dof() != 1;
                                  }),
                   jointNames.end());
  nbActuatedJoints = jointNames.size();
  mc_rtc::log::info("[NewRLQPController] {} actuated joints retained out of {} in refJointOrder",
                    nbActuatedJoints, robot().refJointOrder().size());

  q_rl              = Eigen::VectorXd::Zero(nbActuatedJoints);
  q_rl_prev_        = Eigen::VectorXd::Zero(nbActuatedJoints);
  ffPrevQ_          = Eigen::VectorXd::Zero(nbActuatedJoints);
  ffVel_            = Eigen::VectorXd::Zero(nbActuatedJoints);
  ffPrevVel_        = Eigen::VectorXd::Zero(nbActuatedJoints);
  ffAcc_            = Eigen::VectorXd::Zero(nbActuatedJoints);
  ffInit_           = false;
  q_zero            = Eigen::VectorXd::Zero(nbActuatedJoints);
  actionScale       = Eigen::VectorXd::Zero(nbActuatedJoints);
  currentActionScaled = Eigen::VectorXd::Zero(nbActuatedJoints);
  kp_    = Eigen::VectorXd::Zero(nbActuatedJoints);
  kd_    = Eigen::VectorXd::Zero(nbActuatedJoints);
  kpBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  kdBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);

  pdGainsRatio_ = config_("policies")[currentPolicyIndex]("pd_gains_ratio", 1.0);
  std::map<std::string, double> actionScale_map = config_("policies")[currentPolicyIndex]("action_scale");
  std::map<std::string, double> kp_map = config_("policies")[currentPolicyIndex]("kp");
  std::map<std::string, double> kd_map = config_("policies")[currentPolicyIndex]("kd");
  q0_map_ = config_("policies")[currentPolicyIndex]("q0");

  auto updateIfExists = [&](auto & target, const auto & map, const std::string & joint_name)
  {
    if(auto it = map.find(joint_name); it != map.end()) target = it->second;
  };

  // N*Kt par joint. Table optionnelle et volontairement incomplete : seuls les
  // joints a moteur unique y figurent, les autres restent a 0 et ne sont pas
  // convertis. Voir joint_torque_scale dans le yaml.
  std::map<std::string, double> torqueScale_map;
  if(config_.has("joint_torque_scale")) { torqueScale_map = config_("joint_torque_scale"); }
  jointTorqueScale_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  jointTorqueNm_    = Eigen::VectorXd::Zero(nbActuatedJoints);
  jointCurrentA_    = Eigen::VectorXd::Zero(nbActuatedJoints);

  // Correspondance indice filtre -> indice dans le refJointOrder complet.
  {
    const auto & rjo = robot().refJointOrder();
    refIdx_.assign(nbActuatedJoints, -1);
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      auto it = std::find(rjo.begin(), rjo.end(), jointNames[i]);
      if(it != rjo.end()) refIdx_[i] = static_cast<int>(std::distance(rjo.begin(), it));
    }
  }

  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    kpBase_[i]  = kp_map.at(jointNames[i]);
    kdBase_[i]  = kd_map.at(jointNames[i]);
    q_zero[i]   = q0_map_.at(jointNames[i]);
    updateIfExists(actionScale[i], actionScale_map, jointNames[i]);
    updateIfExists(jointTorqueScale_[i], torqueScale_map, jointNames[i]);
  }

  kp_ = pdGainsRatio_ * kpBase_;
  kd_ = sqrt(pdGainsRatio_) * kdBase_;

  // Torque-feasibility projection. Off unless the policy block asks for it, so
  // indices that trained without it are untouched.
  torqueFeasibilityRatio_ = config_("policies")[currentPolicyIndex]("torque_feasibility_ratio", -1.0);
  velTargetFilterAlpha_   = config_("policies")[currentPolicyIndex]("vel_target_filter_alpha", 0.0);

  // Fixed actuation delay for sim-in-sim deployment -- see the class-level
  // comment above qDelayBuf_/qdDelayBuf_ for why this is a constant number of
  // ticks rather than mjlab's randomized DelayBuffer.
  const double actuationDelayMs = config_("policies")[currentPolicyIndex]("actuation_delay_ms", 0.0);
  actuationDelaySteps_ = static_cast<int>(std::lround(actuationDelayMs / 1000.0 / timeStep));
  qDelayBuf_.clear();
  qdDelayBuf_.clear();
  if(actuationDelaySteps_ > 0)
    mc_rtc::log::info("[NewRLQPController] actuation delay: {:.0f} ms ({} ticks at timeStep {:.4f}s)",
                      actuationDelayMs, actuationDelaySteps_, timeStep);

  // Pitch bias on the IMU orientation, positive = forward. sva::RotY(theta)
  // is the successor-frame rotation, so with the robot upright the policy sees
  // projected_gravity = (sin theta, 0, -cos theta): leaning forward by theta.
  const double imuPitchBiasDeg = config_("policies")[currentPolicyIndex]("imu_pitch_bias_deg", 0.0);
  imuBias_ = sva::RotY(imuPitchBiasDeg * M_PI / 180.0);
  if(imuPitchBiasDeg != 0.0)
    mc_rtc::log::info("[NewRLQPController] IMU pitch bias: {:.2f} deg", imuPitchBiasDeg);

  // Closed-loop command replay (sim only), see velCmdReplayT_ in the header.
  velCmdReplayT_.clear();
  velCmdReplayCmd_.clear();
  velCmdReplayIdx_ = 0;
  velCmdReplayElapsed_ = 0.0;
  velCmdReplayClock_ = 0.0;
  velCmdReplayArmAfter_ = config_("vel_cmd_replay_arm_after", -1.0);
  simPushTest_.clear();
  simPushIdx_ = 0;
  simPushBody_ = config_("sim_push_body", std::string(""));
  if(config_.has("sim_push_test"))
  {
    const std::vector<std::vector<double>> pushes = config_("sim_push_test");
    for(const auto & p : pushes)
    {
      if(p.size() != 5)
      {
        mc_rtc::log::error_and_throw<std::runtime_error>(
            "[NewRLQPController] sim_push_test entries are [t, fx, fy, fz, duration]");
      }
      simPushTest_.push_back({p[0], p[1], p[2], p[3], p[4]});
    }
  }
  const std::string velCmdReplayPath = config_("vel_cmd_replay", std::string(""));
  if(!velCmdReplayPath.empty())
  {
    const mc_rtc::Configuration replay(velCmdReplayPath);
    velCmdReplayT_ = replay("t").operator std::vector<double>();
    const std::vector<double> vx = replay("vx");
    const std::vector<double> vy = replay("vy");
    const std::vector<double> wz = replay("wz");
    if(velCmdReplayT_.empty() || vx.size() != velCmdReplayT_.size() || vy.size() != velCmdReplayT_.size()
       || wz.size() != velCmdReplayT_.size())
    {
      mc_rtc::log::error_and_throw<std::runtime_error>(
          "[NewRLQPController] vel_cmd_replay {}: t/vx/vy/wz must be non-empty and of equal size", velCmdReplayPath);
    }
    for(size_t i = 0; i < velCmdReplayT_.size(); ++i) { velCmdReplayCmd_.emplace_back(vx[i], vy[i], wz[i]); }
    mc_rtc::log::warning("[NewRLQPController] vel_cmd_replay: {} commands over {:.1f} s from {}, replayed from the "
                         "arming (simulation only)",
                         velCmdReplayT_.size(), velCmdReplayT_.back(), velCmdReplayPath);
  }
  effortLimit_    = Eigen::VectorXd::Zero(nbActuatedJoints);
  velTargetLimitPerJoint_ = Eigen::VectorXd::Constant(nbActuatedJoints, 1e9);
  qdTarget_       = Eigen::VectorXd::Zero(nbActuatedJoints);
  qTargetPrev_    = Eigen::VectorXd::Zero(nbActuatedJoints);
  // Upstream posture filter, off unless the policy trained against one.
  postureFilterK_    = config_("policies")[currentPolicyIndex]("posture_filter_stiffness", 0.0);
  postureQ_          = Eigen::VectorXd::Zero(nbActuatedJoints);
  postureQd_         = Eigen::VectorXd::Zero(nbActuatedJoints);
  postureFilterInit_ = false;

  posturePassthrough_ = config_("policies")[currentPolicyIndex]("posture_passthrough", false);
  postureAccelMax_    = config_("policies")[currentPolicyIndex]("posture_accel_max", 200.0);
  postureFeedforward_ = config_("policies")[currentPolicyIndex]("posture_feedforward", false);
  runawayDisarmVel_   = config_("policies")[currentPolicyIndex]("runaway_disarm_vel", 0.0);

  // Experimental: see restoreQPVelocity()/zeroAlphaOut() and run(). Off by
  // default -- untested on hardware, simulation-only ablation for now.
  qpZeroVelOut_  = config_("policies")[currentPolicyIndex]("qp_zero_vel_out", false);
  alphaOutShadow_ = Eigen::VectorXd::Zero(nbActuatedJoints);

  // Policy trained with a zero velocity reference, and whether the QP still
  // gets one: see zeroVelRef_ in the header. zero_vel_ref overrides
  // qp_zero_vel_out; both reset the GUI's posture refVel toggle on load.
  zeroVelRef_ = config_("policies")[currentPolicyIndex]("zero_vel_ref", false);
  qpReseedIntegral_ = -1;
  if(config_("policies")[currentPolicyIndex].has("qp_reseed_integral"))
  {
    qpReseedIntegral_ = config_("policies")[currentPolicyIndex]("qp_reseed_integral") ? 1 : 0;
    mc_rtc::log::info("[NewRLQPController] qp_reseed_integral: {}", qpReseedIntegral_ ? "re-seeded on QP output"
                                                                                       : "free-running");
  }
  integrateFromMeasured_ = config_("policies")[currentPolicyIndex]("integrate_from_measured", false);
  if(integrateFromMeasured_)
  {
    mc_rtc::log::info("[NewRLQPController] integrate_from_measured: q_rl re-seeded on the measured joint position");
  }
  postureRefVel_ = config_("policies")[currentPolicyIndex]("posture_ref_vel", true);
  if(zeroVelRef_)
  {
    qpZeroVelOut_ = true;
    mc_rtc::log::info("[NewRLQPController] zero_vel_ref: no desired velocity to the low-level PD (alpha out = 0)");
  }
  if(!postureRefVel_)
  {
    mc_rtc::log::info("[NewRLQPController] posture_ref_vel false: PostureTask refVel held at 0");
  }


  // Velocity damper, off unless the policy declares velocity_damper_di.
  const auto & pol = config_("policies")[currentPolicyIndex];
  damperDi_         = pol("velocity_damper_di", 0.0);
  damperDs_         = pol("velocity_damper_ds", 0.0);
  damperVelPercent_ = pol("velocity_damper_vel_percent", 0.9);
  jointLower_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  jointUpper_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  velLimit_   = Eigen::VectorXd::Zero(nbActuatedJoints);
  if(damperDi_ > 0.0)
  {
    // Hard error on a missing entry rather than a default: a joint silently left
    // at lo == hi is skipped by the damper, i.e. one joint quietly running a
    // different plant from the other 29.
    std::map<std::string, std::vector<double>> lim_map = pol("joint_limits");
    std::map<std::string, double> vlim_map = pol("velocity_limits");
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const auto itL = lim_map.find(jointNames[i]);
      const auto itV = vlim_map.find(jointNames[i]);
      if(itL == lim_map.end() || itL->second.size() != 2 || itV == vlim_map.end())
        mc_rtc::log::error_and_throw(
            "[NewRLQPController] velocity_damper_di is set but joint '{}' has no "
            "joint_limits [lo, hi] and/or velocity_limits entry",
            jointNames[i]);
      jointLower_(i) = itL->second[0];
      jointUpper_(i) = itL->second[1];
      velLimit_(i)   = itV->second;
      if(!(jointUpper_(i) > jointLower_(i)))
        mc_rtc::log::error_and_throw("[NewRLQPController] joint_limits for '{}' are not lo < hi",
                                     jointNames[i]);
    }
  }
  // The projection is only meaningful when the plant downstream really is the PD
  // it was derived from. Its correctness proof in training is an identity:
  // tau(q*) = kp*(q* - q) + kd*(qd* - qdot) is affine and increasing in q*, so
  // clamping tau to +/-e and projecting q* onto tau's preimage of [-e, e] are the
  // same operation -- same torque, same dynamics, no new constraint.
  //
  // Under use_QP that PD does not exist. q_rl becomes a PostureTask target and the
  // QP integrates it in OpenLoop, so nothing anywhere applies kp = 20000. The
  // projection then stops being an identity and becomes a hard constraint pinning
  // the target within budget/kp of the *measured* position -- 0.0018 rad on
  // CROTCH_Y, 0.007 rad on CROTCH_P. The QP's tracking error is an order of
  // magnitude larger than that, so essentially every command collapses onto the
  // measurement, the posture task sees no error, and the robot goes limp.
  //
  // Nothing is lost by skipping it here: the deterministic rollout of this
  // checkpoint left only 3.0% of joint-steps outside the window (mean demand
  // 0.269), i.e. the projection had already done its work at training time by
  // shaping what the policy learned to emit. The QP enforces its own torque and
  // velocity limits for its own plant.
  //
  // The QP check is made per call in projectTorqueFeasible, NOT here. Zeroing the
  // ratio at init looked equivalent and is not: "Toggle QP Control" flips useQP_
  // at runtime, so a config loaded with use_QP true would reach the bypass path
  // with the projection permanently destroyed -- i.e. exactly the raw, unclamped
  // behaviour this exists to prevent, on the one path where it is valid.
  // The per-joint qd* clamp belongs to updateRawTorqueRatio(), which runs for
  // every policy, not to the projection. Loading it only under the projection
  // left qdTarget_ at 1e9 -- unclamped -- on every policy without a
  // torque_feasibility_ratio, which is invisible until something reads it. The
  // PostureTask feedforward does.
  // Horloge de demarche, PAR POLITIQUE. Ces quatre valeurs etaient en dur
  // (2.0 / 1.1 / 0.1 / 0.7) et aucune n'etait lue depuis la configuration,
  // alors que le commentaire de leur declaration dit qu'elles doivent
  // reproduire l'horloge de mjlab EXACTEMENT sous peine de presenter au reseau
  // un canal contre lequel il n'a jamais ete entraine.
  //
  // C'est exactement ce qui est arrive a l'index 12, entraine a 0.9 s : le
  // controleur faisait avancer sa phase a 2.0 s, moins de la moitie du rythme
  // attendu, et le robot n'avancait pas du tout sur une commande avant --
  // 0.002 m/s mesures pour 0.30 commandes.
  //
  // Les defauts restent 2.0 / 1.1 / 0.1 / 0.7, les valeurs des index 9, 10 et
  // 11, qui ont bien ete entraines ainsi.
  gaitPeriodSlow_       = pol("gait_period_slow", 2.0);
  gaitPeriodFast_       = pol("gait_period_fast", 1.1);
  gaitCommandThreshold_ = pol("gait_command_threshold", 0.1);
  gaitCommandRef_       = pol("gait_command_ref", 0.7);
  if(utils::hasGaitPhase(obsFormat_))
  {
    mc_rtc::log::info("[NewRLQPController] horloge de demarche : periode {} a {} s, "
                      "seuil {} ref {}",
                      gaitPeriodSlow_, gaitPeriodFast_, gaitCommandThreshold_, gaitCommandRef_);
  }

  if(pol.has("vel_target_limit_per_joint"))
  {
    std::map<std::string, double> vtl_map = pol("vel_target_limit_per_joint");
    for(int i = 0; i < nbActuatedJoints; ++i) { updateIfExists(velTargetLimitPerJoint_[i], vtl_map, jointNames[i]); }
  }

  if(torqueFeasibilityRatio_ > 0.0)
  {
    std::map<std::string, double> eff_map = config_("policies")[currentPolicyIndex]("effort_limit");
    for(int i = 0; i < nbActuatedJoints; ++i) { effortLimit_[i] = eff_map.at(jointNames[i]); }
    mc_rtc::log::info("[NewRLQPController] Torque-feasibility projection ARMED (ratio {}, "
                      "vel_target_filter_alpha {}) -- applied only while QP control is "
                      "bypassed; currently useQP={}",
                      torqueFeasibilityRatio_, velTargetFilterAlpha_, useQP_);
  }

  // effort_limit/kp, the training actuator's anti-windup bound. kpBase_, not
  // kp_: the actuator clamps with its own nominal stiffness, which does not
  // carry the runtime pd_gains_ratio. Left at 0 (clamp skipped) for joints
  // whose policy block declares no effort_limit.
  maxTargetDev_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    if(effortLimit_(i) > 0.0 && kpBase_(i) > 1e-9) { maxTargetDev_(i) = effortLimit_(i) / kpBase_(i); }
  }

  maxVelX_          = config_("policies")[currentPolicyIndex]("max_vel_x",         0.6);
  maxVelY_          = config_("policies")[currentPolicyIndex]("max_vel_y",         0.4);
  maxYawCmd_        = config_("policies")[currentPolicyIndex]("max_yaw",           0.7);
  joystickDeadZone_ = config_("policies")[currentPolicyIndex]("joystick_deadzone", 0.05);
  velRampRate_      = config_("policies")[currentPolicyIndex]("vel_ramp_rate",     0.5);
  // Matches the training actuator's velocity_target_limit (rad/s): clamp on
  // the finite-difference velocity feedforward in byPassQPControl().
  velTargetLimit_   = config_("policies")[currentPolicyIndex]("vel_target_limit",  8.0);

  logImpactVel_          = config_("log_impact_vel", false);
  impactForceThreshold_  = config_("impact_force_threshold", 30.0);
  impactForceHysteresis_ = config_("impact_force_hysteresis_ratio", 0.5);

  // postureStiffness(), singular. There used to be a non-const overload
  // returning the bare 0.2/(policyDt*timeStep) formula, and because both call
  // sites live in non-const members it won overload resolution every time --
  // so posture_stiffness was dead everywhere it was written: the global key in
  // mc_rtc_superbuild.yaml and its mujoco overlay, the per-policy overrides,
  // and the GUI input. Every measurement taken "at 1600" was taken at 8000.

  // Sentinel -1: auto, i.e. whatever stiffness() just set as a side effect
  // (2*sqrt(K), TrajectoryTaskGeneric.cpp:227 -- critically damped). >= 0
  // overrides it. Read here, applied below and everywhere else stiffness()
  // is called (applyPostureMode(), the GUI slider) -- see
  // applyPostureDampingOverride()'s own comment for why it has to be
  // reapplied at every one of those, not just here.
  postureDampingOverride_ = config_("policies")[currentPolicyIndex]("posture_damping", -1.0);

  const double K = postureStiffness();
  auto pt = getPostureTask(robot().name());
  pt->stiffness(K);
  applyPostureDampingOverride(pt);
  mc_rtc::log::info("[NewRLQPController] useQP={} PostureTask stiffness={:.0f} damping={:.1f}", useQP_, K,
                    pt->damping());
}

void NewRLQPController::applyPostureDampingOverride(mc_tasks::PostureTaskPtr & pt)
{
  // stiffness(K) resets damping to 2*sqrt(K) as a side effect every time it
  // is called (TrajectoryTaskGeneric.cpp:227) -- initializeRobot(), the
  // non-passthrough branch of applyPostureMode(), and the "Stiffness K" GUI
  // slider all call it. Without reapplying the override right after each of
  // those, moving that slider (or a reset) would silently wipe out an active
  // posture_damping and nothing would say so -- the same class of bug as the
  // dead posture_stiffness override found earlier, avoided here by never
  // letting stiffness() be the last word on damping when an override is set.
  if(pt && postureDampingOverride_ >= 0.0) { pt->damping(postureDampingOverride_); }
}

double NewRLQPController::postureTaskStiffness()
{
  auto pt = getPostureTask(robot().name());
  return pt ? pt->stiffness() : 0.0;
}

void NewRLQPController::initializeRLPolicy()
{
  policyPaths_ = config_("policy_path", std::vector<std::string>{"walking_better_h1.onnx"});
  configRL();

  currentObservation = Eigen::VectorXd::Zero(rlPolicy->getObservationSize());
  currentAction      = Eigen::VectorXd::Zero(rlPolicy->getActionSize());
  q_rl = q_zero;


  initializeRLObservation();
}

void NewRLQPController::initializeRLObservation()
{
  auto & rr = realRobot(robots()[0].name());
  const std::string & baseName = rr.mb().body(0).name();
  const Eigen::Matrix3d R_w2b = rr.bodyPosW(baseName).rotation();

  const Eigen::Vector3d lv = R_w2b * rr.bodyVelW(baseName).linear();
  const Eigen::Vector3d av = R_w2b * rr.bodyVelW(baseName).angular();
  const Eigen::Vector3d pg = R_w2b * Eigen::Vector3d(0, 0, -1);

  const int actionDim = rlPolicy->getActionSize();
  Eigen::VectorXd jp = Eigen::VectorXd::Zero(actionDim);
  Eigen::VectorXd jv = Eigen::VectorXd::Zero(actionDim);
  for(int j = 0; j < actionDim; ++j)
  {
    int mcIdx = rr.jointIndexByName(refJointOrderRLAction[j]);
    jp(j) = rr.mbc().q[mcIdx][0] - q_zero[actionToDofMap[j]];
    jv(j) = rr.mbc().alpha[mcIdx][0];
  }
  const Eigen::VectorXd ja = Eigen::VectorXd::Zero(actionDim);

  for(int i = 0; i < HISTORY_SIZE; ++i)
  {
    linVel_[i]   = lv;
    angVel_[i]   = av;
    projGrav_[i] = pg;
    jointPos_[i] = jp;
    jointVel_[i] = jv;
    jointAct_[i] = ja;
    velCmd_[i]   = currentVelCmd_;
    gaitPhase_[i].setZero();
  }
  gaitPhase_value_ = 0.0;

  // Zero, not the current demand: at init the target is the measured posture, so
  // the true ratio is ~0 anyway, and mjlab's buffer starts zeroed as well.
  for(int i = 0; i < RAW_TORQUE_HISTORY; ++i)
  {
    rawTorque_[i] = Eigen::VectorXd::Zero(actionDim);
  }
  rawTorqueRatio_ = Eigen::VectorXd::Zero(nbActuatedJoints);

  histInitialized_ = true;

  // Policy index 4's own depth-40 history (see V3_DEEP_HISTORY_SIZE in the
  // header): same seeding as the depth-5 buffers above, just over more slots.
  for(int i = 0; i < V3_DEEP_HISTORY_SIZE; ++i)
  {
    linVelDeep_[i]   = lv;
    angVelDeep_[i]   = av;
    projGravDeep_[i] = imuBias_ * pg;
    jointPosDeep_[i] = jp;
    jointVelDeep_[i] = jv;
    jointActDeep_[i] = ja;
    velCmdDeep_[i]   = currentVelCmd_;
  }
  histInitializedV3Deep_ = true;
}

void NewRLQPController::updateRawTorqueRatio(const Eigen::VectorXd & qTarget)
{
  auto & rr = realRobot(robots()[0].name());

  // First call: seed the history with this very target so the finite difference
  // is exactly zero, as the actuator's `uninitialized` branch does. Seeding with
  // q_zero instead injects a spurious first-step velocity of (qTarget - q_zero)/dt.
  if(!projInitialized_)
  {
    qTargetPrev_ = qTarget;
    qdTarget_.setZero();
    projInitialized_ = true;
  }

  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    // qd*: EMA-filtered finite difference of the *target*, not of the measured
    // position. Order matters -- estimate, clamp, then filter, as the actuator does.
    double raw = (qTarget(i) - qTargetPrev_(i)) / policyStepSize;
    raw = std::clamp(raw, -velTargetLimitPerJoint_(i), velTargetLimitPerJoint_(i));
    qdTarget_(i) = velTargetFilterAlpha_ > 0.0
                       ? velTargetFilterAlpha_ * qdTarget_(i) + (1.0 - velTargetFilterAlpha_) * raw
                       : raw;

    const int mcIdx = rr.jointIndexByName(jointNames[i]);
    const double q = rr.mbc().q[mcIdx][0];
    const double qdot = rr.mbc().alpha[mcIdx][0];

    // kpBase_/kdBase_, not kp_/kd_: this channel has to reproduce what the
    // training actuator measured, and those gains are fixed in mjlab. kp_ carries
    // the runtime pd_gains_ratio, so using it would feed the network a rescaled
    // version of a quantity it learned at ratio 1.
    const double tau = kpBase_(i) * (qTarget(i) - q) + kdBase_(i) * (qdTarget_(i) - qdot);
    // effortLimit_ is only filled when the policy block declares one. Guard on it
    // rather than clamping the divisor: a policy with no effort_limit would
    // otherwise get tau/1e-6, i.e. ~1e9, silently poured into a channel that
    // happens to be unread today and would be read the moment someone adds a V5
    // sibling. Zero says "not measured" instead of lying with a huge number.
    rawTorqueRatio_(i) = effortLimit_(i) > 0.0 ? std::abs(tau) / effortLimit_(i) : 0.0;
  }

  // The finite difference is taken between two *raw* targets, never against the
  // projected one. FiniteDifferencePdActuator stores `_last_position_target`
  // before `_apply_torque_feasibility` runs, so qd* measures how fast the policy
  // is moving its command, not how far the projection had to pull it back.
  //
  // Storing the projected target here is a runaway, and it is what blew the robot
  // up: the projected target sits within budget/kp of the measurement (7e-3 rad on
  // CROTCH_P), so the next raw target is a whole action away from it, the
  // difference saturates the per-joint clamp, and v_term = kd*(qd* - qdot) reaches
  // 400*8 = 3200 Nm. Divided by kp that shoves the window ~0.16 rad clear of q --
  // more than 20 window widths -- so the projection commands a large step in the
  // direction of its own saturated velocity estimate, every tick, and diverges.
  qTargetPrev_ = qTarget;

  // Shift the ratio history (index 0 = most recent) and publish the new value,
  // reordered into the policy's joint order. rawTorqueRatio_ is indexed by
  // jointNames (mc_rtc order); the network expects ref_joint_order, and the two
  // are not the same list -- actionToDofMap[j] = i is the bridge, as it is for
  // jointPos_/jointVel_.
  for(int i = RAW_TORQUE_HISTORY - 1; i > 0; --i) { rawTorque_[i] = rawTorque_[i - 1]; }
  const int actionDim = static_cast<int>(refJointOrderRLAction.size());
  rawTorque_[0] = Eigen::VectorXd::Zero(actionDim);
  for(int j = 0; j < actionDim; ++j) { rawTorque_[0](j) = rawTorqueRatio_(actionToDofMap[j]); }
}

bool NewRLQPController::switchPolicy(size_t index)
{
  if(policyArmed_)
  {
    mc_rtc::log::error("[NewRLQPController] refusing to switch policy while ARMED -- disarm first");
    return false;
  }
  if(index >= policyPaths_.size())
  {
    mc_rtc::log::error("[NewRLQPController] policy index {} out of range (have {})", index,
                       policyPaths_.size());
    return false;
  }
  if(index == currentPolicyIndex)
  {
    mc_rtc::log::info("[NewRLQPController] policy {} already loaded", index);
    return true;
  }

  const size_t previous = currentPolicyIndex;
  // Hold the commanded posture and the operator's QP choice across the reload:
  // initializeRobot() re-reads use_QP from the policy block, and a switch is not
  // a reason to put the QP back in the loop behind the operator's back.
  const Eigen::VectorXd qHold = q_rl;
  const bool qpChoice = useQP_;

  currentPolicyIndex = index;
  try
  {
    initializeRobot();     // per-policy kp/kd/q0/action_scale/effort_limit/ratio/filter
    initializeRLPolicy();  // ONNX + mappings + observation buffers
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::error("[NewRLQPController] policy {} failed to load ({}), reverting to {}", index,
                       e.what(), previous);
    currentPolicyIndex = previous;
    initializeRobot();
    initializeRLPolicy();
    useQP_ = qpChoice;
    q_rl = qHold;
    return false;
  }

  useQP_ = qpChoice;
  // Same clearing as reset(): the projection seeds qTargetPrev_ on its next call,
  // the posture filter seeds on its next command, and the observation history is
  // re-seeded by initializeRLObservation() above. Carrying any of it over would
  // mix two different plants.
  q_rl = qHold;
  q_rl_prev_ = qHold;
  qTargetPrev_ = qHold;
  qdTarget_.setZero();
  projInitialized_ = false;
  postureFilterInit_ = false;
  histInitialized_ = false;
  ffInit_ = false;

  applyPostureMode();

  mc_rtc::log::success("[NewRLQPController] policy {} -> {} loaded ({}), QP {}, disarmed", previous,
                       index, policyPaths_[index], useQP_ ? "enforced" : "bypassed");
  return true;
}

Eigen::VectorXd NewRLQPController::applyPostureFilter(const Eigen::VectorXd & qCmd)
{
  if(postureFilterK_ <= 0.0) { return qCmd; }

  if(!postureFilterInit_)
  {
    // Seed on the command, never on zero: from zero the filter sends the robot
    // to q = 0 on the first step. Same branch as the actuator's `uninitialized`.
    postureQ_ = qCmd;
    postureQd_.setZero();
    postureFilterInit_ = true;
    return postureQ_;
  }

  // 2 substeps = the training decimation (sim dt 0.0025, policy dt 0.005).
  constexpr int nSub = 2;
  const double dt = policyStepSize / nSub;
  const double damping = 2.0 * std::sqrt(postureFilterK_); // as mc_rtc derives it
  for(int s = 0; s < nSub; ++s)
  {
    const Eigen::VectorXd acc = postureFilterK_ * (qCmd - postureQ_) - damping * postureQd_;
    postureQd_ += acc * dt;   // semi-implicit: velocity first,
    postureQ_ += postureQd_ * dt; // then position with the updated velocity
  }
  return postureQ_;
}

const Eigen::VectorXd & NewRLQPController::delayedQRl_()
{
  if(actuationDelaySteps_ <= 0) { return q_rl; }
  qDelayBuf_.push_back(q_rl);
  while(static_cast<int>(qDelayBuf_.size()) > actuationDelaySteps_ + 1) { qDelayBuf_.pop_front(); }
  return qDelayBuf_.front();
}

const Eigen::VectorXd & NewRLQPController::delayedQdTarget_()
{
  if(actuationDelaySteps_ <= 0) { return qdTarget_; }
  qdDelayBuf_.push_back(qdTarget_);
  while(static_cast<int>(qdDelayBuf_.size()) > actuationDelaySteps_ + 1) { qdDelayBuf_.pop_front(); }
  return qdDelayBuf_.front();
}

int NewRLQPController::postureDofOffset() const
{
  return robot().mb().joint(0).type() == rbd::Joint::Free ? 6 : 0;
}

void NewRLQPController::applyPostureMode()
{
  auto pt = getPostureTask(robot().name());
  if(!pt) { return; }
  if(posturePassthrough_) { pt->stiffness(0.0); pt->damping(0.0); }
  else
  {
    if(postureRefAccelWritten_ && !postureFeedforward_)
    {
      const Eigen::VectorXd z = Eigen::VectorXd::Zero(robot().mb().nrDof() - postureDofOffset());
      pt->refAccel(z);
      pt->refVel(z);
      postureRefAccelWritten_ = false;
    }
    pt->stiffness(postureStiffness());
    applyPostureDampingOverride(pt);
  }
}

void NewRLQPController::setPostureRefVel(mc_tasks::PostureTaskPtr & pt)
{
  const auto & mb = robot().mb();
  const int off = postureDofOffset();
  const int n = mb.nrDof() - off;
  Eigen::VectorXd v = Eigen::VectorXd::Zero(n);
  const Eigen::VectorXd & qdDelayed = delayedQdTarget_();
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int dof = mb.jointPosInDof(robot().jointIndexByName(jointNames[i])) - off;
    if(dof < 0 || dof >= n) { continue; }
    // Defense in depth, matching setPostureFeedforward's own clamp: qdTarget_
    // is already bounded upstream (vel_target_limit_per_joint for
    // velocity_action, applyVelocityDamper/the EMA filter for position_action),
    // but nothing re-checks it here otherwise.
    v(dof) = std::clamp(qdDelayed(i), -velTargetLimit_, velTargetLimit_);
  }
  pt->refVel(v);
  postureRefAccelWritten_ = true;
}

void NewRLQPController::setPostureRefAccel(mc_tasks::PostureTaskPtr & pt)
{
  const auto & mb = robot().mb();
  const auto & mbc = robot().mbc();
  const int off = postureDofOffset();
  // T floored at 3 ticks: the deadbeat has |lambda| 2.41 at T == dt (diverges),
  // 0.58 at 3 dt. On the robot timeStep and policy_step_size are both 0.005.
  const double T = std::max(policyStepSize, 3.0 * timeStep);
  Eigen::VectorXd a = Eigen::VectorXd::Zero(mb.nrDof() - off);
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int jIdx = robot().jointIndexByName(jointNames[i]);
    const int dof = mb.jointPosInDof(jIdx) - off; // index into qJoints, not nrDof
    if(dof < 0 || dof >= a.size()) { continue; }
    const double q = mbc.q[jIdx][0];
    const double dq = mbc.alpha[jIdx][0];
    const double acc = 2.0 * (q_rl(i) - q - dq * T) / (T * T);
    a(dof) = std::clamp(acc, -postureAccelMax_, postureAccelMax_);
  }
  pt->refAccel(a);
  postureRefAccelWritten_ = true;
}

void NewRLQPController::updatePostureFeedforward()
{
  if(!ffInit_)
  {
    ffPrevQ_ = q_rl;
    ffVel_.setZero();
    ffPrevVel_.setZero();
    ffAcc_.setZero();
    ffInit_ = true;
    return;
  }
  // Hold across substeps: q_rl only moves on a policy step, so differentiating
  // every tick would give one spike in policyStepSize/timeStep ticks and zeros
  // in between.
  if(q_rl == ffPrevQ_) { return; }
  const double dt = std::max(policyStepSize, timeStep);
  ffVel_     = (q_rl - ffPrevQ_) / dt;
  ffAcc_     = (ffVel_ - ffPrevVel_) / dt;
  ffPrevVel_ = ffVel_;
  ffPrevQ_   = q_rl;
}

void NewRLQPController::setPostureFeedforward(mc_tasks::PostureTaskPtr & pt)
{
  const auto & mb = robot().mb();
  const int off = postureDofOffset();
  const int n = mb.nrDof() - off;
  Eigen::VectorXd v = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd a = Eigen::VectorXd::Zero(n);
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int dof = mb.jointPosInDof(robot().jointIndexByName(jointNames[i])) - off;
    if(dof < 0 || dof >= n) { continue; }
    // qd* itself, not a second derivation of it. updateRawTorqueRatio() runs
    // unconditionally every policy step and maintains exactly the signal the
    // training PD is handed: finite difference over the POLICY step, per-joint
    // clamp, EMA at vel_target_filter_alpha. ffVel_ re-derived the same q_rl
    // without the EMA and with the legacy scalar clamp, so the task would have
    // been fed a harsher velocity than the policy ever trained against -- the
    // same three-way mismatch the comment in setSimulationTargets() records
    // having already fixed once for mbc().alpha.
    //
    // The acceleration keeps its own derivation: training's PD has no
    // acceleration term at all, so there is no qd*-equivalent to match, and
    // refAccel here is purely mc_rtc-side feedforward.
    v(dof) = std::clamp(qdTarget_(i), -velTargetLimit_, velTargetLimit_);
    a(dof) = std::clamp(ffAcc_(i), -postureAccelMax_, postureAccelMax_);
  }
  pt->refVel(v);
  pt->refAccel(a);
  postureRefAccelWritten_ = true;
}

Eigen::VectorXd NewRLQPController::applyVelocityDamper(const Eigen::VectorXd & qTarget)
{
  if(damperDi_ <= 0.0) { return qTarget; }

  auto & rr = realRobot(robots()[0].name());
  Eigen::VectorXd out = qTarget;
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    // Velocity clamp first, as the actuator does: qd* feeds the projection's
    // v_term, so clamping it after would leave a different window behind.
    if(velLimit_(i) > 0.0)
    {
      const double vMax = damperVelPercent_ * velLimit_(i);
      qdTarget_(i) = std::clamp(qdTarget_(i), -vMax, vMax);
    }

    const double lo = jointLower_(i), hi = jointUpper_(i);
    if(!(hi > lo)) { continue; }
    const double range = hi - lo;
    const double dsAbs = damperDs_ * range;
    const double span = std::max(damperDi_ * range - dsAbs, 1e-6);

    const int mcIdx = rr.jointIndexByName(jointNames[i]);
    const double q = rr.mbc().q[mcIdx][0];

    // alpha = 1 outside the inflection zone (the target may reach the safety
    // margin); alpha -> 0 at the margin, where it may not move toward the limit
    // at all. Squaring through alpha*dist is what makes the approach smooth.
    const double distHi = (hi - dsAbs) - q;
    const double qMax = q + std::clamp(distHi / span, 0.0, 1.0) * std::max(distHi, 0.0);
    const double distLo = q - (lo + dsAbs);
    const double qMin = q - std::clamp(distLo / span, 0.0, 1.0) * std::max(distLo, 0.0);

    out(i) = std::clamp(qTarget(i), qMin, qMax);
  }
  return out;
}

Eigen::VectorXd NewRLQPController::projectTorqueFeasible(const Eigen::VectorXd & qTarget)
{
  if(torqueFeasibilityRatio_ <= 0.0) { return qTarget; }

  // Runs under the QP too. This clamp is part of the plant the policy learned,
  // not a torque guard for the QP: mjlab projects the position target with the
  // same formula and the same kp/effort_limit, and at ratio 1.0 the policy emits
  // targets far outside the window on purpose. On 2026-08-17_00-34-31 at the
  // nominal pose, ANKLE_R and CROTCH_P overshoot it ~10x -- skipping it here
  // splayed the legs. Policies without the ratio (index 0) returned above.

  auto & rr = realRobot(robots()[0].name());
  Eigen::VectorXd out = qTarget;

  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    // qd* was computed on the raw target by updateRawTorqueRatio() this step.
    const int mcIdx = rr.jointIndexByName(jointNames[i]);
    const double q = rr.mbc().q[mcIdx][0];
    const double qdot = rr.mbc().alpha[mcIdx][0];

    const double budget = torqueFeasibilityRatio_ * effortLimit_(i);
    const double vTerm = kd_(i) * (qdTarget_(i) - qdot);
    const double kp = std::max(kp_(i), 1e-6);
    const double lo = q + (-budget - vTerm) / kp;
    const double hi = q + (budget - vTerm) / kp;
    out(i) = std::clamp(qTarget(i), lo, hi);
  }

  // qTargetPrev_ is NOT written here: updateRawTorqueRatio() owns it and has
  // already stored the raw target. Storing `out` instead would be the runaway
  // documented there.
  return out;
}

void NewRLQPController::gaitPhaseStep()
{
  // Commanded planar speed PLUS yaw magnitude drives cadence and amplitude.
  //
  // Le commentaire precedent affirmait l'inverse -- "yaw is deliberately
  // excluded: mjlab's clock keys off the linear command only" -- et c'est faux.
  // gait_phase_tracking.__call__ calcule
  //     total_command = norm(command[:, :2]) + abs(command[:, 2])
  // et s'en sert pour les TROIS quantites : `active` qui autorise l'horloge a
  // avancer, `amplitude` qui met l'observation a l'echelle, et `speed_frac` qui
  // interpole la periode. Sur une commande de rotation pure, l'horloge du robot
  // serait restee figee pendant que celle de l'entrainement tourne.
  const double speed = currentVelCmd_.head<2>().norm() + std::abs(currentVelCmd_(2));

  // Amplitude ramps 0 -> 1 over [0, threshold]; the clock itself only advances
  // above the threshold. Below it the phase is held, but the amplitude scaling
  // takes the whole block to zero, so a held phase is never visible.
  const double amplitude = std::clamp(speed / gaitCommandThreshold_, 0.0, 1.0);

  if(speed >= gaitCommandThreshold_)
  {
    // Period interpolates linearly between the slow point (at the threshold)
    // and the fast point (at the reference speed), clamped outside that span.
    const double t = std::clamp(
        (speed - gaitCommandThreshold_) / std::max(gaitCommandRef_ - gaitCommandThreshold_, 1e-9),
        0.0, 1.0);
    const double period = gaitPeriodSlow_ + t * (gaitPeriodFast_ - gaitPeriodSlow_);
    gaitPhase_value_ += policyStepSize / std::max(period, 1e-6);
    gaitPhase_value_ -= std::floor(gaitPhase_value_); // wrap into [0, 1)
  }

  const double phiL = 2.0 * M_PI * gaitPhase_value_;
  // Right foot is the left shifted by half a period; sin/cos are pi-antiperiodic,
  // so the right block is exactly the negation of the left.
  gaitPhase_[0] << amplitude * std::sin(phiL), amplitude * std::cos(phiL),
      -amplitude * std::sin(phiL), -amplitude * std::cos(phiL);
}

void NewRLQPController::updateVelocityCommand()
{
  // useJoystick_ false: the operator drives via the GUI sliders/Stop button
  // instead (see the GUI section below), which own currentVelCmd_ in that
  // mode -- returning untouched here is correct, not a gap.
  if(!useJoystick_) return;

  // useJoystick_ true but the joystick vanished (unplugged, plugin not
  // running, or connected() not yet published): the operator has no
  // interface driving currentVelCmd_ at all -- neither this function's
  // normal read below, nor the GUI sliders, which are for the OTHER mode.
  // Previously this just returned, leaving currentVelCmd_ at its last
  // value: the robot kept walking at the last commanded velocity, forever,
  // with the operator holding a joystick that no longer does anything.
  // Zero immediately (not ramped like a stick recentering, see the deadzone
  // logic below) -- a stick returning to zero is a normal input a ramp
  // makes smooth, an unplug is a loss of control that should stop the
  // robot as fast as the plant can safely absorb the step, not glide there.
  const bool connected =
      datastore().has("Joystick::connected") && datastore().get<bool>("Joystick::connected");
  if(!connected || !datastore().has("Joystick::Stick"))
  {
    currentVelCmd_.setZero();
    return;
  }

  // ...but `connected` above is only "the plugin opened /dev/input/js0 once":
  // see joystickLost_ in the header. Skipped in replay, where the device need
  // not exist and the sticks come from the log.
  if(!datastore().has("Replay::Log"))
  {
    if(--joystickCheckCountdown_ <= 0)
    {
      joystickCheckCountdown_ = joystickCheckPeriod_;
      std::error_code ec;
      joystickDevicePresent_ = std::filesystem::exists("/dev/input/js0", ec);
    }
    const Eigen::Vector2d ls = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::L_STICK);
    const Eigen::Vector2d rs = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::R_STICK);
    const Eigen::Vector4d sticks(ls(0), ls(1), rs(0), rs(1));
    if(!joystickDevicePresent_ && !joystickLost_)
    {
      joystickLost_ = true;
      joystickFrozen_ = sticks;
      mc_rtc::log::error("[NewRLQPController] joystick device /dev/input/js0 gone -- velocity command forced to "
                         "ZERO until it is back, the JoystickPlugin Reset button pressed and a stick moved");
    }
    if(joystickLost_)
    {
      const bool live = (sticks - joystickFrozen_).cwiseAbs().maxCoeff() > 1e-6;
      if(joystickDevicePresent_ && live)
      {
        joystickLost_ = false;
        mc_rtc::log::warning("[NewRLQPController] joystick live again -- velocity command re-enabled");
      }
      else
      {
        currentVelCmd_.setZero();
        return;
      }
    }
  }

  Eigen::Vector3d targetCmd = Eigen::Vector3d::Zero();

  auto leftStick = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::L_STICK);
  if(std::abs(leftStick(0) - 0.5) > joystickDeadZone_)
    targetCmd(0) = (leftStick(0) - 0.5) * 2.0 * maxVelX_;
  if(std::abs(leftStick(1) - 0.5) > joystickDeadZone_)
    targetCmd(1) = std::clamp((leftStick(1) - 0.5) * 2.0 * maxVelY_, -maxVelY_, maxVelY_);

  auto rightStick = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::R_STICK);
  if(std::abs(rightStick(1) - 0.5) > joystickDeadZone_)
    targetCmd(2) = (rightStick(1) - 0.5) * 2.0 * maxYawCmd_;

  const double maxDelta = velRampRate_ * timeStep;
  for(int i = 0; i < 3; ++i)
  {
    const double diff = targetCmd(i) - currentVelCmd_(i);
    currentVelCmd_(i) += std::abs(diff) > maxDelta ? std::copysign(maxDelta, diff) : diff;
  }
}

bool NewRLQPController::reseedQRl() const
{
  // Not under pass-through nor with an actuation delay (utils.cpp,
  // velocity_action block); qp_reseed_integral overrides the default, which
  // re-seeds unless zero_vel_ref runs with posture_ref_vel off.
  const bool reseed = qpReseedIntegral_ >= 0 ? (qpReseedIntegral_ == 1) : !(zeroVelRef_ && !postureRefVel_);
  return useQP_ && !posturePassthrough_ && actuationDelaySteps_ == 0 && reseed;
}

void NewRLQPController::applyOnnxMetadata()
{
  // Runs before initializeRobot() reads action_scale and q0 (and configRL()
  // reads q0 again), so writing them into the policy block is enough. The
  // metadata is rounded to 3 decimals: <= 5e-4 rad on q0, < 0.1 % on
  // action_scale.
  auto pol = config_("policies")[currentPolicyIndex];
  const std::vector<std::string> paths = config_("policy_path", std::vector<std::string>{});
  if(!pol("use_onnx_metadata", true) || currentPolicyIndex >= paths.size())
  {
    mc_rtc::log::warning("[NewRLQPController] use_onnx_metadata false: action_scale and q0 taken from the yaml");
    return;
  }
  const std::string & path = paths[currentPolicyIndex];
  std::map<std::string, std::string> meta;
  try
  {
    Ort::Env env(ORT_LOGGING_LEVEL_ERROR, "onnx_metadata");
    Ort::SessionOptions opts;
    Ort::Session session(env, path.c_str(), opts);
    Ort::AllocatorWithDefaultOptions alloc;
    auto md = session.GetModelMetadata();
    for(const char * key : {"run_path", "joint_names", "default_joint_pos", "action_scale", "observation_names"})
    {
      if(auto value = md.LookupCustomMetadataMapAllocated(key, alloc)) { meta[key] = value.get(); }
    }
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::error_and_throw<std::runtime_error>("[NewRLQPController] cannot read the metadata of {}: {}", path,
                                                     e.what());
  }
  auto split = [](const std::string & s)
  {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string tok;
    while(std::getline(ss, tok, ',')) { out.push_back(tok); }
    return out;
  };
  auto numbers = [&](const std::string & key)
  {
    std::vector<double> out;
    for(const auto & tok : split(meta[key])) { out.push_back(std::stod(tok)); }
    return out;
  };
  for(const char * key : {"joint_names", "default_joint_pos", "action_scale", "observation_names"})
  {
    if(!meta.count(key))
      mc_rtc::log::error_and_throw<std::runtime_error>(
          "[NewRLQPController] {} has no {} metadata -- set use_onnx_metadata: false and give action_scale / q0 in "
          "the yaml",
          path, key);
  }

  // utils.cpp builds obs_format 8 with exactly these terms, in this order.
  const std::vector<std::string> obsNames = split(meta["observation_names"]);
  const int obsFormat = pol("obs_format", int(currentPolicyIndex));
  const std::vector<std::string> expected = {"base_lin_vel", "base_ang_vel", "projected_gravity", "joint_pos",
                                             "joint_vel",    "actions",      "command"};
  if(obsFormat == 8 && obsNames != expected)
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[NewRLQPController] {}: observation_names [{}] do not match obs_format 8 [{}]", path,
        mc_rtc::io::to_string(obsNames), mc_rtc::io::to_string(expected));

  // The onnx does not name the action joints: ref_joint_order (yaml) has to be
  // the subsequence of joint_names that action_scale was exported over.
  const std::vector<std::string> names = split(meta["joint_names"]);
  const std::vector<double> q0 = numbers("default_joint_pos");
  const std::vector<double> scale = numbers("action_scale");
  const std::vector<std::string> order = pol("ref_joint_order", std::vector<std::string>{});
  if(q0.size() != names.size())
    mc_rtc::log::error_and_throw<std::runtime_error>("[NewRLQPController] {}: {} default_joint_pos for {} joint_names",
                                                     path, q0.size(), names.size());
  size_t next = 0;
  for(const auto & j : order)
  {
    while(next < names.size() && names[next] != j) { ++next; }
    if(next++ >= names.size())
      mc_rtc::log::error_and_throw<std::runtime_error>(
          "[NewRLQPController] {}: ref_joint_order is not a subsequence of the onnx joint_names (at {})", path, j);
  }
  if(scale.size() != order.size())
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[NewRLQPController] {}: {} action_scale entries for {} joints in ref_joint_order", path, scale.size(),
        order.size());

  std::map<std::string, double> scaleMap, q0Map;
  for(size_t k = 0; k < order.size(); ++k) { scaleMap[order[k]] = scale[k]; }
  // Same filter as jointNames in initializeRobot(): configRL() wants exactly
  // one q0 entry per actuated joint.
  for(const auto & j : robot().refJointOrder())
  {
    if(!robot().hasJoint(j) || robot().mb().joint(robot().jointIndexByName(j)).dof() != 1) { continue; }
    const auto it = std::find(names.begin(), names.end(), j);
    if(it == names.end())
      mc_rtc::log::error_and_throw<std::runtime_error>("[NewRLQPController] {}: no default_joint_pos for {}", path, j);
    q0Map[j] = q0[static_cast<size_t>(it - names.begin())];
  }

  auto replace = [&](const std::string & key, const std::map<std::string, double> & values)
  {
    std::string diff;
    size_t n = 0;
    if(pol.has(key))
    {
      const std::map<std::string, double> yaml = pol(key);
      for(const auto & [j, v] : values)
      {
        const auto it = yaml.find(j);
        if(it == yaml.end() || std::abs(it->second - v) <= 6e-4 + 1e-3 * std::abs(v)) { continue; }
        if(n++ < 6) { diff += fmt::format(" {} {:.4f} -> {:.3f}", j, it->second, v); }
      }
    }
    if(n > 0)
      mc_rtc::log::warning("[NewRLQPController] yaml {} replaced by the onnx one, {} joints differ:{}{}", key, n,
                           diff, n > 6 ? " ..." : "");
    auto c = pol.add(key);
    for(const auto & [j, v] : values) { c.add(j, v); }
  };
  replace("action_scale", scaleMap);
  replace("q0", q0Map);
  mc_rtc::log::success("[NewRLQPController] {} (run {}): action_scale ({}) and q0 ({}) from the onnx metadata, "
                       "observation_names checked; kp/kd from the yaml",
                       path, meta.count("run_path") ? meta["run_path"] : "?", scaleMap.size(), q0Map.size());
}

void NewRLQPController::applyVelCmdReplay()
{
  if(velCmdReplayCmd_.empty()) return;
  velCmdReplayClock_ += timeStep;
  if(!policyArmed_ && velCmdReplayArmAfter_ >= 0.0 && velCmdReplayClock_ >= velCmdReplayArmAfter_ && isSimulated())
  {
    policyArmed_ = true;
    velCmdReplayArmAfter_ = -1.0;  // once: a later disarm (runaway guard) stays disarmed
    mc_rtc::log::warning("[NewRLQPController] vel_cmd_replay: policy ARMED automatically at {:.2f} s",
                         velCmdReplayClock_);
  }
  if(!policyArmed_)
  {
    velCmdReplayIdx_ = 0;
    velCmdReplayElapsed_ = 0.0;
    currentVelCmd_.setZero();
    return;
  }
  // Checked once armed, not at load: isSimulated() is only reliable once
  // mc_mujoco has registered its datastore calls (see its doc comment). A
  // recorded command sequence must never drive the real robot.
  if(!isSimulated())
  {
    mc_rtc::log::error("[NewRLQPController] vel_cmd_replay ignored: not running under mc_mujoco");
    velCmdReplayT_.clear();
    velCmdReplayCmd_.clear();
    currentVelCmd_.setZero();
    return;
  }
  while(velCmdReplayIdx_ + 1 < velCmdReplayT_.size() && velCmdReplayT_[velCmdReplayIdx_ + 1] <= velCmdReplayElapsed_)
  {
    ++velCmdReplayIdx_;
  }
  currentVelCmd_ = velCmdReplayCmd_[velCmdReplayIdx_];
  while(simPushIdx_ < simPushTest_.size() && simPushTest_[simPushIdx_][0] <= velCmdReplayElapsed_)
  {
    const auto & p = simPushTest_[simPushIdx_++];
    const std::string call = robot().name() + "::ApplyForce";
    if(!datastore().has(call))
    {
      mc_rtc::log::error("[NewRLQPController] sim_push_test: {} not available (mc_mujoco without ApplyForce)", call);
      continue;
    }
    mc_rtc::log::warning("[NewRLQPController] sim_push_test at {:.2f} s: ({:.0f}, {:.0f}, {:.0f}) N for {:.2f} s",
                         velCmdReplayElapsed_, p[1], p[2], p[3], p[4]);
    datastore().call<void, const std::string &, const Eigen::Vector3d &, double>(
        call, simPushBody_.empty() ? robot().mb().body(0).name() : simPushBody_, Eigen::Vector3d(p[1], p[2], p[3]),
        p[4]);
  }
  velCmdReplayElapsed_ += timeStep;
}

void NewRLQPController::updateImpactVelocity()
{
  // realRobot(), not robot(): a force reading only means something against
  // the measured plant. robot() is the QP's own kinematic plan (see the
  // ctrl_q/ctrl_alpha comment above) and carries no contact information of
  // its own.
  auto & rr = realRobot(robots()[0].name());

  auto processFoot = [&](const std::string & sensorName, const std::string & bodyName, bool & contact,
                         double & forceZ, Eigen::Vector3d & impactVel)
  {
    if(!rr.hasForceSensor(sensorName)) return;
    forceZ = rr.forceSensor(sensorName).wrench().force().z();

    if(!contact && forceZ > impactForceThreshold_)
    {
      // Rising edge: touchdown. Body velocity read this same tick, i.e. at
      // (or a control period after) the instant the force crossed the
      // threshold -- the closest available approximation of the pre-impact
      // velocity without sub-stepping the detection.
      contact = true;
      impactVel = rr.bodyVelW(bodyName).linear();
    }
    else if(contact && forceZ < impactForceHysteresis_ * impactForceThreshold_)
    {
      // Falling edge, with hysteresis so noise around the threshold mid-stance
      // does not flip contact_ back and forth and refire the impact.
      contact = false;
    }
  };

  // HRP5P body names (this branch is HRP5P-only): Lleg_Link5/Rleg_Link5 are
  // what LeftFootForceSensor/RightFootForceSensor are actually attached to
  // (mc_hrp5_p.cpp's ForceSensor registration), unlike RHPS1's
  // L_ANKLE_P_LINK/R_ANKLE_P_LINK which don't exist on this robot and threw
  // std::out_of_range out of mc_rbdyn::Robot::bodyIndexByName on first impact.
  processFoot("LeftFootForceSensor", "Lleg_Link5", leftFootContact_, leftFootForceZ_, leftFootImpactVel_);
  processFoot("RightFootForceSensor", "Rleg_Link5", rightFootContact_, rightFootForceZ_, rightFootImpactVel_);
}

bool NewRLQPController::byPassQPControl()
{
  if(useQP_) return false;

  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int idx = robot().jointIndexByName(jointNames[i]);
    robot().mbc().q[idx][0] = q_rl(i);
    // Velocity feedforward from finite differences of the position target.
    // Clamped like the training actuator (FiniteDifferencePdActuator
    // velocity_target_limit): a policy-step target jump of 0.1 rad otherwise
    // becomes a 20+ rad/s velocity target and the kd term injects torque
    // kicks the policy never experienced in training (observed: hip-yaw
    // blow-up at the first inference of the 2026-07-16 checkpoint).
    //
    // When the policy declares a ratio, qd* already exists: updateRawTorqueRatio()
    // maintains exactly the signal the training PD is handed -- finite difference
    // over the POLICY step, per-joint clamp, EMA at vel_target_filter_alpha. Use
    // it rather than re-deriving one here. The old derivation differed three ways:
    // dt was timeStep (1 ms in mc_mujoco, 5x too large, and a one-tick-in-five
    // spike since q_rl only moves on a policy step), no EMA, and the legacy
    // scalar clamp instead of the per-joint one. That matters because the
    // projection's bound |tau| <= effort_limit only holds for the PD it assumes;
    // feed the servo a different qd* and the kd term leaves the budget, which is
    // what mjlab's own torch.clamp(torque, +/-force_limit) then absorbs.
    if(velTargetFilterAlpha_ > 0.0) { robot().mbc().alpha[idx][0] = qdTarget_(i); }
    else
    {
      const double alphaRaw = (q_rl(i) - q_rl_prev_(i)) / timeStep;
      robot().mbc().alpha[idx][0] =
          std::max(-velTargetLimit_, std::min(velTargetLimit_, alphaRaw));
    }
  }
  return true;
}

void NewRLQPController::updateSelfCollisionDistances()
{
  auto & rr = realRobot(robots()[0].name());
  for(size_t i = 0; i < selfColPairs_.size(); ++i)
  {
    const auto & [b1, b2, pair] = selfColPairs_[i];
    sch::mc_rbdyn::transform(*rr.convex(b1).second, rr.collisionTransform(b1) * rr.bodyPosW(b1));
    sch::mc_rbdyn::transform(*rr.convex(b2).second, rr.collisionTransform(b2) * rr.bodyPosW(b2));
    Eigen::Vector3d p1, p2;
    // sch returns the signed *squared* distance.
    const double d2 = sch::mc_rbdyn::distance(*pair, p1, p2);
    selfColDists_(static_cast<int>(i)) = d2 >= 0 ? std::sqrt(d2) : -std::sqrt(-d2);
  }
}

bool NewRLQPController::isSimulated() const
{
  // See the doc comment on the declaration (NewRLQPController.h) for why this
  // check exists and why it is not cached.
  return datastore().has(robot().name() + "::SetPosW");
}

void NewRLQPController::addLog()
{
  // Ground-truth sch distances of the module's minimalSelfCollisions pairs,
  // measured on the realRobot with the same convex objects as the QP.
  auto & rr = realRobot(robots()[0].name());
  for(const auto & col : robot().module().minimalSelfCollisions())
  {
    if(!rr.hasConvex(col.body1) || !rr.hasConvex(col.body2))
    {
      mc_rtc::log::warning("[NewRLQPController] selfcol_dist: no convex for {}/{}", col.body1, col.body2);
      continue;
    }
    selfColPairs_.emplace_back(col.body1, col.body2,
                               std::make_shared<sch::CD_Pair>(rr.convex(col.body1).second.get(),
                                                              rr.convex(col.body2).second.get()));
    mc_rtc::log::info("[NewRLQPController] selfcol_dist[{}] = {}/{}", selfColPairs_.size() - 1, col.body1,
                      col.body2);
  }
  selfColDists_ = Eigen::VectorXd::Zero(static_cast<int>(selfColPairs_.size()));
  logger().addLogEntry("NewRLQPController_selfcol_dist", [this]() -> const Eigen::VectorXd & {
    const_cast<NewRLQPController *>(this)->updateSelfCollisionDistances();
    return selfColDists_;
  });
  logger().addLogEntry("NewRLQPController_kp_base",          [this]() { return kpBase_; });
  logger().addLogEntry("NewRLQPController_kd_base",          [this]() { return kdBase_; });
  logger().addLogEntry("NewRLQPController_kp_current",       [this]() { return kp_; });
  logger().addLogEntry("NewRLQPController_kd_current",       [this]() { return kd_; });
  logger().addLogEntry("NewRLQPController_pd_gains_ratio",   [this]() { return pdGainsRatio_; });
  logger().addLogEntry("NewRLQPController_RL_q",             [this]() { return q_rl; });
  logger().addLogEntry("NewRLQPController_RL_qZero",         [this]() { return q_zero; });
  logger().addLogEntry("NewRLQPController_qdTarget",         [this]() { return qdTarget_; });
  // What mc_mujoco's PD actually receives. The stock qOut/alphaOut entries
  // read outputRobot() (the canonical robot), NOT the control robot mujoco
  // reads -- in bypass they showed alpha=0.0003 while the commanded value was
  // -0.044, which is what made the QP-vs-bypass difference invisible in the
  // 2026-08-07 logs. These two read the same mbc() mujoco does.
  logger().addLogEntry("NewRLQPController_ctrl_q", [this]() -> Eigen::VectorXd {
    Eigen::VectorXd v = Eigen::VectorXd::Zero(nbActuatedJoints);
    for(int i = 0; i < nbActuatedJoints; ++i)
      v(i) = robot().mbc().q[robot().jointIndexByName(jointNames[i])][0];
    return v;
  });
  logger().addLogEntry("NewRLQPController_ctrl_alpha", [this]() -> Eigen::VectorXd {
    Eigen::VectorXd v = Eigen::VectorXd::Zero(nbActuatedJoints);
    for(int i = 0; i < nbActuatedJoints; ++i)
      v(i) = robot().mbc().alpha[robot().jointIndexByName(jointNames[i])][0];
    return v;
  });
  logger().addLogEntry("NewRLQPController_RL_currentObservation", [this]() { return currentObservation; });
  logger().addLogEntry("NewRLQPController_RL_currentAction", [this]() { return currentAction; });
  logger().addLogEntry("NewRLQPController_RL_actionScale",   [this]() { return actionScale; });
  logger().addLogEntry("NewRLQPController_useQP",            [this]() { return useQP_; });
  logger().addLogEntry("NewRLQPController_qpZeroVelOut",     [this]() { return qpZeroVelOut_; });
  logger().addLogEntry("NewRLQPController_postureRefVel",    [this]() { return postureRefVel_; });
  logger().addLogEntry("NewRLQPController_zeroVelRef",       [this]() { return zeroVelRef_; });
  logger().addLogEntry("NewRLQPController_reseedQRl",        [this]() { return reseedQRl(); });
  logger().addLogEntry("NewRLQPController_integrateFromMeasured", [this]() { return integrateFromMeasured_; });
  logger().addLogEntry("NewRLQPController_velCmd",           [this]() { return currentVelCmd_; });

  if(logImpactVel_)
  {
    // Raw Fz logged unconditionally: needed to pick impactForceThreshold_ in
    // the first place, from a run with the default value.
    logger().addLogEntry("NewRLQPController_leftFootForceZ",   [this]() { return leftFootForceZ_; });
    logger().addLogEntry("NewRLQPController_rightFootForceZ",  [this]() { return rightFootForceZ_; });
    logger().addLogEntry("NewRLQPController_leftFootContact",  [this]() { return leftFootContact_; });
    logger().addLogEntry("NewRLQPController_rightFootContact", [this]() { return rightFootContact_; });
    // World-frame linear velocity of the ankle body, captured on the tick of
    // the last rising edge. Held between impacts -- find the value at each
    // touchdown by reading it where *FootContact_ steps 0 -> 1.
    logger().addLogEntry("NewRLQPController_leftFootImpactVel",  [this]() { return leftFootImpactVel_; });
    logger().addLogEntry("NewRLQPController_rightFootImpactVel", [this]() { return rightFootImpactVel_; });
  }

  // Ce que les drives mesurent, en amperes : sur RHPS1 le "tau" de
  // RobotHardware est un courant, gearRatio et torqueConst valant 1 dans le
  // VRML. Journalise tel quel, sans conversion, pour pouvoir le comparer
  // directement aux limites CL/PL des drives.
  // tauIn de mc_rtc est laisse en place (donnee brute, indexee sur le
  // refJointOrder complet). Les entrees ci-dessous la doublent avec un nom
  // explicite et une unite, une par joint pour etre lisibles dans mc_log_ui.
  logger().addLogEntry("NewRLQPController_joint_current_A", [this]() -> const Eigen::VectorXd &
  {
    const auto & cur = robot().jointTorques();
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const int k = refIdx_[i];
      jointCurrentA_(i) = (k >= 0 && k < static_cast<int>(cur.size())) ? cur[k] : 0.0;
    }
    return jointCurrentA_;
  });

  // Le meme signal converti en N.m, la ou on sait le faire : tau = I * N * Kt.
  // Reste a 0 sur les joints absents de joint_torque_scale (paires
  // differentielles, articulations a verins).
  //
  // Sauf sous mc_mujoco (isSimulated(), cf. son commentaire) : le "courant"
  // qu'il publie sur jointTorques() EST deja le couple en N.m, donc y
  // appliquer jointTorqueScale_ double-convertirait et gonflerait le log
  // d'un facteur ~10-20x selon le joint, sans rapport avec le couple reel
  // applique/clampe.
  logger().addLogEntry("NewRLQPController_joint_torque_Nm", [this]() -> const Eigen::VectorXd &
  {
    const auto & cur = robot().jointTorques();
    const bool sim = isSimulated();
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const int k = refIdx_[i];
      const double s = sim ? 1.0 : jointTorqueScale_(i);
      jointTorqueNm_(i) = (k >= 0 && k < static_cast<int>(cur.size())) ? cur[k] * s : 0.0;
    }
    return jointTorqueNm_;
  });

  // Une entree par joint, nommee, pour pouvoir la retrouver dans mc_log_ui
  // sans compter les indices. current_* existe pour les 30 joints ; torque_*
  // seulement pour ceux dont on connait N*Kt, sinon la courbe serait un zero
  // trompeur.
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    logger().addLogEntry("current_" + jointNames[i], [this, i]() -> double
    {
      const auto & cur = robot().jointTorques();
      const int k = refIdx_[i];
      return (k >= 0 && k < static_cast<int>(cur.size())) ? cur[k] : 0.0;
    });
    if(jointTorqueScale_(i) != 0.0)
    {
      // isSimulated(): see its doc -- mc_mujoco already reports N.m here, so
      // jointTorqueScale_ (the real robot's current->torque conversion) must
      // not be applied a second time under mc_mujoco.
      logger().addLogEntry("torque_" + jointNames[i], [this, i]() -> double
      {
        const auto & cur = robot().jointTorques();
        const int k = refIdx_[i];
        const double s = isSimulated() ? 1.0 : jointTorqueScale_(i);
        return (k >= 0 && k < static_cast<int>(cur.size())) ? cur[k] * s : 0.0;
      });
    }
  }
  // The whole point of the raw-torque campaign: what the policy would demand of
  // each joint if nothing clipped it, in units of effort_limit. 1.0 = at the
  // training limit. Reading the max here is the deployment-side counterpart of
  // Metrics/raw_torque_peak_max, and the knee is the one to watch -- its
  // effort_limit is 70 N.m against a real continuous rating of 21.4.
  logger().addLogEntry("NewRLQPController_rawTorqueRatio",   [this]() { return rawTorqueRatio_; });
  logger().addLogEntry("NewRLQPController_rawTorqueRatioMax", [this]() {
    return rawTorqueRatio_.size() ? rawTorqueRatio_.maxCoeff() : 0.0;
  });
  // Per-joint gap between the RL target and the measured position (refJointOrder).
  // With QP on, a joint whose gap grows/saturates is being clamped by a QP
  // constraint (joint-limit/velocity damper or collision damper).
  //
  // refIdx_, pas i : encoderValues() est indexe sur le refJointOrder COMPLET,
  // ou le module RHPS1 insere L_HAND et l-one-finger entre le poignet gauche et
  // l'epaule droite (rhps1.cpp, construction de _ref_joint_order). jointNames
  // les a filtres, donc a partir de l'index 23 tout le bras droit se comparait
  // au voisin -- meme decalage que celui corrige sur les courants en f82bfba.
  //
  // Ce n'etait pas visible en simulation : RHPS1_MuJoCo ne liste que les 30
  // joints pilotes, les deux ordres coincident et l'erreur est nulle. Sur le
  // robot le run du 2026-08-06 rapportait R_ELBOW_P a -37.29 deg bloque a son
  // maximum 100 % du temps, ce qui a ete lu comme une anomalie du bras droit.
  logger().addLogEntry("NewRLQPController_RL_q_tracking_error", [this]() {
    const auto & enc = robot().encoderValues();
    Eigen::VectorXd err = q_rl;
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const int k = i < static_cast<int>(refIdx_.size()) ? refIdx_[i] : -1;
      if(k >= 0 && k < static_cast<int>(enc.size())) { err(i) -= enc[k]; }
      else { err(i) = 0.0; }
    }
    return err;
  });
}

void NewRLQPController::addGui()
{
  gui()->addElement({"NewRLQPController", "Policy"},
    // Switching is refused while ARMED, so this is safe to leave in the GUI.
    mc_rtc::gui::IntegerInput("Policy index (disarm to change)",
                              [this]() { return static_cast<int>(currentPolicyIndex); },
                              [this](int i) { if(i >= 0) switchPolicy(static_cast<size_t>(i)); }),
    mc_rtc::gui::Label("Policies available", [this]() { return std::to_string(policyPaths_.size()); }),
    mc_rtc::gui::Label("Current policy",   [this]() -> const std::string & { return policyPaths_[currentPolicyIndex]; }),
    mc_rtc::gui::Label("Policy Loaded",    [this]() { return rlPolicy->isLoaded() ? "Yes" : "No"; }),
    mc_rtc::gui::Label("Observation Size", [this]() { return std::to_string(rlPolicy->getObservationSize()); }),
    mc_rtc::gui::Label("Action Size",      [this]() { return std::to_string(rlPolicy->getActionSize()); })
  );

  // Arming lives at the top level, not under a sub-category, so it is the
  // first thing an operator sees. "Hold" freezes the posture target at the
  // policy's last output rather than snapping anywhere, so disarming mid-
  // motion is a stop, not a jump.
  gui()->addElement({"NewRLQPController"},
    mc_rtc::gui::Label("Policy state", [this]() { return policyArmed_ ? "ARMED" : "held (disarmed)"; }),
    mc_rtc::gui::Button("ARM policy", [this]() {
      if(policyArmed_) return;
      policyArmed_ = true;
      mc_rtc::log::warning("[NewRLQPController] policy ARMED from the GUI");
    }),
    mc_rtc::gui::Button("HOLD (disarm)", [this]() {
      if(!policyArmed_) return;
      policyArmed_ = false;
      mc_rtc::log::warning("[NewRLQPController] policy DISARMED -- holding last posture");
    })
  );

  gui()->addElement({"NewRLQPController", "PostureTask"},
    mc_rtc::gui::NumberInput("Stiffness K",
      [this]() {
        auto pt = getPostureTask(robot().name());
        return pt ? pt->stiffness() : 0.0;
      },
      [this](double v) {
        postureStiffnessOverride_ = v;
        auto pt = getPostureTask(robot().name());
        if(pt)
        {
          pt->stiffness(v);
          // Without this, moving K would silently reset damping to
          // 2*sqrt(K) and drop whatever posture_damping/the Damping slider
          // below had set -- see applyPostureDampingOverride()'s comment.
          applyPostureDampingOverride(pt);
        }
        mc_rtc::log::warning("[NewRLQPController] posture stiffness K = {} (GUI override)", v);
      }),
    // Sentinel -1 (postureDampingOverride_) shows as whatever stiffness()
    // last derived automatically (2*sqrt(K)); any value entered here is
    // remembered and reapplied every time K changes, from any source.
    mc_rtc::gui::NumberInput("Damping",
      [this]() {
        auto pt = getPostureTask(robot().name());
        return pt ? pt->damping() : 0.0;
      },
      [this](double v) {
        postureDampingOverride_ = v;
        auto pt = getPostureTask(robot().name());
        if(pt) pt->damping(v);
      })
  );

  gui()->addElement({"ControlMode"},
    mc_rtc::gui::Button("Toggle QP Control",       [this]() { useQP_ = !useQP_; }),
    mc_rtc::gui::Button("Toggle posture pass-through", [this]() {
      posturePassthrough_ = !posturePassthrough_;
      applyPostureMode();
      mc_rtc::log::warning("[NewRLQPController] posture {}",
                           posturePassthrough_ ? "PASS-THROUGH" : "2nd-order task");
    }),
    mc_rtc::gui::Button("Toggle posture feedforward", [this]() {
      postureFeedforward_ = !postureFeedforward_;
      ffInit_ = false;
      applyPostureMode();
      mc_rtc::log::warning("[NewRLQPController] posture feedforward {}",
                           postureFeedforward_ ? "ON" : "OFF");
    }),
    mc_rtc::gui::Label("Posture mode", [this]() {
      return posturePassthrough_ ? "pass-through (refAccel)"
             : postureFeedforward_ ? "2nd-order task + feedforward"
                                   : "2nd-order task"; }),
    mc_rtc::gui::Label("QP Control",               [this]() { return useQP_ ? "Enforced" : "Bypassed"; }),
    // Experimental: see qpZeroVelOut_'s doc comment in the header. Turning it
    // off restores the true velocity immediately rather than waiting for the
    // next tick's (now-skipped) restoreQPVelocity() call, so the QP's state
    // never sits on a stale zero longer than the tick that is already in flight.
    mc_rtc::gui::Button("Toggle QP zero-vel-out", [this]() {
      qpZeroVelOut_ = !qpZeroVelOut_;
      if(!qpZeroVelOut_) { restoreQPVelocity(); }
      mc_rtc::log::warning("[NewRLQPController] QP velocity output to mc_mujoco: {}",
                           qpZeroVelOut_ ? "ZEROED (position only)" : "restored (position + velocity)");
    }),
    mc_rtc::gui::Label("QP vel-out", [this]() { return qpZeroVelOut_ ? "zeroed" : "normal"; }),
    // Turning it off zeroes refVel right away: otherwise the last qdTarget_
    // written would stay latched in the task for as long as the policy is
    // armed. Left alone under feedforward, whose own refVel write owns it.
    mc_rtc::gui::Button("Toggle posture refVel", [this]() {
      postureRefVel_ = !postureRefVel_;
      if(!postureRefVel_ && !postureFeedforward_)
      {
        auto pt = getPostureTask(robot().name());
        if(pt) { pt->refVel(Eigen::VectorXd::Zero(robot().mb().nrDof() - postureDofOffset())); }
      }
      mc_rtc::log::warning("[NewRLQPController] posture refVel (qdTarget_ -> QP): {}",
                           postureRefVel_ ? "ON" : "OFF");
    }),
    mc_rtc::gui::Label("Posture refVel", [this]() { return postureRefVel_ ? "qdTarget_" : "off (zero)"; }),
    mc_rtc::gui::Button("Toggle print limits",     [this]() { printLimits_ = !printLimits_; }),
    mc_rtc::gui::Label("Print joint limits",       [this]() { return printLimits_ ? "Enabled" : "Disabled"; })
  );

  gui()->addElement({"NewRLQPController", "Velocity Command"},
    mc_rtc::gui::Checkbox("Use Joystick", [this]() { return useJoystick_; }, [this]() { useJoystick_ = !useJoystick_; }),
    mc_rtc::gui::NumberSlider("vx  (m/s)",   [this]() { return currentVelCmd_.x(); }, [this](double v) { currentVelCmd_.x() = v; }, -1.0, 1.0),
    mc_rtc::gui::NumberSlider("vy  (m/s)",   [this]() { return currentVelCmd_.y(); }, [this](double v) { currentVelCmd_.y() = v; }, -0.5, 0.5),
    mc_rtc::gui::NumberSlider("yaw (rad/s)", [this]() { return currentVelCmd_.z(); }, [this](double v) { currentVelCmd_.z() = v; }, -1.0, 1.0),
    mc_rtc::gui::Button("Stop", [this]() { currentVelCmd_.setZero(); }),
    mc_rtc::gui::NumberInput("Max Vx (m/s)",    [this]() { return maxVelX_; },     [this](double v) { maxVelX_     = v; }),
    mc_rtc::gui::NumberInput("Max Vy (m/s)",    [this]() { return maxVelY_; },     [this](double v) { maxVelY_     = v; }),
    mc_rtc::gui::NumberInput("Max Yaw (rad/s)", [this]() { return maxYawCmd_; },   [this](double v) { maxYawCmd_   = v; }),
    mc_rtc::gui::NumberInput("Ramp (m/s²)",     [this]() { return velRampRate_; }, [this](double v) { velRampRate_ = v; })
  );
}

void NewRLQPController::configRL()
{
  mc_rtc::log::info("[NewRLQPController] Loading RL policy [{}]: {}", currentPolicyIndex, policyPaths_[currentPolicyIndex]);
  try
  {
    rlPolicy = std::make_unique<RLPolicyInterface>(policyPaths_[currentPolicyIndex]);
    mc_rtc::log::success("[NewRLQPController] RL policy loaded (obs={} act={})",
                         rlPolicy->getObservationSize(), rlPolicy->getActionSize());
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::error_and_throw("[NewRLQPController] Failed to load RL policy: {}", e.what());
  }

  policyStepSize = config_("policies")[currentPolicyIndex]("policy_step_size", 0.01);
  const double physicsStepSize = config_("policies")[currentPolicyIndex]("physics_step_size", 0.001);
  if(physicsStepSize - timeStep > 1e-6)
    mc_rtc::log::warning("[NewRLQPController] physics_step_size ({:.3f}s) > controller timeStep ({:.3f}s)",
                         physicsStepSize, timeStep);

  refJointOrderRLAction = config_("policies")[currentPolicyIndex]("ref_joint_order", std::vector<std::string>{});
  if(refJointOrderRLAction.size() != size_t(rlPolicy->getActionSize()))
    mc_rtc::log::error_and_throw("[NewRLQPController] ref_joint_order size ({}) != policy action size ({})",
                                 refJointOrderRLAction.size(), rlPolicy->getActionSize());

  actionToDofMap.assign(refJointOrderRLAction.size(), -1);
  for(size_t j = 0; j < refJointOrderRLAction.size(); ++j)
    for(int i = 0; i < nbActuatedJoints; ++i)
      if(jointNames[i] == refJointOrderRLAction[j]) { actionToDofMap[j] = i; break; }

  auto q0_map_cfg = config_("policies")[currentPolicyIndex]("q0");
  std::vector<std::string> keys = q0_map_cfg.keys();
  if(keys.size() != static_cast<size_t>(nbActuatedJoints))
    mc_rtc::log::error_and_throw("[NewRLQPController] q0 size ({}) != robot dof ({})",
                                 keys.size(), nbActuatedJoints);

  mcRtcToRLFrameworkJointMap.assign(nbActuatedJoints, -1);
  for(int j = 0; j < static_cast<int>(keys.size()); ++j)
    for(int i = 0; i < nbActuatedJoints; ++i)
      if(jointNames[i] == keys[j]) { mcRtcToRLFrameworkJointMap[i] = j; break; }

  for(int i = 0; i < nbActuatedJoints; ++i)
    if(mcRtcToRLFrameworkJointMap[i] == -1)
      mc_rtc::log::error_and_throw("[NewRLQPController] Joint '{}' not mapped!", jointNames[i]);
}

void NewRLQPController::computeLimits()
{
  constexpr double eps = 1e-5;
  auto & rr = realRobot(robots()[0].name());

  // jointNames, not refJointOrder(): the latter names joints the robot does
  // not carry at all (L_HAND on MainRobot: RHPS1), and jointIndexByName throws
  // std::out_of_range on those before any bounds check can run. These are also
  // the only joints this controller drives, so they are the only ones whose
  // limits are worth reporting.
  for(const auto & joint : jointNames)
  {
    int i = robot().jointIndexByName(joint);
    // Some DOFs (e.g. connector joints whose child link is in the robot
    // module's filtered_links) keep a real index in the model but carry no
    // parsed position/velocity/torque bounds -- skip rather than dereference
    // an empty bound vector.
    if(!rr.hasJoint(joint) || rr.ql()[i].empty() || rr.qu()[i].empty() || rr.vl()[i].empty()
       || rr.vu()[i].empty() || rr.tl()[i].empty() || rr.tu()[i].empty())
      continue;
    const double ds = dsPercent_ * (rr.qu()[i][0] - rr.ql()[i][0]);

    if(rr.q()[i][0]  > rr.qu()[i][0] - ds + eps)
      mc_rtc::log::warning("[limits] {} pos upper: {:.3f} > {:.3f}", joint, rr.q()[i][0],  rr.qu()[i][0] - ds);
    if(rr.q()[i][0]  < rr.ql()[i][0] + ds - eps)
      mc_rtc::log::warning("[limits] {} pos lower: {:.3f} < {:.3f}", joint, rr.q()[i][0],  rr.ql()[i][0] + ds);
    if(rr.alpha()[i][0] > velPercent_ * rr.vu()[i][0] + eps)
      mc_rtc::log::warning("[limits] {} vel upper: {:.3f} > {:.3f}", joint, rr.alpha()[i][0], velPercent_ * rr.vu()[i][0]);
    if(rr.alpha()[i][0] < velPercent_ * rr.vl()[i][0] - eps)
      mc_rtc::log::warning("[limits] {} vel lower: {:.3f} < {:.3f}", joint, rr.alpha()[i][0], velPercent_ * rr.vl()[i][0]);
    if(rr.jointTorque()[i][0] > rr.tu()[i][0] + eps)
      mc_rtc::log::warning("[limits] {} tau upper: {:.1f} > {:.1f}", joint, rr.jointTorque()[i][0], rr.tu()[i][0]);
    if(rr.jointTorque()[i][0] < rr.tl()[i][0] - eps)
      mc_rtc::log::warning("[limits] {} tau lower: {:.1f} < {:.1f}", joint, rr.jointTorque()[i][0], rr.tl()[i][0]);
  }
}
