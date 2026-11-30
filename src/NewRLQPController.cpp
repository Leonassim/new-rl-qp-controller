#include <fstream>
#include <sstream>
#include "NewRLQPController.h"

#include <algorithm>
#include <cmath>
#include <map>

#include <mc_rbdyn/CompoundJointConstraintDescription.h>
#include <mc_rtc/io_utils.h>

#include "CylinderLimitsConstraint.h"
#include "KinematicsCompat.h"

#include <RBDyn/MultiBodyConfig.h>
#include <mc_joystick_plugin/joystick_inputs.h>

namespace
{
// MainRobot RHPS1_leap_leap is required on rhps1c (hrpsys sends 74 encoders, mc_rtc rejects a mismatch) but the
// hands are off and the policy holds the fingers. MCController adds the module's pairs before this constructor runs,
// so it gets a copy without the finger pairs; one of them (L_FINGERTIP_2/3_LINK, iDist = sDist = 0.005) even makes
// the TVM damper throw. Pairs with iDist <= sDist are dropped for the same reason.
bool isFingerLink(const std::string & b)
{
  for(const char * k : {"_MCP_", "_PIP_", "_DIP_", "_FINGERTIP_", "_THUMB_"})
  {
    if(b.find(k) != std::string::npos) { return true; }
  }
  return false;
}

mc_rbdyn::RobotModulePtr withValidSelfCollisions(mc_rbdyn::RobotModulePtr rm)
{
  const auto bad = [](const mc_rbdyn::Collision & c)
  { return !(c.iDist > c.sDist) || isFingerLink(c.body1) || isFingerLink(c.body2); };
  if(std::none_of(rm->minimalSelfCollisions().begin(), rm->minimalSelfCollisions().end(), bad)
     && std::none_of(rm->commonSelfCollisions().begin(), rm->commonSelfCollisions().end(), bad))
  {
    return rm;
  }
  auto copy = std::make_shared<mc_rbdyn::RobotModule>(*rm);
  for(auto * v : {&copy->_minimalSelfCollisions, &copy->_commonSelfCollisions})
  {
    for(const auto & c : *v)
    {
      if(!(c.iDist > c.sDist)) { mc_rtc::log::warning("[NewRLQPController] self-collision {}/{} dropped: iDist {} <= sDist {}", c.body1, c.body2, c.iDist, c.sDist); }
    }
    const auto n = v->size();
    v->erase(std::remove_if(v->begin(), v->end(), bad), v->end());
    mc_rtc::log::info("[NewRLQPController] self-collisions: {} of {} module pairs kept (finger pairs dropped)", v->size(), n);
  }
  return copy;
}
} // namespace

NewRLQPController::NewRLQPController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(withValidSelfCollisions(rm), dt, config, Backend::TVM)
{
  config_ = config;
  currentPolicyIndex = size_t(config_("default_policy_index", 0));
  // Banc autonome : l'index passe aussi par l'environnement. Une section
  // NewRLQPController d'un recouvrement mc_rtc ne fusionne pas avec la
  // configuration du controleur (2026-09-15) -- default_policy_index y restait
  // a 0 et le banc mesurait la policy 0 en croyant mesurer la mienne.
  if(const char * pi = std::getenv("RLQP_BENCH_POLICY_INDEX"))
  {
    currentPolicyIndex = size_t(std::max(0, std::atoi(pi)));
    mc_rtc::log::warning("[NewRLQPController] BANC : index de policy force a {}",
                         currentPolicyIndex);
  }

  if(const int port = config_("joystick_udp_port", 0); port > 0 && joyUdp_.open(port))
  {
    joyUdpTimeout_ = config_("joystick_udp_timeout", 0.5);
    mc_rtc::log::info("[NewRLQPController] gamepad over UDP on port {} (stop after {} s without packets)", port,
                      joyUdpTimeout_);
  }

  // Full module minimalSelfCollisions kept: the RL policy is trained to stay
  // out of the dampers' braking zones (proximity penalties in mjlab-rhps1),
  // so the QP acts as a pure safety net. One module value is corrected: the
  // thigh pair's iDist (0.06) exceeds the thighs' *standing* sch distance
  // (0.028), so its damper braked permanently and killed lateral stepping.
  // 0.025 turns it back into a protection (sDist stays 0.01). Edited in the
  // stored `cols` because setCollisionsDampers re-creates every pair from it.
  for(auto & col : selfCollisionConstraint->cols)
  {
    const bool thighPair = (col.body1 == "L_CROTCH_P_LINK" && col.body2 == "R_CROTCH_P_LINK")
                           || (col.body1 == "R_CROTCH_P_LINK" && col.body2 == "L_CROTCH_P_LINK");
    if(thighPair)
    {
      col.iDist = 0.025;
      mc_rtc::log::info("[NewRLQPController] Thigh self-collision iDist corrected to {} (sDist {})", col.iDist,
                        col.sDist);
    }
  }
  selfCollisionConstraint->setCollisionsDampers(solver(), {zeta_selfCollision_, lambda_selfCollision_});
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
  kinematicsConstraint = mc_rtc::unique_ptr<mc_solver::KinematicsConstraint>(
    rlqp_compat::makeCbfKinematics<mc_solver::KinematicsConstraint>(robots(), solver().dt(),
      {diPercent_, dsPercent_, 0.0, zeta_jointLimit_, lambda_jointLimit_}, velPercent_, 0));
  solver().addConstraintSet(kinematicsConstraint);
  if(!rlqp_compat::kVelocityRateBuiltIn && zeta_jointLimit_ >= 1.0)
  {
    cbfVelLimits_ = std::make_shared<rlqp_compat::CbfVelocityLimits>(robot(), velPercent_, lambda_jointLimit_);
    solver().addConstraintSet(*cbfVelLimits_);
  }
  mc_rtc::log::info("[NewRLQPController] joint limits: CBF m {} lambda {}, velocity limits Proportional({}) ({})",
                    zeta_jointLimit_, lambda_jointLimit_,
                    zeta_jointLimit_ >= 1.0 ? lambda_jointLimit_ : 1.0 / solver().dt(),
                    rlqp_compat::kVelocityRateBuiltIn ? "mc_rtc built-in" : "added by the controller");
  initCylinderLimits();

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
  visionTime_ += timeStep;
  if(visionLink_)
  {
    publishVisionPose();
    visionLink_->setCamera(int(currentPolicyIndex) == visionSlot_ || visionRecord_);
  }

  // BANC AUTONOME (simulation seulement). Sans ces deux cles, rien ne change :
  // benchAutoArm_ vaut 0 et benchVelocity_ est nul par defaut. Elles ne sont
  // lues que depuis un recouvrement de configuration dedie au banc, et le garde
  // ci-dessous les rend inoperantes hors de RHPS1_MuJoCo -- le module du robot
  // reel s'appelle RHPS1, donc l'armement automatique ne peut pas s'y declencher
  // meme si quelqu'un laissait ces cles dans un fichier.
  if(benchAutoArm_ > 0.0 && benchInSimulation_)
  {
    benchElapsed_ += timeStep;
    // RLQP_BENCH_GUI_VISION=t: the operator's path, vision checkbox at t s then ARM through tryArm() once a second.
    if(benchGuiVision_ > 0.0 && benchElapsed_ >= benchGuiVision_)
    {
      benchGuiVision_ = -1.0;
      visionToggle();
    }
    if(benchGuiVision_ < 0.0)
    {
      if(!policyArmed_ && benchElapsed_ >= benchAutoArm_ && benchElapsed_ - benchArmTry_ >= 1.0)
      {
        benchArmTry_ = benchElapsed_;
        tryArm();
      }
    }
    else if(benchGuiVision_ == 0.0 && !policyArmed_ && benchElapsed_ >= benchAutoArm_)
    {
      policyArmed_ = true;
      mc_rtc::log::warning("[NewRLQPController] BANC : armement automatique a {:.1f} s "
                           "(simulation, RHPS1_MuJoCo)", benchElapsed_);
    }
  }

  updateVelocityCommand();
  if(benchAutoArm_ > 0.0 && benchInSimulation_)
  {
    // RLQP_BENCH_VEL_START_S: zero until that long after arming, the operator's
    // joystick push while the robot stands.
    currentVelCmd_ = benchElapsed_ >= benchAutoArm_ + benchVelStart_ ? benchVelocity_
                                                                     : Eigen::Vector3d::Zero();
    // RLQP_BENCH_VEL_SEQ "dur vx vy wz; dur vx vy wz; ...": piecewise command from the same start, zero after.
    if(!benchVelSeq_.empty())
    {
      double tseq = benchElapsed_ - benchAutoArm_ - benchVelStart_;
      currentVelCmd_.setZero();
      for(const auto & [dur, v] : benchVelSeq_)
      {
        if(tseq < 0.0) break;
        if(tseq < dur)
        {
          currentVelCmd_ = v;
          break;
        }
        tseq -= dur;
      }
    }
    // RLQP_BENCH_STOP_X "x1 x2 ...": zero for RLQP_BENCH_STOP_S once the pelvis passes each x, as the vision gate.
    const double px = realRobot().posW().translation().x();
    if(benchStopNext_ < benchStopX_.size() && px >= benchStopX_[benchStopNext_])
    {
      benchStopUntil_ = benchElapsed_ + benchStopS_;
      mc_rtc::log::warning("[NewRLQPController] BANC : arret {:.1f} s a x = {:.2f}", benchStopS_, px);
      ++benchStopNext_;
    }
    if(benchElapsed_ < benchStopUntil_) currentVelCmd_.setZero();
    // RLQP_BENCH_VEL_DUR_S: back to zero that long after the command started, the stick released mid-walk.
    if(benchVelDur_ > 0.0 && benchElapsed_ >= benchAutoArm_ + benchVelStart_ + benchVelDur_) currentVelCmd_.setZero();
  }
  // Vision gate, last stage whatever the command's source (stick, UDP pad, GUI, bench): scaled to zero over
  // vision_gate_ramp while a doubtful map lasts, back up after.
  if(visionGate_ && obsFormat_ == 12)
  {
    const double step = timeStep / std::max(visionGateRamp_, timeStep);
    visionGateScale_ = visionGateActive_ ? std::max(0.0, visionGateScale_ - step) : std::min(1.0, visionGateScale_ + step);
    currentVelCmd_ *= visionGateScale_;
  }
  if(printLimits_) computeLimits();
  if(logImpactVel_) updateImpactVelocity();

  // Runaway guard. The feedforward/servo instability grows ~1.38 per tick and
  // saturates in under 400 ms, so no operator can catch it; disarm on the
  // measured velocity, which is the quantity that actually breaks the hardware.
  // runaway_disarm_ratio: per joint, a fraction of the URDF velocity limit (Leo 2026-11-30).
  if(policyArmed_ && (runawayDisarmVel_ > 0.0 || runawayDisarmRatio_ > 0.0))
  {
    const auto & rr = realRobot(robots()[0].name());
    double vmax = 0.0;
    for(int i = 0; i < nbActuatedJoints && policyArmed_; ++i)
    {
      const int k = rr.jointIndexByName(jointNames[i]);
      if(rr.mbc().alpha[k].empty()) { continue; }
      const double v = std::abs(rr.mbc().alpha[k][0]);
      vmax = std::max(vmax, v);
      if(runawayDisarmRatio_ > 0.0 && !rr.vu()[k].empty())
      {
        const double lim = runawayDisarmRatio_ * rr.vu()[k][0];
        if(std::isfinite(lim) && lim > 0.0 && v > lim)
        {
          policyArmed_ = false;
          mc_rtc::log::error("[NewRLQPController] RUNAWAY: {} |alpha| {:.2f} > {:.2f} rad/s ({:.0f} % of its URDF limit), "
                             "policy DISARMED", jointNames[i], v, lim, 100.0 * runawayDisarmRatio_);
        }
      }
    }
    if(policyArmed_ && runawayDisarmVel_ > 0.0 && vmax > runawayDisarmVel_)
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
    // Bench only: the real actuators lag the target 30-35 ms more than
    // mc_mujoco's; RLQP_BENCH_DELAY_MS replays that latency in simulation.
    Eigen::VectorXd q_send = q_rl;
    if(benchDelaySteps_ > 0)
    {
      benchDelayBuf_.push_back(q_rl);
      while(static_cast<int>(benchDelayBuf_.size()) > benchDelaySteps_ + 1) { benchDelayBuf_.pop_front(); }
      q_send = benchDelayBuf_.front();
      benchQSend_ = q_send;  // the Initial state writes the posture after this
    }
    std::map<std::string, std::vector<double>> q_target;
    for(int i = 0; i < nbActuatedJoints; ++i)
      q_target[jointNames[i]] = {q_send(i)};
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

  bool ret = mc_control::fsm::Controller::run(mc_solver::FeedbackType::OpenLoop);
  // After the state updated q_rl: the bypass sends it now, the QP posture target takes it next tick.
  projectCylinderLimits();
  applyHeldJoints();
  rampHeadDisarmed();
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
  commandAsSign_ = config_("policies")[currentPolicyIndex]("command_as_sign", false);
  commandSignDeadZone_ =
    config_("policies")[currentPolicyIndex]("command_sign_deadzone", 0.1);
  commandFilterTau_ = config_("policies")[currentPolicyIndex]("command_filter_tau", 0.0);
  if(commandFilterTau_ > 0.0)
  {
    mc_rtc::log::info("[NewRLQPController] commande filtree, tau {} s", commandFilterTau_);
  }
  actionFilterHz_ = actionFilterHzOverride_ >= 0.0
                      ? actionFilterHzOverride_
                      : static_cast<double>(config_("policies")[currentPolicyIndex]("action_filter_hz", 0.0));
  qFiltInit_ = false;
  if(actionFilterHz_ > 0.0)
  {
    mc_rtc::log::info("[NewRLQPController] cible filtree passe-bas, {} Hz", actionFilterHz_);
  }
  if(commandAsSign_)
  {
    mc_rtc::log::info("[NewRLQPController] commande envoyee au reseau en SIGNE "
                      "(zone morte {})", commandSignDeadZone_);
  }
  // Defaut = velocityAction_ : actif pour les politiques dont qdTarget_ est
  // reellement la sortie du reseau, inactif pour les autres. Voir la
  // declaration de postureRefVel_.
  postureRefVel_ = velocityAction_;
  config_("policies")[currentPolicyIndex]("posture_ref_vel", postureRefVel_);
  obsFormat_      = size_t(int(config_("policies")[currentPolicyIndex]("obs_format", int(currentPolicyIndex))));
  stairsGeom_ = false;
  stairsTruePose_ = false;
  // Bench control for obs_format 12: RLQP_BENCH_VISION_EXACT=true|est feeds the analytic scan (true or estimated
  // pose) instead of the map; the vision link keeps running for the logs.
  const char * visExact = obsFormat_ == 12 ? std::getenv("RLQP_BENCH_VISION_EXACT") : nullptr;
  visionExact_ = false;
  if(obsFormat_ == 11 || visExact)
  {
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    const bool sim = prog.find("mc_mujoco") != std::string::npos;
    const char * g = std::getenv("RLQP_STAIRS");
    if(sim && g)
    {
      std::istringstream is(g);
      is >> stairsCx_ >> stairsCy_ >> stairsYaw_ >> stairsH_ >> stairsTread_ >> stairsSteps_ >> stairsPlatform_;
      stairsGeom_ = !is.fail();
    }
    stairsTruePose_ = sim && robot().hasBodySensor("FloatingBase") && !(visExact && std::string(visExact) == "est");
    visionExact_ = visExact && stairsGeom_;
    if(stairsGeom_)
    {
      mc_rtc::log::warning("[NewRLQPController] obs_format 11: escalier centre ({:.2f}, {:.2f}) lacet {:.2f} rad, "
                           "{} marches de {:.3f} m, giron {:.2f} m, palier {:.2f} m ; pose {}",
                           stairsCx_, stairsCy_, stairsYaw_, stairsSteps_, stairsH_, stairsTread_,
                           stairsPlatform_, stairsTruePose_ ? "vraie (FloatingBase)" : "ESTIMEE");
    }
    else
    {
      mc_rtc::log::warning("[NewRLQPController] obs_format 11 sans RLQP_STAIRS (ou hors simulation) : "
                           "le scan voit un sol plat");
    }
  }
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
  // Only the policy's joints (its kp keys): MainRobot RHPS1_leap_leap, needed on rhps1c because hrpsys always sends
  // 74 encoders and mc_rtc 2.14 rejects a count mismatch, adds 32 finger joints the posture task simply holds.
  const std::map<std::string, double> policyKp = config_("policies")[currentPolicyIndex]("kp");
  jointNames.erase(std::remove_if(jointNames.begin(), jointNames.end(),
                                  [this, &policyKp](const std::string & j) {
                                    return !robot().hasJoint(j)
                                           || robot().mb().joint(robot().jointIndexByName(j)).dof() != 1
                                           || !policyKp.count(j);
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

  // Opt-in: absent, the arming sequence is exactly the legacy one.
  armPosture_.resize(0);
  const auto & polCfg = config_("policies")[currentPolicyIndex];
  heldJoints_.clear();
  heldRate_ = polCfg("held_joint_rate", 0.5);
  if(polCfg.has("held_joints"))
  {
    std::map<std::string, double> hm = polCfg("held_joints");
    for(const auto & [name, v] : hm)
    {
      auto it = std::find(jointNames.begin(), jointNames.end(), name);
      if(it == jointNames.end())
      {
        mc_rtc::log::error_and_throw("[NewRLQPController] held_joints: {} is not an actuated joint", name);
      }
      heldJoints_.push_back({static_cast<int>(std::distance(jointNames.begin(), it)), v, 0.0, false});
      mc_rtc::log::warning("[NewRLQPController] held_joints: {} held at {:.4f} rad ({:.2f} rad/s from arming)",
                           name, v, heldRate_);
    }
  }
  {
    auto it = std::find(jointNames.begin(), jointNames.end(), "HEAD_P");
    headIdx_ = it == jointNames.end() ? -1 : static_cast<int>(std::distance(jointNames.begin(), it));
    headRate_ = config_("head_rate", 0.1);
    visionSlot_ = -1;
    for(size_t i = 0; i < config_("policies").size(); ++i)
    {
      const auto & pc = config_("policies")[i];
      if(pc.has("obs_format") && int(pc("obs_format")) == 12)
      {
        visionSlot_ = static_cast<int>(i);
        break;
      }
    }
  }
  if(obsFormat_ == 12)
  {
    visionMaxAge_ = polCfg("vision_max_age", 0.5);
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    visionSim_ = prog.find("mc_mujoco") != std::string::npos && robot().hasBodySensor("FloatingBase");
    visionTruePose_ = visionSim_ && std::getenv("RLQP_BENCH_VISION_TRUEPOSE");  // bench: isolate the estimator
    visionLegZ_ = polCfg("vision_leg_z", true) && !std::getenv("RLQP_BENCH_VISION_WAIKO_Z");
    visionAnchor_ = -1;
    visionDz_ = 0.0;
    if(visionTruePose_) { mc_rtc::log::warning("[NewRLQPController] obs_format 12: BANC, pose vraie pour la vision"); }
    if(!visionLink_ || !visionLink_->ok()) { visionLink_ = std::make_unique<vision_link::Link>(); }
    visionGate_ = polCfg("vision_gate", true);
    visionGateAge_ = polCfg("vision_gate_age", 0.7);
    visionGateHFrac_ = polCfg("vision_gate_hfrac", 0.08);
    visionGateValid_ = polCfg("vision_gate_valid", 0.1);
    visionGateHold_ = polCfg("vision_gate_hold", 1.0);
    visionGateRamp_ = polCfg("vision_gate_ramp", 0.5);
    visionGateUntil_ = -1.0;
    visionGateActive_ = false;
    visionGateScale_ = 1.0;
    mc_rtc::log::warning("[NewRLQPController] obs_format 12: onboard height map, pose -> {}, map <- {} ({}); {}",
                         vision_link::POSE_SHM, vision_link::MAP_SHM,
                         visionLink_->ok() ? "pose published" : "SHM FAILED",
                         visionGate_ ? fmt::format("gate ON: command paused when no frame for {:.2f} s, > {:.0f} % "
                                                   "of points 0.6 m high or < {:.0f} % of rays back, {:.1f} s hold; "
                                                   "the last map is kept",
                                                   visionGateAge_, 100.0 * visionGateHFrac_,
                                                   100.0 * visionGateValid_, visionGateHold_)
                                     : fmt::format("gate OFF: maps older than {:.2f} s read as flat ground",
                                                   visionMaxAge_));
  }
  if(polCfg.has("arm_posture"))
  {
    std::map<std::string, double> armMap = polCfg("arm_posture");
    armPosture_ = q_zero;
    for(int i = 0; i < nbActuatedJoints; ++i) { updateIfExists(armPosture_[i], armMap, jointNames[i]); }
    armRampSpeed_  = polCfg("arm_ramp_speed", 0.1);
    armSettleTime_ = polCfg("arm_settle_time", 0.5);
    mc_rtc::log::info("[NewRLQPController] arming: min-jerk ramp to arm_posture ({:.2f} rad/s mean), "
                      "{:.2f} s settle, first inference seeded", armRampSpeed_, armSettleTime_);
  }
  // arm_blend_time: the first policy targets are blended in from the held posture,
  // so a vivid first move cannot trip the runaway guard at arming.
  armBlendTime_ = polCfg("arm_blend_time", 0.0);
  if(const char * bl = std::getenv("RLQP_BENCH_ARM_BLEND_S")) { armBlendTime_ = std::atof(bl); }
  if(armBlendTime_ > 0.0)
  {
    mc_rtc::log::info("[NewRLQPController] arming: {:.2f} s soft start", armBlendTime_);
  }

  kp_ = pdGainsRatio_ * kpBase_;
  kd_ = sqrt(pdGainsRatio_) * kdBase_;

  // Torque-feasibility projection. Off unless the policy block asks for it, so
  // indices that trained without it are untouched.
  torqueFeasibilityRatio_ = config_("policies")[currentPolicyIndex]("torque_feasibility_ratio", -1.0);
  velTargetFilterAlpha_   = config_("policies")[currentPolicyIndex]("vel_target_filter_alpha", 0.0);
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
  runawayDisarmRatio_ = config_("policies")[currentPolicyIndex]("runaway_disarm_ratio", 0.0);
  if(runawayDisarmRatio_ > 0.0)
  {
    const auto & rb = robots()[0];
    std::string lims;
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      const int k = rb.jointIndexByName(jointNames[i]);
      if(!rb.vu()[k].empty()) { lims += fmt::format(" {} {:.1f}", jointNames[i], runawayDisarmRatio_ * rb.vu()[k][0]); }
    }
    mc_rtc::log::info("[NewRLQPController] runaway guard per joint (rad/s):{}", lims);
  }
  // Banc autonome : cles de PREMIER niveau, pas dans le bloc de la politique --
  // le banc pilote le controleur, pas une politique particuliere.
  // Banc autonome : par VARIABLES D'ENVIRONNEMENT, pas par la configuration.
  // La section NewRLQPController d'un recouvrement mc_rtc ne fusionne pas avec
  // la configuration propre du controleur (constate le 2026-09-15 : la cle
  // arrivait toujours a 0). Une variable d'environnement ne peut pas se perdre
  // dans une fusion, et elle est absente sur le robot par construction.
  benchAutoArm_ = 0.0;
  benchElapsed_ = 0.0;
  benchVelocity_.setZero();
  if(const char * a = std::getenv("RLQP_BENCH_AUTO_ARM"))
  {
    // Le nom du MODULE ne distingue pas la simulation du materiel : il vaut
    // 'rhps1' des deux cotes (mesure le 2026-09-15). On regarde donc le
    // PROGRAMME qui tourne. Le robot reel passe par mc_openrtm/choreonoid,
    // jamais par mc_mujoco -- l'armement automatique y est donc impossible,
    // quelles que soient les variables d'environnement presentes.
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    benchInSimulation_ = prog.find("mc_mujoco") != std::string::npos;
    benchAutoArm_ = std::atof(a);
    const char * g = std::getenv("RLQP_BENCH_GUI_VISION");
    if(g && benchGuiVision_ == 0.0) { benchGuiVision_ = std::atof(g); }  // once: switchPolicy re-runs this
    benchVelStart_ = 0.0;
    if(const char * s = std::getenv("RLQP_BENCH_VEL_START_S")) { benchVelStart_ = std::atof(s); }
    if(const char * s = std::getenv("RLQP_BENCH_STOP_X"))
    {
      std::istringstream in(s);
      for(double x; in >> x;) benchStopX_.push_back(x);
    }
    if(const char * s = std::getenv("RLQP_BENCH_STOP_S")) { benchStopS_ = std::atof(s); }
    if(const char * s = std::getenv("RLQP_BENCH_VEL_DUR_S")) { benchVelDur_ = std::atof(s); }
    benchVelSeq_.clear();
    if(const char * s = std::getenv("RLQP_BENCH_VEL_SEQ"))
    {
      std::istringstream all(s);
      for(std::string seg; std::getline(all, seg, ';');)
      {
        std::istringstream in(seg);
        double d;
        Eigen::Vector3d v;
        if(in >> d >> v.x() >> v.y() >> v.z()) benchVelSeq_.emplace_back(d, v);
      }
      mc_rtc::log::warning("[NewRLQPController] BANC : sequence de {} commandes", benchVelSeq_.size());
    }
    if(const char * v = std::getenv("RLQP_BENCH_VELOCITY"))
    {
      std::istringstream is(v);
      is >> benchVelocity_.x() >> benchVelocity_.y() >> benchVelocity_.z();
    }
    mc_rtc::log::warning("[NewRLQPController] BANC demande : programme='{}' simulation={} "
                         "arm={:.1f}s vel=[{:.3f} {:.3f} {:.3f}]",
                         prog, benchInSimulation_, benchAutoArm_,
                         benchVelocity_.x(), benchVelocity_.y(), benchVelocity_.z());
  }
  benchDelaySteps_ = 0;
  benchDelayBuf_.clear();
  if(const char * dl = std::getenv("RLQP_BENCH_DELAY_MS"))
  {
    // Same guard as the auto-arm: only when the host program is mc_mujoco.
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    if(prog.find("mc_mujoco") != std::string::npos)
    {
      benchDelaySteps_ = static_cast<int>(std::lround(std::atof(dl) / 1000.0 / timeStep));
      mc_rtc::log::warning("[NewRLQPController] BANC : cible retardee de {} ms ({} pas), simulation",
                           dl, benchDelaySteps_);
    }
  }
  // RLQP_BENCH_CMD_TAU: bench a filtered-command policy in any slot without
  // editing the installed yaml. mc_mujoco only, like the two above.
  if(const char * ct = std::getenv("RLQP_BENCH_CMD_TAU"))
  {
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    if(prog.find("mc_mujoco") != std::string::npos)
    {
      commandFilterTau_ = std::atof(ct);
      mc_rtc::log::warning("[NewRLQPController] BANC : commande filtree, tau {} s (simulation)",
                           commandFilterTau_);
    }
  }
  // RLQP_BENCH_ACTION_FILTER_HZ: the GUI's target low-pass override, set from the bench.
  if(const char * af = std::getenv("RLQP_BENCH_ACTION_FILTER_HZ"))
  {
    std::ifstream comm("/proc/self/comm");
    std::string prog;
    std::getline(comm, prog);
    if(prog.find("mc_mujoco") != std::string::npos)
    {
      actionFilterHzOverride_ = std::atof(af);
      actionFilterHz_ = actionFilterHzOverride_;
      qFiltInit_ = false;
      mc_rtc::log::warning("[NewRLQPController] BANC : cible filtree passe-bas {} Hz (simulation)",
                           actionFilterHz_);
    }
  }

  // Experimental: see restoreQPVelocity()/zeroAlphaOut() and run(). Off by
  // default -- untested on hardware, simulation-only ablation for now.
  qpZeroVelOut_  = config_("policies")[currentPolicyIndex]("qp_zero_vel_out", false);
  alphaOutShadow_ = Eigen::VectorXd::Zero(nbActuatedJoints);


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
  // Bench: candidate checkpoint in the forced slot's block.
  const char * benchPath = std::getenv("RLQP_BENCH_POLICY_PATH");
  if(benchPath && std::getenv("RLQP_BENCH_POLICY_INDEX") && currentPolicyIndex < policyPaths_.size())
  {
    policyPaths_[currentPolicyIndex] = benchPath;
    mc_rtc::log::warning("[NewRLQPController] BANC : policy {} chargee depuis {}", currentPolicyIndex, benchPath);
  }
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
    velCmd_[i]   = obsVelCmd();
    gaitPhase_[i].setZero();
  }
  cmdFilt_ = obsVelCmd();  // training resets the filter to the raw command
  qFiltInit_ = false;
  footLoadInit_ = false;
  footWrenchInit_ = false;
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
    projGravDeep_[i] = pg;
    jointPosDeep_[i] = jp;
    jointVelDeep_[i] = jv;
    jointActDeep_[i] = ja;
    velCmdDeep_[i]   = obsVelCmd();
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
  startHeadRamp();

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
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int dof = mb.jointPosInDof(robot().jointIndexByName(jointNames[i])) - off;
    if(dof < 0 || dof >= n) { continue; }
    // Defense in depth, matching setPostureFeedforward's own clamp: qdTarget_
    // is already bounded upstream (vel_target_limit_per_joint for
    // velocity_action, applyVelocityDamper/the EMA filter for position_action),
    // but nothing re-checks it here otherwise.
    v(dof) = std::clamp(qdTarget_(i), -velTargetLimit_, velTargetLimit_);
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
  joyUdp_.poll();
  if(!useJoystick_) return;

  // Sticks as mc_joystick_plugin reports them: (up/down, left/right) in [0, 1], 0.5 at rest.
  Eigen::Vector2d leftStick(0.5, 0.5), rightStick(0.5, 0.5);
  if(joyUdp_.everReceived())
  {
    if(joyUdp_.age() < joyUdpTimeout_)
    {
      leftStick << joyUdp_.axis(1), joyUdp_.axis(0);
      rightStick << joyUdp_.axis(4), joyUdp_.axis(3);
    }
  }
  else
  {
    if(!datastore().has("Joystick::connected") || !datastore().get<bool>("Joystick::connected")) return;
    if(!datastore().has("Joystick::Stick")) return;
    leftStick = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::L_STICK);
    rightStick = datastore().call<Eigen::Vector2d>("Joystick::Stick", joystickAnalogicInputs::R_STICK);
  }

  Eigen::Vector3d targetCmd = Eigen::Vector3d::Zero();

  if(std::abs(leftStick(0) - 0.5) > joystickDeadZone_)
    targetCmd(0) = (leftStick(0) - 0.5) * 2.0 * maxVelX_;
  if(std::abs(leftStick(1) - 0.5) > joystickDeadZone_)
    targetCmd(1) = std::clamp((leftStick(1) - 0.5) * 2.0 * maxVelY_, -maxVelY_, maxVelY_);

  if(std::abs(rightStick(1) - 0.5) > joystickDeadZone_)
    targetCmd(2) = (rightStick(1) - 0.5) * 2.0 * maxYawCmd_;

  const double maxDelta = velRampRate_ * timeStep;
  for(int i = 0; i < 3; ++i)
  {
    const double diff = targetCmd(i) - currentVelCmd_(i);
    currentVelCmd_(i) += std::abs(diff) > maxDelta ? std::copysign(maxDelta, diff) : diff;
  }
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

  processFoot("LeftFootForceSensor", "L_ANKLE_P_LINK", leftFootContact_, leftFootForceZ_, leftFootImpactVel_);
  processFoot("RightFootForceSensor", "R_ANKLE_P_LINK", rightFootContact_, rightFootForceZ_, rightFootImpactVel_);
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

void NewRLQPController::initCylinderLimits()
{
  // Hip and ankle roll/pitch are each driven by two cylinders: the reachable set is the URDF box minus four
  // corners where one cylinder runs out of stroke. The config lists conservative half-planes (cylinder_limits).
  if(!config_.has("cylinder_limits") || !config_("cylinder_limits")("enabled", false))
  {
    mc_rtc::log::info("[NewRLQPController] cylinder_limits disabled");
    return;
  }
  const auto list = config_("cylinder_limits")("compound_joints");
  mc_rbdyn::CompoundJointConstraintDescriptionVector descs;
  for(size_t k = 0; k < list.size(); ++k)
  {
    const mc_rbdyn::CompoundJointConstraintDescription desc = list[k];
    descs.push_back(desc);
    cylLimits_.push_back({desc.j1, desc.j2, desc.p1, desc.p2 - desc.p1});
  }
  // In the QP with the joint limits' damper settings: brakes from di before the line, stops ds short (TVM or Tasks).
  cylLimitsConstraint_ = std::make_shared<CylinderLimitsConstraint>(
      robots(), 0, timeStep, descs,
      CylinderLimitsConstraint::Damper{diPercent_, dsPercent_, 0.5, zeta_jointLimit_, lambda_jointLimit_});
  solver().addConstraintSet(*cylLimitsConstraint_);
  cylProject_ = config_("cylinder_limits")("project_targets", true);
  mc_rtc::log::info("[NewRLQPController] cylinder_limits: {} half-planes in the QP ({} backend, velocity damper as "
                    "the joint limits){}",
                    cylLimitsConstraint_->size(),
                    solver().backend() == mc_solver::QPSolver::Backend::TVM ? "TVM" : "Tasks",
                    cylProject_ ? " and on the policy targets" : ", policy targets NOT projected");
}

void NewRLQPController::projectCylinderLimits()
{
  cylProjCount_ = 0.0;
  cylProjMax_ = 0.0;
  if(!cylProject_ || cylLimits_.empty() || q_rl.size() != static_cast<int>(jointNames.size())) { return; }
  if(cylIdxFor_ != jointNames.size())
  {
    auto idx = [this](const std::string & j)
    {
      const auto it = std::find(jointNames.begin(), jointNames.end(), j);
      if(it == jointNames.end())
      {
        mc_rtc::log::error_and_throw("[NewRLQPController] cylinder_limits: {} is not an actuated joint", j);
      }
      return static_cast<int>(std::distance(jointNames.begin(), it));
    };
    for(auto & c : cylLimits_)
    {
      c.i1 = idx(c.j1);
      c.i2 = idx(c.j2);
    }
    cylIdxFor_ = jointNames.size();
  }
  const auto & ql = robot().ql();
  const auto & qu = robot().qu();
  // Alternating projections onto convex sets (half-planes, joint range): a few sweeps reach the intersection.
  for(int sweep = 0; sweep < 10; ++sweep)
  {
    bool moved = false;
    for(const auto & c : cylLimits_)
    {
      const Eigen::Vector2d q(q_rl(c.i1), q_rl(c.i2));
      const Eigen::Vector2d v = q - c.p1;
      const double cross = v.x() * c.d.y() - v.y() * c.d.x();
      if(cross <= 0.0) { continue; }
      const Eigen::Vector2d n(c.d.y(), -c.d.x());
      const Eigen::Vector2d dq = -cross / n.squaredNorm() * n;
      q_rl(c.i1) += dq.x();
      q_rl(c.i2) += dq.y();
      cylProjMax_ = std::max(cylProjMax_, dq.norm());
      if(sweep == 0) { cylProjCount_ += 1.0; }
      moved = true;
      for(const int i : {c.i1, c.i2})
      {
        const auto mcIdx = robot().jointIndexByName(jointNames[i]);
        if(!ql[mcIdx].empty() && !qu[mcIdx].empty()) { q_rl(i) = std::clamp(q_rl(i), ql[mcIdx][0], qu[mcIdx][0]); }
      }
    }
    if(!moved) { break; }
  }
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
  logger().addLogEntry("NewRLQPController_cyl_proj_count",   [this]() { return cylProjCount_; });
  logger().addLogEntry("NewRLQPController_cyl_proj_max",     [this]() { return cylProjMax_; });
  logger().addLogEntry("NewRLQPController_kp_base",          [this]() { return kpBase_; });
  logger().addLogEntry("NewRLQPController_kd_base",          [this]() { return kdBase_; });
  logger().addLogEntry("NewRLQPController_kp_current",       [this]() { return kp_; });
  logger().addLogEntry("NewRLQPController_kd_current",       [this]() { return kd_; });
  logger().addLogEntry("NewRLQPController_pd_gains_ratio",   [this]() { return pdGainsRatio_; });
  logger().addLogEntry("NewRLQPController_RL_q",             [this]() { return q_rl; });
  logger().addLogEntry("NewRLQPController_RL_qZero",         [this]() { return q_zero; });
  logger().addLogEntry("NewRLQPController_vision_age",        [this]() { return visionAge_; });
  logger().addLogEntry("NewRLQPController_joy_udp_age", [this]() { return std::min(joyUdp_.age(), 99.0); });
  logger().addLogEntry("NewRLQPController_joy_udp_seq", [this]() { return static_cast<double>(joyUdp_.seq()); });
  logger().addLogEntry("NewRLQPController_vision_known",      [this]() { return visionKnown_; });
  logger().addLogEntry("NewRLQPController_vision_gate", [this]() { return visionGateActive_ ? 1.0 : 0.0; });
  logger().addLogEntry("NewRLQPController_vision_gate_high", [this]() { return visionGateHigh_; });
  logger().addLogEntry("NewRLQPController_vision_gate_valid", [this]() { return visionGateValidShare_; });
  logger().addLogEntry("NewRLQPController_vision_dz",         [this]() { return visionDz_; });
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

double NewRLQPController::stairsHeightAt(double x, double y) const
{
  if(!stairsGeom_) { return 0.0; }
  // Nested boxes as mjlab's StepPyramidCfg: box k (1..N) has half-width P/2 + (N - k) t and top k h.
  const double dx = x - stairsCx_, dy = y - stairsCy_;
  const double c = std::cos(stairsYaw_), s = std::sin(stairsYaw_);
  const double d = std::max(std::abs(c * dx + s * dy), std::abs(-s * dx + c * dy));
  const double half = 0.5 * stairsPlatform_;
  if(d <= half) { return stairsSteps_ * stairsH_; }
  const int k = stairsSteps_ - static_cast<int>(std::ceil((d - half) / stairsTread_));
  return k > 0 ? k * stairsH_ : 0.0;
}

Eigen::VectorXd NewRLQPController::stairsScan()
{
  constexpr int NX = 25, NY = 13;
  constexpr double RES = 0.05, FWD = 0.3, OFFSET = 0.84;
  if(!stairsGeom_)
  {
    // Flat ground: height of the pelvis over the lowest sole, both in the estimated frame. On the robot the
    // estimator's world height has no guaranteed origin; read as is it could show a 0.84 m drop everywhere.
    const auto & rr = realRobot(robots()[0].name());
    double ground = 1e9;
    for(const char * a : {"L_ANKLE_P_LINK", "R_ANKLE_P_LINK"})
    {
      const auto & Xa = rr.bodyPosW(a);
      ground = std::min(ground, (Xa.translation() - Xa.rotation().transpose() * Eigen::Vector3d(0, 0, 0.097)).z());
    }
    stairsScan_.setConstant(NX * NY, std::clamp(rr.posW().translation().z() - ground - OFFSET, -1.0, 1.0));
    return stairsScan_;
  }
  Eigen::Vector3d p;
  Eigen::Matrix3d R;  // body to world
  if(stairsTruePose_)
  {
    const auto & bs = robot().bodySensor("FloatingBase");
    p = bs.position();
    R = bs.orientation().toRotationMatrix().transpose();  // mc_mujoco stores the inverse quaternion
  }
  else
  {
    const auto & X = realRobot(robots()[0].name()).posW();
    p = X.translation();
    R = X.rotation().transpose();
  }
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  const double c = std::cos(yaw), s = std::sin(yaw);
  stairsScan_.resize(NX * NY);
  for(int iy = 0; iy < NY; ++iy)
  {
    const double ly = -0.3 + iy * RES;
    for(int ix = 0; ix < NX; ++ix)
    {
      const double lx = -0.6 + ix * RES + FWD;
      const double h = stairsHeightAt(p.x() + c * lx - s * ly, p.y() + s * lx + c * ly);
      stairsScan_(iy * NX + ix) = std::clamp(p.z() - h - OFFSET, -1.0, 1.0);
    }
  }
  return stairsScan_;
}

void NewRLQPController::applyHeldJoints()
{
  if(heldJoints_.empty()) { return; }
  const auto & rr = realRobot(robots()[0].name());
  for(auto & h : heldJoints_)
  {
    if(!policyArmed_ || !h.init)
    {
      h.cur = rr.mbc().q[rr.jointIndexByName(jointNames[h.i])][0];
      h.init = policyArmed_;
      if(!policyArmed_) { continue; }
    }
    const double step = heldRate_ * timeStep;
    h.cur += std::clamp(h.target - h.cur, -step, step);
    q_rl(h.i) = h.cur;
  }
}

double NewRLQPController::headMeasured() const
{
  const auto & rr = realRobot(robots()[0].name());
  return rr.mbc().q[rr.jointIndexByName("HEAD_P")][0];
}

void NewRLQPController::startHeadRamp()
{
  if(headIdx_ < 0) { return; }
  headRampTarget_ = q_zero(headIdx_);
  for(const auto & h : heldJoints_)
  {
    if(h.i == headIdx_) { headRampTarget_ = h.target; }
  }
  headRampCur_ = headMeasured();
  headRampOn_ = true;
  // A held head re-seeds from the measured angle at arming: already there, it does not move.
  for(auto & h : heldJoints_) { h.init = false; }
  mc_rtc::log::info("[NewRLQPController] head {:.1f} -> {:.1f} deg at {:.2f} rad/s (disarmed)",
                    headRampCur_ * 180.0 / M_PI, headRampTarget_ * 180.0 / M_PI, headRate_);
}

void NewRLQPController::rampHeadDisarmed()
{
  if(!headRampOn_ || policyArmed_ || headIdx_ < 0) { return; }
  const double step = headRate_ * timeStep;
  headRampCur_ += std::clamp(headRampTarget_ - headRampCur_, -step, step);
  auto pt = getPostureTask(robot().name());
  if(pt) { pt->target({{"HEAD_P", {headRampCur_}}}); }
}

std::string NewRLQPController::armBlocker()
{
  if(headRampOn_ && headIdx_ >= 0 && std::abs(headMeasured() - headRampTarget_) > 0.035)
  {
    return fmt::format("head at {:.1f} deg, going to {:.1f}", headMeasured() * 180.0 / M_PI,
                       headRampTarget_ * 180.0 / M_PI);
  }
  if(obsFormat_ == 12 && !std::getenv("RLQP_BENCH_VISION_EXACT"))
  {
    if(!visionLink_) { return "vision link not open"; }
    visionLink_->poll();
    if(!visionLink_->have()) { return "no height map yet (camera starting, or vision process down)"; }
    const double age = visionTime_ - visionLink_->map().t_frame;
    if(age < 0.0 || age > visionGateAge_) { return fmt::format("height map {:.1f} s old", age); }
  }
  return "";
}

void NewRLQPController::tryArm()
{
  if(policyArmed_) { return; }
  // A held head (vision slot) must be there whatever brought this slot in, so the map is built as in training.
  bool held = false;
  for(const auto & h : heldJoints_) { held = held || h.i == headIdx_; }
  if(held && !headRampOn_) { startHeadRamp(); }
  const std::string why = armBlocker();
  if(!why.empty())
  {
    mc_rtc::log::error("[NewRLQPController] ARM refused: {}", why);
    return;
  }
  headRampOn_ = false;
  policyArmed_ = true;
  mc_rtc::log::warning("[NewRLQPController] policy ARMED from the GUI");
}

namespace
{
void putPose(double * d, const sva::PTransformd & X)
{
  const Eigen::Quaterniond q(Eigen::Matrix3d(X.rotation().transpose()));  // body to world
  d[0] = X.translation().x();
  d[1] = X.translation().y();
  d[2] = X.translation().z();
  d[3] = q.w();
  d[4] = q.x();
  d[5] = q.y();
  d[6] = q.z();
}
constexpr double SOLE_DEPTH = 0.097;  // ankle to sole bottom (mjlab stairs.py)
} // namespace

sva::PTransformd NewRLQPController::visionPose(const std::string & body) const
{
  const auto & rr = realRobot(robots()[0].name());
  const sva::PTransformd X = body.empty() ? rr.posW() : rr.bodyPosW(body);
  if(!visionTruePose_) { return sva::PTransformd(X.rotation(), X.translation() + Eigen::Vector3d(0.0, 0.0, visionDz_)); }
  // Bench: same kinematics, pelvis from mc_mujoco's ground truth (it stores the inverse quaternion).
  const auto & bs = robot().bodySensor("FloatingBase");
  const sva::PTransformd Xt(Eigen::Matrix3d(bs.orientation().toRotationMatrix()), bs.position());
  return X * rr.posW().inv() * Xt;
}

void NewRLQPController::updateVisionZ()
{
  if(!visionLegZ_ || visionTruePose_) { visionDz_ = 0.0; return; }
  const auto & rr = realRobot(robots()[0].name());
  const char * ankles[2] = {"L_ANKLE_P_LINK", "R_ANKLE_P_LINK"};
  const char * sensors[2] = {"LeftFootForceSensor", "RightFootForceSensor"};
  double z[2], f[2];
  for(int k = 0; k < 2; ++k)
  {
    // Lowest sole corner, not the sole centre: it stays on the ground while the foot rolls on its heel or toe.
    // Centre-anchored, the height crept up ~1 cm per step on heel strikes (offline replay, mc_mujoco 6 cm).
    const auto X = rr.bodyPosW(ankles[k]);
    const Eigen::Matrix3d R = X.rotation().transpose();
    z[k] = 1e9;
    for(double cx : {0.015 - 0.1145, 0.015 + 0.1145})
    {
      for(double cy : {-0.065, 0.065}) { z[k] = std::min(z[k], (X.translation() + R * Eigen::Vector3d(cx, cy, -SOLE_DEPTH)).z()); }
    }
    f[k] = robot().hasForceSensor(sensors[k]) ? robot().forceSensor(sensors[k]).wrench().force().z() : 0.0;
  }
  const int heavy = f[0] >= f[1] ? 0 : 1;
  if(f[heavy] < 100.0) { return; }  // no foot down: keep the offset
  if(visionAnchor_ < 0) { visionAnchorZ_ = z[heavy]; }
  else if(heavy != visionAnchor_) { visionAnchorZ_ = z[heavy] + visionDz_; }  // weight moved: continuous hand-over
  visionAnchor_ = heavy;
  visionDz_ = visionAnchorZ_ - z[visionAnchor_];
}

void NewRLQPController::publishVisionPose()
{
  updateVisionZ();
  vision_link::Pose p{};
  p.t = visionTime_;
  putPose(p.pelvis, visionPose(""));
  putPose(p.head, visionPose("HEAD_P_LINK"));
  std::fill(std::begin(p.pelvis_true), std::end(p.pelvis_true), NAN);
  if(visionSim_)
  {
    const auto & bs = robot().bodySensor("FloatingBase");
    const Eigen::Quaterniond q(Eigen::Matrix3d(bs.orientation().toRotationMatrix().transpose()));
    const Eigen::Vector3d & t = bs.position();
    const double v[7] = {t.x(), t.y(), t.z(), q.w(), q.x(), q.y(), q.z()};
    std::copy(v, v + 7, p.pelvis_true);
  }
  const char * ankles[2] = {"L_ANKLE_P_LINK", "R_ANKLE_P_LINK"};
  const char * sensors[2] = {"LeftFootForceSensor", "RightFootForceSensor"};
  for(int k = 0; k < 2; ++k)
  {
    const auto X = visionPose(ankles[k]);
    const Eigen::Matrix3d R = X.rotation().transpose();
    const Eigen::Vector3d sole = X.translation() - R * Eigen::Vector3d(0.0, 0.0, SOLE_DEPTH);
    p.soles[k][0] = sole.x();
    p.soles[k][1] = sole.y();
    p.soles[k][2] = sole.z();
    p.soles[k][3] = std::atan2(R(1, 0), R(0, 0));
    // The ankle sensor reads -10 to -19 N on a swinging foot (its weight and inertia): |Fz| > 10 flagged the
    // swing foot loaded 91 % of the time and its footprint raised the map behind the robot by ~3 cm.
    p.loaded[k] = robot().hasForceSensor(sensors[k])
                      && robot().forceSensor(sensors[k]).wrench().force().z() > 100.0 ? 1.0 : 0.0;
  }
  visionLink_->publish(p);
}

Eigen::VectorXd NewRLQPController::visionScan()
{
  constexpr int NX = 25, NY = 13;
  constexpr double RES = 0.05, FWD = 0.3, OFFSET = 0.84;
  const auto X = visionPose("");
  const Eigen::Vector3d p = X.translation();
  const Eigen::Matrix3d R = X.rotation().transpose();
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  const double c = std::cos(yaw), s = std::sin(yaw);
  double fill = 1e9;
  for(const char * a : {"L_ANKLE_P_LINK", "R_ANKLE_P_LINK"})
  {
    const auto Xa = visionPose(a);
    fill = std::min(fill, (Xa.translation() - Xa.rotation().transpose() * Eigen::Vector3d(0, 0, SOLE_DEPTH)).z());
  }
  bool use = false;
  if(visionLink_)
  {
    visionLink_->poll();
    if(visionLink_->have())
    {
      visionAge_ = visionTime_ - visionLink_->map().t_frame;
      if(visionGate_) { use = visionAge_ >= 0.0; }  // kept however old: the gate pauses the command instead
      else
      {
        use = visionAge_ >= 0.0 && visionAge_ <= visionMaxAge_;
        if(visionAge_ > 2.0) { visionLink_->dropMap(); }  // the vision process may have restarted
      }
    }
  }
  if(visionGate_) { updateVisionGate(); }
  static const vision_link::MapBlock noMap{};
  const auto & m = visionLink_ ? visionLink_->map() : noMap;
  const int n = static_cast<int>(m.n);
  auto cell = [&](int i, int j, bool & known) -> double {
    if(i < 0 || j < 0 || i >= n || j >= n) { known = false; return fill; }
    const float v = m.h[i * n + j];
    known = !std::isnan(v);
    return known ? static_cast<double>(v) : fill;
  };
  int nKnown = 0;
  visionScan_.resize(NX * NY);
  for(int iy = 0; iy < NY; ++iy)
  {
    const double ly = -0.3 + iy * RES;
    for(int ix = 0; ix < NX; ++ix)
    {
      const double lx = -0.6 + ix * RES + FWD;
      double h = fill;
      if(use)
      {
        const double fx = (p.x() + c * lx - s * ly - m.origin[0]) / m.res - 0.5;
        const double fy = (p.y() + s * lx + c * ly - m.origin[1]) / m.res - 0.5;
        const int i0 = static_cast<int>(std::floor(fx)), j0 = static_cast<int>(std::floor(fy));
        const double wx = fx - i0, wy = fy - j0;
        bool k00, k10, k01, k11;
        h = (1 - wx) * (1 - wy) * cell(i0, j0, k00) + wx * (1 - wy) * cell(i0 + 1, j0, k10)
            + (1 - wx) * wy * cell(i0, j0 + 1, k01) + wx * wy * cell(i0 + 1, j0 + 1, k11);
        bool kn;
        cell(static_cast<int>(std::lround(fx)), static_cast<int>(std::lround(fy)), kn);
        nKnown += kn ? 1 : 0;
      }
      visionScan_(iy * NX + ix) = std::clamp(p.z() - h - OFFSET, -1.0, 1.0);
    }
  }
  visionKnown_ = static_cast<double>(nKnown) / (NX * NY);
  if(!use && visionWarn_++ % 100 == 0)
  {
    mc_rtc::log::warning("[NewRLQPController] obs_format 12: {} -- scan = flat ground at the lowest sole",
                         visionLink_ && visionLink_->have() ? fmt::format("map {:.2f} s old", visionAge_)
                                                            : std::string("no map yet"));
  }
  return visionScan_;
}

void NewRLQPController::updateVisionGate()
{
  const bool have = visionLink_ && visionLink_->have();
  std::string why;
  if(!have) { why = "no map yet"; }
  else if(visionAge_ < 0.0 || visionAge_ > visionGateAge_) { why = fmt::format("map {:.2f} s old", visionAge_); }
  else
  {
    const auto & m = visionLink_->map();
    if(m.gate_magic == vision_link::GATE_MAGIC)
    {
      visionGateHigh_ = m.gate_high;
      visionGateValidShare_ = m.gate_valid;
      if(m.gate_high > visionGateHFrac_) { why = fmt::format("{:.0f} % of points 0.6 m high", 100.0 * m.gate_high); }
      else if(m.gate_valid < visionGateValid_)
      {
        why = fmt::format("{:.0f} % of rays back", 100.0 * m.gate_valid);
      }
    }
    else { visionGateHigh_ = visionGateValidShare_ = NAN; }  // older vision process: age only
  }
  if(!why.empty())
  {
    visionGateUntil_ = visionTime_ + visionGateHold_;
    visionGateWhy_ = why;
  }
  const bool active = visionTime_ < visionGateUntil_;
  if(active != visionGateActive_)
  {
    if(active) { mc_rtc::log::warning("[NewRLQPController] vision gate: command paused ({})", visionGateWhy_); }
    else { mc_rtc::log::info("[NewRLQPController] vision gate: command released"); }
  }
  visionGateActive_ = active;
}

void NewRLQPController::visionToggle()
{
  if(visionSlot_ < 0) { mc_rtc::log::error("[NewRLQPController] no obs_format 12 policy in the config"); return; }
  if(policyArmed_) { mc_rtc::log::error("[NewRLQPController] vision: disarm first"); return; }
  if(int(currentPolicyIndex) == visionSlot_)
  {
    const size_t back = visionPrevSlot_ < policyPaths_.size() && visionPrevSlot_ != size_t(visionSlot_)
                            ? visionPrevSlot_
                            : size_t(int(config_("vision_fallback_index", 18)));
    switchPolicy(back);
  }
  else
  {
    const size_t prev = currentPolicyIndex;
    if(switchPolicy(size_t(visionSlot_))) { visionPrevSlot_ = prev; }
  }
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
    mc_rtc::gui::Label("Action Size",      [this]() { return std::to_string(rlPolicy->getActionSize()); }),
    mc_rtc::gui::Label("Vision map (obs 12)", [this]() -> std::string {
      if(obsFormat_ != 12) return "-";
      if(!visionLink_ || !visionLink_->have()) return "no map (vision process not running?)";
      return fmt::format("age {:.2f} s | known {:.0f} % | scan [{:.2f}, {:.2f}] | gate {}", visionAge_,
                         100.0 * visionKnown_, visionScan_.minCoeff(), visionScan_.maxCoeff(),
                         !visionGate_ ? std::string("off")
                                      : (visionGateActive_ ? "PAUSED (" + visionGateWhy_ + ")" : std::string("clear")));
    }),
    mc_rtc::gui::Label("Stairs scan (obs 11)", [this]() -> std::string {
      if(obsFormat_ != 11) return "-";
      if(!stairsGeom_) return "flat ground (no RLQP_STAIRS)";
      return fmt::format("{} x {:.3f} m, tread {:.2f} | pose {} | scan [{:.2f}, {:.2f}]", stairsSteps_, stairsH_,
                         stairsTread_, stairsTruePose_ ? "true" : "ESTIMATED", stairsScan_.minCoeff(),
                         stairsScan_.maxCoeff());
    })
  );

  // Arming lives at the top level, not under a sub-category, so it is the
  // first thing an operator sees. "Hold" freezes the posture target at the
  // policy's last output rather than snapping anywhere, so disarming mid-
  // motion is a stop, not a jump.
  gui()->addElement({"NewRLQPController"},
    mc_rtc::gui::Label("Policy state", [this]() { return policyArmed_ ? "ARMED" : "held (disarmed)"; }),
    mc_rtc::gui::Label("ARM", [this]() -> std::string {
      if(policyArmed_) return "-";
      const std::string why = armBlocker();
      return why.empty() ? "ready" : "blocked: " + why;
    }),
    mc_rtc::gui::Button("ARM policy", [this]() { tryArm(); }),
    mc_rtc::gui::Button("HOLD (disarm)", [this]() {
      if(!policyArmed_) return;
      policyArmed_ = false;
      mc_rtc::log::warning("[NewRLQPController] policy DISARMED -- holding last posture");
    })
  );

  // Vision in one checkbox (Leo 2026-11-20): the vision processes run from boot; this loads the vision slot (the
  // head then lowers at head_rate) or goes back to the slot loaded before.
  gui()->addElement({"NewRLQPController", "Vision"},
    mc_rtc::gui::Checkbox(
      "Vision (disarm to change)", [this]() { return visionSlot_ >= 0 && int(currentPolicyIndex) == visionSlot_; },
      [this]() { visionToggle(); }),
    mc_rtc::gui::Label("Vision process", [this]() -> std::string {
      if(!visionLink_) return "link closed (load the vision policy once)";
      visionLink_->poll();
      if(!visionLink_->have()) return "no map: vision process not running";
      const auto & m = visionLink_->map();
      const double age = visionTime_ - m.t_frame;
      std::string s = fmt::format("map {:.2f} s old", age);
      if(m.gate_magic == vision_link::GATE_MAGIC)
      {
        s += fmt::format(" | rays back {:.0f} % | high {:.0f} %", 100.0 * m.gate_valid, 100.0 * m.gate_high);
      }
      if(m.rec_frames > 0) s += fmt::format(" | recording, {} frames", m.rec_frames);
      return s;
    }),
    mc_rtc::gui::Label("Head", [this]() -> std::string {
      if(headIdx_ < 0) return "-";
      return headRampOn_ ? fmt::format("{:.1f} deg -> {:.1f}", headMeasured() * 180.0 / M_PI,
                                       headRampTarget_ * 180.0 / M_PI)
                         : fmt::format("{:.1f} deg", headMeasured() * 180.0 / M_PI);
    }),
    mc_rtc::gui::Checkbox("Record depth (rl_deploy/logs)", [this]() { return visionRecord_; },
      [this]() {
        if(!visionLink_) { mc_rtc::log::error("[NewRLQPController] record: vision link not open"); return; }
        visionRecord_ = !visionRecord_;
        visionLink_->setRecord(visionRecord_);
        mc_rtc::log::info("[NewRLQPController] depth recording {}", visionRecord_ ? "requested" : "stopped");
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

  gui()->addElement({"NewRLQPController", "Action filter"},
    mc_rtc::gui::NumberInput("Low-pass cutoff (Hz, 0 = off)",
      [this]() { return actionFilterHz_; },
      [this](double v) {
        actionFilterHzOverride_ = std::max(0.0, v);
        actionFilterHz_ = actionFilterHzOverride_;
        qFiltInit_ = false;
        mc_rtc::log::warning("[NewRLQPController] target low-pass = {} Hz (GUI override)", actionFilterHz_);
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
  // Bench, simulation only: a candidate trained at another policy rate in the forced slot (50 Hz = 0.02).
  if(const char * ps = std::getenv("RLQP_BENCH_POLICY_STEP"); ps && std::getenv("RLQP_BENCH_POLICY_INDEX"))
  {
    policyStepSize = std::atof(ps);
    mc_rtc::log::warning("[NewRLQPController] BANC : policy_step_size {:.4f} s", policyStepSize);
  }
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
