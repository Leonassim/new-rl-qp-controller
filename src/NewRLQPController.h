#pragma once

#include <array>
#include <deque>
#include <mc_control/fsm/Controller.h>
#include <mc_rbdyn/SCHAddon.h>

#include "api.h"

#include "RLPolicyInterface.h"
#include "vision_link.h"
#include "joystick_udp.h"
#include "utils.h"

struct CylinderLimitsConstraint;
namespace rlqp_compat
{
struct CbfVelocityLimits;
}

/**
 * @brief RL-QP Controller for deploying reinforcement learning policies on real robots.
 *
 * This controller bridges a trained RL policy (exported as ONNX) with mc_rtc's
 * whole-body QP framework augmented with Control Barrier Functions (CBFs).
 *
 * ## Control Pipeline
 *
 * At each policy step (typically 20ms):
 *   1. Build the observation vector from robot state (joint positions, velocities,
 *      IMU data, contact forces, velocity commands, etc.)
 *   2. Run inference: action = policy(observation)
 *   3. Compute position target: q* = action * action_scale + q_zero
 *   4. Compute desired torque via PD control: τ = Kp*(q* - q) - Kd*q̇
 *   5. Either:
 *      - (useQP=true)  Feed τ as input to TorqueJointTask inside the CBF-QP solver,
 *        which enforces joint limits, velocity limits, and self-collision constraints.
 *      - (useQP=false) Apply τ directly to the robot joints, bypassing the QP.
 *
 * ## Torque Equation
 *
 *   τ_i = clip(Kp_i * (q*_i - q_i) - Kd_i * q̇_i,  ±effort_limit_i)
 *
 * where:
 *   - q*_i  = action_i * action_scale_i + q_zero_i   (position target)
 *   - Kp_i  = pd_gains_ratio * kp_base_i
 *   - Kd_i  = sqrt(pd_gains_ratio) * kd_base_i
 *
 * ## Configuration
 *
 * All parameters are loaded from the YAML config file. See etc/NewRLQPController.in.yaml
 * for a fully documented example. Key sections per policy entry:
 *   - policy_path:       Path(s) to ONNX policy file(s)
 *   - action_scale:      Per-joint scale applied to raw policy output (map: joint -> scale)
 *   - q0:                Reference joint positions (default pose), in radians
 *   - kp / kd:           PD gains per joint
 *   - ref_joint_order:   Ordered list of joints controlled by the policy (action vector order)
 *   - use_QP:            Whether to route torques through the CBF-QP (true) or apply directly (false)
 *   - pd_gains_ratio:    Runtime gain scaling factor (1.0 = nominal gains)
 *   - policy_step_size:  Policy inference period in seconds (e.g. 0.02)
 *   - physics_step_size: Simulation/control timestep in seconds (e.g. 0.0025)
 *
 * ## Observation Vector
 *
 * The observation is built in utils::getCurrentObservation() and must exactly match
 * what the policy was trained on. Typical terms (history_length stacked, oldest first):
 *   - base_lin_vel:          Linear velocity of the floating base in body frame   [3]
 *   - base_ang_vel:          Angular velocity of the floating base in body frame   [3]
 *   - projected_gravity:     Unit gravity vector in body frame (from R_world_to_body * [0,0,-1]) [3]
 *   - joint_pos:             Joint positions relative to default pose: q - q_zero  [N_joints]
 *   - joint_vel:             Joint velocities                                      [N_joints]
 *   - foot_contact_forces:   Log-compressed world-frame contact forces             [N_feet * 3]
 *   - last_action:           Previous raw policy output (before scaling)           [N_action]
 *   - command:               Velocity command [vx, vy, yaw_rate]                  [3]
 *
 * Contact forces must be log-compressed before insertion:
 *   f_obs = sign(f) * log(1 + |f|)
 *
 * @see utils.h for the observation/action state machine helpers.
 * @see RLPolicyInterface.h for ONNX inference wrapper.
 */
struct NewRLQPController_DLLAPI NewRLQPController : public mc_control::fsm::Controller
{
  NewRLQPController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;
  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** @brief Enable or disable the CBF-QP layer at runtime. */
  void activateQPControl(bool activate);

  /**
   * @brief Populate the history buffers with the current robot state.
   *
   * Called once at startup and at the beginning of each RL FSM state.
   * Must be overridden (filled in) by the user to match the specific
   * observation structure expected by the loaded policy.
   *
   * Typical implementation:
   * @code
   *   auto & robot = realRobot(robots()[0].name());
   *   // ... fill linVel[0], angVel[0], jointPos[0], etc. ...
   * @endcode
   */
  void initializeRLObservation();

  /** @brief PostureTask stiffness: `posture_stiffness` from the current
   *  policy's entry if it declares one, else from the global configuration,
   *  else the historical 0.2/(policyDt*timeStep).
   *
   *  A policy trained against a modelled PostureTask filter must run under the
   *  same stiffness: the lag it learned is 1/sqrt(K) and does not depend on the
   *  control rate -- see the note in the implementation. */
  double postureStiffness() const;

  /** @brief Whether the projected target drives the command, or only the
   *  observation.
   *
   *  The projection encodes a torque, not a pose: its correctness is the
   *  identity "clamping tau and projecting q* onto tau's preimage are the same
   *  operation", which holds only for the PD it was derived from. Measured in
   *  mc_mujoco, the projected ankle-roll target sits 26 window widths from the
   *  measurement (the v_term shift, by design) -- fine for a PD that turns it
   *  into exactly effort_limit, absurd for a PostureTask at K=40000, which reads
   *  it as a ~4700 rad/s^2 demand. So under the QP the command keeps the
   *  filtered physical target and the QP's own torque bounds do the clamping;
   *  the observation still reads the projected target, as training does. */
  bool projectionFeedsCommand() const { return !useQP_; }

  /** @brief Load another policy index at runtime, from the GUI.
   *
   *  Refuses while ARMED: every per-policy plant parameter changes underneath
   *  the running loop otherwise. Replays initializeRobot() + initializeRLPolicy(),
   *  which is what startup does, then clears the projection, posture-filter and
   *  observation-history state so nothing carries over from the previous policy.
   *  The commanded posture is preserved across the switch so the PostureTask
   *  target does not jump, and the operator's QP toggle is preserved too --
   *  switching a policy is not a reason to silently re-enter the QP.
   *
   *  @return false and logs an error if armed or the index is out of range. */
  bool switchPolicy(size_t index);

  // =========================================================================
  // Robot state
  // =========================================================================

  /** @brief Total number of actuated joints (from robot().refJointOrder()). */
  int nbActuatedJoints = 0;

  /**
   * @brief Joint names in mc_rtc's reference order (robot().refJointOrder()).
   *
   * This order is used as the canonical ordering for all Eigen vectors
   * in this controller (kp_, kd_, q_zero, q_rl, etc.).
   */
  std::vector<std::string> jointNames;

  // =========================================================================
  // RL action
  // =========================================================================

  /**
   * @brief Current joint position targets sent to the PD controller.
   *
   * Computed as: q_rl = currentActionScaled + q_zero
   * Size: nbActuatedJoints (uncontrolled joints keep their q_zero value).
   */
  Eigen::VectorXd q_rl;

  /** @brief Previous q_rl, used to compute finite-difference velocity in byPassQPControl(). */
  Eigen::VectorXd q_rl_prev_;

   /**
   * @brief Default/reference joint positions loaded from config (q0).
   *
   * Corresponds to the robot's nominal standing pose used during RL training.
   * A zero policy output produces q_rl = q_zero.
   * Units: radians. Size: nbActuatedJoints.
   */
  Eigen::VectorXd q_zero;                      // Reference joint positions

  /**
   * @brief Arming sequence target, opt-in per slot via `arm_posture`.
   *
   * Empty (the default) keeps the legacy sequence: linear ramp to q_zero, first
   * inference right after. Set, the ramp is min-jerk, ends here instead, holds
   * for armSettleTime_, and the first inference sees the matching last action.
   * Meant to be the policy's own standing fixed point: a policy whose stance
   * differs from q_zero otherwise snaps to it on its first action.
   */
  Eigen::VectorXd armPosture_;
  double armRampSpeed_ = 0.1;  ///< Mean joint speed of the min-jerk ramp (rad/s)
  double armSettleTime_ = 0.5; ///< Hold at armPosture_ before the first inference (s)
  double armBlendTime_ = 0.0;  ///< Soft start: min-jerk blend held posture -> policy target (s)

  /**
   * @brief Raw output from the RL policy (before scaling).
   *
   * Directly returned by rlPolicy->predict(). Typically in [-1, 1] if the
   * policy uses a tanh output activation. Size: action space dimension.
   */
  Eigen::VectorXd currentAction;

  /**
   * @brief Scaled policy output: currentActionScaled = currentAction * actionScale.
   *
   * Has the same size as q_rl (nbActuatedJoints). Joints not controlled by
   * the policy have value 0.
   */
  Eigen::VectorXd currentActionScaled;

  /**
   * @brief Per-joint action scaling factors loaded from config.
   *
   * Typically computed as effort_limit / Kp to keep the policy output
   * in a physically meaningful range. Size: nbActuatedJoints.
   */
  Eigen::VectorXd actionScale;

  /** @brief N*Kt par joint, pour convertir en couple ce que le robot mesure.
   *
   * Sur RHPS1, ce que RobotHardware publie sur `tau` (et que setJointTorques
   * range dans robot().jointTorques()) n'est PAS un couple : le VRML donne
   * gearRatio = 1 et torqueConst = 1, donc la valeur vaut ratedCurrent *
   * 0x6077/1000, c'est-a-dire un COURANT en amperes.
   *
   * Rempli depuis `joint_torque_scale` du yaml, et laisse a 0 pour les joints
   * absents de cette table : les paires differentielles n'ont pas de Kt par
   * articulation, et les articulations a verins ont un bras de levier variable
   * qui demande CylinderToAngle. Size: nbActuatedJoints.
   */
  Eigen::VectorXd jointTorqueScale_;

  /** @brief Couples mesures en N.m, = jointTorques() * jointTorqueScale_.
   *  Zero sur les joints sans facteur connu. Size: nbActuatedJoints. */
  Eigen::VectorXd jointTorqueNm_;

  /** @brief Pour chaque joint pilote, son indice dans le refJointOrder COMPLET.
   *
   * robot().jointTorques() est indexe sur le refJointOrder complet, mains
   * comprises, alors que jointNames est filtre (30 joints). Sans cette
   * table, tout ce qui suit L_HAND est decale d'un cran et le bras droit
   * lit les valeurs du joint voisin. */
  std::vector<int> refIdx_;

  /** @brief Courants mesures en amperes, tels que publies par le robot.
   *  Tampon distinct de jointTorqueNm_ : les deux entrees de log sont
   *  evaluees dans le meme cycle. Size: nbActuatedJoints. */
  Eigen::VectorXd jointCurrentA_;

  /** @brief True quand le controleur tourne sous mc_mujoco plutot que sur le
   *  robot reel.
   *
   *  jointTorqueScale_ (voir plus haut) convertit le courant que publie
   *  RobotHardware sur le VRAI robot en couple. mc_mujoco publie deja un
   *  couple physique sur robot().jointTorques() -- lui reappliquer
   *  jointTorqueScale_ double-convertit et gonfle le log d'un facteur egal a
   *  ce scale (observe : L_KNEE_P sature a 45 N.m via le forcerange MuJoCo
   *  mais torque_L_KNEE_P affichait -954.45 = -45 * 21.21).
   *
   *  Detecte via le datastore : mc_mujoco (MjSimImpl::makeDatastoreCalls,
   *  mj_sim.cpp) enregistre un call "<robot>::SetPosW" pour chaque robot
   *  qu'il simule ; RobotHardware/CB sur le vrai robot n'a pas d'equivalent.
   *  Non mis en cache -- addLog() tourne dans le constructeur, avant que
   *  mc_mujoco n'ait forcement deja enregistre ce call, donc verifie a
   *  chaque appel des lambdas de log (executees bien plus tard, une fois la
   *  sim demarree) plutot qu'une fois a la construction. */
  bool isSimulated() const;

  // =========================================================================
  // Self-collision distance monitoring
  // =========================================================================

  /** @brief sch distance pairs mirroring the module minimalSelfCollisions,
   * evaluated on the realRobot for logging (NewRLQPController_selfcol_dist). */
  std::vector<std::tuple<std::string, std::string, std::shared_ptr<sch::CD_Pair>>> selfColPairs_;
  Eigen::VectorXd selfColDists_;
  void updateSelfCollisionDistances();

  // =========================================================================
  // Coupled hip/ankle roll-pitch limits (two cylinders per joint)
  // =========================================================================

  /** @brief Half-plane (q - p1) x (p2 - p1) <= 0 on q = [q_rl(i1), q_rl(i2)], config cylinder_limits. */
  struct CylinderLimit
  {
    std::string j1, j2;
    Eigen::Vector2d p1, d;
    int i1 = -1, i2 = -1;  // in jointNames, resolved by projectCylinderLimits() (jointNames is set later)
  };
  std::vector<CylinderLimit> cylLimits_;
  size_t cylIdxFor_ = 0;  // jointNames.size() the indices were resolved for
  /** @brief The same half-planes in the QP, with a velocity damper (TVM or Tasks backend). */
  std::shared_ptr<CylinderLimitsConstraint> cylLimitsConstraint_;
  /** @brief Proportional(lambda) velocity limits, only on mc_rtc forks whose KinematicsConstraint lacks them. */
  std::shared_ptr<rlqp_compat::CbfVelocityLimits> cbfVelLimits_;
  /** @brief Constraints that moved q_rl this tick, and the largest move [rad] (logged). */
  double cylProjCount_ = 0.0;
  double cylProjMax_ = 0.0;
  /** @brief cylinder_limits/project_targets: also project the policy targets (false: QP only, for testing). */
  bool cylProject_ = true;
  void initCylinderLimits();
  /** @brief Projects q_rl into the cylinder polygons and the joint range (alternating projections). */
  void projectCylinderLimits();

  // =========================================================================
  // Observation
  // =========================================================================

  /** @brief Full observation vector fed to the policy at each inference step. */
  Eigen::VectorXd currentObservation;

  // Observation history buffers.
  // Index 0 = most recent, index HISTORY_SIZE-1 = oldest.
  // Stacked oldest-first into the observation vector to match mjlab ordering.
  // Shared by policy indices 0/1/2/3 (V3/V4/V5), all trained with a 5-step
  // history. Do NOT bump this for a policy that wants a different depth --
  // it is a compile-time array size shared by every case in the switch, so
  // changing it silently breaks every other case's observation size (see
  // the dedicated V3-deep-history buffers below for how a case with its own
  // depth is meant to be added instead).
  static constexpr int HISTORY_SIZE = 5;
  bool histInitialized_ = false;
  std::array<Eigen::Vector3d, HISTORY_SIZE> linVel_;
  std::array<Eigen::Vector3d, HISTORY_SIZE> angVel_;
  std::array<Eigen::Vector3d, HISTORY_SIZE> projGrav_;
  std::array<Eigen::VectorXd, HISTORY_SIZE> jointPos_;
  std::array<Eigen::VectorXd, HISTORY_SIZE> jointVel_;
  std::array<Eigen::VectorXd, HISTORY_SIZE> jointAct_;
  std::array<Eigen::Vector3d, HISTORY_SIZE> velCmd_;
  // V4 only: [sin(2pi*phi_L), cos(2pi*phi_L), sin(2pi*phi_R), cos(2pi*phi_R)]
  // scaled by the clock amplitude. See gaitPhaseStep().
  std::array<Eigen::Vector4d, HISTORY_SIZE> gaitPhase_;

  // V5 only: |tau_raw| / effort_limit per joint, history 10 (deeper than the
  // other blocks, which is why it does not share HISTORY_SIZE). See
  // updateRawTorqueRatio().
  static constexpr int RAW_TORQUE_HISTORY = 10;
  std::array<Eigen::VectorXd, RAW_TORQUE_HISTORY> rawTorque_;

  // Policy index 4 only (hippolyte's run, obs = 4080 = 40 * 102): history 40
  // on every term (base_lin_vel, base_ang_vel, projected_gravity, joint_pos,
  // joint_vel, actions, command), unlike V3/V4/V5's depth-5 history. Kept in
  // its own buffers rather than resizing HISTORY_SIZE, for the same reason
  // rawTorque_ has its own RAW_TORQUE_HISTORY: one array size is shared by
  // every case's declarations, so bumping it for one policy silently breaks
  // the observation size of all the others.
  static constexpr int V3_DEEP_HISTORY_SIZE = 10;
  bool histInitializedV3Deep_ = false;
  std::array<Eigen::Vector3d, V3_DEEP_HISTORY_SIZE> linVelDeep_;
  std::array<Eigen::Vector3d, V3_DEEP_HISTORY_SIZE> angVelDeep_;
  std::array<Eigen::Vector3d, V3_DEEP_HISTORY_SIZE> projGravDeep_;
  std::array<Eigen::VectorXd, V3_DEEP_HISTORY_SIZE> jointPosDeep_;
  std::array<Eigen::VectorXd, V3_DEEP_HISTORY_SIZE> jointVelDeep_;
  std::array<Eigen::VectorXd, V3_DEEP_HISTORY_SIZE> jointActDeep_;
  std::array<Eigen::Vector3d, V3_DEEP_HISTORY_SIZE> velCmdDeep_;

  Eigen::Vector3d currentVelCmd_ = Eigen::Vector3d::Zero();

  /** @brief Command as the OBSERVATION should carry it.
   *
   * A direction-trained policy (index 4, the BWC copy) only ever saw -1, 0 and
   * +1: the training command is the SIGN of the reference displacement. Feeding
   * it the joystick's 0.3 puts it off-distribution -- measured 2026-09-18, the
   * robot walks differently at 0.3 than at 1.0 although the two mean the same
   * thing to it. commandAsSign_ restores what it was trained on; the QP, the
   * runaway guard and the logs keep the real command.
   */
  Eigen::Vector3d obsVelCmd() const
  {
    if(!commandAsSign_) return currentVelCmd_;
    Eigen::Vector3d s = Eigen::Vector3d::Zero();
    for(int i = 0; i < 3; ++i)
    {
      if(std::abs(currentVelCmd_(i)) > commandSignDeadZone_)
        s(i) = currentVelCmd_(i) > 0.0 ? 1.0 : -1.0;
    }
    return s;
  }

  /** @brief obsVelCmd() through the training's first-order filter, one step per
   *  inference: y += (policyStepSize / tau) * (u - y). command_filter_tau must
   *  equal the policy's RHPS1_CMD_TAU; 0 (default) passes obsVelCmd() through.
   *  A 0 -> 1 step made every checkpoint jolt in the 0.3 s after the joystick push. */
  Eigen::Vector3d policyVelCmd()
  {
    if(commandFilterTau_ <= 0.0) return obsVelCmd();
    cmdFilt_ += (policyStepSize / commandFilterTau_) * (obsVelCmd() - cmdFilt_);
    return cmdFilt_;
  }

  bool commandAsSign_ = false;
  double commandSignDeadZone_ = 0.1;
  double commandFilterTau_ = 0.0;
  Eigen::Vector3d cmdFilt_ = Eigen::Vector3d::Zero();

  /** obs_format 9: soles' vertical loads (L, R) in body weights, low-passed like
   *  mjlab's _foot_force_obs (tau 0.02 s, clamp [-0.1, 2.5]); reset at arming. */
  static constexpr double FOOT_LOAD_WEIGHT_N = 540.0;
  double footLoadTau_ = 0.02;
  bool footLoadInit_ = false;
  Eigen::Vector2d footLoad_ = Eigen::Vector2d::Zero();
  /** obs_format 11: the stairs policy's height scan (mjlab stairs_scan), 25 x 13 rays every 5 cm from the
   *  pelvis, x in [-0.3, 0.9] m ahead and y in [-0.3, 0.3], yaw-aligned; pelvis height above the terrain
   *  minus 0.84, clipped to [-1, 1], x fastest. The terrain is the training step pyramid, analytic, from
   *  RLQP_STAIRS="cx cy yaw h tread nsteps platform" (simulation only; scripts/mc_mujoco_stairs.sh writes
   *  the same geometry into the scene). Pose: mc_mujoco's ground-truth FloatingBase, as training reads the
   *  true pose; without geometry or sensor, flat ground under the estimated pose. */
  Eigen::VectorXd stairsScan();
  double stairsHeightAt(double x, double y) const;
  bool stairsGeom_ = false;
  bool stairsTruePose_ = false;
  double stairsCx_ = 0.0, stairsCy_ = 0.0, stairsYaw_ = 0.0, stairsH_ = 0.0;
  double stairsTread_ = 0.27, stairsPlatform_ = 1.6;
  int stairsSteps_ = 3;
  Eigen::VectorXd stairsScan_ = Eigen::VectorXd::Zero(325);
  /** obs_format 12: the same scan read from the onboard height map that the vision process builds
   *  (scripts/vision/rhps1_vision.py, mjlab vision_map.py in training), through vision_link shared memory.
   *  Estimated pose (as on the robot), bilinear between cell centres, unknown cells at the lowest sole;
   *  no map or one older than vision_max_age: flat ground at the lowest sole. */
  Eigen::VectorXd visionScan();
  void publishVisionPose();
  std::unique_ptr<vision_link::Link> visionLink_;
  double visionTime_ = 0.0;
  double visionAge_ = -1.0;
  double visionKnown_ = 0.0;
  double visionMaxAge_ = 0.5;
  /** Vision gate (docs/vision_safety.md in mjlab, policy keys vision_gate*): a doubtful map pauses the velocity
   *  command (ramped to zero as a released stick) until GATE_HOLD after the last doubtful frame. Doubtful: no frame
   *  for vision_gate_age, more than vision_gate_hfrac of a frame's points 0.6 m above the lowest sole, or under
   *  vision_gate_valid of its rays returning. With the gate on, the last map is kept (never read as flat): flat
   *  ground on real stairs is unsafe going down. */
  void updateVisionGate();
  bool visionGate_ = false;
  double visionGateAge_ = 0.7;
  double visionGateHFrac_ = 0.08;
  double visionGateValid_ = 0.1;
  double visionGateHold_ = 1.0;
  double visionGateRamp_ = 0.5;  // s, command scaled to zero (and back) over this
  double visionGateScale_ = 1.0;
  double visionGateUntil_ = -1.0;
  bool visionGateActive_ = false;
  double visionGateHigh_ = NAN;
  double visionGateValidShare_ = NAN;
  std::string visionGateWhy_;
  bool visionSim_ = false;
  bool visionExact_ = false;  // bench: analytic scan instead of the map (RLQP_BENCH_VISION_EXACT)
  bool visionTruePose_ = false;  // bench: ground-truth pelvis for the vision (RLQP_BENCH_VISION_TRUEPOSE)
  /** Body pose for the vision link ("" = pelvis): estimated, or the bench's ground truth. */
  sva::PTransformd visionPose(const std::string & body) const;
  /** Vision height from leg odometry (vision_leg_z, default on): MCWaiko's 6D z overshoots stair climbs in
   *  mc_mujoco (+5 to +13 cm over 12 cm). The loaded sole carrying the most weight keeps its height and the
   *  pelvis follows through the kinematics; visionDz_ is added to MCWaiko's z, x/y/yaw stay MCWaiko's. */
  void updateVisionZ();
  bool visionLegZ_ = true;
  int visionAnchor_ = -1;
  double visionAnchorZ_ = 0.0;
  double visionDz_ = 0.0;
  int visionWarn_ = 0;
  Eigen::VectorXd visionScan_ = Eigen::VectorXd::Zero(325);
  /** held_joints {name: target}: the controller holds these joints whatever the policy outputs (the vision
   *  student trains with HEAD_P held at 25 deg), reached at held_joint_rate rad/s from the arming posture.
   *  Applied to the command only: the policy still sees its own raw output as last action, as in training. */
  struct HeldJoint { int i; double target; double cur; bool init; };
  std::vector<HeldJoint> heldJoints_;
  double heldRate_ = 0.5;
  void applyHeldJoints();
  /** Head on a policy switch (Leo 2026-11-20): while disarmed, HEAD_P moves at head_rate rad/s to the new slot's
   *  head (its held_joints HEAD_P, else q_zero); ARM is refused until it is there. The vision slot (first
   *  obs_format 12) also refuses ARM without a fresh map. */
  int headIdx_ = -1;
  bool headRampOn_ = false;
  double headRampCur_ = 0.0, headRampTarget_ = 0.0, headRate_ = 0.1;
  int visionSlot_ = -1;
  size_t visionPrevSlot_ = size_t(-1);  // slot before the vision checkbox; unset: vision_fallback_index
  bool visionRecord_ = false;
  void startHeadRamp();
  void rampHeadDisarmed();
  double headMeasured() const;
  std::string armBlocker();
  void tryArm();
  void visionToggle();
  double benchGuiVision_ = 0.0, benchArmTry_ = -1e9;
  /** obs_format 10: both soles' 6-axis wrenches, same filter, history HISTORY_SIZE. */
  bool footWrenchInit_ = false;
  Eigen::Matrix<double, 12, 1> footWrenchLP_ = Eigen::Matrix<double, 12, 1>::Zero();
  std::array<Eigen::Matrix<double, 12, 1>, 5> footWrenchHist_{};

  /** First-order low-pass on the position target sent to the QP, `action_filter_hz`
   *  per policy (0, the default, is off). The real robot holds a 5.5 Hz limit cycle
   *  at rest after walking (2026-10-15 logs): the policy's action and the joints
   *  oscillate together, the joints 1.7x the target. Applied after the executed
   *  action is fed back, so the observation keeps the raw action training saw. */
  double actionFilterHz_ = 0.0;
  double actionFilterHzOverride_ = -1.0;  ///< GUI value, survives policy reloads; -1 = yaml
  bool qFiltInit_ = false;
  Eigen::VectorXd qFilt_;

  // =========================================================================
  // Gait phase clock (V4 observation only)
  // =========================================================================
  //
  // mjlab drives the gait with an open-loop clock and feeds its phase to the
  // policy, so this has to reproduce that clock exactly or the network sees a
  // channel it never trained against. Mirrors mdp.rewards.gait_phase_tracking:
  // phase advances by dt/period each policy step and wraps into [0, 1); the
  // right foot is the left shifted by 0.5; the clock FREEZES while the
  // commanded speed is below gaitCommandThreshold_; the period interpolates
  // linearly from gaitPeriodSlow_ at that threshold to gaitPeriodFast_ at
  // gaitCommandRef_; and the block is scaled by an amplitude ramping 0 -> 1
  // over [0, gaitCommandThreshold_], so it goes flat at zero command instead of
  // freezing on whatever encoding the clock happened to stop on. A frozen but
  // nonzero encoding is indistinguishable from an active gait to the network.
  double gaitPhase_value_ = 0.0;
  double gaitPeriodSlow_ = 2.0;
  double gaitPeriodFast_ = 1.1;
  double gaitCommandThreshold_ = 0.1;
  double gaitCommandRef_ = 0.7;

  /** @brief Advance the gait clock one policy step and refresh gaitPhase_[0]. */
  void gaitPhaseStep();

  /**
   * @brief Config key: velocity_action (default false).
   *
   * Selects which mjlab action/actuator contract this policy was trained
   * against -- they are NOT interchangeable:
   *
   * - false (default, policies 0-3): position action (mjlab
   *   FiniteDifferencePdActuator). q_rl = q_zero + currentActionScaled is
   *   recomputed fresh every policy step; updateRawTorqueRatio()/
   *   projectTorqueFeasible() reconstruct the velocity feedforward by
   *   finite-differencing consecutive q_rl targets, exactly as the training
   *   actuator does.
   * - true (policy 4, "hippolyte's velocity policy"): velocity action
   *   (mjlab JointVelocityAction + IdealPdActuator). q_rl = measured joint
   *   position + currentActionScaled * policyStepSize -- the actuator's own
   *   pos_target update, reseeded from the real robot state every policy
   *   step rather than integrated from its own previous value. qdTarget_ is
   *   currentActionScaled directly: the actuator's vel_error uses
   *   cmd.velocity_target raw and independently of how pos_target is built,
   *   so no finite difference and no torque-feasibility projection (a
   *   position-action-only concept) apply here.
   */
  bool velocityAction_ = false;
  /** @brief Ecrire qdTarget_ comme refVel de la PostureTask.
   *
   *  Par defaut: uniquement pour les politiques velocity_action. Ce writer a
   *  ete rendu inconditionnel le 2026-09-11 et applique a TOUTES les entrees,
   *  alors que sa justification ne vaut que pour velocity_action -- la ou
   *  qdTarget_ EST l'action du reseau. Pour une politique position_action c'est
   *  une difference finie filtree, et Leo a constate que ca ne marche pas du
   *  tout sur le robot reel.
   *
   *  Surchargeable par la cle posture_ref_vel du bloc de la politique. */
  bool postureRefVel_ = false;

  /** @brief Is the CBF-QP layer active? (read by utils::run_rl_state) */
  bool useQP() const noexcept { return useQP_; }

  /** @brief Live PostureTask stiffness (tunable from the GUI), 0 if absent. */
  double postureTaskStiffness();


  // =========================================================================
  // Torque-feasibility projection (mirrors mjlab FiniteDifferencePdActuator)
  // =========================================================================
  //
  // Clamps the position target so the PD it feeds can never demand more than
  // ratio * effort_limit:
  //
  //   v_term = kd * (qd* - qdot)
  //   q* in [ q + (-budget - v_term)/kp , q + (budget - v_term)/kp ]
  //
  // The interval always has width 2*budget/kp > 0; the velocity term shifts it
  // rather than shrinking it, and when the velocity error alone would blow the
  // budget the whole interval sits on one side of q -- the projection then
  // commands the joint *back*, which is what the effort clamp was doing
  // implicitly anyway.
  //
  // Why it belongs here and not only in training: the policy learned on a plant
  // that projects. Without it the controller is a different plant, and the gap
  // shows up in transients, where demand peaks (a deterministic rollout of the
  // abl7 checkpoint read a max ratio of 234 against a steady-state mean of 0.27).
  //
  // qd* is NOT the measured velocity: it is the EMA-filtered finite difference
  // of the position target, exactly as the actuator computes it --
  //   raw   = clamp((q*_k - q*_{k-1}) / dt, +/- vel_target_limit)
  //   qd*_k = alpha * qd*_{k-1} + (1 - alpha) * raw
  // With alpha = 0.8 this carries state, which is why the policy is also given
  // an action history: nothing else in the observation reveals it.
  double torqueFeasibilityRatio_ = -1.0; ///< <= 0 disables the projection.
  double velTargetFilterAlpha_ = 0.0;
  Eigen::VectorXd effortLimit_;
  Eigen::VectorXd velTargetLimitPerJoint_; ///< Per-joint clamp used by the projection only (the scalar velTargetLimit_ below is the older feedforward clamp, kept separate on purpose).

  /**
   * @brief Anti-windup bound on the integrated position target, effort_limit/kp.
   *
   * Mirrors IdealPdActuator's `max_dev = force_limit / stiffness` clamp. A
   * free-running integral of the velocity command drifts without bound once the
   * joint saturates and stops tracking it, so the training actuator pins
   * pos_target to within this distance of the MEASURED position. That bound is
   * what makes the integral form usable at all -- without it the target runs
   * away (observed as the waddle, then divergence).
   *
   * It is the position error whose proportional term alone spends the whole
   * torque budget: 120/20000 = 6 mrad on CROTCH_P, 70/20000 = 3.5 mrad on the
   * knee, against 2 mrad of travel per policy step at 0.2 rad/s. Below
   * saturation it is inactive, so consecutive targets still differ by exactly
   * velocity*policyStepSize and the commanded velocity stays recoverable by
   * differencing -- which is what the QP path depends on.
   *
   * Zero (or negative) entries mean the policy declared no effort_limit for
   * that joint; the clamp is then skipped rather than pinning the target to
   * the measurement.
   */
  Eigen::VectorXd maxTargetDev_;
  Eigen::VectorXd qdTarget_;    ///< Filtered velocity target (qd*).
  Eigen::VectorXd qTargetPrev_; ///< Previous *raw* position target, for the finite difference.
  bool projInitialized_ = false; ///< False until the first target seeds qTargetPrev_.
  Eigen::VectorXd rawTorqueRatio_; ///< |tau_raw| / effort_limit, current step.

  // Upstream PostureTask filter, `posture_filter_stiffness` per policy.
  //
  // Training puts the QP's PostureTask BEFORE the finite difference and the
  // projection (finite_difference_pd_actuator.py:308) -- the mc_rtc PostureTask
  // is downstream of both, so that ordering only exists here if we integrate it
  // ourselves. Without it qd* is the finite difference of the RAW target, which
  // for this policy jumps ~20 action units a step, saturates
  // vel_target_limit_per_joint and shoves the projection window ~0.3 rad off the
  // measurement -- the runaway described on qTargetPrev_ below, reached from the
  // other side. 0 disables it: index 0 trained with no filter at all.
  double postureFilterK_ = 0.0;
  Eigen::VectorXd postureQ_;  ///< Filter state, position.
  Eigen::VectorXd postureQd_; ///< Filter state, velocity.
  bool postureFilterInit_ = false;

  /** @brief Second-order posture filter, semi-implicit, `n` substeps of
   *  policyStepSize/n. Returns qCmd unchanged when the policy declares no
   *  posture_filter_stiffness. */
  Eigen::VectorXd applyPostureFilter(const Eigen::VectorXd & qCmd);

  // Velocity damper, `velocity_damper_di` per policy. mjlab runs it between the
  // qd* estimate and the torque projection (finite_difference_pd_actuator.py:377)
  // and it is NOT optional for the observation: _executed_position_target is
  // allocated unconditionally, so executed_action reads the POST-damper target
  // even when the projection is off. Under the QP mc_rtc's KinematicsConstraint
  // covers the command side, but nothing covered the observation, and the bypass
  // path had no damper at all.
  //
  // joint_limits must be mjlab's mj_model.jnt_range, not mc_rtc's -- the damper's
  // zone is a fraction of the range, so a different range is a different plant.
  // Declared in the yaml rather than read from the robot so the two cannot drift
  // apart silently.
  double damperDi_ = 0.0;
  double damperDs_ = 0.0;
  double damperVelPercent_ = 0.9;
  Eigen::VectorXd jointLower_, jointUpper_, velLimit_;

  /** @brief Apply the posture task gains for the current policy. */
  void applyPostureMode();

  // Posture pass-through, `posture_passthrough` per policy. The QP here is
  // kinematic, so the task's 2nd order is a stage training does not have:
  // q* -> [task + QP] -> q_out -> PD, against q* -> PD.
  //
  // Under TVM, PostureFunction is an IdentityFunction over qJoints and refAccel
  // sets normalAcceleration_ = -acc, so the QP row reads
  // q̈ = -Kp f - Kv ḟ + refAccel: additive, and zero gains leave q̈ = refAccel.
  //
  // SIZE TRAP: mc_tasks::PostureTask::refAccel asserts nrDof, the TVM function
  // asserts its own size, and on a floating base those differ by 6. Both are
  // compiled out in RelWithDebInfo, so a nrDof vector silently resizes
  // refAccel_ and corrupts the function -- that is what blew the robot up on
  // 2026-08-18. The function size is the correct one; a Debug build will trip
  // the mc_tasks assert, which is an mc_rtc inconsistency worth reporting.
  bool posturePassthrough_ = false;
  double postureAccelMax_ = 200.0;
  // Despite the name, this now guards THREE writers of refVel/refAccel --
  // setPostureRefAccel (posturePassthrough_), setPostureFeedforward
  // (postureFeedforward_), and setPostureRefVel (the plain default path,
  // refVel only) -- so that whichever one ran, the disarm branch in run()
  // and the mode switch in applyPostureMode() know there is something to
  // zero back out.
  bool postureRefAccelWritten_ = false;

  // Feedforward on the 2nd-order task. Gains alone are pure feedback, so the
  // task lags any moving target by 1/sqrt(K) and, worse, low-passes it at
  // sqrt(K) rad/s -- 40 here. Feeding the commanded trajectory's own qd* and
  // qdd* alongside makes the QP row q_ddot = qdd* + K(q* - q) + Kv(qd* - qd):
  // the gains only correct error, and a target the policy slews smoothly is
  // tracked without lag. mc_tvm::PostureFunction already composes it that way
  // (velocity_ -= refVel_, normalAcceleration_ = -refAccel).
  //
  // Off by default: qd*/qdd* are finite differences, so they amplify tremor by
  // 1/dt and 1/dt^2. Worth having only for a policy trained with the smoothness
  // penalties -- on a shaky one it makes things worse, not better.
  bool postureFeedforward_ = false;
  bool ffInit_ = false;
  Eigen::VectorXd ffPrevQ_, ffVel_, ffPrevVel_, ffAcc_;

  // Experimental ablation: hide the QP's own computed velocity from
  // mc_mujoco, sending position only (alpha_ref = 0 in MjRobot::sendControl's
  // PD). NOT a straight zero-out of robot().mbc().alpha -- the solver's own
  // OpenLoop integration uses that same storage as its state from one tick to
  // the next, so restoreQPVelocity()/zeroAlphaOut() shuttle the true value
  // through alphaOutShadow_ across ticks instead. See run(). Off by default,
  // config key qp_zero_vel_out, simulation-only for now.
  bool qpZeroVelOut_ = false;
  Eigen::VectorXd alphaOutShadow_;

  /** @brief Put back the velocity zeroAlphaOut() hid from mc_mujoco last
   *  tick, before the solver integrates from it again. Must run before
   *  mc_control::fsm::Controller::run(). */
  void restoreQPVelocity();

  /** @brief Stash this tick's true QP-computed velocity into
   *  alphaOutShadow_ and zero robot().mbc().alpha so mc_mujoco's PD sees no
   *  velocity feedforward. Must run after
   *  mc_control::fsm::Controller::run(). */
  void zeroAlphaOut();

  // -1 = auto (whatever stiffness() derives as 2*sqrt(K)); >= 0 = explicit
  // override, config key posture_damping. Kept as a member, not applied once
  // and forgotten, because stiffness() resets damping as a side effect every
  // time it runs -- see applyPostureDampingOverride().
  double postureDampingOverride_ = -1.0;

  /** @brief Reapply postureDampingOverride_ after any pt->stiffness(...)
   *  call, which resets damping to 2*sqrt(K) as a side effect and would
   *  otherwise silently drop the override. No-op if postureDampingOverride_
   *  is the -1 sentinel (auto). */
  void applyPostureDampingOverride(mc_tasks::PostureTaskPtr & pt);

  /** @brief Dofs the posture function spans: nrDof minus the floating base. */
  int postureDofOffset() const;

  /** @brief Write qdTarget_ as refVel, every tick, unconditionally (the plain
   *  default path -- no posture_passthrough/posture_feedforward involved).
   *  qdTarget_ is already the exact commanded velocity for velocity_action
   *  policies (utils.cpp run_rl_state, no finite difference) and the
   *  EMA-filtered finite difference of the target for position_action ones
   *  (NewRLQPController::updateRawTorqueRatio). Harmless under
   *  posturePassthrough_ (damping is zeroed there, so the Kv*(refVel-qdot)
   *  term it feeds is inert) and overwritten by setPostureFeedforward() when
   *  postureFeedforward_ is on (that path owns refVel with its own, richer
   *  qd-star / qdd-star pair). Sets postureRefAccelWritten_ so the existing disarm path
   *  zeroes it back out -- see run(). */
  void setPostureRefVel(mc_tasks::PostureTaskPtr & pt);

  /** @brief refAccel = 2 (q* - q_out - dq_out T) / T^2, clamped, T floored at
   *  3 ticks -- the receding-horizon deadbeat diverges at T == dt. */
  void setPostureRefAccel(mc_tasks::PostureTaskPtr & pt);

  /** @brief Refresh the velocity and acceleration feedforward from finite
   *  differences of q_rl, once per policy step (q_rl is a staircase when
   *  policyStepSize > timeStep). */
  void updatePostureFeedforward();

  /** @brief Write the feedforward as refVel and refAccel, gains kept. */
  void setPostureFeedforward(mc_tasks::PostureTaskPtr & pt);

  /** @brief Clamp qd* to vel_percent * velocity_limits and project the target
   *  into the joint-limit safe region, as mjlab's _apply_velocity_damper does.
   *  No-op when the policy declares no velocity_damper_di. */
  Eigen::VectorXd applyVelocityDamper(const Eigen::VectorXd & qTarget);

  /**
   * @brief Advance qd*, compute the raw-torque ratio and push it into rawTorque_.
   *
   * Must run once per inference, on the RAW target, BEFORE projectTorqueFeasible
   * and regardless of use_QP -- the V5 network was trained with this channel and
   * will read garbage without it. Splitting it out of the projection is also what
   * keeps qTargetPrev_ fresh across a QP interlude: the projection used to be the
   * only writer, so it had to drop its seed on the way out.
   *
   * The ratio is the pre-clamp demand of the training PD:
   *   ratio_i = |kp_i (q*_i - q_i) + kd_i (qd*_i - qdot_i)| / effort_limit_i
   * evaluated on the raw target, which is what mjlab's actuator peak-holds over
   * the substeps between two policy steps.
   *
   * KNOWN APPROXIMATION: abl15 trained with decimation 2 (sim 0.0025 s, policy
   * 0.005 s), so its channel is the max over TWO substeps; this is a single
   * evaluation at the policy boundary. A max over two samples is >= either one,
   * so the controller feeds a slightly LOW ratio -- conservative in the sense
   * that it never invents demand, but it is not bit-exact. On the real robot
   * mc_rtc's dt equals the policy step, so there is no second sample to take.
   */
  void updateRawTorqueRatio(const Eigen::VectorXd & qTarget);

  /**
   * @brief Project @p qTarget onto the torque-feasible interval.
   * @return the projected target; unchanged when the projection is disabled.
   * @pre updateRawTorqueRatio() ran this step: qd* is read, not recomputed.
   */
  Eigen::VectorXd projectTorqueFeasible(const Eigen::VectorXd & qTarget);

  // =========================================================================
  // Policy / timing
  // =========================================================================

  /**
   * @brief Policy inference period in seconds.
   *
   * The policy runs once every policyStepSize seconds. Between inference steps,
   * q_rl is held constant while the PD torque is recomputed at every controller
   * timestep using fresh joint state (equivalent to a real onboard PD loop).
   */
  double policyStepSize;

  /**
   * @brief Ordered joint names that correspond to the policy's action vector.
   *
   * Loaded from config ref_joint_order. May be a subset of jointNames if the
   * policy does not control all joints (e.g. fingers excluded).
   */
  std::vector<std::string> refJointOrderRLAction;

  /**
   * @brief Maps action vector index → mc_rtc joint index (jointNames).
   *
   * actionToDofMap[j] = i means policy output j controls jointNames[i].
   * Size: action space dimension.
   */
  std::vector<int> actionToDofMap;

  /**
   * @brief Maps mc_rtc joint index → RL framework joint index.
   *
   * mcRtcToRLFrameworkJointMap[i] = j means jointNames[i] corresponds to
   * position j in the RL observation/action joint ordering (from q0 config keys).
   * Size: nbActuatedJoints.
   */
  std::vector<int> mcRtcToRLFrameworkJointMap;

  // =========================================================================
  // Policy management
  // =========================================================================

  /** @brief Index of the currently active policy (indexes into policy_path list). */
  size_t currentPolicyIndex = 0;
  /// Observation layout, from `obs_format`. Defaults to currentPolicyIndex, so
  /// the switch in utils.cpp keeps its historical meaning; declare it when a
  /// slot reuses another slot's network format.
  size_t obsFormat_ = 0;
  /// Stiffness typed into the GUI, -1 when untouched. Wins over the yaml so
  /// applyPostureMode() cannot silently undo it mid-experiment.
  double postureStiffnessOverride_ = -1.0;
  /// Auto-disarm above this measured joint velocity (rad/s), 0 = off. A runaway
  /// reaches saturation in ~400 ms, faster than an operator can react.
  double runawayDisarmVel_ = 0.0;
  double runawayDisarmRatio_ = 0.0; // > 0: disarm when a joint exceeds this fraction of its URDF velocity limit

  /** @brief ONNX runtime wrapper for running policy inference. */
  std::unique_ptr<RLPolicyInterface> rlPolicy;

  /** @brief Utility helpers for FSM state lifecycle and observation building. */
  utils utilsClass;

  /** @brief Policy engaged? False until the operator arms it from the GUI.
   *
   * Loading the controller and running the policy are deliberately separate on
   * real hardware. While disarmed nothing calls the policy and nothing writes
   * the posture target, so the PostureTask keeps holding the posture mc_rtc
   * captured at reset -- the robot stands where the operator left it, under QP,
   * for as long as they want. Arming is what runs start_rl_state (measured-
   * posture hold, then ramp to q_zero) and starts inference.
   *
   * Public because the Initial state reads and sets it.
   */
  bool policyArmed_ = false;
  /** @brief Banc autonome, simulation seulement : delai d'armement en secondes.
   *  0 (defaut) desactive tout. Voir run(). */
  double benchAutoArm_ = 0.0;
  /** @brief Vrai seulement si le programme hote est mc_mujoco. */
  bool benchInSimulation_ = false;
  double benchElapsed_ = 0.0;
  Eigen::Vector3d benchVelocity_ = Eigen::Vector3d::Zero();
  /** @brief Banc, simulation seulement : retard de la cible (RLQP_BENCH_DELAY_MS). */
  int benchDelaySteps_ = 0;
  std::deque<Eigen::VectorXd> benchDelayBuf_;
  Eigen::VectorXd benchQSend_;  ///< Delayed target, when benchDelaySteps_ > 0
  double benchVelStart_ = 0.0;  ///< Seconds after arming before benchVelocity_ applies
  std::vector<double> benchStopX_;  ///< Pelvis x where the bench command stops (RLQP_BENCH_STOP_X)
  double benchStopS_ = 2.0;
  double benchVelDur_ = -1.0;
  std::vector<std::pair<double, Eigen::Vector3d>> benchVelSeq_;  // RLQP_BENCH_VEL_SEQ
  double benchStopUntil_ = -1.0;
  size_t benchStopNext_ = 0;

private:
  mc_rtc::Configuration config_;

  /** @brief Register data entries visible in mc_log_ui. */
  void addLog();
  /** @brief Register GUI elements visible in RViz and mc_mujoco. */
  void addGui();

  /** @brief Abort if no floating-base observer made it into the pipeline. */
  void checkFloatingBaseObserver();

  /** @brief Load robot parameters (gains, action scale, q0) from config. */
  void initializeRobot();

  /** @brief Install the constraints needed by the QP backend. */
  void configureSolverConstraints();

  /** @brief Load and validate the ONNX policy, build joint mappings. */
  void configRL();

  /** @brief Instantiate rlPolicy and initialize observation buffers. */
  void initializeRLPolicy();

   /**
   * @brief Apply RL torques directly, bypassing the QP (useQP=false mode).
   *
   * Computes τ = Kp*(q_rl - q) - Kd*q̇ and writes it to robot().mbc().jointTorque.
   * @return true if bypass was applied, false if QP should run instead.
   */
  bool byPassQPControl();
  bool useQP_ = true; ///< Route torques through CBF-QP (true) or apply directly (false)











  /** @brief Read joystick via datastore and apply velocity ramp to currentVelCmd_. */
  void updateVelocityCommand();

  // --- Joystick / velocity command ---
  double maxVelX_          = 0.6;
  double maxVelY_          = 0.4;
  double maxYawCmd_        = 0.7;
  double joystickDeadZone_ = 0.05;
  double velRampRate_      = 0.5; ///< m/s per second rate limit on velocity command
  double velTargetLimit_   = 8.0; ///< rad/s clamp on the finite-difference velocity feedforward (training actuator velocity_target_limit)
  bool   useJoystick_      = true;
  /** @brief Gamepad from another PC (joystick_udp_port in the global config, 0 = off). Once a packet has arrived it
   *  replaces the local plugin; a stream older than joystick_udp_timeout [s] centres the sticks (ramped stop). */
  JoystickUdp joyUdp_;
  double joyUdpTimeout_ = 0.5;

  /** @brief Detect foot touchdown from the ankle F/T sensors (RHPS1_MuJoCo's
   * rf_force/lf_force sites, see RHPS1main.xml) and record the ankle body
   * velocity at the instant of impact. Config key log_impact_vel -- present
   * in the yaml since the project's first commit but never wired up until
   * now. Rising-edge detection on Fz with hysteresis so noise around the
   * threshold does not retrigger it mid-stance. */
  void updateImpactVelocity();

  // --- Impact velocity logging ---
  bool   logImpactVel_          = false; ///< config: log_impact_vel
  double impactForceThreshold_  = 30.0;  ///< N on Fz, rising edge = touchdown. config: impact_force_threshold
  double impactForceHysteresis_ = 0.5;   ///< falling-edge threshold = ratio * impactForceThreshold_. config: impact_force_hysteresis_ratio
  bool   leftFootContact_       = false;
  bool   rightFootContact_      = false;
  double leftFootForceZ_        = 0.0;   ///< last-read Fz, logged raw to help pick impactForceThreshold_
  double rightFootForceZ_       = 0.0;
  Eigen::Vector3d leftFootImpactVel_  = Eigen::Vector3d::Zero(); ///< world-frame linear velocity of L_ANKLE_P_LINK at last touchdown; holds between impacts
  Eigen::Vector3d rightFootImpactVel_ = Eigen::Vector3d::Zero();

  /** @brief Log warnings when joint position/velocity/torque limits are exceeded. */
  void computeLimits();
  bool printLimits_ = true;

  std::string robotName_;
  
  // --- CBF-QP constraint parameters ---
  double velPercent_ = 0.95; // Percentage of the max velocity taking account in the joint velocity constraint.
  double dsPercent_ = 0.01; // Percentage of the max joint range taking account in the joint position limit constraint.
  double diPercent_ = 0.1; // Doesn't matter since di > ds. This variable is not used in the constraint dynamics.

  // --- CBF Gains ---
  // More details are explained in the paper cf. Readme.md. 
  // Must be tuned depending on the robot.
  double zeta_jointLimit_ = 1.2;
  double lambda_jointLimit_ = 100.0; // Same gain for joint position limits and velocity limits. 
  double zeta_selfCollision_ = 1.2;
  double lambda_selfCollision_ = 10.0; 

  // --- PD gains ---
  double pdGainsRatio_ = 1.0;
  Eigen::VectorXd kp_;      ///< Active proportional gains = pdGainsRatio_ * kpBase_
  Eigen::VectorXd kd_;      ///< Active derivative gains   = sqrt(pdGainsRatio_) * kdBase_
  Eigen::VectorXd kpBase_;  ///< Nominal Kp from config
  Eigen::VectorXd kdBase_;  ///< Nominal Kd from config

  // --- Policy ---
  std::vector<std::string> policyPaths_; ///< Paths to ONNX files (one per policy index)
  std::map<std::string, double> q0_map_; ///< Raw q0 map used to build mcRtcToRLFrameworkJointMap
};
