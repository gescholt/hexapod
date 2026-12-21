// MuJoCo software-in-the-loop adapter for Vitor's full firmware controller.
//
// Links hexapod::controller_portable (every Arduino-free source under
// firmware/openrb150/src, chosen by the exclusion list in its CMakeLists.txt)
// and steps controller::ControllerCore once per control tick, exactly as the
// ROS 2 SIL adapter does (robot_ros_simulation/hexapod_controller_ros/src/
// ros2_control_sil_adapter.cpp, sample() and publish()). MuJoCo supplies the
// joint feedback, the RC/safety inputs and the Jetson motion intent; the
// controller returns the joint goals. Nothing in firmware/ is modified.
//
// Joint arrays are in joint-index order leg * 3 + joint (coxa, femur, tibia),
// in the firmware's servo angle convention (dxl::ServoMap), radians.

#include <stdint.h>
#include <string.h>

#include "config/config_schema.h"
#include "controller/controller_core.h"
#include "dxl/servo_map.h"

namespace {

constexpr uint32_t kConfigRevision = 1;  // as in the ROS 2 SIL adapter

struct Core {
  config::RobotConfig cfg;
  bool cfg_valid = false;
  controller::ControllerCore core;
  controller::RobotCommand cmd;
  dxl::ServoMap* map = nullptr;
  uint32_t now_ms = 0;
  // Safety inputs (SilSafetyState in the ROS adapter).
  bool rc_seen = false, rc_kill = true, rc_armed = false, rc_autonomy = false;
  bool host_estop = false;
  uint16_t battery_mv = 12000;
  // Jetson motion intent with an expiry, like motion_expires_.
  protocol::MotionIntent motion{};
  uint32_t motion_expires_ms = 0;
  bool motion_valid = false;
  uint32_t motion_seq = 0;
};

}  // namespace

extern "C" {

void* hc_create() {
  Core* c = new Core();
  config::defaultRobotConfig(c->cfg);
  c->cfg_valid = config::validateRobotConfig(c->cfg);
  c->map = new dxl::ServoMap(c->cfg);
  c->core.reset();
  return c;
}

void hc_destroy(void* h) {
  Core* c = static_cast<Core*>(h);
  delete c->map;
  delete c;
}

int hc_config_valid(void* h) { return static_cast<Core*>(h)->cfg_valid ? 1 : 0; }

void hc_set_safety(void* h, int rc_seen, int rc_kill, int rc_armed, int autonomy,
                   int host_estop, int battery_mv) {
  Core* c = static_cast<Core*>(h);
  c->rc_seen = rc_seen != 0;
  c->rc_kill = rc_kill != 0;
  c->rc_armed = rc_armed != 0;
  c->rc_autonomy = autonomy != 0;
  c->host_estop = host_estop != 0;
  c->battery_mv = static_cast<uint16_t>(battery_mv);
}

// SET_MOTION as the Jetson sends it: twist normalised to [-1, 1] in the
// operator command frame (forward, left, yaw CCW); valid for `validity_ms`.
void hc_set_motion(void* h, int gait, int body_height_mm, int stride_mm,
                   int step_height_mm, int duty_x255, int speed_x255, float vx,
                   float vy, float wz, const float* pose6, int validity_ms) {
  Core* c = static_cast<Core*>(h);
  protocol::MotionIntent m{};
  m.seq = ++c->motion_seq;
  m.gait = static_cast<uint8_t>(gait);
  m.body_height_mm = static_cast<uint16_t>(body_height_mm);
  m.stride_len_mm = static_cast<uint16_t>(stride_mm);
  m.step_height_mm = static_cast<uint16_t>(step_height_mm);
  m.duty_x255 = static_cast<uint8_t>(duty_x255);
  m.speed_x255 = static_cast<uint8_t>(speed_x255);
  m.twist_vx = vx;
  m.twist_vy = vy;
  m.twist_wz = wz;
  if (pose6 != nullptr) {
    m.pose_x_mm = pose6[0];
    m.pose_y_mm = pose6[1];
    m.pose_z_mm = pose6[2];
    m.pose_roll = pose6[3];
    m.pose_pitch = pose6[4];
    m.pose_yaw = pose6[5];
  }
  c->motion = m;
  c->motion_valid = true;
  c->motion_expires_ms = c->now_ms + static_cast<uint32_t>(validity_ms);
}

// One control tick. q_fb: present joint angles (rad). Writes q_goal (rad) and
// clamped flags for every joint the controller commanded, and
// info = {safety_state, fault_reason, command_source, motion_gate, goal_valid,
//         goals_complete}. Returns 1 when the goals should be sent to the
// servos (motion_gate && goal_valid && all 18 joints present), as publish()
// decides; otherwise the servos keep their last goal.
int hc_step(void* h, uint32_t dt_ms, const float* q_fb, float* q_goal,
            uint8_t* clamped, int* info) {
  Core* c = static_cast<Core*>(h);
  c->now_ms += dt_ms;

  controller::ControllerStepInput in{};
  in.config.robot = c->cfg;
  in.config.revision = kConfigRevision;
  in.config.valid = c->cfg_valid;
  in.config.persistent = false;
  in.state.config_ready = c->cfg_valid;
  in.state.battery.millivolts = c->battery_mv;
  in.state.battery.valid = true;
  in.state.battery.validity = controller::SnapshotValidity::Fresh;
  in.state.watchdog_fault = false;
  // Foot contacts are not fed yet: the snapshot stays Unknown, as in the ROS
  // adapter before its first contact message.

  in.state.dxl.servo_count = config::kNumServos;
  in.state.dxl.validity = controller::SnapshotValidity::Fresh;
  in.state.dxl.configured_servo_coverage = true;
  in.state.dxl.pose_known_mask = (1u << config::kNumServos) - 1u;
  in.state.dxl.config_revision = kConfigRevision;
  in.state.dxl.torque_off = !c->rc_armed;
  in.state.dxl.arming_ready = c->rc_armed;  // no torque transaction in sim
  in.state.dxl.hard_fault = false;
  for (uint8_t i = 0; i < config::kNumServos; ++i) {
    const config::ServoConfig& s = c->cfg.servos[i];
    const uint8_t j = static_cast<uint8_t>(s.leg * config::kJointsPerLeg + s.joint);
    const dxl::JointCommand t = c->map->angleToTick(s.leg, s.joint, q_fb[j]);
    if (t.unmapped) return -1;
    dxl::ServoStatus& st = in.state.dxl.servos[i];
    st.id = s.id;
    st.present_position = t.tick;
    st.torque_enabled = c->rc_armed;
    st.ok = true;
  }

  in.intent.rc.ever_seen = c->rc_seen;
  in.intent.rc.kill = c->rc_kill;
  in.intent.rc.armed = c->rc_armed;
  in.intent.rc.failsafe = c->rc_seen && c->rc_kill;
  in.intent.rc.autonomy_enabled = c->rc_autonomy;
  in.intent.host_estop = c->host_estop;
  in.intent.features.jetson_control_enabled = true;
  if (c->motion_valid && c->now_ms <= c->motion_expires_ms) {
    in.intent.motion = c->motion;
    in.intent.jetson_heartbeat_received = true;
  }

  in.time.now_ms = c->now_ms;
  in.time.dt_ms = dt_ms;
  in.time.valid = true;

  c->core.step(in.state, in.intent, in.config, in.time, c->cmd);
  const controller::RobotCommand& cmd = c->cmd;

  bool found[config::kNumServos] = {};
  bool complete = cmd.goal_valid && cmd.goals.count == config::kNumServos;
  for (uint8_t g = 0; g < cmd.goals.count; ++g) {
    const gait::PipelineJoint& goal = cmd.goals.joints[g];
    if (goal.leg >= config::kNumLegs || goal.joint >= config::kJointsPerLeg) {
      complete = false;
      continue;
    }
    const uint8_t j = static_cast<uint8_t>(goal.leg * config::kJointsPerLeg + goal.joint);
    if (found[j]) {
      complete = false;
      continue;
    }
    found[j] = true;
    q_goal[j] = c->map->tickToAngle(goal.leg, goal.joint, goal.tick);
    clamped[j] = goal.clamped ? 1 : 0;
  }
  for (bool f : found) complete = complete && f;

  info[0] = static_cast<int>(cmd.safety_state);
  info[1] = static_cast<int>(cmd.fault_reason);
  info[2] = static_cast<int>(cmd.command_source);
  info[3] = cmd.motion_gate ? 1 : 0;
  info[4] = cmd.goal_valid ? 1 : 0;
  info[5] = complete ? 1 : 0;
  return (cmd.motion_gate && cmd.goal_valid && complete) ? 1 : 0;
}

}  // extern "C"
