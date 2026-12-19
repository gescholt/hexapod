// C ABI over the firmware's portable gait pipeline and contact estimator, for the
// MuJoCo simulation (sim/firmware.py loads it with ctypes).
//
// Built from firmware/openrb150/src (the same sources as the host-portable CMake
// target, hexapod::controller_portable) by sim/firmware.py's build(); nothing here
// re-implements firmware logic: the sim asks the firmware for joint goals and
// contact states exactly as the robot would compute them.
#include <stdint.h>
#include <string.h>

#include "config/config_schema.h"
#include "controller/command_frame.h"
#include "dxl/servo_map.h"
#include "gait/gait_pipeline.h"
#include "sensors/contact_estimator.h"

namespace {

struct Firmware {
  config::RobotConfig cfg;
  gait::GaitPipeline* pipeline = nullptr;
  dxl::ServoMap* map = nullptr;
  gait::PipelineOutput out;
  sensors::ContactEstimator contact;
};

}  // namespace

extern "C" {

void* hx_create() {
  Firmware* fw = new Firmware();
  config::defaultRobotConfig(fw->cfg);
  fw->pipeline = new gait::GaitPipeline(fw->cfg);
  fw->pipeline->configureFromConfig();
  fw->map = new dxl::ServoMap(fw->cfg);
  return fw;
}

void hx_destroy(void* h) {
  Firmware* fw = static_cast<Firmware*>(h);
  delete fw->pipeline;
  delete fw->map;
  delete fw;
}

void hx_set_gait(void* h, int gait) {
  static_cast<Firmware*>(h)->pipeline->setGait(static_cast<config::GaitId>(gait));
}

void hx_set_params(void* h, int body_height_mm, int stride_mm, int step_height_mm,
                   int duty_x255, int speed_x255) {
  static_cast<Firmware*>(h)->pipeline->setParams(
      static_cast<uint16_t>(body_height_mm), static_cast<uint16_t>(stride_mm),
      static_cast<uint16_t>(step_height_mm), static_cast<uint8_t>(duty_x255),
      static_cast<uint8_t>(speed_x255));
}

// Twist in the operator command frame (forward, left, yaw CCW; each -1..1), as
// SET_BODY_TWIST carries it; rotated into body frame B with the controller's
// own commandPlanarToBody, as ControllerCore does before the pipeline. The
// controller's command shaper (ramps, limits) is not in the loop.
void hx_set_twist(void* h, float forward, float left, float wz) {
  float bx = 0.0f, by = 0.0f;
  controller::commandPlanarToBody(forward, left, bx, by);
  static_cast<Firmware*>(h)->pipeline->setTwist(bx, by, wz);
}

// Body pose offset in the command frame (x forward, y left, mm; roll about
// forward, pitch about left, yaw; rad), converted like ControllerCore's
// commandPoseToBody.
void hx_set_body_pose(void* h, float x_mm, float y_mm, float z_mm, float roll,
                      float pitch, float yaw) {
  gait::BodyPose p;
  controller::commandPlanarToBody(x_mm, y_mm, p.x_mm, p.y_mm);
  controller::commandAttitudeToBody(roll, pitch, p.roll, p.pitch);
  p.z_mm = z_mm;
  p.yaw = yaw;
  static_cast<Firmware*>(h)->pipeline->setBodyPose(p);
}

void hx_reset_phase(void* h) { static_cast<Firmware*>(h)->pipeline->resetPhase(); }

void hx_seed_goal(void* h, int id, int present_tick) {
  static_cast<Firmware*>(h)->pipeline->seedGoal(static_cast<uint8_t>(id),
                                                static_cast<uint16_t>(present_tick));
}

// Advance by dt_ms. Writes 18 joint angles (rad, URDF-zero-relative, leg-major
// coxa/femur/tibia) after the servo map's travel clamp, 18 clamp flags, 6x3 foot
// targets (mm, body frame B: x right, y forward) and 6 leg flags (bit0 swing,
// bit1 reachable, bit2 clamped). Returns the number of mapped joints.
int hx_update(void* h, uint32_t dt_ms, float* q_rad, uint8_t* clamped, float* feet_mm,
              uint8_t* leg_flags) {
  Firmware* fw = static_cast<Firmware*>(h);
  fw->pipeline->update(dt_ms, fw->out);
  for (uint8_t k = 0; k < fw->out.count; ++k) {
    const gait::PipelineJoint& j = fw->out.joints[k];
    const int slot = 3 * j.leg + j.joint;
    if (slot < 0 || slot >= 18) continue;
    q_rad[slot] = fw->map->tickToAngle(j.leg, j.joint, j.tick);
    clamped[slot] = j.clamped ? 1 : 0;
  }
  for (int i = 0; i < config::kNumLegs; ++i) {
    feet_mm[3 * i + 0] = fw->out.legs[i].foot_x_mm;
    feet_mm[3 * i + 1] = fw->out.legs[i].foot_y_mm;
    feet_mm[3 * i + 2] = fw->out.legs[i].foot_z_mm;
    leg_flags[i] = fw->out.legs[i].flags;
  }
  return fw->out.count;
}

// Configure the firmware contact estimator: per-foot pressure baseline (raw
// counts), thresholds (proximity counts; pressure-delta counts) and the default
// ContactParams (two-sample debounce, release at half the touch threshold,
// 200 ms stale timeout). All six feet are enabled.
void hx_contact_configure(void* h, const int32_t* baseline, int near_thresh,
                          int touch_thresh, int load_thresh) {
  Firmware* fw = static_cast<Firmware*>(h);
  config::FootSensorCal cal[sensors::kNumFeet];
  for (uint8_t i = 0; i < sensors::kNumFeet; ++i) {
    cal[i].pressure_baseline = baseline[i];
    cal[i].near_thresh = static_cast<uint16_t>(near_thresh);
    cal[i].touch_thresh = static_cast<uint16_t>(touch_thresh);
    cal[i].load_thresh = static_cast<uint16_t>(load_thresh);
    cal[i].enabled = 1;
  }
  fw->contact.configure(cal, sensors::ContactParams{});
  fw->contact.reset();
}

// One foot sensor sample at now_ms (proximity counts, raw pressure counts).
void hx_contact_update(void* h, int leg, int proximity, int32_t pressure, int ok,
                       uint32_t now_ms) {
  sensors::FootSample s;
  s.proximity_raw = static_cast<uint16_t>(proximity);
  s.pressure_raw = pressure;
  s.ok = ok != 0;
  static_cast<Firmware*>(h)->contact.update(static_cast<uint8_t>(leg), s, now_ms);
}

void hx_contact_tick(void* h, uint32_t now_ms) {
  static_cast<Firmware*>(h)->contact.tickStaleness(now_ms);
}

// Published state per foot: states[6] (0..6 as in contact_state telemetry),
// pressure deltas[6], confidences[6].
void hx_contact_read(void* h, uint8_t* states, int32_t* deltas, uint8_t* confidence) {
  Firmware* fw = static_cast<Firmware*>(h);
  for (uint8_t i = 0; i < sensors::kNumFeet; ++i) {
    const sensors::LegContactState& f = fw->contact.foot(i);
    states[i] = static_cast<uint8_t>(f.state);
    deltas[i] = f.pressure_delta;
    confidence[i] = f.confidence;
  }
}

}  // extern "C"
