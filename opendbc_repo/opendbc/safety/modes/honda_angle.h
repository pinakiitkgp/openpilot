#ifndef SAFETY_MODES_HONDA_ANGLE_H
#define SAFETY_MODES_HONDA_ANGLE_H

// AnglePTM v3 direct-feedback profiles, adapted from Honda-ATM-Testing-pbm f182881d.
// All inputs go through normal Honda bus, length, checksum and rolling counter checks.
#define HONDA_ANGLE_RX_CHECKS(bus_id) \
  {.msg = {{0x6A2, (bus_id), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{0x6A4, (bus_id), 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{0x18F, (bus_id), 7, 100U, .max_counter = 3U, .ignore_quality_flag = true}, {0}, {0}}},

#define HONDA_PARAM_ANGLE 4096U
#define HONDA_ANGLE_MEAS_TIMEOUT_US 50000U
#define HONDA_ANGLE_MAX_LINEAR 5784  // 0.1 deg: the 500 deg published cap in linear units
#define HONDA_PARAM_ANGLE_PROFILE_SHIFT 13U
#define HONDA_PARAM_ANGLE_PROFILE_MASK 0xE000U  // bits 15:13: profile bits 2:0
#define HONDA_PARAM_ANGLE_PROFILE_HI 256U       // bit 8: profile bit 3, only with HONDA_PARAM_ANGLE
// the angle profile in an angle-mode param (bits 15:13 low, bit 8 high)
static uint16_t honda_angle_profile_of(uint16_t param_raw) {
  uint16_t profile = (param_raw & HONDA_PARAM_ANGLE_PROFILE_MASK) >> HONDA_PARAM_ANGLE_PROFILE_SHIFT;
  if (GET_FLAG(param_raw, HONDA_PARAM_ANGLE_PROFILE_HI)) {
    profile |= 8U;
  }
  return profile;
}

// x >= xs[0]: the only table (the jump threshold) starts at 0 m/s and its speed is clamped to at least 1 m/s
static float honda_angle_interp(const float *xs, const float *ys, int n, float x) {
  float ret = ys[n - 1];
  for (int i = 0; i < (n - 1); i++) {
    if (x < xs[i + 1]) {
      ret = ys[i] + ((ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]));
      break;
    }
  }
  return ret;
}

// the angle profiles' vehicle models (index = profile - 1), the same rows as opendbc car/honda/meps/angle_profiles.py
static const AngleSteeringParams HONDA_ANGLE_VM_PARAMS[] = {
  // measured on-center SR and understeer per platform, cautious side (angle_profiles.py); a platform shares a row only
  // when its limit stays within 0.90-1.00 of its own model (test_angle_profiles.py)
  {.slip_factor = -0.000782, .steer_ratio = 16.28, .wheelbase = 2.66},  // 1: HONDA_CRV_5G; HONDA_INSIGHT
  {.slip_factor = -0.000448, .steer_ratio = 14.99, .wheelbase = 2.70},  // 2: HONDA_CIVIC (Nidec)
  {.slip_factor = -0.000638, .steer_ratio = 16.0, .wheelbase = 2.70},   // 3: HONDA_CIVIC_BOSCH
  {.slip_factor = -0.00035, .steer_ratio = 17.81, .wheelbase = 3.00},   // 4: HONDA_ODYSSEY
  {.slip_factor = -0.00075, .steer_ratio = 18.01, .wheelbase = 3.18},   // 5: HONDA_RIDGELINE
  {.slip_factor = -0.001329, .steer_ratio = 17.47, .wheelbase = 2.82},  // 6: HONDA_PILOT
  {.slip_factor = -0.000973, .steer_ratio = 17.0, .wheelbase = 2.53},   // 7: HONDA_FIT
  {.slip_factor = -0.0008, .steer_ratio = 16.40, .wheelbase = 2.83},    // 8: HONDA_ACCORD (TVA angle build 0x15)
  {.slip_factor = -0.0006125, .steer_ratio = 15.435, .wheelbase = 2.78},  // 9: HONDA_ACCORD_9G (T2F EPS, declared: no CAN diagnostics)
  {.slip_factor = -0.00077, .steer_ratio = 16.79, .wheelbase = 2.75},    // 10: ACURA_RDX_3G (TJB carry build: angle from 0x18F)
  {.slip_factor = -0.00049, .steer_ratio = 17.38, .wheelbase = 2.75},    // 11: HONDA_CLARITY
};
#define HONDA_ANGLE_VM_PROFILES (sizeof(HONDA_ANGLE_VM_PARAMS) / sizeof(HONDA_ANGLE_VM_PARAMS[0]))

static bool honda_angle_vm_valid(uint16_t profile) {
  bool bosch = (safety_setup.honda_hw == HONDA_BOSCH) && !safety_setup.honda_bosch_radarless && !safety_setup.honda_bosch_canfd;
  bool nidec = safety_setup.honda_hw == HONDA_NIDEC;
  return (bosch && ((profile == 1U) || (profile == 3U))) ||
         (nidec && ((profile == 2U) || ((profile >= 4U) && (profile <= 7U)) || (profile == 11U)));
}

// a vehicle-model profile: the 3.6 m/s^2 angle, 0.1 deg (speed m/s, >= 1); 0 without a row
static float honda_angle_accel_limit_vm(float speed, uint16_t profile) {
  float lim = 0.0f;
  if (honda_angle_vm_valid(profile)) {
    const AngleSteeringParams params = HONDA_ANGLE_VM_PARAMS[profile - 1U];
    const float max_accel = ISO_LATERAL_ACCEL + (EARTH_G * AVERAGE_ROAD_ROLL);  // ~3.6 m/s^2
    const float curvature_factor = get_curvature_factor(speed, params);
    lim = get_angle_from_curvature(max_accel / (speed * speed), curvature_factor, params) * 10.0f;
  }
  return (lim < (float)HONDA_ANGLE_MAX_LINEAR) ? lim : (float)HONDA_ANGLE_MAX_LINEAR;
}

static void honda_angle_rx(const CANPacket_t *msg) {
  if (msg->addr == 0x158U) {
    const int speed = (msg->data[0] << 8) | msg->data[1];
    if (!safety.honda_angle_speed_seen) {
      for (int i = 0; i < 6; i++) {
        UPDATE_VEHICLE_SPEED((float)speed / 360.0f);
      }
    }
    UPDATE_VEHICLE_SPEED((float)speed / 360.0f);
    safety.honda_angle_speed_seen = true;
    safety.honda_angle_speed_ts = safety_ts;
  }
  if (msg->addr == 0x18FU) {
    // STEER_STATUS 4 is the EPS hard-press latch. Fail closed on any non-normal status.
    safety.honda_angle_eps_ready = (msg->data[4] >> 4U) == 0U;
    safety.honda_angle_eps_ts = safety_ts;
  }
  if (msg->addr == 0x6A4U) {
    // Layout 4, no angle fault, mode 1. Unknown and prototype builds cannot steer.
    safety.honda_angle_status_ready = ((msg->data[0] & 0xC3U) == 0x81U) &&
                                       ((msg->data[1] == 0x15U) || (msg->data[1] == 0x16U));
    safety.honda_angle_status_ts = safety_ts;
  }
  if (msg->addr == 0x6A2U) {
    bool aligned = GET_BIT(msg, 49U);
    if (aligned) {
      int lin = to_signed((msg->data[0] << 8) | msg->data[1], 16);
      if (!safety.honda_angle_aligned || (safety_get_ts_elapsed(safety_ts, safety.honda_angle_meas_ts) > HONDA_ANGLE_MEAS_TIMEOUT_US)) {
        for (int i = 0; i < 6; i++) {
          update_sample(&safety.angle_meas, lin);
        }
        safety.honda_angle_tracking = false;
      } else {
        update_sample(&safety.angle_meas, lin);
      }
    }
    safety.honda_angle_aligned = aligned;
    safety.honda_angle_meas_ts = safety_ts;
  }
}

static bool honda_angle_tx_violation(const CANPacket_t *msg) {
  static const AngleSteeringLimits RT_LIMITS = {.frequency = 100U};
  static const float V[9] = {0., 5., 8., 10., 12., 15., 20., 25., 30.};
  static const float JUMP[9] = {40., 40., 31., 25., 19., 10., 10., 10., 10.};
  const int target = to_signed((msg->data[0] << 8) | msg->data[1], 16);
  const bool standby = (msg->data[2] == 0x0DU) && (target == 0);
  bool violation = (msg->data[3] != 0U) || ((msg->data[4] & 0xC0U) != 0U) ||
                   (honda_compute_checksum(msg) != honda_get_checksum(msg));
  if (!standby) {
    violation |= msg->data[2] != 0x4CU;
    violation |= !(safety.controls_allowed || safety.controls_allowed_lateral);
    violation |= !safety.honda_angle_status_ready || (safety_get_ts_elapsed(safety_ts, safety.honda_angle_status_ts) > 100000U);
    violation |= !safety.honda_angle_aligned || (safety_get_ts_elapsed(safety_ts, safety.honda_angle_meas_ts) > HONDA_ANGLE_MEAS_TIMEOUT_US);
    violation |= !safety.honda_angle_speed_seen || (safety_get_ts_elapsed(safety_ts, safety.honda_angle_speed_ts) > 100000U);
    violation |= !safety.honda_angle_eps_ready || (safety_get_ts_elapsed(safety_ts, safety.honda_angle_eps_ts) > 100000U);

    const uint16_t profile = honda_angle_profile_of(safety_setup.current_safety_param);
    violation |= !honda_angle_vm_valid(profile);
    const float speed = safety_max_float(vehicle_speed_ms(safety.vehicle_speed.min) - 1.0f, 1.0f);
    const float lim = honda_angle_accel_limit_vm(speed, profile);
    const float jump = honda_angle_interp(V, JUMP, 9, speed);
    const float step = ((lim / 100.0f) < jump) ? (lim / 100.0f) : jump;
    const int step_can = (int)(step + 1.0f);
    const int lim_can = (int)(lim + 1.0f);
    const int hi = safety.honda_angle_tracking ? safety.desired_angle_last : safety.angle_meas.max;
    const int lo = safety.honda_angle_tracking ? safety.desired_angle_last : safety.angle_meas.min;
    violation |= safety_max_limit_check(target, hi + step_can, lo - step_can);
    violation |= safety_max_limit_check(target, lim_can, -lim_can);
    violation |= rt_angle_rate_limit_check(RT_LIMITS);
  }
  safety.desired_angle_last = target;
  safety.honda_angle_tracking = !violation && !standby;
  return violation;
}
#endif
