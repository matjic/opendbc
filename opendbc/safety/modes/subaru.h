#ifndef SAFETY_MODES_SUBARU_H
#define SAFETY_MODES_SUBARU_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/subaru_common.h"

#define SUBARU_STEERING_LIMITS_GENERATOR(steer_max, rate_up, rate_down)               \
  {                                                                                   \
    .max_torque = (steer_max),                                                        \
    .max_rt_delta = 940,                                                              \
    .max_rate_up = (rate_up),                                                         \
    .max_rate_down = (rate_down),                                                     \
    .driver_torque_multiplier = 50,                                                   \
    .driver_torque_allowance = 60,                                                    \
    .type = TorqueDriverLimited,                                                      \
    /* the EPS will temporary fault if the steering rate is too high, so we cut the   \
       the steering torque every 7 frames for 1 frame if the steering rate is high */ \
    .min_valid_request_frames = 7,                                                    \
    .max_invalid_request_frames = 1,                                                  \
    .min_valid_request_rt_interval = 144000,  /* 10% tolerance */                     \
    .has_steer_req_tolerance = true,                                                  \
  }

#define MSG_SUBARU_Brake_Status          0x13cU
#define MSG_SUBARU_Cruise_Buttons        0x146U
#define MSG_SUBARU_CruiseControl         0x240U
#define MSG_SUBARU_Throttle              0x40U
#define MSG_SUBARU_Steering_Torque       0x119U
#define MSG_SUBARU_Wheel_Speeds          0x13aU
#define MSG_SUBARU_Brake_Pedal           0x139U

#define MSG_SUBARU_ES_LKAS               0x122U
#define MSG_SUBARU_ES_Distance           0x221U
#define MSG_SUBARU_ES_DashStatus         0x321U
#define MSG_SUBARU_ES_LKAS_State         0x322U
#define MSG_SUBARU_ES_Infotainment       0x323U

#define SUBARU_MAIN_BUS 0U
#define SUBARU_ALT_BUS  1U
#define SUBARU_CAM_BUS  2U

#define SUBARU_PARAM_OUTBACK_SWIPE 32U
#define SUBARU_SWIPE_MIN_INTERVAL 800000U
#define SUBARU_SWIPE_INPUT_TIMEOUT 150000U

#define SUBARU_BASE_TX_MSGS(alt_bus, lkas_msg) \
  {(lkas_msg),                   SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_DashStatus,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_LKAS_State,     SUBARU_MAIN_BUS, 8, .check_relay = true},  \
  {MSG_SUBARU_ES_Infotainment,   SUBARU_MAIN_BUS, 8, .check_relay = true},  \

#define SUBARU_COMMON_TX_MSGS(alt_bus) \
  {MSG_SUBARU_ES_Distance, (alt_bus), 8, .check_relay = false}, \

#define SUBARU_STOP_AND_GO_TX_MSGS \
  {MSG_SUBARU_Throttle,          SUBARU_CAM_BUS,  8, .check_relay = true}, \
  {MSG_SUBARU_Brake_Pedal,       SUBARU_CAM_BUS,  8, .check_relay = true}, \

#define SUBARU_COMMON_RX_CHECKS(alt_bus)                                                                                                         \
  {.msg = {{MSG_SUBARU_Throttle,        SUBARU_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Wheel_Speeds,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_Brake_Status,    (alt_bus),       8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_CruiseControl,   (alt_bus),       8, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{MSG_SUBARU_ES_LKAS_State,   SUBARU_CAM_BUS,  8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static uint32_t subaru_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t subaru_get_counter(const CANPacket_t *msg) {
  return (uint8_t)(msg->data[1] & 0xFU);
}

static uint32_t subaru_compute_checksum(const CANPacket_t *msg) {
  uint32_t len = GET_LEN(msg);
  uint8_t checksum = (uint8_t)(msg->addr) + (uint8_t)((unsigned int)(msg->addr) >> 8U);
  for (uint32_t i = 1U; i < len; i++) {
    checksum += (uint8_t)msg->data[i];
  }
  return checksum;
}

static bool subaru_outback_input_fresh(uint32_t ts, bool seen) {
  return seen && (safety_get_ts_elapsed(safety_ts, ts) <= SUBARU_SWIPE_INPUT_TIMEOUT);
}

static void subaru_outback_rx_fault(void) {
  // Discard requests even if lateral was already paused. Do not carry a
  // partial Off -> Ready sequence or a unified enable across an RX fault.
  safety.subaru_lkas_rx_fault = true;
  safety.subaru_lkas_off_samples = 0U;
  safety.subaru_lkas_ready = false;
  safety.subaru_main_released = false;
  safety.subaru_unified_eligible = false;
  safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
  safety.m_mads_state.controls_requested_lateral = false;
  mads_exit_controls(MADS_DISENGAGE_REASON_LAG);
}

static void subaru_outback_lkas(int hud) {
  const uint32_t gap = safety_get_ts_elapsed(safety_ts, safety.subaru_lkas_ts);
  const bool stable = safety.acc_main_on && safety.subaru_main_released &&
                      subaru_outback_input_fresh(safety.subaru_switch_ts, safety.subaru_switch_seen) &&
                      subaru_outback_input_fresh(safety.subaru_cruise_ts, safety.subaru_cruise_seen);
  if (!stable || (gap == 0U) || (gap > 250000U)) {
    safety.subaru_lkas_off_samples = 0U;
  }
  safety.subaru_lkas_ts = safety_ts;
  // A reserved state must block unified engagement without losing a pending Off.
  safety.subaru_lkas_ready = (hud == 1) || (hud == 2);

  if (hud == 0) {
    if (safety.subaru_lkas_nonzero) {
      safety.subaru_off_seen = true;
      safety.subaru_off_ts = safety_ts;
      // Cancel a queued request as well as a brake pause.
      safety.m_mads_state.controls_requested_lateral = false;
      mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
    }
    safety.subaru_lkas_nonzero = false;
    safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
    if (stable && (safety.subaru_lkas_off_samples < 2U)) {
      safety.subaru_lkas_off_samples++;
    }
  } else {
    const bool brake_blocks = safety.brake_pressed && (safety.m_mads_state.pause_lateral_on_brake ||
                                                      safety.m_mads_state.disengage_lateral_on_brake);
    if ((hud == 1) && (safety.subaru_lkas_off_samples == 2U) && !brake_blocks) {
      safety.mads_button_press = MADS_BUTTON_PRESSED;
    }
    safety.subaru_lkas_off_samples = 0U;
    // Reserved is not an enable and must not mask a later Off.
    if (hud != 3) {
      safety.subaru_lkas_nonzero = true;
    }
  }
}

static void subaru_rx_hook(const CANPacket_t *msg) {
  if (safety_setup.subaru_outback_lkas && GET_FLAG(safety_setup.current_safety_param, SUBARU_PARAM_OUTBACK_SWIPE) &&
      msg_matches(msg, MSG_SUBARU_ES_DashStatus, SUBARU_CAM_BUS)) {
    // ES_DashStatus: conventional cruise, target and Cruise_State (1/3 = hold).
    const uint8_t cruise_state = msg->data[7] >> 4U;
    const uint8_t target = msg->data[5];
    safety.subaru_dash_eligible = !GET_BIT(msg, 32U) && (cruise_state != 1U) && (cruise_state != 3U) &&
                                  (target > 0U) && (target < 255U);
    safety.subaru_dash_ts = safety_ts;
  }

  const unsigned int alt_main_bus = safety_setup.subaru_gen2 ? SUBARU_ALT_BUS : SUBARU_MAIN_BUS;

  if (msg_matches(msg, MSG_SUBARU_Steering_Torque, SUBARU_MAIN_BUS)) {
    int torque_driver_new = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7FFU, 11);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  if (msg_matches(msg, MSG_SUBARU_ES_LKAS_State, SUBARU_CAM_BUS)) {
    int lkas_hud = (msg->data[2] & 0x0CU) >> 2U;
    // Match the host's Off -> Ready edge. Active and unclassified states cannot initiate a press.
    if (safety_setup.subaru_outback_lkas) {
      subaru_outback_lkas(lkas_hud);
    } else if ((lkas_hud == 1) && !safety.subaru_lkas_nonzero) {
      safety.mads_button_press = MADS_BUTTON_PRESSED;
    } else if ((lkas_hud == 0) || (lkas_hud == 3)) {
      safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
    } else {
      // Hold the previous button state through Ready/Active transitions.
    }
    if (!safety_setup.subaru_outback_lkas) {
      safety.subaru_lkas_nonzero = lkas_hud != 0;
    }
  }

  if (safety_setup.subaru_outback_lkas && msg_matches(msg, MSG_SUBARU_Cruise_Buttons, SUBARU_ALT_BUS)) {
    safety.subaru_switch_ts = safety_ts;
    safety.subaru_switch_seen = true;
    safety.subaru_main_released = !GET_BIT(msg, 42U);
    safety.subaru_driver_buttons = GET_BIT(msg, 42U) || GET_BIT(msg, 43U) || GET_BIT(msg, 44U);
    if (!safety.subaru_main_released) {
      safety.subaru_lkas_off_samples = 0U;
    }
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MSG_SUBARU_CruiseControl, alt_main_bus)) {
    bool cruise_engaged = GET_BIT(msg, 41U);
    pcm_cruise_check(cruise_engaged);
    if (safety_setup.subaru_outback_lkas && !cruise_engaged) {
      safety.subaru_swipe_active = false;
    }
    // Only an actual ACC engagement with Main already on can request unified
    // steering. Give an Off edge priority across adjacent CAN frames.
    if (safety_setup.subaru_outback_lkas) {
      const uint16_t SUBARU_PARAM_OUTBACK_UNIFIED = 16U;
      safety.subaru_off_seen = safety.subaru_off_seen && (safety_get_ts_elapsed(safety_ts, safety.subaru_off_ts) <= 250000U);
      safety.subaru_unified_eligible = GET_FLAG(safety_setup.current_safety_param, SUBARU_PARAM_OUTBACK_UNIFIED) &&
                                      safety.subaru_lkas_ready && (safety_get_ts_elapsed(safety_ts, safety.subaru_lkas_ts) <= 250000U) &&
                                      safety.acc_main_on && safety.subaru_main_released &&
                                      subaru_outback_input_fresh(safety.subaru_switch_ts, safety.subaru_switch_seen) && !safety.subaru_off_seen;
    }
    safety.acc_main_on = GET_BIT(msg, 40U);
    if (safety_setup.subaru_outback_lkas) {
      safety.subaru_cruise_ts = safety_ts;
      safety.subaru_cruise_seen = true;
      if (!safety.acc_main_on) {
        safety.subaru_lkas_off_samples = 0U;
        safety.m_mads_state.controls_requested_lateral = false;
      }
    }
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_Wheel_Speeds, alt_main_bus)) {
    uint32_t fr = (GET_BYTES_LE(msg, 1, 3) >> 4) & 0x1FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 3, 3) >> 1) & 0x1FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 4, 3) >> 6) & 0x1FFFU;
    uint32_t fl = (GET_BYTES_LE(msg, 6, 2) >> 3) & 0x1FFFU;

    safety.vehicle_moving = (fr | rr | rl | fl) != 0U;
    if (safety_setup.subaru_outback_lkas) {
      safety.subaru_wheel_ts = safety_ts;
      safety.subaru_wheel_seen = true;
    }
  }

  if (msg_matches(msg, MSG_SUBARU_Brake_Status, alt_main_bus)) {
    safety.brake_pressed = GET_BIT(msg, 62U);
    if (safety_setup.subaru_outback_lkas) {
      safety.subaru_brake_ts = safety_ts;
      safety.subaru_brake_seen = true;
    }
  }

  if (msg_matches(msg, MSG_SUBARU_Throttle, SUBARU_MAIN_BUS)) {
    safety.gas_pressed = msg->data[4] != 0U;
    if (safety_setup.subaru_outback_lkas) {
      safety.subaru_throttle_ts = safety_ts;
      safety.subaru_throttle_seen = true;
    }
  }
}

static bool subaru_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_STEERING_LIMITS      = SUBARU_STEERING_LIMITS_GENERATOR(2047, 50, 70);
  const TorqueSteeringLimits SUBARU_GEN2_STEERING_LIMITS = SUBARU_STEERING_LIMITS_GENERATOR(1500, 35, 50);

  const LongitudinalLimits SUBARU_LONG_LIMITS = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = 3400,      // approx  2 m/s^2 when maxing cruise_rpm and cruise_throttle
    .inactive_gas = 1818,  // this is zero acceleration
    .max_brake = 600,     // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };

  bool tx = true;
  bool violation = false;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 29U);

    const TorqueSteeringLimits limits = safety_setup.subaru_gen2 ? SUBARU_GEN2_STEERING_LIMITS : SUBARU_STEERING_LIMITS;
    // ACC can stay active after Off. Rejected commands must never advance the limiter.
    if (safety_setup.subaru_outback_lkas && safety.m_mads_state.system_enabled && !safety.controls_allowed_lateral) {
      reset_steer_torque_cmd();
      violation = (desired_torque != 0) || steer_req;
    } else {
      violation = steer_torque_cmd_checks(desired_torque, steer_req, limits);
    }
  }

  // check es_distance cruise_throttle limits
  if (msg->addr == MSG_SUBARU_ES_Distance) {
    uint32_t cruise_throttle = GET_BYTES_LE(msg, 2, 2) & 0x1FFFU;
    bool cruise_cancel = GET_BIT(msg, 56U);
    bool cruise_set = GET_BIT(msg, 57U);
    bool cruise_resume = GET_BIT(msg, 58U);

    // A swipe is one asserted edge followed by a neutral host release. Repeated
    // assertions stay latched out until that release and the swipe debounce expire.
    bool valid_throttle = cruise_throttle == (uint32_t)SUBARU_LONG_LIMITS.inactive_gas;
    bool standalone_cancel = cruise_cancel && !cruise_set && !cruise_resume;
    bool swipe_enabled = safety_setup.subaru_outback_lkas && GET_FLAG(safety_setup.current_safety_param, SUBARU_PARAM_OUTBACK_SWIPE);
    bool swipe_release = !cruise_cancel && !cruise_set && !cruise_resume &&
                         swipe_enabled && !safety.subaru_driver_buttons && safety.subaru_swipe_active;
    if (valid_throttle && (standalone_cancel || swipe_release)) {
      safety.subaru_swipe_active = false;
    }
    bool interval_elapsed = !safety.subaru_swipe_seen ||
                            (safety_get_ts_elapsed(safety_ts, safety.subaru_swipe_ts) >= SUBARU_SWIPE_MIN_INTERVAL);
    bool fresh_swipe_inputs =
        subaru_outback_input_fresh(safety.subaru_dash_ts, safety.subaru_dash_eligible) &&
        subaru_outback_input_fresh(safety.subaru_switch_ts, safety.subaru_switch_seen) &&
        subaru_outback_input_fresh(safety.subaru_cruise_ts, safety.subaru_cruise_seen) &&
        subaru_outback_input_fresh(safety.subaru_wheel_ts, safety.subaru_wheel_seen) &&
        subaru_outback_input_fresh(safety.subaru_brake_ts, safety.subaru_brake_seen) &&
        subaru_outback_input_fresh(safety.subaru_throttle_ts, safety.subaru_throttle_seen);
    bool swipe_adjust = valid_throttle && !cruise_cancel && (cruise_set != cruise_resume) &&
                        swipe_enabled && safety.controls_allowed && safety.acc_main_on &&
                        safety.subaru_main_released &&
                        !safety.subaru_driver_buttons && !safety.subaru_swipe_active && interval_elapsed && fresh_swipe_inputs &&
                        safety.vehicle_moving && !safety.brake_pressed && !safety.gas_pressed;
    if (swipe_adjust) {
      safety.subaru_swipe_active = true;
      safety.subaru_swipe_seen = true;
      safety.subaru_swipe_ts = safety_ts;
    }
    violation = !valid_throttle || !(standalone_cancel || swipe_release || swipe_adjust);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static safety_config subaru_init(uint16_t param) {
  static const CanMsg SUBARU_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
  };

  static const CanMsg SUBARU_GEN2_TX_MSGS[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_ALT_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_ALT_BUS)
  };

  static const CanMsg subaru_stop_and_go_tx_msgs[] = {
    SUBARU_BASE_TX_MSGS(SUBARU_MAIN_BUS, MSG_SUBARU_ES_LKAS)
    SUBARU_COMMON_TX_MSGS(SUBARU_MAIN_BUS)
    SUBARU_STOP_AND_GO_TX_MSGS
  };

  const uint16_t SUBARU_PARAM_GEN2 = 1;
  const uint16_t SUBARU_PARAM_OUTBACK_LKAS = 8;

  safety_setup.subaru_gen2 = GET_FLAG(param, SUBARU_PARAM_GEN2);

  safety_setup.subaru_outback_lkas = safety_setup.subaru_gen2 && GET_FLAG(param, SUBARU_PARAM_OUTBACK_LKAS);
  safety.subaru_swipe_active = false;
  safety.subaru_dash_eligible = false;
  safety.subaru_dash_ts = 0U;
  safety.subaru_swipe_seen = false;
  safety.subaru_swipe_ts = 0U;
  subaru_common_init();

  // TODO: re-enable once more work is done on the limits
  // revert this in the PR that re-enables Subaru longitudinal: https://github.com/commaai/opendbc/pull/3689

  safety_config ret;
  if (safety_setup.subaru_outback_lkas) {
    static const RxCheck outback_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS)
      {.msg = {{MSG_SUBARU_Cruise_Buttons, SUBARU_ALT_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    if (GET_FLAG(param, SUBARU_PARAM_OUTBACK_SWIPE)) {
      static const RxCheck swipe_rx_checks[] = {
        SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS)
        {.msg = {{MSG_SUBARU_Cruise_Buttons, SUBARU_ALT_BUS, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_ES_DashStatus, SUBARU_CAM_BUS, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      };
      ret = BUILD_SAFETY_CFG(swipe_rx_checks, SUBARU_GEN2_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(outback_rx_checks, SUBARU_GEN2_TX_MSGS);
    }
  } else if (safety_setup.subaru_gen2) {
    static const RxCheck subaru_gen2_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_ALT_BUS)
    };
    ret = BUILD_SAFETY_CFG(subaru_gen2_rx_checks, SUBARU_GEN2_TX_MSGS);
  } else {
    static const RxCheck subaru_rx_checks[] = {
      SUBARU_COMMON_RX_CHECKS(SUBARU_MAIN_BUS)
    };
    ret = safety_setup.subaru_stop_and_go ? BUILD_SAFETY_CFG(subaru_rx_checks, subaru_stop_and_go_tx_msgs) : \
                               BUILD_SAFETY_CFG(subaru_rx_checks, SUBARU_TX_MSGS);
  }
  return ret;
}

static const safety_hooks subaru_hooks = {
  .init = subaru_init,
  .rx = subaru_rx_hook,
  .tx = subaru_tx_hook,
  .get_counter = subaru_get_counter,
  .get_checksum = subaru_get_checksum,
  .compute_checksum = subaru_compute_checksum,
};

#endif  // SAFETY_MODES_SUBARU_H
