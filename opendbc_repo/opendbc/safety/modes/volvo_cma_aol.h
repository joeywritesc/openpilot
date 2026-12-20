#pragma once

// CMA/SPA (Polestar 2) AOL. The cruise buttons are on FlexRay, so the arm is a cruise double tap read on CAN:
// engage ACC, then cancel it within VOLVO_CMA_AOL_TAP_WINDOW_US. The next cruise edge, Park or an RX fault disarms.
// After thomasfifer/StarPilot@3cf6f1b. Lateral needs Drive and either the arm or a normal engagement; host requests
// only narrow it. No longitudinal axis: CMA keeps the stock ACC.
#define VOLVO_CMA_AOL_TAP_WINDOW_US 500000U
#define VOLVO_CMA_AOL_GEAR_MAX_AGE_US 300000U
#define VOLVO_CMA_GEAR_PARK 0U
#define VOLVO_CMA_GEAR_DRIVE 3U
#define VOLVO_CMA_GEAR_B 4U   // one-pedal "B" mode, Drive to carstate.py

static bool volvo_cma_aol_enabled = false;
static bool volvo_cma_aol_armed = false;
static bool volvo_cma_aol_tap_pending = false;
static uint32_t volvo_cma_aol_tap_ts = 0U;
static bool volvo_cma_aol_cruise_seen = false;
static bool volvo_cma_aol_cruise_prev = false;
static bool volvo_cma_aol_drive = false;
static bool volvo_cma_aol_gear_seen = false;
static uint32_t volvo_cma_aol_gear_ts = 0U;

static void volvo_cma_aol_reset(void) {
  volvo_cma_aol_armed = false;
  volvo_cma_aol_tap_pending = false;
  volvo_cma_aol_tap_ts = 0U;
  volvo_cma_aol_cruise_seen = false;
  volvo_cma_aol_cruise_prev = false;
  volvo_cma_aol_drive = false;
  volvo_cma_aol_gear_seen = false;
  volvo_cma_aol_gear_ts = 0U;
}

// BUS1_CRUISE_CONTROL edges. The first frame only sets the baseline, so ACC already on at init is no tap.
static void volvo_cma_aol_cruise(bool cruise_enabled) {
  if (volvo_cma_aol_enabled) {
    const bool rising = volvo_cma_aol_cruise_seen && cruise_enabled && !volvo_cma_aol_cruise_prev;
    const bool falling = volvo_cma_aol_cruise_seen && !cruise_enabled && volvo_cma_aol_cruise_prev;
    const uint32_t ts = microsecond_timer_get();
    if (volvo_cma_aol_armed) {
      if (rising || falling) {
        volvo_cma_aol_armed = false;
        volvo_cma_aol_tap_pending = false;
      }
    } else if (rising) {
      volvo_cma_aol_tap_pending = true;
      volvo_cma_aol_tap_ts = ts;
    } else if (falling) {
      volvo_cma_aol_armed = volvo_cma_aol_tap_pending &&
        (safety_get_ts_elapsed(ts, volvo_cma_aol_tap_ts) <= VOLVO_CMA_AOL_TAP_WINDOW_US);
      volvo_cma_aol_tap_pending = false;
    } else if (volvo_cma_aol_tap_pending &&
               (safety_get_ts_elapsed(ts, volvo_cma_aol_tap_ts) > VOLVO_CMA_AOL_TAP_WINDOW_US)) {
      // ACC stayed on past the window: a normal engagement, not a tap. Expiring it here also keeps a uint32
      // timer wrap (~71.6 min of ACC) from making the eventual cancel look like a fresh tap.
      volvo_cma_aol_tap_pending = false;
    } else {
      // no edge: state holds
    }
    volvo_cma_aol_cruise_prev = cruise_enabled;
    volvo_cma_aol_cruise_seen = true;
  }
}

// GEAR_POSITION (0x80): SG_ GEAR_POSITION : 58|3@0+, byte 7 bits 2:0 (0 P, 1 R, 2 N, 3 D, 4 B)
static void volvo_cma_aol_gear(const CANPacket_t *msg) {
  if (volvo_cma_aol_enabled) {
    const unsigned int gear = (unsigned int)msg->data[7] & 0x7U;
    volvo_cma_aol_gear_seen = true;
    volvo_cma_aol_gear_ts = microsecond_timer_get();
    volvo_cma_aol_drive = (gear == VOLVO_CMA_GEAR_DRIVE) || (gear == VOLVO_CMA_GEAR_B);
    if (gear == VOLVO_CMA_GEAR_PARK) {
      volvo_cma_aol_armed = false;
      volvo_cma_aol_tap_pending = false;
    }
  }
}

static uint8_t volvo_cma_aol_request(void) {
  uint8_t request = 0U;
  if (heartbeat_engaged && aol_rx_healthy() && !safety_rx_checks_invalid && !relay_malfunction &&
      (safety_get_ts_elapsed(microsecond_timer_get(), aol_host_request_ts) <= AOL_HOST_REQUEST_TIMEOUT_US)) {
    request = aol_host_axis_mask;
  }
  return request;
}

static uint8_t volvo_cma_aol_permission(void) {
  const uint8_t request = volvo_cma_aol_request();
  uint8_t permission = 0U;
  const bool drive = volvo_cma_aol_gear_seen && volvo_cma_aol_drive &&
    (safety_get_ts_elapsed(microsecond_timer_get(), volvo_cma_aol_gear_ts) <= VOLVO_CMA_AOL_GEAR_MAX_AGE_US);
  if (drive && (volvo_cma_aol_armed || controls_allowed)) {
    permission = request & 1U;
  }
  return permission;
}
