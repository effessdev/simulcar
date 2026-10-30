#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "ble.h"
#include "car.h"

static const char *TAG = "app";

/* -------------------------------------------------------------------------
 * Demo driving profile. These are properties of this example program, not of
 * the car itself - tune the vehicle in components/car/include/car.h.
 * ---------------------------------------------------------------------- */

#define DRIVE_TICK_MS (100)         /* control loop period */
#define PEDAL_RAMP_PER_TICK (0.03f) /* full pedal travel in ~3.3 s */
#define THROTTLE_GAIN_KMH                                                      \
  (10.0f)                      /* speed error that asks for full throttle      \
                                */
#define BRAKE_GAIN_KMH (20.0f) /* speed error that asks for full brake */
#define CRUISE_SPEED_KMH (80.0f)
#define LAUNCH_TOLERANCE_KMH (2.0f) /* "reached cruise speed" window */
#define CRUISE_TIME_MS (6000)
#define REST_TIME_MS (3000)
#define STOPPED_SPEED_KMH (0.36f) /* below this the car counts as stopped */
#define LOG_EVERY_N_TICKS (5)     /* telemetry every 500 ms */

typedef enum {
  PHASE_LAUNCH = 0,
  PHASE_CRUISE,
  PHASE_BRAKE,
  PHASE_REST,
} phase_t;

/* -------------------------------------------------------------------------
 * Helpers
 * ---------------------------------------------------------------------- */

static const char *phase_name(phase_t phase) {
  switch (phase) {
  case PHASE_LAUNCH:
    return "launch";
  case PHASE_CRUISE:
    return "cruise";
  case PHASE_BRAKE:
    return "brake";
  case PHASE_REST:
    return "rest";
  default:
    return "?";
  }
}

static float clamp01(float value) {
  if (!(value > 0.0f)) {
    return 0.0f; /* also catches NaN */
  }
  return (value > 1.0f) ? 1.0f : value;
}

/* Move a value towards a target by at most one step. */
static float approach(float current, float target, float step) {
  if (target > current) {
    return fminf(target, current + step);
  }
  return fmaxf(target, current - step);
}

/* Simple speed cruise controller: maps the speed error to smooth pedal inputs.
 */
static void apply_pedals(float target_kmh, float *throttle, float *brake) {
  const float error_kmh = target_kmh - car_get_state().speed_kmh;

  const float throttle_target = clamp01(error_kmh / THROTTLE_GAIN_KMH);
  const float brake_target = clamp01(-error_kmh / BRAKE_GAIN_KMH);

  *throttle = approach(*throttle, throttle_target, PEDAL_RAMP_PER_TICK);
  *brake = approach(*brake, brake_target, PEDAL_RAMP_PER_TICK);

  car_set_throttle(*throttle);
  car_set_brake(*brake);
}

static phase_t enter_phase(phase_t next, uint32_t *ticks_in_phase) {
  *ticks_in_phase = 0;
  ESP_LOGI(TAG, "--- phase: %s (%.1f km/h) ---", phase_name(next),
           car_get_state().speed_kmh);
  return next;
}

static void log_telemetry(uint32_t tick, float distance_km, phase_t phase) {
  const car_state_t st = car_get_state();

  ESP_LOGI(TAG, "t=%5.1f s  d=%6.3f km  v=%6.1f km/h  thr=%.2f  brk=%.2f  [%s]",
           tick * (float)DRIVE_TICK_MS / 1000.0f, distance_km, st.speed_kmh,
           st.throttle, st.brake, phase_name(phase));
}

/* -------------------------------------------------------------------------
 * Application entry point
 * ---------------------------------------------------------------------- */

void app_main(void) {
  ble_init();

  // car component unused for now.
}
