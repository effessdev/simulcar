#include "car.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* -------------------------------------------------------------------------
 * Module state
 *
 * One car per firmware image: the state lives here and is guarded by s_lock
 * because both the simulation task and the caller touch it.
 * ---------------------------------------------------------------------- */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static car_state_t s_state;
static bool s_initialized;

/* -------------------------------------------------------------------------
 * Internal helpers
 *
 * Force model and state plumbing. Everything here is static, so it stays
 * inside this translation unit; the public API below is the only way in.
 * ---------------------------------------------------------------------- */

/* Clamp a pedal input into 0.0 - 1.0; NaN falls through to 0.0. */
static float clamp01(float value) {
  if (!(value > 0.0f)) {
    return 0.0f;
  }
  return (value > 1.0f) ? 1.0f : value;
}

static float rolling_resistance_force(void) {
  return CAR_ROLLING_RESISTANCE_COEFF * CAR_MASS_KG * CAR_GRAVITY_MPS2;
}

/* Standing-still threshold expressed in the SI unit the physics works in. */
static float speed_epsilon_mps(void) {
  return CAR_SPEED_EPSILON_KMH / CAR_KMH_PER_MPS;
}

static float drag_force(float speed_mps) {
  return 0.5f * CAR_AIR_DENSITY_KG_M3 * CAR_DRAG_AREA_M2 * speed_mps *
         speed_mps;
}

/* Drive force is limited by tyre traction at low speed and by engine power
 * once the car is moving, so the model cannot accelerate past its power. */
static float drive_force_available(float throttle, float speed_mps) {
  float force = throttle * CAR_MAX_DRIVE_FORCE_N;

  if (speed_mps > speed_epsilon_mps()) {
    const float power_force =
        (throttle * CAR_MAX_POWER_KW * 1000.0f) / speed_mps;
    if (power_force < force) {
      force = power_force;
    }
  }

  return force;
}

static car_state_t state_snapshot(void) {
  car_state_t snapshot;

  taskENTER_CRITICAL(&s_lock);
  snapshot = s_state;
  taskEXIT_CRITICAL(&s_lock);

  return snapshot;
}

static void state_commit(float speed_kmh) {
  taskENTER_CRITICAL(&s_lock);
  s_state.speed_kmh = speed_kmh;
  taskEXIT_CRITICAL(&s_lock);
}

/* Single integration step: new_v = v + (F_net / m) * dt */
static void car_step(float dt_s) {
  const car_state_t st = state_snapshot();
  /* The physics runs in SI; the state is published in km/h. */
  const float v = st.speed_kmh / CAR_KMH_PER_MPS;

  const float drive = drive_force_available(st.throttle, v);
  const float brake = st.brake * CAR_MAX_BRAKE_FORCE_N;
  const float rolling = rolling_resistance_force();
  const float drag = drag_force(v);

  float net_force;
  bool held_by_brake = false;

  if (v > speed_epsilon_mps()) {
    net_force = drive - brake - rolling - drag;
  } else {
    /* Standing still: the brake acts as a holding force, so the car only
     * starts moving once the drive force overcomes brake + rolling. */
    const float hold_force = brake + rolling;
    held_by_brake = !(drive > hold_force);
    net_force = held_by_brake ? 0.0f : (drive - hold_force);
  }

  float new_speed_mps =
      held_by_brake ? 0.0f : (v + (net_force / CAR_MASS_KG) * dt_s);

  /* Resistive forces can slow the car down, but never reverse it. */
  if (new_speed_mps < 0.0f) {
    new_speed_mps = 0.0f;
  }

  state_commit(new_speed_mps * CAR_KMH_PER_MPS);
}

static void car_task(void *arg) {
  (void)arg;

  const TickType_t period = pdMS_TO_TICKS(CAR_SIM_PERIOD_MS);
  TickType_t last_wake = xTaskGetTickCount();
  int64_t last_us = esp_timer_get_time();

  for (;;) {
    vTaskDelayUntil(&last_wake, period);

    /* Integrate the real elapsed time so the model stays true to the clock. */
    const int64_t now_us = esp_timer_get_time();
    float dt_s = (float)(now_us - last_us) / 1000000.0f;
    last_us = now_us;

    if (dt_s <= 0.0f) {
      continue;
    }
    if (dt_s > CAR_SIM_MAX_STEP_S) {
      dt_s = CAR_SIM_MAX_STEP_S;
    }

    car_step(dt_s);
  }
}

/* -------------------------------------------------------------------------
 * Public API - declared in car.h
 * ---------------------------------------------------------------------- */

esp_err_t car_init(void) {
  taskENTER_CRITICAL(&s_lock);
  const bool already_running = s_initialized;
  s_initialized = true;
  taskEXIT_CRITICAL(&s_lock);

  if (already_running) {
    return ESP_OK;
  }

  if (xTaskCreate(car_task, "car", CAR_TASK_STACK_SIZE, NULL, CAR_TASK_PRIORITY,
                  NULL) != pdPASS) {
    taskENTER_CRITICAL(&s_lock);
    s_initialized = false;
    taskEXIT_CRITICAL(&s_lock);
    return ESP_ERR_NO_MEM;
  }

  return ESP_OK;
}

void car_reset(void) {
  taskENTER_CRITICAL(&s_lock);
  s_state.speed_kmh = 0.0f;
  s_state.throttle = 0.0f;
  s_state.brake = 0.0f;
  taskEXIT_CRITICAL(&s_lock);
}

void car_set_throttle(float throttle) {
  taskENTER_CRITICAL(&s_lock);
  s_state.throttle = clamp01(throttle);
  taskEXIT_CRITICAL(&s_lock);
}

void car_set_brake(float brake) {
  taskENTER_CRITICAL(&s_lock);
  s_state.brake = clamp01(brake);
  taskEXIT_CRITICAL(&s_lock);
}

car_state_t car_get_state(void) { return state_snapshot(); }

float car_get_top_speed_kmh(void) {
  /* Solve P = (F_drag + F_rolling) * v for v with a bisection search. */
  const float max_power_w = CAR_MAX_POWER_KW * 1000.0f;
  const float rolling = rolling_resistance_force();

  float lo = 0.0f;
  float hi = 200.0f; /* 720 km/h, far above any realistic road car. */

  for (int i = 0; i < 40; i++) {
    const float mid = 0.5f * (lo + hi);
    if ((drag_force(mid) + rolling) * mid < max_power_w) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  return 0.5f * (lo + hi) * CAR_KMH_PER_MPS;
}
