#include "car.h"

#include "car_actual.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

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
 * Simulation parameters
 *
 * Tuned in menuconfig (Component config -> Car Simulation) and shipped in
 * sdkconfig.defaults. Menuconfig only knows integers, so the fractional
 * values are configured in scaled units and put back into SI here.
 * ---------------------------------------------------------------------- */

/* The API, the state and the telemetry speak km/h; the force integration
 * works in SI (m/s). */
#define KMH_PER_MPS (3.6f)

#define MASS_KG ((float)CONFIG_CAR_MASS_KG)
#define MAX_DRIVE_FORCE_N ((float)CONFIG_CAR_MAX_DRIVE_FORCE_N)
#define MAX_POWER_W ((float)CONFIG_CAR_MAX_POWER_KW * 1000.0f)
#define MAX_BRAKE_FORCE_N ((float)CONFIG_CAR_MAX_BRAKE_FORCE_N)
#define DRAG_AREA_M2 ((float)CONFIG_CAR_DRAG_AREA_DM2 * 0.01f)
#define AIR_DENSITY_KG_M3 ((float)CONFIG_CAR_AIR_DENSITY_G_M3 * 0.001f)
#define ROLLING_COEFF ((float)CONFIG_CAR_ROLLING_COEFF_MILLI * 0.001f)
#define GRAVITY_MPS2 ((float)CONFIG_CAR_GRAVITY_C_MPS2 * 0.01f)
#define SIM_PERIOD_MS (CONFIG_CAR_SIM_PERIOD_MS)
#define SIM_MAX_STEP_S ((float)CONFIG_CAR_SIM_MAX_STEP_MS * 0.001f)
/* Below this speed the car counts as standing still. */
#define SPEED_EPSILON_MPS ((float)CONFIG_CAR_SPEED_EPSILON_MM_S * 0.001f)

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

/* Clamp a signed control input into -1.0 - 1.0; NaN falls through to 0.0. */
static float clamp_signed(float value) {
  if (value > 1.0f) {
    return 1.0f;
  }
  if (value < -1.0f) {
    return -1.0f;
  }
  /* NaN compares false against every bound, so catch it here. */
  return (value == value) ? value : 0.0f;
}

static float rolling_resistance_force(void) {
  return ROLLING_COEFF * MASS_KG * GRAVITY_MPS2;
}

static float drag_force(float speed_mps) {
  return 0.5f * AIR_DENSITY_KG_M3 * DRAG_AREA_M2 * speed_mps * speed_mps;
}

/* Drive force is limited by tyre traction at low speed and by engine power
 * once the car is moving, so the model cannot accelerate past its power. */
static float drive_force_available(float throttle, float speed_mps) {
  float force = throttle * MAX_DRIVE_FORCE_N;

  if (speed_mps > SPEED_EPSILON_MPS) {
    const float power_force = (throttle * MAX_POWER_W) / speed_mps;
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
  const float v = st.speed_kmh / KMH_PER_MPS;

  const float drive = drive_force_available(st.throttle, v);
  const float brake = st.brake * MAX_BRAKE_FORCE_N;
  const float rolling = rolling_resistance_force();
  const float drag = drag_force(v);

  float net_force;
  bool held_by_brake = false;

  if (v > SPEED_EPSILON_MPS) {
    net_force = drive - brake - rolling - drag;
  } else {
    /* Standing still: the brake acts as a holding force, so the car only
     * starts moving once the drive force overcomes brake + rolling. */
    const float hold_force = brake + rolling;
    held_by_brake = !(drive > hold_force);
    net_force = held_by_brake ? 0.0f : (drive - hold_force);
  }

  float new_speed_mps =
      held_by_brake ? 0.0f : (v + (net_force / MASS_KG) * dt_s);

  /* Resistive forces can slow the car down, but never reverse it. */
  if (new_speed_mps < 0.0f) {
    new_speed_mps = 0.0f;
  }

  state_commit(new_speed_mps * KMH_PER_MPS);
}

static void car_task(void *arg) {
  (void)arg;

  const TickType_t period = pdMS_TO_TICKS(SIM_PERIOD_MS);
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
    if (dt_s > SIM_MAX_STEP_S) {
      dt_s = SIM_MAX_STEP_S;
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

  TaskHandle_t sim_task = NULL;
  if (xTaskCreate(car_task, "car", CONFIG_CAR_TASK_STACK_SIZE, NULL,
                  CONFIG_CAR_TASK_PRIORITY, &sim_task) != pdPASS) {
    taskENTER_CRITICAL(&s_lock);
    s_initialized = false;
    taskEXIT_CRITICAL(&s_lock);
    return ESP_ERR_NO_MEM;
  }

  /* The motors just follow the state the model publishes, so the output task
   * is started together with the simulation. If it cannot start, the model is
   * stopped again instead of running without hardware. */
  if (car_actual_start() != ESP_OK) {
    vTaskDelete(sim_task);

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
  s_state.steering = 0.0f;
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

void car_set_steering(float steering) {
  taskENTER_CRITICAL(&s_lock);
  s_state.steering = clamp_signed(steering);
  taskEXIT_CRITICAL(&s_lock);
}

car_state_t car_get_state(void) { return state_snapshot(); }

float car_get_top_speed_kmh(void) {
  /* Solve P = (F_drag + F_rolling) * v for v with a bisection search. */
  const float rolling = rolling_resistance_force();

  float lo = 0.0f;
  float hi = 200.0f; /* 720 km/h, far above any realistic road car. */

  for (int i = 0; i < 40; i++) {
    const float mid = 0.5f * (lo + hi);
    if ((drag_force(mid) + rolling) * mid < MAX_POWER_W) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  return 0.5f * (lo + hi) * KMH_PER_MPS;
}
