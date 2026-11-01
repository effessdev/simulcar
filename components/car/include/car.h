#pragma once

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Vehicle state and API
 *
 * The physics tunables (mass, forces, drag, task resources, ...) are Kconfig
 * options: run "idf.py menuconfig" and open "Component config -> Car
 * Simulation". The shipped baseline lives in sdkconfig.defaults.
 * ---------------------------------------------------------------------- */

typedef struct {
  float speed_kmh; /* Signed road speed, km/h (0 when stopped). */
  float throttle;  /* Acceleration pedal position, 0.0 - 1.0. */
  float brake;     /* Brake pedal position, 0.0 - 1.0. */
  float steering; /* Turn direction, -1.0 (left) - 1.0 (right), 0 = straight. */
} car_state_t;

/**
 * @brief Initialize the car at standstill and start its simulation and motor
 * output tasks.
 *
 * Safe to call more than once; subsequent calls are a no-op.
 */
esp_err_t car_init(void);

/**
 * @brief Return the car to standstill and release both pedals.
 */
void car_reset(void);

/**
 * @brief Set the acceleration pedal position (the 0 - 1 input you can ramp).
 *
 * Values outside 0.0 - 1.0 and NaN are clamped to 0.0.
 */
void car_set_throttle(float throttle);

/**
 * @brief Set the brake pedal position, 0.0 (released) to 1.0 (full braking).
 *
 * Values outside 0.0 - 1.0 and NaN are clamped to 0.0.
 */
void car_set_brake(float brake);

/**
 * @brief Set the turn direction, -1.0 (full left) through 0.0 (straight) to
 * 1.0 (full right).
 *
 * The physics model does not steer with it: the value is only stored in the
 * state, and the hardware output task applies it to the real steering servo.
 * Values outside -1.0 - 1.0 and NaN are clamped to 0.0.
 */
void car_set_steering(float steering);

/**
 * @brief Get a consistent snapshot of the current vehicle state.
 */
car_state_t car_get_state(void);

/**
 * @brief Theoretical top speed implied by power, drag and rolling resistance.
 *
 * Handy to sanity check a parameter set without driving the model.
 */
float car_get_top_speed_kmh(void);

#ifdef __cplusplus
}
#endif
