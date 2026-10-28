#pragma once

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Vehicle parameters
 *
 * Every value below is guarded with #ifndef, so you can tune a car in three
 * ways:
 *   1. Edit the default right here.
 *   2. Override it from the build system: -D CAR_MASS_KG=1350.0f
 *   3. Redefine it before including this header in your own source file.
 * ---------------------------------------------------------------------- */

/* Kerb weight incl. driver and fuel, in kilograms. */
#ifndef CAR_MASS_KG
#define CAR_MASS_KG (1450.0f)
#endif

/* Maximum drive force the tyres can put down (traction / torque limit), in
 * newtons. */
#ifndef CAR_MAX_DRIVE_FORCE_N
#define CAR_MAX_DRIVE_FORCE_N (4500.0f)
#endif

/* Peak engine or motor power, in kilowatts. Limits force at higher speeds. */
#ifndef CAR_MAX_POWER_KW
#define CAR_MAX_POWER_KW (110.0f)
#endif

/* Maximum braking force at full brake input, in newtons (14000 N ~ 1 g for 1450
 * kg). */
#ifndef CAR_MAX_BRAKE_FORCE_N
#define CAR_MAX_BRAKE_FORCE_N (14000.0f)
#endif

/* Aerodynamic drag factor: drag coefficient * frontal area (Cd * A), in m^2. */
#ifndef CAR_DRAG_AREA_M2
#define CAR_DRAG_AREA_M2 (0.65f)
#endif

/* Air density at sea level, in kg/m^3. Lower it for altitude. */
#ifndef CAR_AIR_DENSITY_KG_M3
#define CAR_AIR_DENSITY_KG_M3 (1.225f)
#endif

/* Rolling resistance coefficient (tyres + drivetrain losses). 0.010-0.015 road
 * car. */
#ifndef CAR_ROLLING_RESISTANCE_COEFF
#define CAR_ROLLING_RESISTANCE_COEFF (0.015f)
#endif

/* Gravitational acceleration, in m/s^2. */
#ifndef CAR_GRAVITY_MPS2
#define CAR_GRAVITY_MPS2 (9.81f)
#endif

/* Simulation step period, in milliseconds (10 ms = 100 Hz update rate). */
#ifndef CAR_SIM_PERIOD_MS
#define CAR_SIM_PERIOD_MS (10)
#endif

/* Longest time step integrated in one go, in seconds. A larger gap (scheduler
 * stall, debugger break) is clamped so the model never jumps. */
#ifndef CAR_SIM_MAX_STEP_S
#define CAR_SIM_MAX_STEP_S (0.1f)
#endif

/* Below this speed the car is treated as standing still, in m/s. */
#ifndef CAR_SPEED_EPSILON_MPS
#define CAR_SPEED_EPSILON_MPS (0.05f)
#endif

/* FreeRTOS resources of the internal simulation task. */
#ifndef CAR_TASK_STACK_SIZE
#define CAR_TASK_STACK_SIZE (3072)
#endif

#ifndef CAR_TASK_PRIORITY
#define CAR_TASK_PRIORITY (5)
#endif

/* -------------------------------------------------------------------------
 * Vehicle state and API
 * ---------------------------------------------------------------------- */

typedef struct {
  float speed_mps;         /* Signed road speed, m/s (0 when stopped). */
  float acceleration_mps2; /* Longitudinal acceleration of the last step, m/s^2.
                            */
  float throttle;          /* Acceleration pedal position, 0.0 - 1.0. */
  float brake;             /* Brake pedal position, 0.0 - 1.0. */
} car_state_t;

/**
 * @brief Initialize the car at standstill and start its simulation task.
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
 * @brief Get a consistent snapshot of the current vehicle state.
 */
car_state_t car_get_state(void);

float car_get_speed_mps(void);
float car_get_speed_kmh(void);
float car_get_acceleration_mps2(void);

/**
 * @brief Theoretical top speed implied by power, drag and rolling resistance.
 *
 * Handy to sanity check a parameter set without driving the model.
 */
float car_get_top_speed_kmh(void);

#ifdef __cplusplus
}
#endif
