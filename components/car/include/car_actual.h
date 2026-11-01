#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Hardware output interface
 *
 * Internal to the car component: car_init() starts the output task and
 * nothing else calls into it. The task mirrors the simulated vehicle state
 * onto the real drive motor and steering servo of the RC car.
 * ---------------------------------------------------------------------- */

/**
 * @brief Start the task that applies the vehicle state to the real motors.
 *
 * Reached through car_init(), which starts the output task together with the
 * simulation task; calling it on its own would leave the model stopped.
 */
esp_err_t car_actual_start(void);

#ifdef __cplusplus
}
#endif
