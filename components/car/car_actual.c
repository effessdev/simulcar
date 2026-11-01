#include "car_actual.h"

#include "car.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "car_actual";

/* -------------------------------------------------------------------------
 * Motor output parameters
 *
 * The output task only reads the model and forwards its numbers to the
 * actuators, so it can run slower than the physics step. These describe the
 * hardware rather than the vehicle model, so they live here instead of in
 * menuconfig.
 * ---------------------------------------------------------------------- */

/* Actuator update period, in milliseconds. */
#define ACTUAL_PERIOD_MS (20)
#define ACTUAL_TASK_STACK_SIZE (3072)
/* Kept above the simulation task, so the actuator cadence is not lost. */
#define ACTUAL_TASK_PRIORITY (6)

/* -------------------------------------------------------------------------
 * Private functions
 *
 * Hardware access is confined to this file: every helper is static and the
 * only way in is car_actual_start(). The two apply functions are where the
 * real PWM / servo writes will live once the hardware is hooked up, so for
 * now they only log what they would command.
 * ---------------------------------------------------------------------- */

/* --- Drive motor --- */
/* Command the drive motor to hold the speed the model has reached. */
static void drive_motor_apply(float speed_kmh) {
  ESP_LOGD(TAG, "drive motor -> %6.1f km/h", speed_kmh);
}

/* --- Steering servo --- */
/* Command the steering servo to the stored direction (-1.0 left, 1.0 right). */
static void steering_servo_apply(float steering) {
  ESP_LOGD(TAG, "steering servo -> %+3.0f%%", steering * 100.0f);
}

/* --- Task loop --- */
static void car_actual_task(void *arg) {
  (void)arg;

  const TickType_t period = pdMS_TO_TICKS(ACTUAL_PERIOD_MS);
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last_wake, period);

    /* One snapshot per cycle, so both actuators see a consistent pair. */
    const car_state_t st = car_get_state();

    drive_motor_apply(st.speed_kmh);
    steering_servo_apply(st.steering);
  }
}

/* -------------------------------------------------------------------------
 * Public entry point - declared in car_actual.h
 * ---------------------------------------------------------------------- */

esp_err_t car_actual_start(void) {
  if (xTaskCreate(car_actual_task, "car_actual", ACTUAL_TASK_STACK_SIZE, NULL,
                  ACTUAL_TASK_PRIORITY, NULL) != pdPASS) {
    ESP_LOGE(TAG, "failed to create motor output task");
    return ESP_ERR_NO_MEM;
  }

  ESP_LOGI(TAG, "motor output task started (%d ms period)", ACTUAL_PERIOD_MS);

  return ESP_OK;
}
