#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "car.h"

static const char *TAG = "app";

static void log_state(const char *phase) {
  const car_state_t st = car_get_state();

  ESP_LOGI(TAG, "%-11s v=%6.1f km/h  a=%5.2f m/s^2  throttle=%.2f  brake=%.2f",
           phase, st.speed_mps * 3.6f, st.acceleration_mps2, st.throttle,
           st.brake);
}

void app_main(void) {
  ESP_ERROR_CHECK(car_init());

  ESP_LOGI(
      TAG,
      "Car ready: %.0f kg, %.0f kW, max drive %.0f N, est. top speed %.0f km/h",
      CAR_MASS_KG, CAR_MAX_POWER_KW, CAR_MAX_DRIVE_FORCE_N,
      car_get_top_speed_kmh());

  /* Half throttle for 5 s. */
  car_set_throttle(0.5f);
  for (int i = 0; i < 10; i++) {
    vTaskDelay(pdMS_TO_TICKS(500));
    log_state("accelerating");
  }

  /* Coast for 3 s: drag and rolling resistance only. */
  car_set_throttle(0.0f);
  for (int i = 0; i < 6; i++) {
    vTaskDelay(pdMS_TO_TICKS(500));
    log_state("coasting");
  }

  /* Brake until the car comes to a stop. */
  car_set_brake(0.7f);
  for (int i = 0; i < 10; i++) {
    vTaskDelay(pdMS_TO_TICKS(500));
    log_state("braking");
  }

  car_set_brake(0.0f);
  ESP_LOGI(TAG, "Stopped.");
}
