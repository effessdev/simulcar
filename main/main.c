#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "ble.h"
#include "car.h"

static const char *TAG = "app";

/* How often the vehicle state is printed, in milliseconds. */
#define TELEMETRY_PERIOD_MS (500)

/* -------------------------------------------------------------------------
 * BLE control interface
 *
 * The only place where the BLE service and the car model meet: the service
 * calls these hooks, so neither component has to know about the other.
 * ---------------------------------------------------------------------- */

/* car_set_throttle, car_set_brake and car_set_steering already match the
 * interface signature, so they are plugged in as is; only the state snapshot
 * needs translating. */
static ble_vehicle_state_t control_get_state(void) {
  const car_state_t st = car_get_state();
  return (ble_vehicle_state_t){
      .speed_kmh = st.speed_kmh,
      .throttle = st.throttle,
      .brake = st.brake,
      .steering = st.steering,
  };
}

static const ble_control_iface_t s_ble_control = {
    .set_throttle = car_set_throttle,
    .set_brake = car_set_brake,
    .set_steering = car_set_steering,
    .get_state = control_get_state,
};

/* -------------------------------------------------------------------------
 * Application entry point
 * ---------------------------------------------------------------------- */

/* Report what the BLE side is currently doing to the car. */
static void telemetry_task(void *arg) {
  (void)arg;

  for (;;) {
    const car_state_t st = car_get_state();
    ESP_LOGI(TAG, "v=%6.1f km/h  thr=%3.0f%%  brk=%3.0f%%  str=%+3.0f%%",
             st.speed_kmh, st.throttle * 100.0f, st.brake * 100.0f,
             st.steering * 100.0f);
    vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
  }
}

void app_main(void) {
  /* The vehicle model has to run before the BLE service drives its pedals. */
  ESP_ERROR_CHECK(car_init());

  ble_init(&s_ble_control);

  if (xTaskCreate(telemetry_task, "telemetry", 3072, NULL, 4, NULL) != pdPASS) {
    ESP_LOGE(TAG, "failed to create telemetry task");
  }
}
