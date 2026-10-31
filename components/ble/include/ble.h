#ifndef BLE_H
#define BLE_H

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Vehicle control interface
 *
 * The BLE component knows nothing about vehicles: the application supplies
 * these hooks, so the BLE service and the car model stay independent.
 * ---------------------------------------------------------------------- */

typedef struct {
  float speed_kmh; /* Signed road speed, km/h. */
  float throttle;  /* Acceleration pedal position, 0.0 - 1.0. */
  float brake;     /* Brake pedal position, 0.0 - 1.0. */
  float steering; /* Turn direction, -1.0 (left) - 1.0 (right), 0 = straight. */
} ble_vehicle_state_t;

typedef struct {
  void (*set_throttle)(float throttle);
  void (*set_brake)(float brake);
  void (*set_steering)(float steering);
  ble_vehicle_state_t (*get_state)(void);
} ble_control_iface_t;

/**
 * @brief Start the BLE stack and expose the vehicle control service.
 *
 * @param control Hooks the service uses to move pedals and read the vehicle
 *                state. It has to stay valid (usually static storage) for the
 *                lifetime of the firmware; pass NULL to keep the component
 *                dormant.
 */
void ble_init(const ble_control_iface_t *control);

#ifdef __cplusplus
}
#endif

#endif
