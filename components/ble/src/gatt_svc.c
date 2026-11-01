/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
/* ========================================================================== *
 * INCLUDES
 * ========================================================================== */

#include "gatt_svc.h"
#include "common.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_uuid.h"
#include "os/os_mbuf.h"

/* ========================================================================== *
 * DEFINES
 * ========================================================================== */

/* A pedal value travels from released (0) to floored (100) in whole percent. */
#define PEDAL_PERCENT_MAX (100)

/* A steering value travels from full left (-100) to full right (100). */
#define STEER_PERCENT_MAX (100)

/* ========================================================================== *
 * PRIVATE FUNCTION DECLARATIONS
 * ========================================================================== */

static int pedal_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg);
static int speed_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg);
static int steering_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg);
static int user_desc_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg);

/* ========================================================================== *
 * PRIVATE VARIABLES
 * ========================================================================== */

/* Vehicle hooks, supplied by the application through gatt_svr_set_control */
static const ble_control_iface_t *s_control;

/*
 * SimulCar control service, 6d5a0001-8b1f-4f2e-9c3d-1a2b3c4d5e6f.
 *
 * NimBLE stores 128-bit UUIDs least significant byte first, so the byte lists
 * below read backwards compared to the usual UUID string notation.
 */
static const ble_uuid128_t car_svc_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3d, 0x9c, 0x2e, 0x4f,
                     0x1f, 0x8b, 0x01, 0x00, 0x5a, 0x6d);

/* Throttle characteristic, 6d5a0002-...: pedal position in percent. */
static const ble_uuid128_t throttle_chr_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3d, 0x9c, 0x2e, 0x4f,
                     0x1f, 0x8b, 0x02, 0x00, 0x5a, 0x6d);
static uint16_t throttle_chr_val_handle;

/* Brake characteristic, 6d5a0003-...: pedal position in percent. */
static const ble_uuid128_t brake_chr_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3d, 0x9c, 0x2e, 0x4f,
                     0x1f, 0x8b, 0x03, 0x00, 0x5a, 0x6d);
static uint16_t brake_chr_val_handle;

/* Speed characteristic, 6d5a0004-...: live road speed in km/h. */
static const ble_uuid128_t speed_chr_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3d, 0x9c, 0x2e, 0x4f,
                     0x1f, 0x8b, 0x04, 0x00, 0x5a, 0x6d);
static uint16_t speed_chr_val_handle;

static uint16_t speed_chr_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static bool speed_chr_conn_handle_inited = false;
static bool speed_notify_status = false;

/* Steering characteristic, 6d5a0005-...: turn direction in percent. */
static const ble_uuid128_t steering_chr_uuid =
    BLE_UUID128_INIT(0x6f, 0x5e, 0x4d, 0x3c, 0x2b, 0x1a, 0x3d, 0x9c, 0x2e, 0x4f,
                     0x1f, 0x8b, 0x05, 0x00, 0x5a, 0x6d);
static uint16_t steering_chr_val_handle;

/* Characteristic user description (0x2901), so a peer can label the fields. */
static const ble_uuid16_t user_desc_dsc_uuid = BLE_UUID16_INIT(0x2901);

static struct ble_gatt_dsc_def throttle_chr_dscs[] = {
    {.uuid = &user_desc_dsc_uuid.u,
     .att_flags = BLE_GATT_CHR_F_READ,
     .access_cb = user_desc_access,
     .arg = (void *)"Throttle (%)"},
    {0},
};

static struct ble_gatt_dsc_def brake_chr_dscs[] = {
    {.uuid = &user_desc_dsc_uuid.u,
     .att_flags = BLE_GATT_CHR_F_READ,
     .access_cb = user_desc_access,
     .arg = (void *)"Brake (%)"},
    {0},
};

static struct ble_gatt_dsc_def speed_chr_dscs[] = {
    {.uuid = &user_desc_dsc_uuid.u,
     .att_flags = BLE_GATT_CHR_F_READ,
     .access_cb = user_desc_access,
     .arg = (void *)"Speed (km/h)"},
    {0},
};

static struct ble_gatt_dsc_def steering_chr_dscs[] = {
    {.uuid = &user_desc_dsc_uuid.u,
     .att_flags = BLE_GATT_CHR_F_READ,
     .access_cb = user_desc_access,
     .arg = (void *)"Steering (-100..100)"},
    {0},
};

/* --- GATT services table --- */
static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    /* SimulCar control service */
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &car_svc_uuid.u,
        .characteristics =
            (struct ble_gatt_chr_def[]){
                /* Throttle pedal, written by the peer and readable back */
                {.uuid = &throttle_chr_uuid.u,
                 .access_cb = pedal_chr_access,
                 .descriptors = throttle_chr_dscs,
                 .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                          BLE_GATT_CHR_F_WRITE_NO_RSP,
                 .val_handle = &throttle_chr_val_handle},

                /* Brake pedal, written by the peer and readable back */
                {.uuid = &brake_chr_uuid.u,
                 .access_cb = pedal_chr_access,
                 .descriptors = brake_chr_dscs,
                 .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                          BLE_GATT_CHR_F_WRITE_NO_RSP,
                 .val_handle = &brake_chr_val_handle},

                /* Road speed, read only and pushed out by notification */
                {.uuid = &speed_chr_uuid.u,
                 .access_cb = speed_chr_access,
                 .descriptors = speed_chr_dscs,
                 .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                 .val_handle = &speed_chr_val_handle},

                /* Turn direction, written by the peer and readable back */
                {.uuid = &steering_chr_uuid.u,
                 .access_cb = steering_chr_access,
                 .descriptors = steering_chr_dscs,
                 .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                          BLE_GATT_CHR_F_WRITE_NO_RSP,
                 .val_handle = &steering_chr_val_handle},

                {
                    0, /* No more characteristics in this service. */
                }},
    },

    {
        0, /* No more services. */
    },
};

/* ========================================================================== *
 * PRIVATE FUNCTIONS
 * ========================================================================== */

/* Pedal position as a whole percentage, for a peer to read back. */
static uint8_t pedal_percent(float pedal) {
  return (uint8_t)(pedal * (float)PEDAL_PERCENT_MAX + 0.5f);
}

/* Turn direction as a whole percentage, rounded away from straight. */
static int8_t steering_percent(float steering) {
  const float scaled = steering * (float)STEER_PERCENT_MAX;
  return (int8_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

/* ------------------------------------------ *
 * GATT CHARACTERISTIC ACCESS CALLBACKS
 * ------------------------------------------ */

/*
 * 1. Handling a Write Operation (when ctxt->op ==
 * BLE_GATT_ACCESS_OP_WRITE_CHR): the incoming payload is contained inside
 * ctxt->om.
 *
 * 2. Handling a Read Operation (when ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR):
 * ctxt->om is used to append the data you want to send back as a response using
 * NimBLE's os_mbuf_append function.
 */

/*
 *  Write a pedal position or read back the current one.
 *  Both pedals share this callback; the attribute handle picks the pedal.
 */
static int pedal_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg) {
  /* Local variables */
  const bool is_throttle = (attr_handle == throttle_chr_val_handle);
  const char *name = is_throttle ? "throttle" : "brake";

  /* Without the application's hooks there is nothing to drive */
  if (s_control == NULL) {
    ESP_LOGE(TAG, "no vehicle control interface registered");
    return BLE_ATT_ERR_UNLIKELY;
  }

  /* Handle access events */
  switch (ctxt->op) {

  /* Write characteristic event */
  case BLE_GATT_ACCESS_OP_WRITE_CHR: {
    /* A pedal value is a single byte holding 0 - 100 percent */
    if (ctxt->om->om_len != 1) {
      goto error;
    }

    uint8_t percent = 0;
    os_mbuf_copydata(ctxt->om, 0, sizeof(percent), &percent);
    if (percent > PEDAL_PERCENT_MAX) {
      percent = PEDAL_PERCENT_MAX;
    }

    if (is_throttle) {
      s_control->set_throttle((float)percent / (float)PEDAL_PERCENT_MAX);
    } else {
      s_control->set_brake((float)percent / (float)PEDAL_PERCENT_MAX);
    }

    ESP_LOGI(TAG, "%s set to %u%%; conn_handle=%d", name, (unsigned)percent,
             conn_handle);
    return 0;
  }

  /* Read characteristic event */
  case BLE_GATT_ACCESS_OP_READ_CHR: {
    const ble_vehicle_state_t st = s_control->get_state();
    const uint8_t percent = pedal_percent(is_throttle ? st.throttle : st.brake);
    int rc = os_mbuf_append(ctxt->om, &percent, sizeof(percent));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
  }

  /* Unknown event */
  default:
    goto error;
  }

error:
  ESP_LOGE(TAG, "unexpected access operation to %s characteristic, opcode: %d",
           name, ctxt->op);
  return BLE_ATT_ERR_UNLIKELY;
}

/*
 *  Read the live road speed.
 *  Note: the speed characteristic is read only; updates use notifications.
 */
static int speed_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg) {
  /* Without the application's hooks there is no speed to report */
  if (s_control == NULL) {
    ESP_LOGE(TAG, "no vehicle control interface registered");
    return BLE_ATT_ERR_UNLIKELY;
  }

  /* Handle access events */
  switch (ctxt->op) {

  /* Read characteristic event */
  case BLE_GATT_ACCESS_OP_READ_CHR: {
    /* Two bytes, km/h, little endian */
    const uint16_t speed_kmh =
        (uint16_t)(s_control->get_state().speed_kmh + 0.5f);
    int rc = os_mbuf_append(ctxt->om, &speed_kmh, sizeof(speed_kmh));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
  }

  /* Unknown event */
  default:
    goto error;
  }

error:
  ESP_LOGE(TAG,
           "unexpected access operation to speed characteristic, opcode: %d",
           ctxt->op);
  return BLE_ATT_ERR_UNLIKELY;
}

/*
 *  Write a turn direction or read back the current one.
 *  A steering value is a single signed byte holding -100 - 100 percent.
 */
static int steering_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
  /* Without the application's hooks there is nothing to steer */
  if (s_control == NULL) {
    ESP_LOGE(TAG, "no vehicle control interface registered");
    return BLE_ATT_ERR_UNLIKELY;
  }

  /* Handle access events */
  switch (ctxt->op) {

  /* Write characteristic event */
  case BLE_GATT_ACCESS_OP_WRITE_CHR: {
    if (ctxt->om->om_len != 1) {
      goto error;
    }

    int8_t percent = 0;
    os_mbuf_copydata(ctxt->om, 0, sizeof(percent), &percent);
    if (percent > STEER_PERCENT_MAX) {
      percent = STEER_PERCENT_MAX;
    } else if (percent < -STEER_PERCENT_MAX) {
      percent = -STEER_PERCENT_MAX;
    }

    s_control->set_steering((float)percent / (float)STEER_PERCENT_MAX);

    ESP_LOGI(TAG, "steering set to %d%%; conn_handle=%d", (int)percent,
             conn_handle);
    return 0;
  }

  /* Read characteristic event */
  case BLE_GATT_ACCESS_OP_READ_CHR: {
    const int8_t percent = steering_percent(s_control->get_state().steering);
    int rc = os_mbuf_append(ctxt->om, &percent, sizeof(percent));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
  }

  /* Unknown event */
  default:
    goto error;
  }

error:
  ESP_LOGE(TAG,
           "unexpected access operation to steering characteristic, opcode: %d",
           ctxt->op);
  return BLE_ATT_ERR_UNLIKELY;
}

/* ------------------------------------------ *
 * GATT DESCRIPTOR ACCESS CALLBACK
 * ------------------------------------------ */

/*
 *  Read a characteristic user description.
 *  The descriptor definition carries its own label in the arg field.
 */
static int user_desc_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg) {
  /* Note: user description descriptors are read only */
  if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC) {
    ESP_LOGE(TAG, "unexpected access operation to user description, opcode: %d",
             ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
  }

  const char *name = (const char *)arg;
  if (name == NULL) {
    return BLE_ATT_ERR_UNLIKELY;
  }

  int rc = os_mbuf_append(ctxt->om, name, strlen(name));
  return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* ========================================================================== *
 * PUBLIC FUNCTIONS
 * ========================================================================== */

/*
 *  Register the vehicle hooks the service drives and reads through.
 */
void gatt_svr_set_control(const ble_control_iface_t *control) {
  s_control = control;
}

/*
 * Called from ble.c car_status_task. Does nothing while no peer
 * listens.
 */
void gatt_svr_notify_car_status(void) {
  if (s_control == NULL || !speed_notify_status ||
      !speed_chr_conn_handle_inited) {
    return;
  }

  const uint16_t speed_kmh =
      (uint16_t)(s_control->get_state().speed_kmh + 0.5f);
  struct os_mbuf *om = ble_hs_mbuf_from_flat(&speed_kmh, sizeof(speed_kmh));
  if (om == NULL) {
    ESP_LOGE(TAG, "failed to allocate speed notification");
    return;
  }

  /* The stack takes ownership of the mbuf, also on failure */
  int rc =
      ble_gatts_notify_custom(speed_chr_conn_handle, speed_chr_val_handle, om);
  if (rc != 0) {
    ESP_LOGD(TAG, "failed to send speed notification, error code: %d", rc);
  }
}

/*
 *  Handle GATT attribute register events
 *      - Service register event
 *      - Characteristic register event
 *      - Descriptor register event
 */
void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
  /* Local variables */
  char buf[BLE_UUID_STR_LEN];

  /* Handle GATT attributes register events */
  switch (ctxt->op) {

  /* Service register event */
  case BLE_GATT_REGISTER_OP_SVC:
    ESP_LOGD(TAG, "registered service %s with handle=%d",
             ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf), ctxt->svc.handle);
    break;

  /* Characteristic register event */
  case BLE_GATT_REGISTER_OP_CHR:
    ESP_LOGD(TAG,
             "registering characteristic %s with "
             "def_handle=%d val_handle=%d",
             ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
             ctxt->chr.def_handle, ctxt->chr.val_handle);
    break;

  /* Descriptor register event */
  case BLE_GATT_REGISTER_OP_DSC:
    ESP_LOGD(TAG, "registering descriptor %s with handle=%d",
             ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf), ctxt->dsc.handle);
    break;

  /* Unknown event */
  default:
    assert(0);
    break;
  }
}

/*
 *  GATT server subscribe event callback
 *      1. Update speed notification subscription status
 */
void gatt_svr_subscribe_cb(struct ble_gap_event *event) {
  /* Check connection handle */
  if (event->subscribe.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
    ESP_LOGI(TAG, "subscribe event; conn_handle=%d attr_handle=%d",
             event->subscribe.conn_handle, event->subscribe.attr_handle);
  } else {
    ESP_LOGI(TAG, "subscribe by nimble stack; attr_handle=%d",
             event->subscribe.attr_handle);
  }

  /* Check attribute handle */
  if (event->subscribe.attr_handle == speed_chr_val_handle) {
    /* Update speed notification subscription status */
    speed_chr_conn_handle = event->subscribe.conn_handle;
    speed_chr_conn_handle_inited = true;
    speed_notify_status = event->subscribe.cur_notify;
  }
}

/*
 *  Drop the subscription, release the pedals and centre the steering.
 *  A controller that walks away must not leave the car driving or turning.
 */
void gatt_svr_reset_car_state(void) {
  speed_chr_conn_handle = BLE_HS_CONN_HANDLE_NONE;
  speed_chr_conn_handle_inited = false;
  speed_notify_status = false;

  /* Release the controls; without hooks there is nothing to release */
  if (s_control != NULL) {
    s_control->set_throttle(0.0f);
    s_control->set_brake(0.0f);
    s_control->set_steering(0.0f);
  }
}

/*
 *  GATT server initialization
 *      1. Initialize GATT service
 *      2. Update NimBLE host GATT services counter
 *      3. Add GATT services to server
 */
int gatt_svc_init(void) {
  /* Local variables */
  int rc = 0;

  /* 1. GATT service initialization */
  ble_svc_gatt_init();

  /* 2. Update GATT services counter */
  rc = ble_gatts_count_cfg(gatt_svr_svcs);
  if (rc != 0) {
    return rc;
  }

  /* 3. Add GATT services */
  rc = ble_gatts_add_svcs(gatt_svr_svcs);
  if (rc != 0) {
    return rc;
  }

  return 0;
}
