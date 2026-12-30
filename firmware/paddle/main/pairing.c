///=============================================================================
///
/// @copyright 2026 Todd D. Wade
///
/// @file pairing.c
/// @brief Which radio unit this paddle uses, and pairing with another.
/// @details NimBLE keeps the paired radio unit's address and key in flash, so
///          they last through deep sleep and power-off.
///
///=============================================================================
// clang-format off

#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "ulp/shared_data.h"
#include "pairing.h"

#define BUTTON_GPIO                        GPIO_NUM_9           // BOOT.  Low while held
#define HOLD_US                            (3 * 1000 * 1000)
#define WINDOW_US                          (60 * 1000 * 1000)   // As long as the radio unit waits
#define MAX_PAIRED                         (CONFIG_BT_NIMBLE_MAX_BONDS)

//
// Our app label
//
static const char *TAG = "PAIRING";

static volatile bool    window_open = false;    // Accessed from BLE callbacks and the queue task
static volatile int64_t window_end = 0;
static int64_t          button_since = 0;       // When it went down; 0 while it is up
static bool             button_done = false;    // This press has been acted on

//
// NimBLE has no header for this
//
void ble_store_config_init(void);

//
// Internal prototypes
//
static int listPaired(ble_addr_t *paired);

///
/// @fn: listPaired
/// @details Lists the radio units that are paired.
///
/// @param[out] paired - receives up to MAX_PAIRED addresses
///
/// @returns int - how many there are
///
static int listPaired(ble_addr_t *paired)
{
    int         count = 0;

    if (ble_store_util_bonded_peers(paired, &count, MAX_PAIRED) != 0)
    {
        count = 0;
    }

    return count;
}

///
/// @fn: pairing_init
/// @details Sets up the button and Bluetooth's security, and reads which radio
///          unit is paired.  Call it after each nimble_port_init(), before the
///          host task starts.
///
/// @param[in] none
///
/// @returns none
///
void pairing_init(void)
{
    const gpio_config_t button_config =
    {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&button_config);

    //
    // Neither end has a screen or keys to check a number with, so the radio
    // unit's button is what proves that the operator wants this paddle.
    //
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();
}

///
/// @fn: pairing_hasRadio
/// @details Tells which radio unit is paired.
///
/// @param[out] addr - receives its address, if there is one; or NULL
///
/// @returns bool - true if there is one
///
bool pairing_hasRadio(ble_addr_t *addr)
{
    ble_addr_t  paired[MAX_PAIRED];
    int         count = listPaired(paired);

    if (
           (count > 0) &&
           (addr != NULL)
       )
    {
        // There is only ever one, unless the power failed while changing it
        *addr = paired[count - 1];
    }

    return (count > 0);
}

///
/// @fn: pairing_isOpen
/// @details Tells whether the paddle is looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns bool - true if it is
///
bool pairing_isOpen(void)
{
    return window_open;
}

///
/// @fn: pairing_open
/// @details Starts looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns none
///
void pairing_open(void)
{
    ESP_LOGI(TAG, "Looking for a radio unit to pair with");
    window_end = esp_timer_get_time() + WINDOW_US;
    window_open = true;
}

///
/// @fn: pairing_close
/// @details Stops looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns none
///
void pairing_close(void)
{
    window_open = false;
}

///
/// @fn: pairing_isTimeUp
/// @details Tells whether the paddle has looked for long enough.
///
/// @param[in] none
///
/// @returns bool - true if it is looking and should stop
///
bool pairing_isTimeUp(void)
{
    return (
               (window_open) &&
               (esp_timer_get_time() >= window_end)
           );
}

///
/// @fn: pairing_wasButtonHeld
/// @details Looks at the button.  Call it often.
///
/// @param[in] none
///
/// @returns bool - true once for each press, when it has been held for 3 s
///
bool pairing_wasButtonHeld(void)
{
    int64_t     now = esp_timer_get_time();
    bool        ret = false;

    if (gpio_get_level(BUTTON_GPIO) != 0)
    {
        button_since = 0;
        button_done = false;
    }
    else if (button_since == 0)
    {
        button_since = now;
    }
    else if (
                (!button_done) &&
                (now - button_since >= HOLD_US)
            )
    {
        button_done = true;
        ret = true;
    }

    return ret;
}

///
/// @fn: pairing_isWanted
/// @details Tells whether to connect to a device that was heard: while
///          pairing, any radio unit that is ready to pair; otherwise only the
///          paired one.
///
/// @param[in] heard - what it sent
///
/// @returns bool - true to connect to it
///
bool pairing_isWanted(const struct ble_gap_disc_desc *heard)
{
    struct ble_hs_adv_fields    fields;
    ble_addr_t                  radio;
    bool                        ret = false;

    if (window_open)
    {
        ret = (
                  (ble_hs_adv_parse_fields(&fields, heard->data, heard->length_data) == 0) &&
                  (fields.name != NULL) &&
                  (fields.name_len == strlen(RADIO_DEVICE_NAME)) &&
                  (memcmp(fields.name, RADIO_DEVICE_NAME, fields.name_len) == 0) &&
                  ((fields.flags & BLE_HS_ADV_F_DISC_LTD) != 0)
              );
    }
    else
    {
        ret = (
                  (pairing_hasRadio(&radio)) &&
                  (ble_addr_cmp(&radio, &heard->addr) == 0)
              );
    }

    return ret;
}

///
/// @fn: pairing_secure
/// @details Starts encrypting a new connection, or pairing.  An
///          ENC_CHANGE event follows.
///
/// @param[in] conn_handle - the connection
///
/// @returns int - 0 on success, otherwise a NimBLE error code
///
int pairing_secure(uint16_t conn_handle)
{
    struct ble_gap_conn_desc    desc;
    int                         rc = ble_gap_conn_find(conn_handle, &desc);

    if (
           (rc == 0) &&
           (window_open)
       )
    {
        //
        // If it is the one already paired, start again with a new key: the
        // radio unit may have forgotten the old one.
        //
        (void)ble_store_util_delete_peer(&desc.peer_id_addr);
    }
    if (rc == 0)
    {
        rc = ble_gap_security_initiate(conn_handle);
    }

    return rc;
}

///
/// @fn: pairing_finish
/// @details Checks a connection that is now encrypted.  If the paddle was
///          pairing, this radio unit takes the place of any other.
///
/// @param[in] conn_handle - the connection
///
/// @returns bool - true if the connection can be used
///
bool pairing_finish(uint16_t conn_handle)
{
    struct ble_gap_conn_desc    desc;
    ble_addr_t                  paired[MAX_PAIRED];
    int                         count = 0;
    bool                        ret = false;

    ret = (
              (ble_gap_conn_find(conn_handle, &desc) == 0) &&
              (desc.sec_state.encrypted) &&
              (desc.sec_state.bonded)
          );
    if (
           (ret) &&
           (window_open)
       )
    {
        count = listPaired(paired);
        for (int i = 0; i < count; ++i)
        {
            if (ble_addr_cmp(&paired[i], &desc.peer_id_addr) != 0)
            {
                (void)ble_store_util_delete_peer(&paired[i]);
            }
        }
        window_open = false;
        ESP_LOGI(TAG, "Paired with a radio unit");
    }

    return ret;
}
