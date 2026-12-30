///=============================================================================
///
/// @copyright 2026 Todd D. Wade
///
/// @file pairing.c
/// @brief Which devices may key the rig, and pairing with new ones.
/// @details Strangers are kept out in three ways.  Outside the pairing minute
///          the radio ignores their attempts to connect, and the host refuses
///          to pair.  And no message is acted on until its connection is
///          encrypted with the key of a device that was paired with the button.
///
///=============================================================================
// clang-format off

#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "nimble/nimble_port.h"
#include "pairing.h"

#define BUTTON_GPIO                    GPIO_NUM_9           // BOOT.  Low while held
#define HOLD_PAIR_US                   (3 * 1000 * 1000)
#define HOLD_FORGET_US                 (10 * 1000 * 1000)
#define WINDOW_US                      (60 * 1000 * 1000)   // How long a new device may take
#define UNTRUSTED_US                   (10 * 1000 * 1000)   // Longest that an untrusted connection may last
#define IDLE_TICK_MS                   (250)                // Between looks at the button, to let the unit sleep
#define BUSY_TICK_MS                   (50)
#define PAIRING_ADV_ITVL               (0x00A0)             // 100ms (160 * 0.625ms), so that it is found quickly
#define MAX_PAIRED                     (CONFIG_BT_NIMBLE_MAX_BONDS)

//
// How the LED flashes.  A count of 0 goes on until something else is shown.
//
typedef struct
{
    int64_t on_us;
    int64_t off_us;
    int     count;
} flash_t;

static const flash_t FLASH_PAIRING = { 500 * 1000, 500 * 1000, 0 };
static const flash_t FLASH_PAIRED = { 100 * 1000, 100 * 1000, 10 };
static const flash_t FLASH_FORGOTTEN = { 1000 * 1000, 500 * 1000, 3 };

// Used for logging
static const char *TAG = "PAIRING";

static pairing_calls_t rest;
static struct ble_npl_callout tick_callout;

//
// The button
//
static bool button_seen_up = false;     // Ignore one that is stuck down from the start
static bool button_done = false;        // This press has already opened the window
static bool button_forgot = false;      // This press has already forgotten the devices
static int64_t button_since = 0;        // When it went down; 0 while it is up

//
// Pairing
//
static bool window_open = false;
static int64_t window_end = 0;

//
// The connection
//
static uint16_t link_handle = BLE_HS_CONN_HANDLE_NONE;
static int64_t link_since = 0;
static bool link_known = false;         // The device was paired before it connected
static bool link_may_pair = false;      // It connected while the window was open
static bool link_trusted = false;

//
// The LED
//
static const flash_t *flash = NULL;     // NULL while the LED is left alone
static int64_t flash_start = 0;
static bool flash_is_on = false;

//
// NimBLE has no header for this
//
void ble_store_config_init(void);

// =============================================
// INTERNAL PROTOTYPES
// =============================================

static void showFlash(const flash_t *which);
static void runFlash(int64_t now);
static bool isPaired(const ble_addr_t *addr);
static bool dropLink(void);
static void openWindow(void);
static void closeWindow(void);
static void forgetAll(void);
static void watchButton(int64_t now);
static void tick(struct ble_npl_event *event);
static void linkEncrypted(uint16_t conn_handle, int status);

// =============================================
// LED
// =============================================

///
/// @fn: showFlash
/// @details Starts flashing the LED, or stops.
///
/// @param[in] which - how to flash, or NULL to stop
///
/// @returns none
///
static void showFlash(const flash_t *which)
{
    flash = which;
    flash_start = esp_timer_get_time();
    if (flash_is_on)
    {
        rest.set_led(false);
        flash_is_on = false;
    }
}

///
/// @fn: runFlash
/// @details Switches the LED when it is time to.
///
/// @param[in] now - the time, in microseconds
///
/// @returns none
///
static void runFlash(int64_t now)
{
    int64_t     period = 0;
    int64_t     since = now - flash_start;
    bool        on = false;

    if (flash != NULL)
    {
        period = flash->on_us + flash->off_us;
        if (
               (flash->count > 0) &&
               (since >= period * flash->count)
           )
        {
            showFlash(NULL);
        }
        else
        {
            on = ((since % period) < flash->on_us);
            if (on != flash_is_on)
            {
                rest.set_led(on);
                flash_is_on = on;
            }
        }
    }
}

// =============================================
// PAIRED DEVICES AND THE WINDOW
// =============================================

///
/// @fn: isPaired
/// @details Tells whether a device is paired.
///
/// @param[in] addr - its address
///
/// @returns bool - true if it is
///
static bool isPaired(const ble_addr_t *addr)
{
    ble_addr_t      paired[MAX_PAIRED];
    int             count = 0;
    bool            ret = false;

    if (ble_store_util_bonded_peers(paired, &count, MAX_PAIRED) == 0)
    {
        for (int i = 0; i < count; ++i)
        {
            if (ble_addr_cmp(&paired[i], addr) == 0)
            {
                ret = true;
            }
        }
    }

    return ret;
}

///
/// @fn: dropLink
/// @details Ends the connection, if there is one.
///
/// @param[in] none
///
/// @returns bool - true if a disconnect event will follow
///
static bool dropLink(void)
{
    int             rc = BLE_HS_ENOTCONN;

    link_trusted = false;
    if (link_handle != BLE_HS_CONN_HANDLE_NONE)
    {
        rc = ble_gap_terminate(link_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc == BLE_HS_ENOTCONN)
        {
            link_handle = BLE_HS_CONN_HANDLE_NONE;
        }
    }

    return (rc != BLE_HS_ENOTCONN);
}

///
/// @fn: openWindow
/// @details Lets a new device pair for a while.  Whatever is connected is
///          dropped, as the unit takes one connection.
///
/// @param[in] none
///
/// @returns none
///
static void openWindow(void)
{
    ESP_LOGI(TAG, "Ready to pair");
    window_open = true;
    window_end = esp_timer_get_time() + WINDOW_US;
    ble_hs_cfg.sm_sec_lvl = 0;
    showFlash(&FLASH_PAIRING);
    if (!dropLink())
    {
        rest.advertise();
    }
}

///
/// @fn: closeWindow
/// @details Lets no more devices pair.  One that is already pairing may finish.
///
/// @param[in] none
///
/// @returns none
///
static void closeWindow(void)
{
    if (window_open)
    {
        ESP_LOGI(TAG, "No longer ready to pair");
        window_open = false;
        ble_hs_cfg.sm_sec_lvl = 1;          // The host then refuses to pair
        showFlash(NULL);
        if (link_handle == BLE_HS_CONN_HANDLE_NONE)
        {
            rest.advertise();
        }
    }
}

///
/// @fn: forgetAll
/// @details Forgets every paired device.
///
/// @param[in] none
///
/// @returns none
///
static void forgetAll(void)
{
    ble_addr_t      paired[MAX_PAIRED];
    int             count = 0;

    ESP_LOGW(TAG, "Forgetting every paired device");
    if (ble_store_util_bonded_peers(paired, &count, MAX_PAIRED) == 0)
    {
        for (int i = 0; i < count; ++i)
        {
            (void)ble_store_util_delete_peer(&paired[i]);
        }
    }

    // Any device that is still connected is no longer a paired one
    link_known = false;
    link_may_pair = false;
    (void)dropLink();
    closeWindow();
    showFlash(&FLASH_FORGOTTEN);
}

///
/// @fn: watchButton
/// @details Acts on the button once it has been held for long enough.
///
/// @param[in] now - the time, in microseconds
///
/// @returns none
///
static void watchButton(int64_t now)
{
    if (gpio_get_level(BUTTON_GPIO) != 0)
    {
        button_seen_up = true;
        button_done = false;
        button_forgot = false;
        button_since = 0;
    }
    else if (button_seen_up)
    {
        if (button_since == 0)
        {
            button_since = now;
        }
        if (
               (!button_forgot) &&
               (now - button_since >= HOLD_FORGET_US)
           )
        {
            button_forgot = true;
            forgetAll();
        }
        else if (
                    (!button_done) &&
                    (now - button_since >= HOLD_PAIR_US)
                )
        {
            button_done = true;
            openWindow();
        }
    }
}

///
/// @fn: tick
/// @details Watches the button, the window and the connection, and runs the
///          LED.  Then sets itself to be called again.
///
/// @param[in] event - the callout's event (unused)
///
/// @returns none
///
static void tick(struct ble_npl_event *event)
{
    int64_t         now = esp_timer_get_time();
    bool            busy = false;

    watchButton(now);

    if (
           (window_open) &&
           (now >= window_end)
       )
    {
        closeWindow();
    }

    // Don't let a device that can't prove itself keep the others out
    if (
           (link_handle != BLE_HS_CONN_HANDLE_NONE) &&
           (!link_trusted) &&
           (now - link_since >= UNTRUSTED_US)
       )
    {
        link_since = now;
        if (!dropLink())
        {
            rest.advertise();
        }
    }

    runFlash(now);

    busy = (
               (flash != NULL) ||
               (button_since != 0)
           );
    (void)ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(busy ? BUSY_TICK_MS : IDLE_TICK_MS));
}

// =============================================
// CONNECTIONS
// =============================================

///
/// @fn: linkEncrypted
/// @details Decides whether to trust a connection, now that it is encrypted or
///          has failed to be.
///
/// @param[in] conn_handle - the connection
/// @param[in] status - 0 if it is encrypted
///
/// @returns none
///
static void linkEncrypted(uint16_t conn_handle, int status)
{
    struct ble_gap_conn_desc    desc;
    bool                        ok = false;

    ok = (
             (status == 0) &&
             (conn_handle == link_handle) &&
             (ble_gap_conn_find(conn_handle, &desc) == 0) &&
             (desc.sec_state.encrypted) &&
             (desc.sec_state.bonded)
         );

    if (
           (ok) &&
           (link_known) &&
           (!window_open)
       )
    {
        link_trusted = true;
    }
    else if (
                (ok) &&
                (!link_known) &&
                (link_may_pair)
            )
    {
        ESP_LOGI(TAG, "Paired with a new device");
        link_trusted = true;
        closeWindow();
        showFlash(&FLASH_PAIRED);
    }
    else
    {
        //
        // It failed, or it is a stranger.  Or it is paired already, but the
        // window is open and it would keep the new device out.
        //
        ESP_LOGW(TAG, "Connection refused; status=%d", status);
        if (
               (ok) &&
               (!link_known)
           )
        {
            (void)ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        (void)dropLink();
    }
}

// =============================================
// CALLED FROM THE REST OF THE PROGRAM
// =============================================

///
/// @fn: pairing_init
/// @details Sets up the button and Bluetooth's security.  Call it after
///          nimble_port_init() and before the host task starts.
///
/// @param[in] calls - what pairing needs from the rest of the program
///
/// @returns none
///
void pairing_init(const pairing_calls_t *calls)
{
    const gpio_config_t button_conf =
    {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    rest = *calls;
    gpio_config(&button_conf);

    //
    // Neither end has a screen or keys to check a number with, so the button
    // is what proves that the operator wants the device.
    //
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_sec_lvl = 1;              // Refuse to pair until the window opens
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_store_config_init();

    ble_npl_callout_init(&tick_callout, nimble_port_get_dflt_eventq(), tick, NULL);
}

///
/// @fn: pairing_start
/// @details Starts watching the button.  Call it when the host is ready.
///
/// @param[in] none
///
/// @returns none
///
void pairing_start(void)
{
    (void)ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(IDLE_TICK_MS));
}

///
/// @fn: pairing_setAdvertising
/// @details Says who may connect: anyone while pairing, otherwise only paired
///          devices.  Call it while not advertising.
///
/// @param[in,out] params - the advertising parameters
/// @param[in,out] fields - what is advertised
///
/// @returns none
///
void pairing_setAdvertising(struct ble_gap_adv_params *params, struct ble_hs_adv_fields *fields)
{
    ble_addr_t      paired[MAX_PAIRED];
    int             count = 0;
    int             rc = 0;

    if (window_open)
    {
        // A new device looks for this flag, so that it picks the right unit
        fields->flags = BLE_HS_ADV_F_DISC_LTD | BLE_HS_ADV_F_BREDR_UNSUP;
        params->itvl_min = PAIRING_ADV_ITVL;
        params->itvl_max = PAIRING_ADV_ITVL;
        params->filter_policy = BLE_HCI_ADV_FILT_NONE;
    }
    else
    {
        params->filter_policy = BLE_HCI_ADV_FILT_CONN;
        rc = ble_store_util_bonded_peers(paired, &count, MAX_PAIRED);
        if (rc == 0)
        {
            rc = ble_gap_wl_set(paired, count);
        }
        if (rc != 0)
        {
            // Strangers can then connect, but still can't pair or key the rig
            ESP_LOGE(TAG, "Failed to limit who connects; rc=%d", rc);
            params->filter_policy = BLE_HCI_ADV_FILT_NONE;
        }
        ESP_LOGI(TAG, "Paired devices: %d", count);
    }
}

///
/// @fn: pairing_handleEvent
/// @details Follows connections and decides which to trust.  Give it every GAP
///          event, before acting on the event.
///
/// @param[in] event - the event
///
/// @returns int - what the GAP event handler should return
///
int pairing_handleEvent(const struct ble_gap_event *event)
{
    struct ble_gap_conn_desc    desc;
    int                         ret = 0;

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0)
            {
                link_handle = event->connect.conn_handle;
                link_since = esp_timer_get_time();
                link_trusted = false;
                link_may_pair = window_open;
                link_known = (
                                 (ble_gap_conn_find(link_handle, &desc) == 0) &&
                                 (isPaired(&desc.peer_id_addr))
                             );
            }
        break;

        case BLE_GAP_EVENT_DISCONNECT:
            link_handle = BLE_HS_CONN_HANDLE_NONE;
            link_trusted = false;
        break;

        case BLE_GAP_EVENT_ENC_CHANGE:
            linkEncrypted(event->enc_change.conn_handle, event->enc_change.status);
        break;

        case BLE_GAP_EVENT_REPEAT_PAIRING:
            //
            // A device that is paired here has lost its own key and asks to
            // pair again.  It has to be treated as a new one.
            //
            ret = BLE_GAP_REPEAT_PAIRING_IGNORE;
            if (
                   (window_open) &&
                   (link_may_pair) &&
                   (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) &&
                   (ble_store_util_delete_peer(&desc.peer_id_addr) == 0)
               )
            {
                link_known = false;
                ret = BLE_GAP_REPEAT_PAIRING_RETRY;
            }
        break;

        default:
        break;
    }

    return ret;
}

///
/// @fn: pairing_isTrusted
/// @details Tells whether a connection may key the rig.
///
/// @param[in] conn_handle - the connection
///
/// @returns bool - true if it may
///
bool pairing_isTrusted(uint16_t conn_handle)
{
    return (
               (link_trusted) &&
               (conn_handle == link_handle)
           );
}

///
/// @fn: pairing_reset
/// @details Forgets the connection, as Bluetooth has restarted.
///
/// @param[in] none
///
/// @returns none
///
void pairing_reset(void)
{
    link_handle = BLE_HS_CONN_HANDLE_NONE;
    link_trusted = false;
}
