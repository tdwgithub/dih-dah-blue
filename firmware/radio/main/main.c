///=============================================================================
///
/// @copyright 2024, 2025, 2026 Todd D. Wade
///
/// @file radio_side_main.c (NimBLE version for ESP32-C6)
/// @brief Radio-side BLE server for wireless CW paddle
/// @details This ESP32-C6 acts as a BLE GATT server using NimBLE stack.
///          It receives paddle transition events from the paddle-side
///          client over BLE, and keys the radio transmitter with precise timing.
///
///=============================================================================
// clang-format off

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"

// NimBLE includes
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "store/config/ble_store_config.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_pm.h"
#include "esp_task_wdt.h"
#include "soc/rtc.h"
#include "pairing.h"


//#define LOG_PADDLES                    (1)
#define LOW_POWER_MODE                 (0)  // Enable for production power savings - DISABLED FOR DEBUGGING
#define DIRECT_KEYING                  (1)  // Key GPIO directly in BLE callback for lowest latency
#define KEY_TASK_PRIORITY              (7)  // High priority for immediate keying response (unused if DIRECT_KEYING)
#define INTERNAL_ANTENNA_GPIO          (GPIO_NUM_14)

//
// Radio keying GPIOs
//
#define RADIO_KEY_GPIO                 GPIO_NUM_1   // Keys for both DIT and DAH (direct radio keying)
#define DIT_GPIO                       GPIO_NUM_0   // DIT paddle output only
#define DAH_GPIO                       GPIO_NUM_2   // DAH paddle output only

//
// This is the signal level for GPIO to use to ACTIVATE the solid-state relay.
//
#define RELAY_ACTIVE                   (0)

//
// IO control macros
//
#define SET_IO(io, state)               do {gpio_hold_dis(io);  gpio_set_level(io, state); gpio_hold_en(io); } while (0)

//
// The longest that a key line may stay closed.  If a release never comes, the
// lines open by themselves.
//
#define MAX_CLOSED_US                  (10 * 1000 * 1000)

//
// Timed messages come from a sender that makes Morse by itself, not from an
// operator's paddle.  The link delivers messages unevenly, so each is held for
// a moment, then keyed at the spacing it was sent with.  HOLD_US has to be
// longer than the link's delays vary.
//
#define MODE_TIMED                     (100)               // In the packet's mode.  A paddle's modes are 0 to 3
#define HOLD_US                        (100 * 1000)
#define MAX_TIMED_CLOSED_US            (2 * 1000 * 1000)   // The longest element is far shorter than this
#define NEW_START_US                   (1000 * 1000)       // After a pause this long, work out the timing afresh
#define MAX_WAITING                    (64)                // Timed messages waiting for their moment

//
// A paddle and a sender of timed messages can be connected at once.  The
// paddle always wins: the sender is told to stop, and the rest of what it
// sends is ignored until it answers with EVENT_STOP, or pauses.
//
#define TIMED_PAUSE_US                 (3 * 1000 * 1000)   // Longer than a gap between words at the slowest speed
#define PADDLE_PAUSE_US                (1000 * 1000)       // The paddle is in use for this long after it was touched

//
// Logging macros - in LOW_POWER_MODE, verbose logs are completely disabled
//
#ifdef LOW_POWER_MODE
    #define LOG_VERBOSE(tag, format, ...)  do {} while(0)  // No logging in low power mode
#else
    #define LOG_VERBOSE(tag, format, ...)  ESP_LOGI(tag, format, ##__VA_ARGS__)
#endif

//
// BLE Power and Connection Parameters
// Optimized for power savings while maintaining acceptable CW keying latency
//
#define BLE_TX_POWER_LEVEL             ESP_PWR_LVL_N12     // -12 dBm - low power, short range

#ifdef LOW_POWER_MODE
    #define BLE_CONN_ITVL_MIN          12                  // 15ms (12 * 1.25ms) - matches paddle-side normal interval
    #define BLE_CONN_ITVL_MAX          12                  // 15ms - same as min for consistency
    #define BLE_CONN_SLAVE_LATENCY     0                   // Don't skip events - better CW response
    #define STATS_INTERVAL_MS          120000              // 120 seconds - reduce CPU wake events
#else
    #define BLE_CONN_ITVL_MIN          12                  // 15ms (12 * 1.25ms) - matches paddle-side normal interval
    #define BLE_CONN_ITVL_MAX          12                  // 15ms - same as min for consistency
    #define BLE_CONN_SLAVE_LATENCY     0                   // Don't skip any events
    #define STATS_INTERVAL_MS          30000               // 30 seconds
#endif

#define BLE_CONN_SUPERVISION_TIMEOUT   200                 // 2 seconds (200 * 10ms) - faster reconnect detection
#define BLE_ADV_ITVL_MIN               0x0320              // 500ms (800 * 0.625ms) - saves power
#define BLE_ADV_ITVL_MAX               0x0640              // 1000ms (1600 * 0.625ms)

//
// BLE Server configuration (must match paddle-side)
//
#define RADIO_SERVICE_UUID16    0x1234
#define RADIO_CHAR_UUID16       0x5678
#define RADIO_DEVICE_NAME       "CW_Radio"

// Used for logging
static const char *TAG = "CW_RADIO";

//
// BLE Packet structure (must match paddle-side)
//
typedef struct __attribute__((packed))
{
    uint8_t paddle_type;     // 0=dit, 1=dah
    uint8_t event_type;      // 0=press, 1=release, 2=stop (timed messages only)
    uint8_t mode;            // Current paddle mode, or MODE_TIMED
    uint16_t duration_ms;    // Press duration (0-65535ms), only meaningful for RELEASE
    uint64_t timestamp;      // Relative timing for precise reconstruction
} ble_morse_packet_t;

//
// Paddle types
//
typedef enum
{
    PADDLE_DIT = 0,
    PADDLE_DAH = 1
} paddle_type_t;

//
// Event types
//
typedef enum
{
    EVENT_PRESS = 0,
    EVENT_RELEASE = 1,
    EVENT_STOP = 2           // Drop what is waiting and open the key lines
} event_type_t;

//
// A timed message waiting for its moment
//
typedef struct
{
    int64_t due;             // When to act on it, in microseconds
    uint8_t paddle_type;
    uint8_t event_type;
} timed_event_t;

//
// What closed the key lines
//
typedef enum
{
    OWNER_NONE = 0,          // They are open
    OWNER_PADDLE,
    OWNER_TIMED
} line_owner_t;

//
// Opens the key lines if they have been closed for too long
//
static esp_timer_handle_t closed_timer = NULL;

//
// The LED shares its pin with the straight-key line.  While a line is closed
// the LED can't be used for anything else.  Protected by line_spinlock, as the
// lines and the LED are switched from different tasks.
//
static line_owner_t line_owner = OWNER_NONE;
static portMUX_TYPE line_spinlock = portMUX_INITIALIZER_UNLOCKED;

//
// Timed messages, oldest first, and the timer that acts on them.  Protected by
// timed_spinlock, as they arrive in one task and are keyed in another.
//
static timed_event_t timed_events[MAX_WAITING];
static size_t timed_first = 0;
static size_t timed_count = 0;
static int64_t timed_offset = 0;    // From the sender's clock to when to key, in microseconds
static int64_t timed_last_due = 0;  // Of the newest message; 0 if there has been none
static esp_timer_handle_t timed_timer = NULL;
static portMUX_TYPE timed_spinlock = portMUX_INITIALIZER_UNLOCKED;

//
// Keeps the unit out of light sleep while a paddle or other sender is
// connected.  At the short intervals the link uses, the unit can fail to wake
// from light sleep.  The outputs would then keep their state, and as no timer
// runs in light sleep, nothing would open them.
//
static esp_pm_lock_handle_t awake_lock = NULL;
static bool is_awake = false;       // The lock is held

//
// Who is keying.  Used only in the NimBLE host task.
//
static uint16_t paddle_sender = BLE_HS_CONN_HANDLE_NONE;    // The connection of the last paddle used
static int64_t paddle_seen = 0;                             // When it was last touched
static uint16_t timed_sender = BLE_HS_CONN_HANDLE_NONE;     // The connection that sends timed messages
static int64_t timed_seen = 0;                              // When the last one came
static bool timed_refused = false;                          // It was told to stop

static uint8_t own_addr_type;

// Characteristic value handle (filled in during registration)
static uint16_t char_val_handle;

//
// Timing tracking for precise reconstruction
//
static uint64_t last_packet_timestamp = 0;

//
// Statistics
//
static struct
{
    uint32_t packets_received;
    uint32_t packets_dropped;      // Track dropped packets when queue full
    uint32_t queue_high_water;     // Track maximum queue depth
    uint32_t dits_received;
    uint32_t dahs_received;
    uint32_t connections;
    uint32_t disconnections;
} stats = {0};

// Spinlock for protecting stats from concurrent access
static portMUX_TYPE stats_spinlock = portMUX_INITIALIZER_UNLOCKED;

//
// Async packet processing queue
//
#define PACKET_QUEUE_SIZE 32
static QueueHandle_t packet_queue = NULL;

// Task handles for potential graceful shutdown
static TaskHandle_t keying_task_handle = NULL;
static TaskHandle_t stats_task_handle = NULL;

//
// Keying timing state
//
static uint64_t last_key_end_time = 0;

// =============================================
// INTERNAL PROTOTYPES
// =============================================

static void closeLine(line_owner_t owner, uint8_t paddle_type, uint64_t max_closed_us);
static void openLines(void);
static line_owner_t lineOwner(void);
static void openLinesOf(line_owner_t owner);
static void setLed(bool on);
static void stayAwake(bool on);
static void closedTooLong(void *arg);
static void addTimed(const ble_morse_packet_t *packet);
static void dropTimed(void);
static void waitForTimed(void);
static void keyTimed(void *arg);
static void tellToStop(uint16_t conn_handle);
static void stopTimed(void);
static void takeTimed(uint16_t conn_handle, const ble_morse_packet_t *packet);
static void takePaddle(uint16_t conn_handle, const ble_morse_packet_t *packet);
static void senderLost(uint16_t conn_handle);
static void startAdvertising(void);

// =============================================
// KEY LINES
// =============================================

///
/// @fn: stayAwake
/// @details Keeps the unit awake, or lets it sleep again.  Called only from
///          the NimBLE host task.
///
/// @param[in] on - true to stay awake
///
/// @returns none
///
static void stayAwake(bool on)
{
    if (
           (on) &&
           (!is_awake)
       )
    {
        ESP_ERROR_CHECK(esp_pm_lock_acquire(awake_lock));
    }
    else if (
                (!on) &&
                (is_awake)
            )
    {
        ESP_ERROR_CHECK(esp_pm_lock_release(awake_lock));
    }
    is_awake = on;
}

///
/// @fn: closeLine
/// @details Closes a paddle's key line and the straight-key line, and limits
///          how long they can stay closed.
///
/// @param[in] owner - what is closing it
/// @param[in] paddle_type - PADDLE_DIT or PADDLE_DAH
/// @param[in] max_closed_us - the limit, in microseconds
///
/// @returns none
///
static void closeLine(line_owner_t owner, uint8_t paddle_type, uint64_t max_closed_us)
{
    esp_err_t       ret = ESP_OK;

    portENTER_CRITICAL(&line_spinlock);
    line_owner = owner;
    SET_IO(RADIO_KEY_GPIO, RELAY_ACTIVE);
    if (paddle_type == PADDLE_DIT)
    {
        SET_IO(DIT_GPIO, RELAY_ACTIVE);
    }
    else
    {
        SET_IO(DAH_GPIO, RELAY_ACTIVE);
    }
    portEXIT_CRITICAL(&line_spinlock);

    //
    // The time runs from the first line to close, so further presses don't
    // extend it: the timer is then already running, which isn't an error.
    // It is started after closing the line, so that a line can never be
    // closed without it.
    //
    ret = esp_timer_start_once(closed_timer, max_closed_us);
    if (
           (ret != ESP_OK) &&
           (ret != ESP_ERR_INVALID_STATE)
       )
    {
        openLines();
    }
}

///
/// @fn: openLines
/// @details Opens every key line.
///
/// @param[in] none
///
/// @returns none
///
static void openLines(void)
{
    portENTER_CRITICAL(&line_spinlock);
    line_owner = OWNER_NONE;
    SET_IO(RADIO_KEY_GPIO, RELAY_ACTIVE ^ 1);
    SET_IO(DIT_GPIO, RELAY_ACTIVE ^ 1);
    SET_IO(DAH_GPIO, RELAY_ACTIVE ^ 1);
    portEXIT_CRITICAL(&line_spinlock);

    // Not running if the lines were already open, which doesn't matter
    (void)esp_timer_stop(closed_timer);
}

///
/// @fn: lineOwner
/// @details Tells what closed the key lines.
///
/// @param[in] none
///
/// @returns line_owner_t - what did, or OWNER_NONE if they are open
///
static line_owner_t lineOwner(void)
{
    line_owner_t    ret = OWNER_NONE;

    portENTER_CRITICAL(&line_spinlock);
    ret = line_owner;
    portEXIT_CRITICAL(&line_spinlock);

    return ret;
}

///
/// @fn: openLinesOf
/// @details Opens every key line, unless something else closed them.
///
/// @param[in] owner - what may have closed them
///
/// @returns none
///
static void openLinesOf(line_owner_t owner)
{
    if (lineOwner() == owner)
    {
        openLines();
    }
}

///
/// @fn: setLed
/// @details Switches the LED while pairing.  This also closes the straight-key
///          line, which the relay on the published board isn't connected to.
///
/// @param[in] on - true to light it
///
/// @returns none
///
static void setLed(bool on)
{
    portENTER_CRITICAL(&line_spinlock);
    if (line_owner == OWNER_NONE)
    {
        SET_IO(RADIO_KEY_GPIO, on ? RELAY_ACTIVE : (RELAY_ACTIVE ^ 1));
    }
    portEXIT_CRITICAL(&line_spinlock);
}

///
/// @fn: closedTooLong
/// @details Timer callback: opens the key lines, as no release has come.  They
///          stay open until the next press.
///
/// @param[in] arg - timer callback argument (unused)
///
/// @returns none
///
static void closedTooLong(void *arg)
{
    openLines();
    ESP_LOGW(TAG, "Key lines opened: closed for too long");
}

// =============================================
// TIMED MESSAGES
// =============================================

///
/// @fn: addTimed
/// @details Works out when to act on a timed message, and adds it to those
///          waiting.  The first after a pause is held for HOLD_US, and sets the
///          timing for those that follow.
///
/// @param[in] packet - the message
///
/// @returns none
///
static void addTimed(const ble_morse_packet_t *packet)
{
    int64_t     now = esp_timer_get_time();
    int64_t     sent = (int64_t)packet->timestamp * 1000;
    int64_t     due = 0;
    bool        full = false;

    portENTER_CRITICAL(&timed_spinlock);
    due = sent + timed_offset;
    if (
           (timed_last_due == 0) ||
           (now - timed_last_due > NEW_START_US) ||
           (due < timed_last_due) ||
           (due - now > NEW_START_US)
       )
    {
        //
        // The first, or one that doesn't follow on from the last: the
        // sender's clock may have started again.
        //
        due = now + HOLD_US;
        if (due < timed_last_due)
        {
            due = timed_last_due;
        }
        timed_offset = due - sent;
    }
    else if (due < now)
    {
        //
        // It came too late to be on time.  Those that follow move by as much,
        // so that one gap is stretched and no element is cut short.
        //
        due = now;
        timed_offset = due - sent;
    }

    full = (timed_count >= MAX_WAITING);
    if (!full)
    {
        timed_event_t *event = &timed_events[(timed_first + timed_count) % MAX_WAITING];

        event->due = due;
        event->paddle_type = packet->paddle_type;
        event->event_type = packet->event_type;
        ++timed_count;
        timed_last_due = due;
    }
    portEXIT_CRITICAL(&timed_spinlock);

    if (full)
    {
        // Losing one message could lose a release, so give them all up
        dropTimed();
        openLinesOf(OWNER_TIMED);
    }
    else
    {
        waitForTimed();
    }
}

///
/// @fn: dropTimed
/// @details Forgets the timed messages that are waiting.  Call openLinesOf()
///          after it, not before, or one of them could still close a line.
///
/// @param[in] none
///
/// @returns none
///
static void dropTimed(void)
{
    portENTER_CRITICAL(&timed_spinlock);
    timed_count = 0;
    timed_last_due = 0;
    portEXIT_CRITICAL(&timed_spinlock);
}

///
/// @fn: waitForTimed
/// @details Sets the timer for the oldest timed message that is waiting.
///
/// @param[in] none
///
/// @returns none
///
static void waitForTimed(void)
{
    int64_t     wait = 0;
    bool        waiting = false;

    portENTER_CRITICAL(&timed_spinlock);
    waiting = (timed_count > 0);
    if (waiting)
    {
        wait = timed_events[timed_first].due - esp_timer_get_time();
    }
    portEXIT_CRITICAL(&timed_spinlock);

    if (waiting)
    {
        // If keyTimed() runs between these two, it has set the timer itself
        (void)esp_timer_stop(timed_timer);
        (void)esp_timer_start_once(timed_timer, (wait > 0) ? (uint64_t)wait : 0);
    }
}

///
/// @fn: keyTimed
/// @details Timer callback: acts on the timed messages whose moment has come.
///
/// @param[in] arg - timer callback argument (unused)
///
/// @returns none
///
static void keyTimed(void *arg)
{
    timed_event_t   event;
    bool            ready = true;

    while (ready)
    {
        portENTER_CRITICAL(&timed_spinlock);
        ready = (
                    (timed_count > 0) &&
                    (timed_events[timed_first].due <= esp_timer_get_time())
                );
        if (ready)
        {
            event = timed_events[timed_first];
            timed_first = (timed_first + 1) % MAX_WAITING;
            --timed_count;
        }
        portEXIT_CRITICAL(&timed_spinlock);

        if (
               (ready) &&
               (event.event_type == EVENT_PRESS)
           )
        {
            closeLine(OWNER_TIMED, event.paddle_type, MAX_TIMED_CLOSED_US);
        }
        else if (ready)
        {
            openLinesOf(OWNER_TIMED);
        }
    }

    waitForTimed();
}

// =============================================
// WHO IS KEYING
// =============================================

///
/// @fn: tellToStop
/// @details Tells a sender of timed messages that the rest of its text won't be
///          keyed.  Only such senders are told, and they expect it, so it is
///          sent without their having subscribed to it.
///
/// @param[in] conn_handle - the sender's connection
///
/// @returns none
///
static void tellToStop(uint16_t conn_handle)
{
    const uint8_t       notice = EVENT_STOP;
    struct os_mbuf     *om = ble_hs_mbuf_from_flat(&notice, sizeof(notice));

    // If it can't be told, what it sends is still ignored
    if (om != NULL)
    {
        (void)ble_gatts_notify_custom(conn_handle, char_val_handle, om);
    }
}

///
/// @fn: stopTimed
/// @details Stops keying timed messages, and refuses the rest of the text.
///
/// @param[in] none
///
/// @returns none
///
static void stopTimed(void)
{
    dropTimed();
    openLinesOf(OWNER_TIMED);
    if (!timed_refused)
    {
        timed_refused = true;
        tellToStop(timed_sender);
    }
}

///
/// @fn: takeTimed
/// @details Acts on a timed message, unless its sender has to give way to a
///          paddle or to another such sender.
///
/// @param[in] conn_handle - the sender's connection
/// @param[in] packet - the message
///
/// @returns none
///
static void takeTimed(uint16_t conn_handle, const ble_morse_packet_t *packet)
{
    int64_t     now = esp_timer_get_time();

    if (packet->event_type == EVENT_STOP)
    {
        if (conn_handle == timed_sender)
        {
            dropTimed();
            openLinesOf(OWNER_TIMED);
            timed_sender = BLE_HS_CONN_HANDLE_NONE;
            timed_refused = false;
        }
    }
    else if (
                (timed_sender != BLE_HS_CONN_HANDLE_NONE) &&
                (timed_sender != conn_handle) &&
                (now - timed_seen < TIMED_PAUSE_US)
            )
    {
        tellToStop(conn_handle);
    }
    else
    {
        if (
               (timed_sender != conn_handle) ||
               (now - timed_seen >= TIMED_PAUSE_US)
           )
        {
            timed_refused = false;
        }
        timed_sender = conn_handle;
        timed_seen = now;

        if (
               (lineOwner() == OWNER_PADDLE) ||
               (now - paddle_seen < PADDLE_PAUSE_US)
           )
        {
            stopTimed();
        }
        if (!timed_refused)
        {
            addTimed(packet);
        }
    }
}

///
/// @fn: takePaddle
/// @details Keys what a paddle does, at once.  A press stops any text that is
///          being sent.
///
/// @param[in] conn_handle - the paddle's connection
/// @param[in] packet - its message
///
/// @returns none
///
static void takePaddle(uint16_t conn_handle, const ble_morse_packet_t *packet)
{
    paddle_sender = conn_handle;
    paddle_seen = esp_timer_get_time();

    if (packet->event_type == EVENT_PRESS)
    {
        if (
               (timed_sender != BLE_HS_CONN_HANDLE_NONE) &&
               (paddle_seen - timed_seen < TIMED_PAUSE_US)
           )
        {
            stopTimed();
        }
        closeLine(OWNER_PADDLE, packet->paddle_type, MAX_CLOSED_US);
    }
    else
    {
        openLinesOf(OWNER_PADDLE);
    }
}

///
/// @fn: senderLost
/// @details Opens the key lines if the device that closed them has gone, as its
///          release may have been lost with the link.
///
/// @param[in] conn_handle - the connection that has ended
///
/// @returns none
///
static void senderLost(uint16_t conn_handle)
{
    if (conn_handle == timed_sender)
    {
        dropTimed();
        openLinesOf(OWNER_TIMED);
        timed_sender = BLE_HS_CONN_HANDLE_NONE;
        timed_refused = false;
    }
    if (conn_handle == paddle_sender)
    {
        openLinesOf(OWNER_PADDLE);
        paddle_sender = BLE_HS_CONN_HANDLE_NONE;
    }
}

#ifdef LOW_POWER_MODE

///
/// @fn: disableUARTConsole
/// @details Disables UART console output to save 5-10 mA power consumption.
///          Call after initialization is complete.
///
/// @param[in] none
///
/// @returns none
///
static void disableUARTConsole(void)
{
    // Flush any pending output
    uart_wait_tx_done(CONFIG_ESP_CONSOLE_UART_NUM, pdMS_TO_TICKS(100));

    // Disable UART TX to save power (console becomes silent)
    uart_driver_delete(CONFIG_ESP_CONSOLE_UART_NUM);

    ESP_LOGI(TAG, "UART console disabled for power savings (last message)");
}
#endif

// =============================================
// GPIO CONFIGURATION
// =============================================

///
/// @fn: initGPIO
/// @details Configures GPIO pins for radio keying outputs (RADIO_KEY, DIT, DAH),
///          internal antenna selection, and the timers for the key lines
///
/// @param[in] none
///
/// @returns none
///
static void initGPIO(void)
{
    const esp_timer_create_args_t timer_args =
    {
        .callback = closedTooLong,
        .name = "key_closed"
    };

    const esp_timer_create_args_t timed_args =
    {
        .callback = keyTimed,
        .name = "key_timed"
    };

    // Without these the key lines have no time limit, so don't run
    ESP_ERROR_CHECK(esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "connected", &awake_lock));
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &closed_timer));
    ESP_ERROR_CHECK(esp_timer_create(&timed_args, &timed_timer));

    //
    // Choose "open" before the pins become outputs, as an output starts low,
    // which would close the lines for a moment
    //
    openLines();

    // Configure radio keying outputs (all three)
    gpio_config_t io_conf =
    {
        .pin_bit_mask = (1ULL << RADIO_KEY_GPIO) | (1ULL << DIT_GPIO) | (1ULL << DAH_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    //
    // Set initial state of paddle IO so that we don't key the
    // rig on power-up, then hold the levels.
    //
    // GPIO0-GPIO2 are LP GPIO pins on ESP32-C6. When light sleep is enabled,
    // the LP GPIO controller takes over these pads during sleep and resets them
    // to input/low unless gpio_hold_en() is called. Hold must be released before
    // each gpio_set_level() and re-enabled afterward.
    //
    openLines();

    //
    // Configure internal antenna for XIAO ESP32C6 - reuse io_conf
    // GPIO 3 = LOW enables RF switch, GPIO 14 = LOW selects internal PCB antenna
    //
    io_conf.pin_bit_mask = (1ULL << GPIO_NUM_3) | (1ULL << INTERNAL_ANTENNA_GPIO);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);

    SET_IO(GPIO_NUM_3, 0);

    vTaskDelay(pdMS_TO_TICKS(10));   // Brief delay for RF switch

    gpio_set_level(INTERNAL_ANTENNA_GPIO, 0);  // LOW = internal PCB antenna
    LOG_VERBOSE(TAG, "Internal antenna configured (GPIO3=LOW, GPIO14=LOW)");

    LOG_VERBOSE(TAG, "GPIO configured: KEY=%d, DIT=%d, DAH=%d",
             RADIO_KEY_GPIO, DIT_GPIO, DAH_GPIO);
    ESP_LOGI(TAG, "initGPIO() complete");
}

// =============================================
// PADDLE PACKET PROCESSING
// =============================================

///
/// @fn: processPaddlePacket
/// @details Processes paddle packet - either keys GPIO directly in BLE callback
///          (DIRECT_KEYING) or queues for async processing.
///
/// @param[in] conn_handle - the connection it came over
/// @param[in] data - pointer to packet data
/// @param[in] len - length of packet data in bytes
///
/// @returns none
///
static void processPaddlePacket(uint16_t conn_handle, const uint8_t *data, uint16_t len)
{
    if (len != sizeof(ble_morse_packet_t))
    {
        return;  // Drop silently - can't afford logging here
    }

    const ble_morse_packet_t *packet = (const ble_morse_packet_t *)data;
    portENTER_CRITICAL(&stats_spinlock);
    stats.packets_received++;
    portEXIT_CRITICAL(&stats_spinlock);

    if (packet->mode == MODE_TIMED)
    {
        takeTimed(conn_handle, packet);
        return;
    }

#if (DIRECT_KEYING==1)
    //
    // Key GPIO directly in BLE callback for lowest latency.
    // gpio_hold_dis/en brackets required: GPIO0-GPIO2 are LP GPIO on ESP32-C6
    // and gpio_set_level() is ignored while hold is active.
    //
    takePaddle(conn_handle, packet);
    if (packet->event_type == EVENT_PRESS)
    {
        if (packet->paddle_type == PADDLE_DIT)
        {
            portENTER_CRITICAL(&stats_spinlock);
            stats.dits_received++;
            portEXIT_CRITICAL(&stats_spinlock);
        }
        else
        {
            portENTER_CRITICAL(&stats_spinlock);
            stats.dahs_received++;
            portEXIT_CRITICAL(&stats_spinlock);
        }
    }
#else
    // Queue packet for async processing
    if (xQueueSend(packet_queue, packet, 0) != pdTRUE)
    {
        portENTER_CRITICAL(&stats_spinlock);
        stats.packets_dropped++;
        portEXIT_CRITICAL(&stats_spinlock);
    }
    else
    {
        // Track queue high water mark (fast operation)
        UBaseType_t queue_depth = uxQueueMessagesWaiting(packet_queue);
        portENTER_CRITICAL(&stats_spinlock);
        if (queue_depth > stats.queue_high_water)
        {
            stats.queue_high_water = queue_depth;
        }
        portEXIT_CRITICAL(&stats_spinlock);
    }
#endif
}

// =============================================
// NimBLE GATT SERVER
// =============================================

///
/// @fn: gatt_char_access
/// @details GATT characteristic access callback for write and read operations.
///          Handles incoming paddle packets from BLE client.
///
/// @param[in] conn_handle_param - BLE connection handle
/// @param[in] attr_handle - attribute handle
/// @param[in] ctxt - GATT access context containing operation and data
/// @param[in] arg - user argument (unused)
///
/// @returns int - 0 on success, BLE error code on failure
///
static int gatt_char_access(uint16_t conn_handle_param, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int             ret = 0;

    switch (ctxt->op)
    {
        case BLE_GATT_ACCESS_OP_WRITE_CHR:
            // CRITICAL: No logging here - must be ultra-fast!
            if (pairing_isTrusted(conn_handle_param))
            {
                processPaddlePacket(conn_handle_param, ctxt->om->om_data, ctxt->om->om_len);
            }
            ret = 0;
        break;

        case BLE_GATT_ACCESS_OP_READ_CHR:
            // Could return statistics or status here if needed
            ret = 0;
        break;

        default:
            ret = BLE_ATT_ERR_UNLIKELY;
        break;
    }

    return ret;
}

// GATT service definition
static const struct ble_gatt_svc_def gatt_svcs[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(RADIO_SERVICE_UUID16),
        .characteristics = (struct ble_gatt_chr_def[])
        {
            {
                .uuid = BLE_UUID16_DECLARE(RADIO_CHAR_UUID16),
                .access_cb = gatt_char_access,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_NOTIFY |
                         BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
                .val_handle = &char_val_handle,
            },
            {
                0, // No more characteristics
            }
        },
    },
    {
        0, // No more services
    },
};

// =============================================
// NimBLE GAP EVENT HANDLING
// =============================================

///
/// @fn: gap_event_handler
/// @details Handles NimBLE GAP events including connection, disconnection,
///          advertising completion, and connection parameter updates
///
/// @param[in] event - pointer to GAP event structure
/// @param[in] arg - user argument (unused)
///
/// @returns int - 0, or the answer to a request to pair again
///
static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    int             ret = pairing_handleEvent(event);

    LOG_VERBOSE(TAG, "GAP event: type=%d", event->type);

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:
            ESP_LOGI(TAG, "BLE_GAP_EVENT_CONNECT: status=%d", event->connect.status);
            ESP_LOGI(TAG, "BLE connection %s; status=%d",
                     event->connect.status == 0 ? "established" : "failed",
                     event->connect.status);

            if (event->connect.status == 0)
            {
                stayAwake(true);
                portENTER_CRITICAL(&stats_spinlock);
                stats.connections++;
                portEXIT_CRITICAL(&stats_spinlock);
                // Connection interval is managed by the paddle side (central),
                // which adapts it based on detected CW speed. Do not counter-request here.
            }

            // Connecting ended the advertising, and there may be room for another
            startAdvertising();
        break;

        case BLE_GAP_EVENT_DISCONNECT:
            // First of all: the release may have been lost with the link
            senderLost(event->disconnect.conn.conn_handle);
            stayAwake(pairing_isConnected());

            ESP_LOGI(TAG, ">>> BLE disconnected; reason=%d (restarting advertising)", event->disconnect.reason);
            portENTER_CRITICAL(&stats_spinlock);
            stats.disconnections++;
            portEXIT_CRITICAL(&stats_spinlock);

            // Restart advertising
            startAdvertising();
        break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            LOG_VERBOSE(TAG, "Advertising complete; reason=%d", event->adv_complete.reason);
            startAdvertising();
        break;

        case BLE_GAP_EVENT_CONN_UPDATE:
        {
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->conn_update.conn_handle, &desc);
            if (rc == 0)
            {
                ESP_LOGI(TAG, "Conn params updated: interval=%d (%.1fms), latency=%d, timeout=%d",
                         desc.conn_itvl, desc.conn_itvl * 1.25,
                         desc.conn_latency, desc.supervision_timeout);
            }
            else
            {
                ESP_LOGW(TAG, "Conn update status=%d, but couldn't get params (rc=%d)",
                         event->conn_update.status, rc);
            }
        }
        break;

        case BLE_GAP_EVENT_MTU:
            LOG_VERBOSE(TAG, "MTU update event; conn_handle=%d mtu=%d",
                     event->mtu.conn_handle, event->mtu.value);
        break;
    }

    return ret;
}

// =============================================
// BLE ADVERTISING
// =============================================

///
/// @fn: startAdvertising
/// @details Configures and starts BLE advertising with device name and service UUID.
///          Makes radio side discoverable to paddle side client.  Starts
///          afresh if it is already advertising, and stops if no other device
///          may connect.
///
/// @param[in] none
///
/// @returns none
///
static void startAdvertising(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    int rc;

    LOG_VERBOSE(TAG, ">>> startAdvertising() called");

    (void)ble_gap_adv_stop();
    if (!pairing_hasRoom())
    {
        ESP_LOGI(TAG, ">>> Advertising STOPPED (no room for another device)");
        return;
    }

    memset(&fields, 0, sizeof(fields));
    memset(&adv_params, 0, sizeof(adv_params));

    // Set flags: General discoverable + BR/EDR not supported
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    // Set device name in advertising data
    fields.name = (uint8_t *)RADIO_DEVICE_NAME;
    fields.name_len = strlen(RADIO_DEVICE_NAME);
    fields.name_is_complete = 1;

    LOG_VERBOSE(TAG, "Setting advertising name to: %s (len=%d)", RADIO_DEVICE_NAME, fields.name_len);

    // Set service UUID
    fields.uuids16 = (ble_uuid16_t[])
    {
        BLE_UUID16_INIT(RADIO_SERVICE_UUID16)
    };

    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = BLE_ADV_ITVL_MIN;  // 500ms - power savings
    adv_params.itvl_max = BLE_ADV_ITVL_MAX;  // 1000ms
    pairing_setAdvertising(&adv_params, &fields);

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to set advertising data; rc=%d", rc);
        return;
    }

    LOG_VERBOSE(TAG, "Advertising fields set successfully");

    // Begin advertising
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event_handler, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to start advertising; rc=%d", rc);
        return;
    }

    ESP_LOGI(TAG, ">>> Advertising ACTIVE (interval: %d-%dms)",
             (adv_params.itvl_min * 625) / 1000, (adv_params.itvl_max * 625) / 1000);
}

// =============================================
// NimBLE STACK INITIALIZATION
// =============================================

///
/// @fn: on_sync
/// @details Called when NimBLE host is synchronized and ready.
///          Configures address, prints device info, and starts advertising.
///
/// @param[in] none
///
/// @returns none
///
static void on_sync(void)
{
    int rc;

    ESP_LOGI(TAG, "NimBLE host synchronized");

    // Ensure we have a valid address
    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to ensure address; rc=%d", rc);
        return;
    }

    // Figure out address to use while advertising (no privacy for now)
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to infer address type; rc=%d", rc);
        return;
    }

    // Print our BLE address
    uint8_t addr_val[6] = {0};
    rc = ble_hs_id_copy_addr(own_addr_type, addr_val, NULL);
    ESP_LOGI(TAG, "Device Address: %02x:%02x:%02x:%02x:%02x:%02x (type=%d)",
             addr_val[5], addr_val[4], addr_val[3],
             addr_val[2], addr_val[1], addr_val[0],
             own_addr_type);

    ESP_LOGI(TAG, "Starting advertising as: %s", RADIO_DEVICE_NAME);

    // Begin advertising
    startAdvertising();
    pairing_start();
}

///
/// @fn: on_reset
/// @details Called when NimBLE host resets due to error or controller reset
///
/// @param[in] reason - reset reason code
///
/// @returns none
///
static void on_reset(int reason)
{
    // The links are gone, and there may be no disconnect events
    dropTimed();
    openLines();
    timed_sender = BLE_HS_CONN_HANDLE_NONE;
    timed_refused = false;
    paddle_sender = BLE_HS_CONN_HANDLE_NONE;
    stayAwake(false);
    pairing_reset();

    ESP_LOGE(TAG, "NimBLE host reset; reason=%d", reason);
}

///
/// @fn: nimble_host_task
/// @details FreeRTOS task that runs the NimBLE host stack
///
/// @param[in] param - task parameter (unused)
///
/// @returns none
///
static void nimble_host_task(void *param)
{
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

///
/// @fn: initBLE
/// @details Initializes NimBLE stack as GATT server, configures TX power,
///          registers services and characteristics, and starts host task
///
/// @param[in] none
///
/// @returns none
///
static void initBLE(void)
{
    const pairing_calls_t pairing_calls =
    {
        .advertise = startAdvertising,
        .set_led = setLed
    };
    int rc;

    // Configure power management for reduced power consumption
    esp_pm_config_t pm_config =
    {
        .max_freq_mhz = 80,  // Maximum CPU frequency
        .min_freq_mhz = 40,   // Minimum CPU frequency during light sleep
        .light_sleep_enable = true   // Enabled: may add 1-3ms wake latency, test for acceptability
    };
    ESP_ERROR_CHECK(esp_pm_configure(&pm_config));
    ESP_LOGI(TAG, "Power management configured: CPU 80/40 MHz, light sleep enabled");

    // Initialize NVS (required for BLE)
    esp_err_t ret = nvs_flash_init();
    if ( (ret == ESP_ERR_NVS_NO_FREE_PAGES) || (ret == ESP_ERR_NVS_NEW_VERSION_FOUND) )
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }

    ESP_ERROR_CHECK(ret);

    // Initialize NimBLE
    ESP_ERROR_CHECK(nimble_port_init());

    // Set TX power for balance between range and power consumption
    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, BLE_TX_POWER_LEVEL));
    ESP_ERROR_CHECK(esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, BLE_TX_POWER_LEVEL));
    ESP_LOGI(TAG, "BLE TX power configured for power savings (0 dBm)");

    // Initialize the NimBLE host configuration
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    pairing_init(&pairing_calls);

    // Initialize standard GAP and GATT services
    ble_svc_gap_init();
    ble_svc_gatt_init();

    // Initialize GATT services
    rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to count GATT services; rc=%d", rc);
    }

    rc = ble_gatts_add_svcs(gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to add GATT services; rc=%d", rc);
    }

    // Set device name in GAP service
    rc = ble_svc_gap_device_name_set(RADIO_DEVICE_NAME);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Failed to set device name; rc=%d", rc);
    }
    else
    {
        ESP_LOGI(TAG, "GAP device name set to: %s", RADIO_DEVICE_NAME);
    }

    // Start the NimBLE host task
    nimble_port_freertos_init(nimble_host_task);

    ESP_LOGI(TAG, "NimBLE initialized successfully");
}

// =============================================
// STATISTICS TASK
// =============================================

///
/// @fn: statsTask
/// @details FreeRTOS task that periodically logs connection and packet statistics
///
/// @param[in] param - task parameter (unused)
///
/// @returns none (does not return - runs forever)
///
static void statsTask(void *param)
{
    static uint32_t stats_cycles = 0;

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(STATS_INTERVAL_MS));

        // Get current CPU frequency
        rtc_cpu_freq_config_t freq_config;
        rtc_clk_cpu_freq_get_config(&freq_config);

        // Take a snapshot of stats under lock
        uint32_t local_connections, local_disconnections;
        uint32_t local_packets_received, local_packets_dropped;
        uint32_t local_queue_high_water, local_dits, local_dahs;

        portENTER_CRITICAL(&stats_spinlock);
        local_connections = stats.connections;
        local_disconnections = stats.disconnections;
        local_packets_received = stats.packets_received;
        local_packets_dropped = stats.packets_dropped;
        local_queue_high_water = stats.queue_high_water;
        local_dits = stats.dits_received;
        local_dahs = stats.dahs_received;
        portEXIT_CRITICAL(&stats_spinlock);

        ESP_LOGI(TAG, "=== Statistics ===");
        ESP_LOGI(TAG, "CPU Frequency: %" PRIu32 " MHz", freq_config.freq_mhz);
        ESP_LOGI(TAG, "Connected: %s", pairing_isConnected() ? "YES" : "NO");
        ESP_LOGI(TAG, "Connections: %" PRIu32, local_connections);
        ESP_LOGI(TAG, "Disconnections: %" PRIu32, local_disconnections);
        ESP_LOGI(TAG, "Packets: %" PRIu32 " (dropped: %" PRIu32 ")",
                 local_packets_received, local_packets_dropped);
        ESP_LOGI(TAG, "Queue High Water: %" PRIu32 " / %d", local_queue_high_water, PACKET_QUEUE_SIZE);
        ESP_LOGI(TAG, "DITs: %" PRIu32 ", DAHs: %" PRIu32, local_dits, local_dahs);

        // Reset packet counters periodically to prevent overflow (keep connections/disconnections)
        // 720 cycles at 120s = ~24 hours, or 720 cycles at 30s = ~6 hours
        if (++stats_cycles >= 720)
        {
            ESP_LOGI(TAG, "Resetting packet counters (periodic cycle)");
            portENTER_CRITICAL(&stats_spinlock);
            stats.packets_received = 0;
            stats.packets_dropped = 0;
            stats.queue_high_water = 0;
            stats.dits_received = 0;
            stats.dahs_received = 0;
            portEXIT_CRITICAL(&stats_spinlock);
            stats_cycles = 0;
        }
    }
}

// =============================================
// RADIO KEYING TASK (ASYNC FROM BLE)
// =============================================

#if (DIRECT_KEYING==0)

///
/// @fn: radioKeyingTask
/// @details FreeRTOS task that processes queued paddle packets and controls
///          radio keying outputs. Runs asynchronously from BLE to maintain
///          fast BLE response while allowing precise timing control.
///
/// @param[in] pvParameters - task parameter (unused)
///
/// @returns none (does not return - runs forever)
///
static void radioKeyingTask(void *pvParameters)
{
    ble_morse_packet_t packet;

    ESP_LOGI(TAG, "Radio keying task started (press/release mode)");

    while (1)
    {
        // Wait for packet from queue (this task blocks, but BLE doesn't!)
        if (xQueueReceive(packet_queue, &packet, portMAX_DELAY) == pdTRUE)
        {
        #ifndef LOW_POWER_MODE
            const char* paddle_str = (packet.paddle_type == PADDLE_DIT) ? "DIT" : "DAH";
            const char* event_str = (packet.event_type == EVENT_PRESS) ? "PRESS" : "RELEASE";
            LOG_VERBOSE(TAG, "Processing: %s %s (ts=%" PRIu64 ")", event_str, paddle_str, packet.timestamp);
        #endif

            if (packet.event_type == EVENT_PRESS)
            {
                // PRESS event - key transmitter ON immediately
                closeLine(packet.paddle_type, MAX_CLOSED_US);

                if (packet.paddle_type == PADDLE_DIT)
                {
                    portENTER_CRITICAL(&stats_spinlock);
                    stats.dits_received++;
                    portEXIT_CRITICAL(&stats_spinlock);
                }
                else
                {
                    portENTER_CRITICAL(&stats_spinlock);
                    stats.dahs_received++;
                    portEXIT_CRITICAL(&stats_spinlock);
                }

            #ifndef LOW_POWER_MODE
                LOG_VERBOSE(TAG, "Keyed ON: %s", paddle_str);
            #endif
            }
            else // EVENT_RELEASE
            {
                // RELEASE event - key transmitter OFF immediately
                openLines();

            #ifndef LOW_POWER_MODE
                LOG_VERBOSE(TAG, "Keyed OFF: %s (duration was %d ms)", paddle_str, packet.duration_ms);
            #endif
            }

            last_packet_timestamp = packet.timestamp;
            last_key_end_time = esp_timer_get_time() / 1000;
        }
    }
}
#endif // DIRECT_KEYING==0

// =============================================
// MAIN
// =============================================

///
/// @fn: app_main
/// @details Main entry point for radio side application. Initializes GPIO,
///          creates packet queue, starts keying task, initializes BLE,
///          and starts statistics task.
///
/// @param[in] none
///
/// @returns none
///
void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  Wireless CW Paddle - Radio Side");
    ESP_LOGI(TAG, "  BLE GATT Server (NimBLE/ESP32-C6)");
    ESP_LOGI(TAG, "========================================");

    // Initialize hardware
    ESP_LOGI(TAG, "Initializing GPIO...");
    initGPIO();
    ESP_LOGI(TAG, "GPIO initialization complete");

#if (DIRECT_KEYING==1)
    ESP_LOGI(TAG, "Direct keying mode - GPIO keyed in BLE callback");
#else
    // Create async packet queue
    ESP_LOGI(TAG, "Creating packet queue...");
    packet_queue = xQueueCreate(PACKET_QUEUE_SIZE, sizeof(ble_morse_packet_t));
    if (packet_queue == NULL)
    {
        ESP_LOGE(TAG, "Failed to create packet queue");
        return;
    }
    ESP_LOGI(TAG, "Packet queue created");

    // Start async radio keying task
    ESP_LOGI(TAG, "Starting radio keying task...");
    xTaskCreate(radioKeyingTask, "radio_key", 4096, NULL, KEY_TASK_PRIORITY, &keying_task_handle);
    ESP_LOGI(TAG, "Radio keying task started");
#endif

    // Initialize BLE
    ESP_LOGI(TAG, "Initializing BLE...");
    initBLE();
    ESP_LOGI(TAG, "BLE initialization complete");

    // Start statistics task (2560 bytes for logging + local structs)
#ifndef LOW_POWER_MODE
    ESP_LOGI(TAG, "Starting statistics task...");
    xTaskCreate(statsTask, "stats", 2560, NULL, 5, &stats_task_handle);
    ESP_LOGI(TAG, "Statistics task started");
#else
    ESP_LOGI(TAG, "Statistics task disabled (low power mode)");
#endif
    ESP_LOGI(TAG, "Radio-side initialization complete");
    ESP_LOGI(TAG, "Waiting for paddle-side connection...");

#ifdef LOW_POWER_MODE
    // Check power management locks before disabling console
    vTaskDelay(pdMS_TO_TICKS(1000));  // Wait for system to settle

    ESP_LOGI(TAG, "=== Power Management Status ===");
    esp_pm_dump_locks(stdout);

    // Disable UART console for power savings (5-10 mA)
    vTaskDelay(pdMS_TO_TICKS(500));  // Brief delay to ensure last log prints
    disableUARTConsole();
#else

#endif
}
