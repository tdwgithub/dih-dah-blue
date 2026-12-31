///=============================================================================
///
/// @copyright 2026 Todd D. Wade
///
/// @file pairing.h
/// @brief Which devices may key the rig, and pairing with new ones.
/// @details Holding the BOOT button for 3 seconds lets one new device pair
///          within the next minute.  Holding it for 10 seconds forgets every
///          paired device.  At any other time only paired devices can connect.
///
///          IMPORTANT: everything here runs in the NimBLE host task, except
///          pairing_init(), which is called before that task starts.
///
///=============================================================================
// clang-format off

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "host/ble_hs.h"

//
// What pairing needs from the rest of the program
//
typedef struct
{
    void (*advertise)(void);        // Start advertising, or start it again
    void (*set_led)(bool on);       // Ignored while a key line is closed
} pairing_calls_t;

///
/// @fn: pairing_init
/// @details Sets up the button and Bluetooth's security.  Call it after
///          nimble_port_init() and before the host task starts.
///
/// @param[in] calls - what pairing needs from the rest of the program
///
/// @returns none
///
void pairing_init(const pairing_calls_t *calls);

///
/// @fn: pairing_start
/// @details Starts watching the button.  Call it when the host is ready.
///
/// @param[in] none
///
/// @returns none
///
void pairing_start(void);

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
void pairing_setAdvertising(struct ble_gap_adv_params *params, struct ble_hs_adv_fields *fields);

///
/// @fn: pairing_handleEvent
/// @details Follows connections and decides which to trust.  Give it every GAP
///          event, before acting on the event.
///
/// @param[in] event - the event
///
/// @returns int - what the GAP event handler should return
///
int pairing_handleEvent(const struct ble_gap_event *event);

///
/// @fn: pairing_isTrusted
/// @details Tells whether a connection may key the rig.
///
/// @param[in] conn_handle - the connection
///
/// @returns bool - true if it may
///
bool pairing_isTrusted(uint16_t conn_handle);

///
/// @fn: pairing_isConnected
/// @details Tells whether anything is connected, trusted or not.
///
/// @param[in] none
///
/// @returns bool - true if something is
///
bool pairing_isConnected(void);

///
/// @fn: pairing_hasRoom
/// @details Tells whether another device may connect.  While pairing, only one
///          may be connected, so that only one can pair.
///
/// @param[in] none
///
/// @returns bool - true if one may
///
bool pairing_hasRoom(void);

///
/// @fn: pairing_reset
/// @details Forgets the connections, as Bluetooth has restarted.
///
/// @param[in] none
///
/// @returns none
///
void pairing_reset(void);
