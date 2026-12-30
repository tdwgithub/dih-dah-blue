///=============================================================================
///
/// @copyright 2026 Todd D. Wade
///
/// @file pairing.h
/// @brief Which radio unit this paddle uses, and pairing with another.
/// @details Holding the BOOT button for 3 seconds looks for a radio unit that
///          is also ready to pair, for up to a minute.  The paddle keeps the
///          one it has until it has paired with another.
///
///=============================================================================
// clang-format off

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "host/ble_hs.h"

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
void pairing_init(void);

///
/// @fn: pairing_hasRadio
/// @details Tells which radio unit is paired.
///
/// @param[out] addr - receives its address, if there is one; or NULL
///
/// @returns bool - true if there is one
///
bool pairing_hasRadio(ble_addr_t *addr);

///
/// @fn: pairing_isOpen
/// @details Tells whether the paddle is looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns bool - true if it is
///
bool pairing_isOpen(void);

///
/// @fn: pairing_open
/// @details Starts looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns none
///
void pairing_open(void);

///
/// @fn: pairing_close
/// @details Stops looking for a radio unit to pair with.
///
/// @param[in] none
///
/// @returns none
///
void pairing_close(void);

///
/// @fn: pairing_isTimeUp
/// @details Tells whether the paddle has looked for long enough.
///
/// @param[in] none
///
/// @returns bool - true if it is looking and should stop
///
bool pairing_isTimeUp(void);

///
/// @fn: pairing_wasButtonHeld
/// @details Looks at the button.  Call it often.
///
/// @param[in] none
///
/// @returns bool - true once for each press, when it has been held for 3 s
///
bool pairing_wasButtonHeld(void);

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
bool pairing_isWanted(const struct ble_gap_disc_desc *heard);

///
/// @fn: pairing_secure
/// @details Starts encrypting a new connection, or pairing.  An
///          ENC_CHANGE event follows.
///
/// @param[in] conn_handle - the connection
///
/// @returns int - 0 on success, otherwise a NimBLE error code
///
int pairing_secure(uint16_t conn_handle);

///
/// @fn: pairing_finish
/// @details Checks a connection that is now encrypted.  If the paddle was
///          pairing, this radio unit takes the place of any other.
///
/// @param[in] conn_handle - the connection
///
/// @returns bool - true if the connection can be used
///
bool pairing_finish(uint16_t conn_handle);
