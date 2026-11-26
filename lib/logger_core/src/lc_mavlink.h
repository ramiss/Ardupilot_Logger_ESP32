// Single include point for the official MAVLink C library (ardupilotmega dialect).
#pragma once

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

#include <ardupilotmega/mavlink.h>

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

// The ring/record code assumes these.
static_assert(MAVLINK_MSG_REMOTE_LOG_DATA_BLOCK_FIELD_DATA_LEN == 200, "block size");
static_assert(MAV_REMOTE_LOG_DATA_BLOCK_START == 2147483646, "START seqno");
static_assert(MAV_REMOTE_LOG_DATA_BLOCK_STOP == 2147483645, "STOP seqno");
