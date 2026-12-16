#pragma once

#ifndef ROO_COMMS_PIN_DIGITS
#define ROO_COMMS_PIN_DIGITS 6
#endif
#ifndef ROO_COMMS_HUB_MIN_PIN_DIGITS
#define ROO_COMMS_HUB_MIN_PIN_DIGITS 6
#endif
static_assert(ROO_COMMS_PIN_DIGITS >= 4 && ROO_COMMS_PIN_DIGITS <= 10,
              "Device PIN must have 4 to 10 digits");
static_assert(ROO_COMMS_HUB_MIN_PIN_DIGITS >= 4 &&
                  ROO_COMMS_HUB_MIN_PIN_DIGITS <= 10,
              "Hub minimum must be 4 to 10 digits");
