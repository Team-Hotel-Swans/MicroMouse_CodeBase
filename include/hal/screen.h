#ifndef SCREEN_H
#define SCREEN_H

#include <Arduino.h>
#include <U8g2lib.h>
#include "config/con.h"

namespace hal {
    namespace display {
        void setup();
        void DisplayLogo();
        void DisplayMode(config::OperatingMode OpMode);
        void DisplayClear();
    };
}

#endif // SCREEN_H