#include "hal/motor.h"
#include <Arduino.h>

namespace hal {

    Motor::Motor(int DrivePin, int RotationPin) {
        Motor::pin1 = DrivePin;
        Motor::pin2 = RotationPin;
    }

    void Motor::ReadSpeed(void) {
        currentspeed = analogRead(pin1);
    }


}