#include "hal/motor_control.h"
#include <Arduino.h>
#include "hal/motor.h"


namespace hal {


    Encoder::Encoder(int pin) {
        Encoder::pin = pin;

    }

    void Encoder::Period() {;
        intctr--;
        if (DISTANCE != 0) {
            DISTANCE--; 
        }
        if (intctr == 0) {
            intctr = intctrmax;
            newVal = micros();
            difference = newVal - oldVal;
            oldVal = newVal;
        }
    }
}