#include "sensors/ir_wl_sense.h"
#include "Adafruit_seesaw.h"
#include <Arduino.h>
#include "config/pinout.h"
#include "hal/adafruit_interface.h"

namespace Sensors
{
    WL_Sensor::WL_Sensor(float ThresholdVal, int position, int adafruit_pin) {
        WL_Sensor::Threshold = ThresholdVal;
        WL_Sensor::position = position;
        WL_Sensor::adafruit_pin = adafruit_pin;
    }

    long WL_Sensor::Read_Val(Adafruit_seesaw& Seesaw) {
        int val = Seesaw.analogRead(adafruit_pin);
        // Scale from 10-bit (0-1023) to 12-bit (0-4095) for consistency
        return val * 4;
    }

    bool WL_Sensor::detected(Adafruit_seesaw& Seesaw) {
        // Read the analog value from the sensor
        int val = Seesaw.analogRead(adafruit_pin);
        // Scale from 10-bit (0-1023) to 12-bit (0-4095)
        int scaled_val = val * 4;
        // White line detected if value is BELOW threshold
        // (white reflects less, lower analog reading than black track)
        return scaled_val < Threshold;
    }

    void WL_Sensor::calibrate(bool Shade) {
        // Placeholder for future calibration logic
        WL_Sensor::Shade = Shade;
    }

    IR_Sensor::IR_Sensor(int LogicPin, int position) {
        IR_Sensor::LogicPin = LogicPin;
        IR_Sensor::position = position;
    }

    bool IR_Sensor::detected() {
        // Simple single read - avoids debouncing delays
        // Returns true if HIGH signal (obstacle/line detected)
        return digitalRead(LogicPin) == HIGH;
    }

    void IR_Sensor::detect_pos(int position) {
        switch (position) {
            case 0:
                Serial.println("Front Left!");
                break;
            case 1:
                Serial.println("Front Center!");
                break;
            case 2:
                Serial.println("Front Right!");
                break;
            case 3:
                Serial.println("Back Left!");
                break;
            case 4:
                Serial.println("Back Right!");
                break;
            default:
                if (position < 0 || position > 4) {
                    Serial.println("Invalid Position! Position Value too big or too small");
                }
                break;
        }
    }
}
