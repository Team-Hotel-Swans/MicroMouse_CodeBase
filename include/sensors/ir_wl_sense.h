#ifndef IR_WL_SENSE_H
#define IR_WL_SENSE_H
#include "Adafruit_seesaw.h"

namespace Sensors
{
    class IR_Sensor {
        public:
        IR_Sensor(int LogicPin, int position);
        void detect_pos(int position);
        bool detected();
        private:
        int LogicPin{0};
        int position{0};
    };
    
    class WL_Sensor {
        public:
        WL_Sensor(float Threshold, int position, int adafruit_pin);
        void calibrate(bool Shade);
        long Read_Val(Adafruit_seesaw& Seesaw);
        bool detected(Adafruit_seesaw& Seesaw);  // Returns true if white line detected
        void detect_pos(int position);
        
        
        private:
        float Threshold{500};  // Default threshold for white line detection
        int position{0};
        int adafruit_pin{0};
        bool Shade{false};
    };

} // namespace Sensors

#endif