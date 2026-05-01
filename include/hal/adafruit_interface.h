#ifndef ADAFRUIT_INTERFACE_H
#define ADAFRUIT_INTERFACE_H

#include "Adafruit_seesaw.h"
#include <Wire.h>

namespace hal {
    class Adafruit: public Adafruit_seesaw {
        public:
        Adafruit(int I2C_Address = 0x49);  // Default SeeSaw address
        bool Initialize();
        void Establish_I2C_Connection();
        void Adjust_Address(int AddressAdd);
        bool is_connected() const;
        
        private:
        int I2C_Address;
        bool connected = false;
    };
}

#endif