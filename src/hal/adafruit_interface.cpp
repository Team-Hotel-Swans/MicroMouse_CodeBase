#include "hal/adafruit_interface.h"
#include "Adafruit_seesaw.h"
#include "config/pinout.h"
#include <Arduino.h>

namespace hal {

    Adafruit::Adafruit(int I2C_Address) : Adafruit_seesaw() {
        Adafruit::I2C_Address = I2C_Address;
        connected = false;
    }

    bool Adafruit::Initialize() {
        // Initialize the I2C bus with SeeSaw
        if (!begin(I2C_Address)) {
            Serial.println("SeeSaw not found at address 0x");
            Serial.println(I2C_Address, HEX);
            connected = false;
            return false;
        }
        
        Serial.println("SeeSaw found!");
        Serial.println("Configuring analog pins...");
        connected = true;
        
        // SeeSaw analog pins (0-3) are configured for analog input by default
        // Perform initial reads to initialize I2C communication on those pins
        for (int i = 0; i < 4; i++) {
            int dummy = Adafruit_seesaw::analogRead(i);
            Serial.print("Pin ");
            Serial.print(i);
            Serial.print(" initial value: ");
            Serial.println(dummy);
            delay(10);
        }
        
        Serial.println("SeeSaw analog pins initialized!");
        Serial.println("I2C Connection Established!");
        return true;
    }

    void Adafruit::Establish_I2C_Connection() {
        if (!begin(I2C_Address)) {
            Serial.println("I2C Connection Failed! Please Try Again!");
            connected = false;
            return;
        }
        Serial.println("I2C Connection Established!");
        connected = true;
    }

    bool Adafruit::is_connected() const {
        return connected;
    }

    void Adafruit::Adjust_Address(int AddressAdd) {
        I2C_Address += AddressAdd;
    }

}