#ifndef MOTOR_H
#define MOTOR_H

namespace hal {
    /// @brief enum that declares the Speedset (driving direction) of the motors
    enum class RotationDirection {
        clockwise,
        anticlockwise

    };

    class Motor {
        public:
        Motor(int DrivePin, int RotationPin);
        void SetRotation(RotationDirection Rotation);
        void Brake(void);
        void Coast(void);
        void ReadSpeed(void);
        
        private: 
        int pin1{0};
        int pin2{0};
        float currentspeed{0};
        RotationDirection rotation_direction{RotationDirection::clockwise};
    };
}


#endif