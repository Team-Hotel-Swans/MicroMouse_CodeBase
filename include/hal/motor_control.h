#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

namespace hal {
    class Encoder {
        public:
        Encoder(int pin); // Constructor 
        void Period(void);
        const int intctrmax = 3;
        volatile int intctr = intctrmax;
        volatile int DISTANCE = 0;
        volatile long difference = 0;  
        volatile long oldVal;
        volatile long newVal;
        volatile long diffVal;
        
        
        private: 
        int pin{0};
        
    };
}

#endif