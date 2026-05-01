#ifndef PINOUT_H
#define PINOUT_H
namespace config {

    struct pinout
    {
        /// Naming Convention for Infra Red Sensor pins is as follows, IRS = Infra Red Sensor, next letter indicates direction, 
        /// Right(R), Left(L) or Center(C), and final character stands for Front(F) or Rear(R)
        const int IRSLF = 20;

        const int IRSCF = 15;

        const int IRSRF = 12;

        const int IRSLR = 13;

        const int IRSRR = 14;

        /// The Above pins are all the pins used for the IR Sensors

        /// The Following Pins are the pins used for the Motors within the MM(MicroMouse)

        const int MotorLeftPos = 7;

        const int MotorLeftNeg = 6;

        const int MotorRightPos = 8;

        const int MotorRightNeg = 9;
        
        /// The Above pins are all the pins used for driving the Motors

        /// The Following Pins are the pins used for the operation of the TouchBars
        
        /// The naming Convention for the TouchBar Pins is as follows, TB = Touch Bar, Left (L) and Right(R)

        const int TBL = 22;

        const int TBR = 21;
        
        /// This Marks the end of the pins used for the Touch Bars

        /// This following section will detail the pins used for the I^2C pins

        const int I2C_Data = 4;

        const int I2C_Clock = 5;

        /// This Marks the end of the I^2C Pins

        /// This following section details the pins used for the encoders, they will be listed as follows, Encoder Left (EL) and Encoder Right (ER)

        const int ENCLeft = 2;

        const int ENCRight = 3;
    };
    
    extern const pinout pins;

    struct SeesawPinout
    {
        const int WL_SENSOR_FL = 0;

        const int WL_SENSOR_FR = 1;

        const int WL_SENSOR_BL = 2;

        const int WL_SENSOR_BR = 3;
    };

    extern const SeesawPinout SeesawPins;

}

#endif