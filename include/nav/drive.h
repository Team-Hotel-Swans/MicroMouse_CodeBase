#ifndef DRIVE_H
#define DRIVE_H

#include "hal/motor_control.h"

namespace nav
{

    void Balance_Speeds(const hal::Encoder& Encoderleft, const hal::Encoder& Encoderright);


    enum class Speedset {
        FORWARD,
        FORWARDWL,
        CHARGE,
        CRAWL,
        REVERSE,
        STOP,
        SLEWLEFT,
        SLEWLEFTWL,
        SLEWRIGHT,
        SLEWRIGHTWL,
        CLOCKWISE,
        ANTICLOCKWISE
    };
    
    void setSpeed(Speedset Speed);

    void Forward();

    void ForwardWL();

    void Charge();

    void Crawl();

    void Reverse();

    void Stop();

    void SlewLeft();

    void SlewLeftWL();

    void SlewRight();

    void SlewRightWL();

    void RotateClockwise();

    void RotateAnticlockwise();

} // namespace nav


#endif // DRIVE_H