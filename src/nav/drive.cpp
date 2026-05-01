#include "nav/drive.h"
#include "hal/motor_control.h"
#include "hal/motor.h"
#include <Arduino.h>
#include "config/pinout.h"

namespace nav
{
    // PWM speed values (0-4095 for 12-bit)
    int pwm_speed = 2048;  // 50% speed
    
    void Balance_Speeds(const hal::Encoder& EncoderLeft, const hal::Encoder& EncoderRight) {
        // Placeholder - encoder balancing not critical for basic operation
        // In future, adjust motor speeds based on encoder readings to keep robot straight
    }

    void setSpeed(Speedset Speed) {
        switch (Speed) {
            case Speedset::FORWARD:
                Forward();
                break;
            case Speedset::FORWARDWL:
                ForwardWL();
                break;
            case Speedset::CRAWL:
                Crawl();
                break;
            case Speedset::CHARGE:
                Charge();
                break;
            case Speedset::REVERSE:
                Reverse();
                break;
            case Speedset::STOP:
                Stop();
                break;
            case Speedset::SLEWLEFT:
                SlewLeft();
                break;
            case Speedset::SLEWLEFTWL:
                SlewLeftWL();
                break;
            case Speedset::SLEWRIGHT:
                SlewRight();
                break;
            case Speedset::SLEWRIGHTWL:
                SlewRightWL();
                break;
            case Speedset::CLOCKWISE:
                RotateClockwise();
                break;
            case Speedset::ANTICLOCKWISE:
                RotateAnticlockwise();
                break;
            default:
                Stop();
                break;
        }
    }

    void Forward() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed);
        analogWrite(config::pins.MotorRightPos, pwm_speed);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void ForwardWL() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed - 950); // Slightly slower for white line correction
        analogWrite(config::pins.MotorRightPos, pwm_speed - 950);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void Charge() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed + 1200); // Faster speed for charging
        analogWrite(config::pins.MotorRightPos, pwm_speed + 1200);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void Crawl() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed - 600);
        analogWrite(config::pins.MotorRightPos, pwm_speed - 600);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightNeg, 0);

    }

    void Reverse() {
        analogWrite(config::pins.MotorLeftNeg, pwm_speed);
        analogWrite(config::pins.MotorRightNeg, pwm_speed);
        analogWrite(config::pins.MotorLeftPos, 0);
        analogWrite(config::pins.MotorRightPos, 0);
    }

    void Stop() {
        analogWrite(config::pins.MotorLeftPos, 0);
        analogWrite(config::pins.MotorRightPos, 0);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void SlewLeft() {
        analogWrite(config::pins.MotorLeftNeg, pwm_speed);
        analogWrite(config::pins.MotorRightPos, pwm_speed);
        analogWrite(config::pins.MotorLeftPos, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void SlewLeftWL() {
        analogWrite(config::pins.MotorLeftNeg, pwm_speed - 1000); // Slightly slower for white line correction
        analogWrite(config::pins.MotorRightPos, pwm_speed - 1000);
        analogWrite(config::pins.MotorLeftPos, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }

    void SlewRight() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed);
        analogWrite(config::pins.MotorRightNeg, pwm_speed);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightPos, 0);
    }

    void SlewRightWL() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed - 1000); // Slightly slower for white line correction
        analogWrite(config::pins.MotorRightNeg, pwm_speed - 1000);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightPos, 0);
    }

    void RotateClockwise() {
        analogWrite(config::pins.MotorLeftPos, pwm_speed);
        analogWrite(config::pins.MotorRightNeg, pwm_speed);
        analogWrite(config::pins.MotorLeftNeg, 0);
        analogWrite(config::pins.MotorRightPos, 0);
    }

    void RotateAnticlockwise() {
        analogWrite(config::pins.MotorLeftNeg, pwm_speed);
        analogWrite(config::pins.MotorRightPos, pwm_speed);
        analogWrite(config::pins.MotorLeftPos, 0);
        analogWrite(config::pins.MotorRightNeg, 0);
    }
}
    
// namespace nav