#include <Arduino.h>
#include "sensors/ir_wl_sense.h"
#include "config/pinout.h"
#include "hal/motor.h"
#include "hal/motor_control.h"
#include "hal/adafruit_interface.h"
#include "nav/drive.h"
#include <Wire.h>
#include "hal/screen.h"
#include "config/con.h"
#include <U8g2lib.h>

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// Encoder instances
hal::Encoder Encoderleft(config::pins.ENCLeft);
hal::Encoder Encoderright(config::pins.ENCRight);

// IR Sensor instances
Sensors::IR_Sensor IRSLF(config::pins.IRSLF, 0);
Sensors::IR_Sensor IRSCF(config::pins.IRSCF, 1);
Sensors::IR_Sensor IRSRF(config::pins.IRSRF, 2);
Sensors::IR_Sensor IRSLR(config::pins.IRSLR, 3);
Sensors::IR_Sensor IRSRR(config::pins.IRSRR, 4);

// SeeSaw instance for white line sensors
hal::Adafruit seesaw(0x49);  // Default SeeSaw address

// White line sensor instances (4 sensors via SeeSaw analog inputs)
// Threshold: 300 (calibrated for WHITE line detection - white is VERY LOW value <250)
Sensors::WL_Sensor WL_FL(300, 0, config::SeesawPins.WL_SENSOR_FL);   // Front Left
Sensors::WL_Sensor WL_FR(300, 1, config::SeesawPins.WL_SENSOR_FR);   // Front Right
Sensors::WL_Sensor WL_BL(300, 2, config::SeesawPins.WL_SENSOR_BL);   // Back Left
Sensors::WL_Sensor WL_BR(300, 3, config::SeesawPins.WL_SENSOR_BR);   // Back Right

// Motor control constants
const int MOTOR_SPEED = 2048;  // 50% of 4095 (12-bit PWM) for obstacle avoidance
const int TURN_SPEED = 1500;   // Slower for turning in obstacle avoidance
const int REVERSE_TIME = 700;  // ms to reverse during normal avoidance
const int TURN_TIME_SIDE = 100; // ms to turn for side obstacles
const int TURN_TIME_CENTER = 180; // ms to turn for center/both obstacles
const int FORWARD_TIME = 600;  // ms to move forward after turn
const int STUCK_REVERSE_TIME = 400; // ms to reverse when stuck
const int STUCK_TURN_TIME = 450; // ms to perform a 180-degree turn when stuck
unsigned long turn_end_time = 0; // timestamp when turning should stop

// Line following constants (much slower for precision)
const int LINE_FOLLOW_SPEED = 1200;      // Forward speed when centered on line
const int LINE_TURN_SPEED = 1000;        // Speed for sharp turns
const int LINE_HUNT_SPEED = 1000;        // Searching for line speed
const int LINE_CENTER_THRESHOLD = 1100;   // Threshold for line detection
const int CORRECTION_AGGRESSIVE = 150;   // Strong correction to turn back to line



// Mode system


config::OperatingMode OpMode = config::MODE_SELECT;  // Default mode
bool prev_button_left = HIGH;
bool prev_button_right = HIGH;

// Obstacle avoidance state machine
enum RobotState {
    MOVING_FORWARD,
    OBSTACLE_DETECTED,
    REVERSING,
    TURNING,
    CLEARING,
    STUCK_REVERSING,
    STUCK_TURNING
};

enum CombatState {
    COMBAT_IDLE,
    COMBAT_ATTACKING,
    COMBAT_DEFENSIVE,
    COMBAT_COLLISION_REVERSE,  // New state for collision retreat
    COMBAT_COLLISION_RESUME     // New state for collision resume
};
bool combat_flag = false; // Flag to indicate if we're in combat mode


CombatState combat_state = COMBAT_IDLE;
RobotState current_state = MOVING_FORWARD;

enum TurnDirection {
    TURN_LEFT,
    TURN_RIGHT
};

TurnDirection turn_direction = TURN_RIGHT;
unsigned long state_start_time = 0;

// Combat collision timing
unsigned long combat_collision_start_time = 0;
const unsigned long COMBAT_REVERSE_DURATION = 200;  // ms
const unsigned long COMBAT_RESUME_DURATION = 100;   // ms

// Searching Movement Function for Combat Mode
void search_movement() {
    // Implementation for searching movement in combat mode
    nav::setSpeed(nav::Speedset::SLEWLEFTWL);
    nav::setSpeed(nav::Speedset::FORWARD);
    delay(50);
    nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
    nav::setSpeed(nav::Speedset::FORWARD);
    delay(50);
    nav::setSpeed(nav::Speedset::ANTICLOCKWISE);
    delay(400);
    // Micromouse searches if no stimuli is recieved from touchbars or IR sensors
}

void attack_retreat() {
    // Implementation for attack retreat behavior in combat mode
    nav::setSpeed(nav::Speedset::FORWARD);
    delay(500); // Reverse for a short time
    nav::setSpeed(nav::Speedset::REVERSE);
    delay(100); // Move forward again
    nav::setSpeed(nav::Speedset::FORWARD);
    delay(500); // Move forward for a short time
}

// Read sensors - returns true if obstacle/line detected
// Front left/right are active-low with INPUT_PULLUP, center is active-high
bool read_front_left() {
    return digitalRead(config::pins.IRSLF) == HIGH;
}

bool read_front_center() {
    return digitalRead(config::pins.IRSCF) == HIGH;
}

bool read_front_right() {
    return digitalRead(config::pins.IRSRF) == HIGH;
}

bool read_rear_left() {
    return digitalRead(config::pins.IRSLR) == HIGH;
}

bool read_rear_right() {
    return digitalRead(config::pins.IRSRR) == HIGH;
}

bool touchbar_pressed() {
    return digitalRead(config::pins.TBL) == LOW || digitalRead(config::pins.TBR) == LOW;
}

//


void handle_arena_detection() {
    int threshold = 1800;

    int fl_val = WL_FL.Read_Val(seesaw);
    int fr_val = WL_FR.Read_Val(seesaw);
    int rl_val = WL_BL.Read_Val(seesaw);
    int rr_val = WL_BR.Read_Val(seesaw);

    // determine if any sensor detects black (value > 2000 means black)
    bool fl_black = (fl_val > threshold); // Adjust threshold as needed
    bool fr_black = (fr_val > threshold);
    bool rl_black = (rl_val > threshold);
    bool rr_black = (rr_val > threshold);
    if (fl_black || fr_black || rl_black || rr_black) {
        Serial.print("Black detected - FL:");
        Serial.print(fl_val);
        Serial.print(" FR:");
        Serial.print(fr_val);
        Serial.print(" RL:");
        Serial.print(rl_val);
        Serial.print(" RR:");
        Serial.println(rr_val);
    
    if ((fl_black & fr_black) && (rl_black & rr_black)) {
        // Both front and rear detect black - stop immediately
        Serial.println("Black detected on both front and rear - stopping!");
        nav::setSpeed(nav::Speedset::STOP);
        
        delay(200);
    }
    else if (fl_black || fr_black) {
        // Front detects black - stop
        Serial.println("Black detected on front - Reversing!");
        nav::setSpeed(nav::Speedset::REVERSE);
        delay(200);
        nav::setSpeed(nav::Speedset::SLEWRIGHT);
        delay(600); // Move forward slightly to get off the black line
    }
    else if (rl_black || rr_black) {
        // Rear detects black - reverse to get back in arena
        Serial.println("Black detected on rear - Charging!");
        nav::setSpeed(nav::Speedset::FORWARD);
        delay(500); // Reverse for a short time to get back in arena
}
    }
}

void IR_search() {
    Serial.print(read_front_left());
    Serial.print(" ");
    Serial.print(read_front_center());
    Serial.print(" ");
    Serial.println(read_front_right());
    handle_arena_detection();
    if (read_front_left() & read_front_right() & read_front_center()) {
        combat_state = COMBAT_ATTACKING;
        return; // No need to search if all front sensors detect an opponent
    }
    
    else if (read_front_left()) {
        nav::setSpeed(nav::Speedset::SLEWLEFTWL);
        delay(50); // Short delay to allow for quick reaction
        nav::setSpeed(nav::Speedset::FORWARDWL);
        delay(150); // Short delay to allow for quick reaction
        combat_state = COMBAT_ATTACKING;
        return;

    } else if (read_front_right()) {
        nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
        delay(50); // Short delay to allow for quick reaction
        nav::setSpeed(nav::Speedset::FORWARDWL);
        delay(150); // Short delay to allow for quick reaction
        combat_state = COMBAT_ATTACKING;
        return;

    } else if (read_front_center()) {
        nav::setSpeed(nav::Speedset::FORWARDWL);
        delay(200); // Short delay to allow for quick reaction
        combat_state = COMBAT_ATTACKING;
        return;
    } else {
        nav::setSpeed(nav::Speedset::FORWARD);
        handle_arena_detection(); // No IR detection, fallback to obstacle avoidance
        
    }
    
}

// Obstacle avoidance state machine
void handle_obstacle_avoidance() {
    // Debug: Print raw pin readings first
    Serial.print("Raw pins - L:");
    Serial.print(digitalRead(config::pins.IRSLF));
    Serial.print(" C:");
    Serial.print(digitalRead(config::pins.IRSCF));
    Serial.print(" R:");
    Serial.println(digitalRead(config::pins.IRSRF));
    Serial.print("Raw pins - RL:");
    Serial.print(digitalRead(config::pins.IRSLR));
    Serial.print(" RR:");
    Serial.println(digitalRead(config::pins.IRSRR));
    
    bool fl = read_front_left();
    bool fc = read_front_center();
    bool fr = read_front_right();
    bool rl = read_rear_left();
    bool rr = read_rear_right();

    if (current_state != STUCK_REVERSING && current_state != STUCK_TURNING && touchbar_pressed()) {
        Serial.println("Touchbar pressed - entering stuck recovery");
        current_state = STUCK_REVERSING;
        state_start_time = millis();
    }

    // Log current state (including center for debugging, but not using it for detection)
    Serial.print("State: ");
    Serial.print(current_state);
    Serial.print(" | Sensors: L:");
    Serial.print(fl);
    Serial.print(" C:");
    Serial.print(fc);
    Serial.print(" R:");
    Serial.println(fr);
    
    switch (current_state) {
        case MOVING_FORWARD:
            if (touchbar_pressed()) {
                Serial.println("Touchbar pressed while moving - entering stuck recovery");
                current_state = STUCK_REVERSING;
                state_start_time = millis();
            } else if (fl || fc || fr) {
                // Obstacle detected, start avoidance
                Serial.println("Obstacle detected - starting evasion");
                current_state = OBSTACLE_DETECTED;
                state_start_time = millis();
            } else {
                // Keep moving forward
                nav::setSpeed(nav::Speedset::FORWARD);
            }
            break;
            
        case OBSTACLE_DETECTED:
            // Immediately reverse
            nav::setSpeed(nav::Speedset::REVERSE);
            current_state = REVERSING;
            state_start_time = millis();
            Serial.println("Reversing...");
            break;
            
        case REVERSING:
            if (millis() - state_start_time >= REVERSE_TIME) {
                // Decide and lock in a turn direction based on obstacle location
                unsigned long turn_duration = TURN_TIME_CENTER;
                if (fl && !fr) {
                    // Obstacle on left -> turn right
                    Serial.println("Left obstacle - turning right");
                    nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
                    turn_direction = TURN_RIGHT;
                    turn_duration = TURN_TIME_SIDE;
                } else if (fr && !fl) {
                    // Obstacle on right -> turn left
                    Serial.println("Right obstacle - turning left");
                    nav::setSpeed(nav::Speedset::SLEWLEFTWL);
                    turn_direction = TURN_LEFT;
                    turn_duration = TURN_TIME_SIDE;
                } else {
                    // Center or both -> default right
                    Serial.println("Center/both obstacles - turning right");
                    nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
                    turn_direction = TURN_RIGHT;
                }
                current_state = TURNING;
                turn_end_time = millis() + turn_duration;
            } else {
                // Continue reversing
                nav::setSpeed(nav::Speedset::REVERSE);
            }
            break;
            
        case STUCK_REVERSING:
            if (millis() - state_start_time >= STUCK_REVERSE_TIME) {
                Serial.println("Stuck recovery: reversing complete, turning 180 deg");
                nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
                current_state = STUCK_TURNING;
                state_start_time = millis();
            } else {
                nav::setSpeed(nav::Speedset::REVERSE);
            }
            break;
            
        case STUCK_TURNING:
            if (millis() - state_start_time >= STUCK_TURN_TIME) {
                Serial.println("Stuck recovery complete, resuming obstacle avoidance");
                current_state = MOVING_FORWARD;
                nav::setSpeed(nav::Speedset::FORWARD);
                state_start_time = millis();
            } else {
                nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
            }
            break;
            
        case TURNING:
            if (millis() >= turn_end_time) {
                // Move forward to clear obstacle
                Serial.println("Clearing obstacle...");
                nav::setSpeed(nav::Speedset::FORWARD);
                current_state = CLEARING;
                state_start_time = millis();
            } else {
                // Continue turning the locked-in direction
                if (turn_direction == TURN_RIGHT) {
                    nav::setSpeed(nav::Speedset::SLEWRIGHT);
                } else {
                    nav::setSpeed(nav::Speedset::SLEWLEFT);
                }
            }
            break;
            
        case CLEARING:
            if (millis() - state_start_time >= FORWARD_TIME) {
                // Check if clear now
                if (!fl && !fc && !fr) {
                    Serial.println("Clear - resuming forward");
                    current_state = MOVING_FORWARD;
                    nav::setSpeed(nav::Speedset::FORWARD);
                } else {
                    // Obstacle still present
                    Serial.println("Still blocked - restarting evasion");
                    current_state = OBSTACLE_DETECTED;
                    state_start_time = millis();
                }
            } else {
                // Keep moving forward
                nav::setSpeed(nav::Speedset::FORWARD);
            }
            break;
    }
}

// Line following code - gentle snaking motion for thin lines
void handle_line_following() {
    if (!seesaw.is_connected()) {
        nav::setSpeed(nav::Speedset::STOP);
        return;
    }
    
    // Read raw white line sensor values (scaled to 12-bit, 0-4095)
    int fl_val = WL_FL.Read_Val(seesaw);
    int fr_val = WL_FR.Read_Val(seesaw);
    
    
    // Determine which sensors see the line (value < 1600 means white)
    bool fl_line = (fl_val < (LINE_CENTER_THRESHOLD));//threshold is scaled to 12-bit
    bool fr_line = (fr_val < (LINE_CENTER_THRESHOLD));
    
    
    
    Serial.print("FL:");
    Serial.print(fl_val);
    Serial.print(" FR:");
    Serial.print(fr_val);
    
    Serial.println(" | Count:");
    
    
    
    
    enum lastSeenSide {
        Left,
        Right,
        null
    };
    static lastSeenSide lastSeenSide = null;  // Default to left for initial turns
    

    if (fl_line & !fr_line) {
         nav::setSpeed(nav::Speedset::SLEWLEFTWL);
         lastSeenSide = Left;
         Serial.println("Seeing line on left - turning left");
    }
    else if (fr_line & !fl_line) {
         nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
         lastSeenSide = Right;
         Serial.println("Seeing line on right - turning right");
    }
    else if (fl_line & fr_line) {
        
        if (lastSeenSide == Left) {
            
            nav::setSpeed(nav::Speedset::SLEWLEFTWL);
            
            delay(50);
            nav::setSpeed(nav::Speedset::CRAWL);
            nav::setSpeed(nav::Speedset::SLEWLEFTWL);
            Serial.println("Seeing line on both - last seen on left, turning left");
        }
         else if (lastSeenSide == Right) {
            
            nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
            delay(50);
            nav::setSpeed(nav::Speedset::CRAWL);
            nav::setSpeed(nav::Speedset::SLEWRIGHTWL);
            
            Serial.println("Seeing line on both - last seen on right, turning right");
        }
        
    }
    else {
            
            nav::setSpeed(nav::Speedset::FORWARDWL);
            delay(150);
            Serial.println("No line detected - moving forward");
        }
}



void handle_combat_mode() {
    combat_flag = true;

    // PRIORITY 1: ALWAYS check arena boundaries FIRST AND CONTINUOUSLY
    // This is critical to prevent driving out of the arena
    handle_arena_detection();

    // PRIORITY 2: Check for collision on touchbars (front sensors)
    // Use state machine to handle collision WITHOUT blocking delays
    if (touchbar_pressed() && combat_state != COMBAT_COLLISION_REVERSE && combat_state != COMBAT_COLLISION_RESUME) {
        Serial.println("COLLISION DETECTED - Entering collision retreat sequence");
        combat_state = COMBAT_COLLISION_REVERSE;
        combat_collision_start_time = millis();
        nav::setSpeed(nav::Speedset::REVERSE);
        return;
    }

    // PRIORITY 3: Combat state machine - handles all combat behavior WITHOUT blocking delays
    switch (combat_state) {
        case COMBAT_IDLE:
            // Idle state: search for opponent using IR sensors
            Serial.println("COMBAT_IDLE - Searching for opponent");
            IR_search();
            break;

        case COMBAT_ATTACKING:
            // Attacking state: charge forward at full speed
            Serial.println("COMBAT_ATTACKING - Charging forward");
            nav::setSpeed(nav::Speedset::CHARGE);
             // Continuously check for opponent and arena boundaries while attacking
            
            
            // Check if still detecting opponent, otherwise return to idle
            if (!read_front_left() && !read_front_center() && !read_front_right()) {
                Serial.println("Opponent lost - returning to idle");
                combat_state = COMBAT_IDLE;
            }
            break;

        case COMBAT_DEFENSIVE:
            // Defensive state: brief retreat then resume attacking
            Serial.println("COMBAT_DEFENSIVE - Retreating");
            nav::setSpeed(nav::Speedset::REVERSE);
            delay(150);
            combat_state = COMBAT_ATTACKING;
            break;

        case COMBAT_COLLISION_REVERSE:
            // Reversing after collision - time-based, no blocking delay
            if (millis() - combat_collision_start_time >= COMBAT_REVERSE_DURATION) {
                Serial.println("Collision retreat complete - resuming forward");
                combat_state = COMBAT_COLLISION_RESUME;
                combat_collision_start_time = millis();
                nav::setSpeed(nav::Speedset::FORWARDWL);
            } else {
                // Keep reversing
                nav::setSpeed(nav::Speedset::REVERSE);
            }
            break;

        case COMBAT_COLLISION_RESUME:
            // Moving forward after collision - time-based, no blocking delay
            if (millis() - combat_collision_start_time >= COMBAT_RESUME_DURATION) {
                Serial.println("Collision recovery complete - returning to attacking");
                combat_state = COMBAT_ATTACKING;
                nav::setSpeed(nav::Speedset::FORWARDWL);
            } else {
                // Keep moving forward
                nav::setSpeed(nav::Speedset::FORWARDWL);
            }
            break;

        default:
            nav::setSpeed(nav::Speedset::FORWARDWL);
            break;
    }
}

    /* COMMENTED OUT OLD COMBAT CODE - Replaced with state-machine approach that allows continuous arena detection
    
    // Old approach with blocking delays (UNSAFE - allows arena boundary violations):
    // if (touchbar_pressed()) {
    //     Serial.println("COLLISION DETECTED - Executing retreat and resume");
    //     nav::setSpeed(nav::Speedset::REVERSE);
    //     delay(300);  // PROBLEM: Blocks arena detection during this time!
    //     nav::setSpeed(nav::Speedset::FORWARD);
    //     delay(100);  // PROBLEM: Blocks arena detection during this time!
    //     return;
    // }
    */


void handle_mode_selection() {

    Serial.println("In MODE SELECT - waiting for mode selection...");

    // if (digitalRead(config::pins.TBL) == LOW && digitalRead(config::pins.TBR) == LOW) {
    //         operating_mode = COMBAT_MODE;
    //         Serial.println("Switched to COMBAT mode");
    //         combat_state = COMBAT_IDLE;  // Reset state
            
    //     } 
    //     else if (digitalRead(config::pins.TBL) == LOW) {
    //         operating_mode = OBSTACLE_AVOIDANCE_MODE;
    //         Serial.println("Switched to OBSTACLE AVOIDANCE mode");
    //         current_state = MOVING_FORWARD;  // Reset state
    //         state_start_time = millis();
    //     } 
    //     else if (digitalRead(config::pins.TBR) == LOW) {
    //         operating_mode = LINE_FOLLOWING_MODE;
    //         Serial.println("Switched to LINE FOLLOWING mode");
            
    //     }
    //     else {
    //         nav::setSpeed(nav::Speedset::STOP);
    //     }



    if (digitalRead(config::pins.TBL) == LOW && digitalRead(config::pins.TBR) == LOW) {
            OpMode = config::COMBAT_MODE;
            Serial.println("Switched to COMBAT mode");
            combat_state = COMBAT_IDLE;  // Reset state
            
        } 
        else if (digitalRead(config::pins.TBL) == LOW) {
            OpMode = config::OBSTACLE_AVOIDANCE_MODE;
            Serial.println("Switched to OBSTACLE AVOIDANCE mode");
            current_state = MOVING_FORWARD;  // Reset state
            state_start_time = millis();
        } 
        else if (digitalRead(config::pins.TBR) == LOW) {
            OpMode = config::LINE_FOLLOWING_MODE;
            Serial.println("Switched to LINE FOLLOWING mode");
            
        }
        else {
            nav::setSpeed(nav::Speedset::STOP);
        }
}

void setup() {
    delay(500);
    Serial.begin(9600);
    
    // Set ADC resolution FIRST before any sensor reads
    analogReadResolution(12);
    analogWriteResolution(12);
    Serial.println("ADC set to 12-bit resolution");
    
    // Initialize I2C bus
    Wire.begin();
    delay(100);
    
    // Initialize SeeSaw
    Serial.println("Initializing SeeSaw...");
    if (!seesaw.Initialize()) {
        Serial.println("WARNING: SeeSaw not found!");
    }

    // initialize display
    hal::display::setup();
    hal::display::DisplayLogo();
    delay(2000);
    
    // Initialize sensor pins - INPUT_PULLUP for IR sensors
    pinMode(config::pins.IRSLF, INPUT);
    pinMode(config::pins.IRSCF, INPUT);
    pinMode(config::pins.IRSRF, INPUT);
    pinMode(config::pins.IRSLR, INPUT);
    pinMode(config::pins.IRSRR, INPUT);
    
    // Initialize motor pins
    pinMode(config::pins.MotorLeftPos, OUTPUT);
    pinMode(config::pins.MotorLeftNeg, OUTPUT);
    pinMode(config::pins.MotorRightPos, OUTPUT);
    pinMode(config::pins.MotorRightNeg, OUTPUT);
    
    // Initialize touch bar pins for mode selection
    pinMode(config::pins.TBL, INPUT_PULLUP);
    pinMode(config::pins.TBR, INPUT_PULLUP);
    
    
    
    Serial.println("MicroMouse initialized!");
    delay(1000);

    
    
    
}

void loop() {
    hal::display::DisplayMode(OpMode);
    // Execute current mode
    switch (OpMode) {
        case config::OBSTACLE_AVOIDANCE_MODE:
            handle_obstacle_avoidance();
            break;
            
        case config::LINE_FOLLOWING_MODE:
            handle_line_following();
            break;
            
        case config::COMBAT_MODE:
            Serial.println("In COMBAT MODE");
            handle_combat_mode();
            break;
        
        case config::MODE_SELECT:
            handle_mode_selection();  
            break;
            
    }
    delay(50);  // Small delay to prevent overwhelming the serial
    u8g2.clearBuffer();
    // Update display with current mode
}
    
    
// need to handle arena detection in combat mode, needs to be evaluated regardless of the current combat state, as it cannot drive out of the arena, it would end in disqualification. 
// could be possibly handled 
