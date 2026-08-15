#include <io/uart/uart.h>
#include <communication/communication.h>
#include <tools/timeTask/timeTask.h>
#include <tools/powerSaver.h>
#include <io/led/led.h>
#include <motor/motor.h>

#include <avr/io.h>                 // AVR IO ports
#include <avr/interrupt.h>          // AVR Interrupts
#include <avr/pgmspace.h>           // AVR Program Space Utilities
#include <math.h>                   // Math functions and constants
#include <inttypes.h>               // Integer type conversions for printf, scanf and alike
#include <stdint.h>
#include <util/delay.h>
#include <stdbool.h>
#include "io/adc/adc.h"
#include "motor/motor.h"
#include "Time.h"
#include "tools/timeTask/timeTask.h"
#include "encoder/ISR.h"
#include "position/odometrie.h"
#include "driving/drivelogic.h"
#include "pathFollower/pathFollower.h"
#include <string.h>
#include "labyrinthLogic/labyrinthLogic.h"
#include "tools/labyrinth/labyrinth.h"
#include "tools/timeTask/timeTask.h"
#include "labyrinthLogic/searchAlgorithm.h"



//Nils test Kommentar
/*
 *******************************************************************************
 * PRIVATE VARIABLES
 *******************************************************************************
 */


machine_state state = WAITING;
volatile uint32_t bump =0;
extern Pose_t pose;
bool labyrinthMode = true;
machine_state prevState = WAITING;
extern bool isSearching;

/*
 *******************************************************************************
 * PRIVATE FUNCTIONS
 *******************************************************************************
 */

// callback function for communication channel CH_IN_DEBUG (Debug View in HWPCS)
static void commDebug(__attribute__((unused)) const uint8_t* packet, const uint16_t size) {
    communication_log(LEVEL_FINE, "received %" PRIu16 " bytes", size);
}

void poseCallback(const uint8_t* packet, const uint16_t size) {
    //getAprilTagPose
    if (size == sizeof(Pose_t)) {
       
        extern Pose_t pose;
        memcpy(&pose, packet, sizeof(Pose_t));  // store data in 'pose'
        communication_writePacket(CH_OUT_POSE, (uint8_t*)&pose, sizeof(pose));
    }
    if(state == PF_REQUESTING_POSE) state = prevState;
    

}

void pathCallback(const uint8_t* p, const uint16_t size) {  
    pathFollower_command(p[0]);

    if (p[0] == FOLLOWER_CMD_START) driveActive = true;
    if (p[0] == FOLLOWER_CMD_PAUSE) driveActive = false;

    // Check if this is a "new path" command
    if (size < 2 || p[0] != FOLLOWER_CMD_NEWPATH) return;

    uint8_t len = p[1];  // number of points in the path
    if (len < 2 || size < 2 + len * sizeof(Point_t)) return;

    // Extract the points
    const Point_t* pts = (const Point_t*)(p + 2);

    // Build path structure
    Path_t path = {
        .pathLength = len,
        .points = (Point_t*)pts
    };

    // Set the new path for the path follower
    bool success = pathFollower_setNewPath(&path);
    if (!success) {
        communication_log(LEVEL_WARNING, "Failed to set new path");
    }
    labyrinthMode = false;
    extern FPoint_t lookaheadPoint;
    lookaheadPoint = pathFollower_getStatus()->lookahead;
    pathFollower_setLookaheadDistance(80);
    pathFollower_setSegmentLimit(3);
    extern machine_state state;
    state = PF_IDLE;

}

// callback function for communication channel CH_IN_USER_COMMAND (User Command View in HWPCS)
static void commUserCommand(const uint8_t* packet, __attribute__((unused)) const uint16_t size) {
    UserCommand_t* cmd = (UserCommand_t*) packet;
    switch (cmd->id) {
    case 0: // command ID 0: stop motors
        driveActive = false;
        extern float v_ramp;
        v_ramp = 0.0f;
        Motor_stopAll();
        break;
    case 1: // command ID 1: turn on spot
        driveOneCell(DIRECTION_NORTH);
        break;
    case 2: // command ID 2: drive forwards
        labyrinthMode = !labyrinthMode;
        break;
    case 3: // command ID 3
        
        //adjustPoseUsingWalls();
        break;
    }
}

// initialization
static void init(void) {
    powerSaver_init(); // must be the first call!
    LED_init();
    uart_init();
    communication_init();
    ADC_init(false);
    Motor_init();
    timeTask_init();
    pathFollower_init();
    labyrinth_init();
    

    ISR_init();

    // register communication callback functions which are executed by
    // communication_readPackets() in main loop when a packet is received from
    // HWPCS on the corresponding communication channel
    communication_setCallback(CH_IN_DEBUG, commDebug);
    communication_setCallback(CH_IN_USER_COMMAND, commUserCommand);
    communication_setCallback(CH_IN_DRIVE, commDriveCommand);
    communication_setCallback(CH_IN_POSE, poseCallback);
    communication_setCallback(CH_IN_PATH_FOLLOW_CTRL, pathCallback);

    // Request AprilTag main pose
    GetPose_t req = { .aprilTagType = APRIL_TAG_MAIN };
    communication_writePacket(CH_OUT_GET_POSE, (uint8_t*)&req, sizeof(req));

    sei(); // Enable global interrupts
}

int main(void) {
    init();

    communication_log_P(LEVEL_INFO, PSTR("Booted"));

    // do forever
    for (;;) {
        

        TIMETASK(every10s, 25000) {   // execute block approximately every 10000ms
            //getAprilTag pose when Pathfollowing
            if(state == PF_IDLE || state == PF_DRIVING || state == PF_TURNING_LEFT || state == PF_TURNING_RIGHT ||state ==WAIT_ON_POSE){
                if(state != WAIT_ON_POSE) prevState = state;
                state = PF_REQUESTING_POSE;
                
                extern float v_ramp;
                v_ramp = 0.0f;
                Motor_stopAll();
                _delay_ms(1000);
                GetPose_t req = { .aprilTagType = APRIL_TAG_MAIN };
                communication_writePacket(CH_OUT_GET_POSE, (uint8_t*)&req, sizeof(req));
            }
        }

        TIMETASK(LED_TASK, 500) { // execute block approximately every 500ms
            LED2_TOGGLE();
        }

        TIMETASK(TELEMETRY_TASK, 300) { // execute block approximately every 300ms
            // send telemetry data to HWPCS
            Telemetry_t telemetry;
            extern uint32_t ink1;
            extern uint32_t ink2;
            
            telemetry.bumpers.value = 0; // initialize with zero
            telemetry.bumpers.bitset.bit1 = 1;
            telemetry.contacts = bump;
            telemetry.encoder1 = ink1;
            telemetry.encoder2 = ink2;
            telemetry.infrared1 = ADC_getFilteredValue(0) ;
            telemetry.infrared2 =  ADC_getFilteredValue(1);
            telemetry.infrared3 =  ADC_getFilteredValue(2);
            telemetry.infrared4 = 0;
            telemetry.infrared5 = 0;

            communication_writePacket(CH_OUT_PATH_FOLLOW_STATUS, (uint8_t*) pathFollower_getStatus(), sizeof(PathFollowerStatus_t));
            //telemetry.user1 = encoder1_dir;
            //telemetry.user2 = total_distance_ticks;
            communication_writePacket(CH_OUT_TELEMETRY, (uint8_t*)&telemetry, sizeof(telemetry));
        }

        TIMETASK(POSE_TASK, 20) { // execute block approximately every 150ms
            update_pose();
            drivelogic_update();
            labyrinthLogicUpdate();
            
            //communication_writePacket(CH_OUT_POSE, (uint8_t*)&pose, sizeof(pose));
        }

         
        // poll receive buffer (read and parse all available packets from UART buffer)
        // and execute registered callback functions
        communication_readPackets();   
    }
    return 0;
}
ISR(PCINT2_vect)
{
    static uint8_t lastPins = 0xFF;   // all unpressed (pull-ups)
    static uint8_t pressed = 0;       // press latch

    uint8_t mask = (1 << PK0) | (1 << PK1) | (1 << PK2);
    uint8_t pins = PINK & mask;

    uint8_t changed = pins ^ lastPins;
    uint8_t falling = changed & lastPins;   // HIGH → LOW (press)

    // Count exactly once per press
    if (!pressed && falling) {
        bump++;            // single increment
        pressed = 1; 
        extern uint16_t driveStartTime;
        driveStartTime = timeTask_getUptime();
        prevState = state;
        state = DRIVE_BACK;      // latch until release
    }

    // Re-arm when ALL bumpers are released
    if (pins == mask) {
        pressed = 0;
    }

    lastPins = pins;
}


// ISR for PCINT0 and PCINT1 (PCIE0)
ISR(PCINT0_vect)
{
    left_encoder();
}

// ISR for PCINT10 and PCINT11 (PCIE1)
ISR(PCINT1_vect)
{
    right_encoder();
}