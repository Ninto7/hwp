#include "drivelogic.h"
#include <math.h>                   // Math functions and constants
#include <inttypes.h>               // Integer type conversions for printf, scanf and alike
#include <stdint.h>
#include "communication/packetTypes.h"
#include "communication/communication.h"
#include "motor/motor.h"
#include "Time.h"
#include "tools/timeTask/timeTask.h"
#include "encoder/ISR.h"
#include "position/odometrie.h"
#include "pathFollower/pathFollower.h"
#include "pathLogic/pathLogic.h"
#include "labyrinthLogic/searchAlgorithm.h"
#include "labyrinthLogic/labyrinthLogic.h"
#include "util/delay.h"

#include <stdbool.h>

extern machine_state state;

bool driveActive = false;
uint16_t driveStartTime = 0;

extern Pose_t pose;
extern bool pathfollowerMode;
extern bool labyrinthMode;

Point_t* path;

void drivelogic_update(void) 
{
    extern bool hasSet;
    extern bool driveActive;
    extern machine_state state;

    if(state== DRIVE_BACK&& driveActive){
        if((timeTask_getUptime()-driveStartTime)>1500){
            Motor_stopAll();
            state = WAIT_ON_POSE;
            extern float v_ramp;
            v_ramp = 0.0f;
            
        }else{
            Motor_setPWM(-2000,2000);
        }
    }
    if(state == DRIVE_BACK || state == WAIT_ON_POSE) return;
    // Exit if there is no path to follow
    if (!pathFollower_update(&pose) &&!hasSet)
    {
        return;
    } 


    if(pathFollower_getExtStatus()->onLastSegment ==true){
        if(pathFollower_getExtStatus()->distanceOPToEnd<5){
            Motor_stopAll();
            extern float v_ramp;
            v_ramp = 0.0f;
            driveActive= false;
            state = WAITING;
            extern bool labyrinthMode;
            pathFollower_command(FOLLOWER_CMD_RESET);
            pathFollower_clearPath();
            extern bool orientating;
            if(labyrinthMode && !orientating) search();
            return;
        }
    }
    

    
    if(driveActive) PathLogic_update();
    else {
        Motor_stopAll();
        extern float v_ramp;
        v_ramp = 0.0f;
    }
}

void commDriveCommand(const uint8_t* packet, __attribute__((unused)) const uint16_t size) {
    DriveCommand_t* cmd = (DriveCommand_t*) packet;

    // cmd->speed = [-8191, 8191], cmd->steering = [-8191, 8191]
    int16_t speed = cmd->speed;
    int16_t steering = cmd->steering;

    // simple differential drive mixing
    int16_t pwmA = speed - steering; // left motor
    int16_t pwmB = speed + steering; // right motor

    // limit PWM values to valid range
    if (pwmA > 8191) pwmA = 8191;
    if (pwmA < -8191) pwmA = -8191;
    if (pwmB > 8191) pwmB = 8191;
    if (pwmB < -8191) pwmB = -8191;
    if(pwmA!=0 && pwmB !=0){
        Motor_setPWM(-pwmA, -pwmB);
        driveActive=true;
        driveStartTime= timeTask_getUptime();
    }    
}

