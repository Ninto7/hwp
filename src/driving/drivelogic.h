#ifndef DRIVELOGIC_H_
#define DRIVELOGIC_H_

#include <stdint.h>
#include <stdbool.h>
#include "communication/packetTypes.h"

typedef enum{
    WAITING,
    PF_IDLE,
    PF_DRIVING,
    PF_TURNING_LEFT,
    PF_TURNING_RIGHT,
    PF_REQUESTING_POSE,
    DRIVE_BACK,
    WAIT_ON_POSE
} machine_state;


/**
 * Legacy communication callback for CH_IN_DRIVE.
 */
void commDriveCommand(const uint8_t* packet, const uint16_t size);

/**
 * Manages the 2 Modes and calls the corresponding functions
 */

void drivelogic_update(void);

/* --------------------------------------------------------------------------
 * Global state flags used by other modules.
 * -------------------------------------------------------------------------- */
extern bool driveActive;
extern uint16_t driveStartTime;

#endif /* DRIVELOGIC_H_ */
