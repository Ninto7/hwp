#include "odometrie.h"
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include "communication/packetTypes.h"
#include "encoder/ISR.h"
#include "communication/communication.h"
#include "tools/timeTask/timeTask.h"
#include "util/atomic.h"

Pose_t pose = { 0.0f, 0.0f, M_PI_2 };  // Start pointing along +Y (90°)

void update_pose(void)
{
    static int32_t last_ink1 = 0, last_ink2 = 0;
    extern volatile uint32_t ink1;
    extern volatile uint32_t ink2;
     static uint32_t last_ts = 0;
    
     uint32_t _ink1 = 0;
     uint32_t _ink2 = 0;
     ATOMIC_BLOCK(ATOMIC_FORCEON){
        _ink1 = ink1;
        _ink2 = ink2;
    }
    // --- 1. Compute tick differences since last update ---
    int32_t d_ink1 = _ink1 - last_ink1;
    int32_t d_ink2 = _ink2 - last_ink2;
    last_ink1 = _ink1;
    last_ink2 = _ink2;

    // --- 2. Constants ---
    uint32_t now = timeTask_getUptime(); // ms uptime (falls verfügbar)
    uint32_t dt_ms = (last_ts == 0) ? 150u : (now - last_ts);
    last_ts = now;
    float dt = dt_ms / 1000.0f; // Sekunden
    const float L_mm   = 121.5f;    // Wheelbase (mm)
    const float D_mm   = 45.8f;     // Wheel diameter (mm)
    const int   N_ticks = 1024;     // Encoder ticks per wheel revolution

    const long double distPerTick = (M_PI * D_mm) / N_ticks;  // mm per encoder tick

    // --- 3. Wheel linear velocities (mm/s) ---
    long double vL = (d_ink1 * distPerTick) / dt;
    long double vR = (d_ink2 * distPerTick) / dt;

    // --- 4. Compute linear and angular velocity ---
    long double v = (vR + vL) * 0.5f;       // Linear velocity (mm/s)
    long double omega = -(vR - vL) / L_mm;
    // --- 5. Integrate motion exactly (unicycle model) ---
    if (fabsf(omega) > 1e-6f) {
        // Robot is turning
        long double dtheta = omega * dt*0.99;
        dtheta = dtheta;
        long double r = v / omega;  // Instantaneous turning radius
        pose.x += (float)(r * (sinl(pose.theta + dtheta) - sinl(pose.theta)));
        pose.y -= (float)(r * (cosl(pose.theta + dtheta) - cosl(pose.theta)));
        pose.theta += (float)dtheta;
    } else {
        // Robot is moving straight
        long double ds = v * dt;
        pose.x += (float)(ds * cosl(pose.theta));
        pose.y += (float)(ds * sinl(pose.theta));
    }

    // --- 6. Normalize theta to [-π, π] ---
    if (pose.theta > M_PI)
        pose.theta -= 2.0f * M_PI;
    else if (pose.theta < -M_PI)
        pose.theta += 2.0f * M_PI;

    // --- 7. Send updated pose via communication ---
    communication_writePacket(CH_OUT_POSE, (uint8_t*)&pose, sizeof(pose));
}
