/*
 * kinematics.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "kinematics.h"

// Uncomment to enable Mixing Mode (Differential / Swashplate style)
// #define KINEMATICS_MIXING_MODE

void Kinematics_Calc_Servo_Angles(float pitch_req, float roll_req) {
    float servo_x, servo_y;

    // [CALIBRATION] Servo Trim (Offset)
    // Adjust these values if your servo arms are not perfectly 90 degrees mechanically.
    // Example: If Servo Y is tilted 45 degrees, set SERVO_Y_TRIM to 45.0f (or -45.0f)
    #define SERVO_X_TRIM 0.0f
    #define SERVO_Y_TRIM 0.0f 

    // [MECHANICAL GAIN]
    // Ratio = (Servo Arm Length) / (Platform Radius)
    // Example: Servo Arm = 2cm, Platform Radius = 10cm -> Ratio = 0.2
    // Meaning: Servo moves 10 degrees -> Platform moves 2 degrees
    // We multiply by (1/Ratio) to compensate. 
    // If PID says "Tilt 5 degrees", Servo needs to move 5 * (1/0.2) = 25 degrees.
    // Assuming standard servo arm ~2cm:
    #define SERVO_MECH_GAIN  (10.0f / 2.0f) // ~5.0
    // If you measure exactly, change 2.0f to your servo arm length.

    #ifdef KINEMATICS_MIXING_MODE
    // [EXPERIMENTAL] Mixing Mode
    servo_x = 90.0f + SERVO_X_TRIM - (roll_req * SERVO_MECH_GAIN) - (pitch_req * SERVO_MECH_GAIN); 
    servo_y = 90.0f + SERVO_Y_TRIM - (roll_req * SERVO_MECH_GAIN) + (pitch_req * SERVO_MECH_GAIN);
    #else
    // [STANDARD] Independent Axes
    // [FIX DIRECTION] Inverted Sign because:
    // PID Output < 0 (Ball Right) -> Need Servo UP (> 90) -> So we use Minus.
    servo_x = 90.0f + SERVO_X_TRIM - (roll_req * SERVO_MECH_GAIN); 
    servo_y = 90.0f + SERVO_Y_TRIM - (pitch_req * SERVO_MECH_GAIN); 
    #endif

    g_sysState.servo_x_angle = servo_x;
    g_sysState.servo_y_angle = servo_y;
}
