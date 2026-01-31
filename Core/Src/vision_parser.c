#include "vision_parser.h"
#include "global.h"
#include "app_control.h" // [FIX 7] Phải có dòng này
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

void Vision_Process_Buffer(uint8_t *data, uint16_t len) {
    char *str = (char*)data;

    // [PROTOCOL MATCH ECHO]
    // ESP32 sends: "B<x>,<y>\n" OR "N\n"
    
    // Case 1: No Ball
    if (str[0] == 'N') {
        g_sysState.is_ball_detected = false;
        return;
    }

    // Case 2: Ball Detected ("B...")
    if (str[0] == 'B') {
        // Format: B123,456
        char *pComma = strchr(str, ',');
        if (pComma) {
            // Parse X (skip 'B')
            float val_x = strtof(str + 1, NULL);
            // Parse Y (skip ',')
            float val_y = strtof(pComma + 1, NULL);
            
            g_sysState.ball_x_meas = val_x;
            g_sysState.ball_y_meas = val_y;
            g_sysState.is_ball_detected = true;
        }
        return;
    }
    
    // Case 3: PID Tuning ("Pkp,ki,kd")
    if (str[0] == 'P') {
        // Format: P1.5,0.01,5.0
        char *pComma1 = strchr(str, ',');
        if (pComma1) {
            char *pComma2 = strchr(pComma1 + 1, ',');
            if (pComma2) {
                float kp = strtof(str + 1, NULL);
                float ki = strtof(pComma1 + 1, NULL);
                float kd = strtof(pComma2 + 1, NULL);
                
                // Update System
                App_Control_UpdatePID(kp, ki, kd);
            }
        }
        return;
    }
}