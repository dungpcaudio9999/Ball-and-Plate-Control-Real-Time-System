/*
 * app_comm.c
 *
 *  Created on: Jan 10, 2026
 *      Author: dungchi
 */

#include "app_comm.h"
#include "global.h"
#include "vision_parser.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include <stm32f411xe.h>

#define RX_LEN 64
uint8_t rx_data[RX_LEN];

void App_Comm_Init(void) {
    // Bắt đầu nhận DMA IDLE
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_data, RX_LEN);
}

// Hàm Callback ngắt UART (Copy đè hàm weak của HAL)
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART1) {
        // [FIX BUFFER OVERFLOW]
        // Size có thể bằng RX_LEN (64). Truy cập rx_data[64] là lỗi.
        if (Size >= RX_LEN) Size = RX_LEN - 1;
        rx_data[Size] = 0; // Null terminate

        // Xử lý dữ liệu
        Vision_Process_Buffer(rx_data, Size);

        // Nhận tiếp
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_data, RX_LEN);
    }
}

// [FIX FREEZE] Handle UART Errors (Overrun, Noise, etc.)
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // Nếu bị lỗi Overrun (ORE), HAL sẽ tắt DMA. Ta phải bật lại.
        // Chỉ cần gọi lại hàm nhận là được.
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_data, RX_LEN);
    }
}
