#include "main.h"
#include "init.h"
#include "dartt.h"
#include "dartt_bl.h"
#include "m_dma_uart.h"
#include "uart_buffers.h"

extern dartt_bl_t gl_bootloader;


int main(void)
{
	HAL_Init();
	SystemClock_Config();
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_FDCAN1_Init();
	MX_USART2_UART_Init();
	dartt_bl_init(&gl_bootloader);
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);
	while (1)
	{
		dartt_bl_event_handler(&gl_bootloader);
	}
}

