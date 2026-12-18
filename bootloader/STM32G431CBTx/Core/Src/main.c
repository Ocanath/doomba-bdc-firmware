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

	//set up for zero-padded head
	size_t npad = 4;
	m_huart2.tx_buf_alias.buf = &m_huart2.tx_mem.buf[npad];
	m_huart2.tx_buf_alias.size = m_huart2.tx_mem.size - npad;
	for(int i = 0; i < npad; i++)
	{
		m_huart2.tx_mem.buf[i] = 0;
	}

	while (1)
	{
		dartt_bl_event_handler(&gl_bootloader);
	}
}

