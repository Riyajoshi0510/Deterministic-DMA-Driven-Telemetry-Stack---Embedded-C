#include "stm32f4xx_hal.h"
#include <stdint.h>

/* ================= CONFIG ================= */
#define DMA_BUFFER_SIZE   256
#define RING_BUFFER_SIZE  1024
#define MAX_PAYLOAD       64
#define START_BYTE        0xAA

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* ================= BUFFERS ================= */
static uint8_t dma_buffer[DMA_BUFFER_SIZE];
static uint8_t ring_buffer[RING_BUFFER_SIZE];

static volatile uint16_t write_idx = 0;
static volatile uint16_t read_idx  = 0;

/* ================= CRC16 ================= */
uint16_t crc16(uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= (data[i] << 8);

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

/* ================= LOCK-FREE BUFFER ================= */
static inline void rb_push(uint8_t byte)
{
    uint16_t next = (write_idx + 1) % RING_BUFFER_SIZE;

    if (next != read_idx)  // drop if full
    {
        ring_buffer[write_idx] = byte;
        write_idx = next;
    }
}

/* ================= DMA CALLBACKS ================= */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        for (int i = 0; i < DMA_BUFFER_SIZE / 2; i++)
            rb_push(dma_buffer[i]);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        for (int i = DMA_BUFFER_SIZE / 2; i < DMA_BUFFER_SIZE; i++)
            rb_push(dma_buffer[i]);
    }
}

/* ================= PARSER ================= */
typedef enum {
    WAIT_START,
    WAIT_LEN,
    WAIT_PAYLOAD,
    WAIT_CRC1,
    WAIT_CRC2
} parser_state_t;

static parser_state_t state = WAIT_START;

static uint8_t payload[MAX_PAYLOAD];
static uint8_t len = 0;
static uint8_t index = 0;
static uint16_t crc_rx = 0;

/* USER CALLBACK */
void process_packet(uint8_t *data, uint8_t len)
{
    // Example: toggle LED / process telemetry
    // Add your logic here
}

void parser_process_byte(uint8_t byte)
{
    switch(state)
    {
        case WAIT_START:
            if (byte == START_BYTE)
                state = WAIT_LEN;
            break;

        case WAIT_LEN:
            if (byte <= MAX_PAYLOAD)
            {
                len = byte;
                index = 0;
                state = WAIT_PAYLOAD;
            }
            else
            {
                state = WAIT_START;
            }
            break;

        case WAIT_PAYLOAD:
            payload[index++] = byte;

            if (index >= len)
                state = WAIT_CRC1;
            break;

        case WAIT_CRC1:
            crc_rx = byte;
            state = WAIT_CRC2;
            break;

        case WAIT_CRC2:
            crc_rx |= (byte << 8);

            uint16_t crc_calc = crc16(payload, len);

            if (crc_calc == crc_rx)
            {
                process_packet(payload, len);
            }

            state = WAIT_START;
            break;
    }
}

/* ================= TELEMETRY PROCESS ================= */
void telemetry_process(void)
{
    while (read_idx != write_idx)
    {
        uint8_t byte = ring_buffer[read_idx];
        read_idx = (read_idx + 1) % RING_BUFFER_SIZE;

        parser_process_byte(byte);
    }
}

/* ================= INIT ================= */
void telemetry_init(void)
{
    HAL_UART_Receive_DMA(&huart2, dma_buffer, DMA_BUFFER_SIZE);
}

/* ================= MAIN ================= */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_USART2_UART_Init();
    MX_DMA_Init();

    telemetry_init();

    while (1)
    {
        telemetry_process();   // non-blocking consumer
    }
}

/* ================= DMA INIT ================= */
void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_usart2_rx.Instance = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    HAL_DMA_Init(&hdma_usart2_rx);
    __HAL_LINKDMA(&huart2, hdmarx, hdma_usart2_rx);

    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
}

/* ================= UART INIT ================= */
void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    HAL_UART_Init(&huart2);
}

/* ================= IRQ HANDLER ================= */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}
