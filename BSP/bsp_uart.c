#include "bsp_uart.h"
#include "bsp_timer.h"
#include "stm32f10x.h"

#define RING_SIZE 256u
#define RING_MASK (RING_SIZE - 1u)

typedef struct {
    uint8_t rx[RING_SIZE], tx[RING_SIZE];
    volatile uint16_t rx_in, rx_out, tx_in, tx_out;
    volatile bool error;
    bool enabled;
} Uart_Buffer;

static Uart_Buffer buffers[2];

void USART1_IRQHandler(void);
void USART2_IRQHandler(void);

static USART_TypeDef *Uart_Device(Uart_Port port)
{
    return port == UART_GPS ? USART1 : USART2;
}

bool Uart_Init(Uart_Port port, uint32_t baud)
{
    USART_TypeDef *device = Uart_Device(port);
    uint32_t pclk = Timer_Pclk(port == UART_GPS);
    uint32_t divisor;

    if (baud == 0 || baud > pclk / 16u)
        return false;
    divisor = (pclk + baud / 2u) / baud;
    if (divisor > 0xFFFFu)
        return false;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    if (port == UART_GPS) {
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        GPIOA->CRH = (GPIOA->CRH & ~(15u << 8)) | (4u << 8); /* PA10 RX */
    } else {
        RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
        GPIOA->CRL = (GPIOA->CRL & ~(255u << 8)) | (0x4Au << 8); /* PA2 TX, PA3 RX */
    }

    device->CR1 = 0;
    device->CR2 = 0;
    device->CR3 = 0;
    device->BRR = (uint16_t)divisor;
    buffers[port].enabled = true;
    device->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_RXNEIE
                | (port == UART_GROUND ? USART_CR1_TE : 0u);
    NVIC_EnableIRQ(port == UART_GPS ? USART1_IRQn : USART2_IRQn);
    return true;
}

bool Uart_Read(Uart_Port port, uint8_t *byte)
{
    Uart_Buffer *b = &buffers[port];
    uint16_t out = b->rx_out;
    if (out == b->rx_in)
        return false;
    __DMB();
    *byte = b->rx[out];
    b->rx_out = (out + 1u) & RING_MASK;
    return true;
}

bool Uart_Write(Uart_Port port, const char *data, size_t size)
{
    Uart_Buffer *b = &buffers[port];
    uint16_t in = b->tx_in;
    size_t free = (b->tx_out - in - 1u) & RING_MASK;
    if (port != UART_GROUND || !b->enabled || size > free)
        return false;
    while (size-- != 0u) {
        b->tx[in] = (uint8_t)*data++;
        in = (in + 1u) & RING_MASK;
    }
    __DMB();
    b->tx_in = in;
    USART2->CR1 |= USART_CR1_TXEIE;
    return true;
}

bool Uart_DiscardOnError(Uart_Port port)
{
    Uart_Buffer *b = &buffers[port];
    uint32_t primask = __get_PRIMASK();
    bool error;
    __disable_irq();
    error = b->error;
    if (error) {
        b->rx_out = b->rx_in;
        b->error = false;
    }
    __set_PRIMASK(primask);
    return error;
}

static void Uart_Interrupt(Uart_Port port)
{
    USART_TypeDef *device = Uart_Device(port);
    Uart_Buffer *b = &buffers[port];
    uint32_t status = device->SR;
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    if (status & (USART_SR_RXNE | errors)) {
        uint8_t byte = (uint8_t)device->DR;
        uint16_t next = (b->rx_in + 1u) & RING_MASK;
        if ((status & errors) || next == b->rx_out) {
            b->error = true;
        } else {
            b->rx[b->rx_in] = byte;
            __DMB();
            b->rx_in = next;
        }
    }
    if ((status & USART_SR_TXE) && (device->CR1 & USART_CR1_TXEIE)) {
        if (b->tx_out == b->tx_in) {
            device->CR1 &= ~USART_CR1_TXEIE;
        } else {
            __DMB();
            device->DR = b->tx[b->tx_out];
            b->tx_out = (b->tx_out + 1u) & RING_MASK;
        }
    }
}

void USART1_IRQHandler(void) { Uart_Interrupt(UART_GPS); }
void USART2_IRQHandler(void) { Uart_Interrupt(UART_GROUND); }
