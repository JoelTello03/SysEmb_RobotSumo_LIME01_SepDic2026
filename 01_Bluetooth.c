/* Proyecto final - Sistemas Embebidos
 * Etapa 1 - Comunicacion Bluetooth HC-05
 * Prueba independiente derivada del firmware original.
 */
#include <stdint.h>
#include "stm32f407g.h"

#define REG32(a) (*(volatile uint32_t *)(a))

volatile char comando = 0;

static void Clock_Init(void)
{
    REG32(ADDR_RCC_BASE) |= 1U;
    while (!(REG32(ADDR_RCC_BASE) & 2U)) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~3U;
    while (REG32(ADDR_RCC_BASE + 0x08UL) & 12U) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~0xFCF0U;
}

static void GPIO_UART_Init(void)
{
    ADDR_RCC_AHB1ENR->gpioa_en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_AHB1ENR);
}

static void USART2_Init(void)
{
    ADDR_RCC_APB1ENR->usart2en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_APB1ENR);
    REG32(ADDR_RCC_BASE + 0x20UL) |= 1U << 17;
    REG32(ADDR_RCC_BASE + 0x20UL) &= ~(1U << 17);

    ADDR_GPIOA_AFRL->AFRL2 = 7;
    ADDR_GPIOA_AFRL->AFRL3 = 7;
    ADDR_GPIOA_MODER->moder2 = 2;
    ADDR_GPIOA_MODER->moder3 = 2;
    ADDR_GPIOA_PUPDR->pupdr3 = 1;

    /* 16 MHz, 9600 baudios, 8N1 */
    ADDR_USART2_BRR->DIV_Mantissa = 104;
    ADDR_USART2_BRR->DIV_Fraction = 3;
    ADDR_USART2_CR1->RE = 1;
    ADDR_USART2_CR1->TE = 1;
    ADDR_USART2_CR1->UE = 1;
}

int main(void)
{
    Clock_Init();
    GPIO_UART_Init();
    USART2_Init();

    while (1)
    {
        uint32_t estado = REG32(ADDR_USART2_BASE + USART_OFFSET_SR);
        if (estado & 0x0FU)
        {
            (void)REG32(ADDR_USART2_BASE + USART_OFFSET_DR);
        }
        else if (estado & (1U << 5))
        {
            comando = (char)(uint8_t)ADDR_USART2_DR->DR;
            if (ADDR_USART2_SR->TXE)
                REG32(ADDR_USART2_BASE + USART_OFFSET_DR) = (uint8_t)comando;
        }
    }
}
