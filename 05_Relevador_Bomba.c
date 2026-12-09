/* Proyecto final - Sistemas Embebidos
 * Etapa 5 - Control independiente de la bomba por Bluetooth
 * Prueba independiente derivada del firmware original.
 */
#include <stdint.h>
#include "stm32f407g.h"

#define TIMEOUT_BOMBA_MS 1000U
#define RELEVADOR_ACTIVO_LOW 0
#define BOMBA_ON  (RELEVADOR_ACTIVO_LOW ? 0U : 1U)
#define BOMBA_OFF (RELEVADOR_ACTIVO_LOW ? 1U : 0U)

#define REG32(a) (*(volatile uint32_t *)(a))

volatile uint32_t ticks_ms = 0;
volatile char comando = 'w';
volatile uint8_t bomba_activa = 0;
volatile uint32_t ultimo_comando_bomba = 0;

static void Clock_Init(void)
{
    REG32(ADDR_RCC_BASE) |= 1U;
    while (!(REG32(ADDR_RCC_BASE) & 2U)) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~3U;
    while (REG32(ADDR_RCC_BASE + 0x08UL) & 12U) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~0xFCF0U;
}

static void GPIO_Bomba_Init(void)
{
    ADDR_RCC_AHB1ENR->gpioe_en = 1;
    ADDR_RCC_AHB1ENR->gpioa_en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_AHB1ENR);

    ADDR_GPIOE_ODR->odr14 = 0;
    ADDR_GPIOE_ODR->odr15 = BOMBA_OFF;
    REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_OTYPER) &= ~((1U << 14) | (1U << 15));
    ADDR_GPIOE_PUPDR->pupdr14 = 2;
    ADDR_GPIOE_PUPDR->pupdr15 = RELEVADOR_ACTIVO_LOW ? 1U : 2U;
    ADDR_GPIOE_MODER->moder14 = 1;
    ADDR_GPIOE_MODER->moder15 = 1;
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

static void SysTick_Init(void)
{
    ADDR_STK_CTRL->enable = 0;
    ADDR_STK_CTRL->tickint = 0;
    ADDR_STK_CTRL->clksource = 1;
    ADDR_STK_LOAD->reload = 15999;
    ADDR_STK_VAL->current = 0;
    ADDR_STK_CTRL->enable = 1;
}

static void Bomba_Apagar(void)
{
    ADDR_GPIOE_ODR->odr15 = BOMBA_OFF;
    bomba_activa = 0;
}

static void Bomba_Encender(void)
{
    ultimo_comando_bomba = ticks_ms;
    ADDR_GPIOE_ODR->odr15 = BOMBA_ON;
    bomba_activa = 1;
}

static void Actualizar_Bomba(void)
{
    if (bomba_activa &&
        (ticks_ms - ultimo_comando_bomba) >= TIMEOUT_BOMBA_MS)
    {
        Bomba_Apagar();
    }
}

int main(void)
{
    Clock_Init();
    GPIO_Bomba_Init();
    USART2_Init();
    SysTick_Init();
    Bomba_Apagar();

    while (1)
    {
        if (ADDR_STK_CTRL->countflag) ticks_ms++;
        uint32_t estado = REG32(ADDR_USART2_BASE + USART_OFFSET_SR);
        if (estado & 0x0FU)
        {
            (void)REG32(ADDR_USART2_BASE + USART_OFFSET_DR);
            Bomba_Apagar();
        }
        else if (estado & (1U << 5))
        {
            comando = (char)(uint8_t)ADDR_USART2_DR->DR;
            if (comando == 'W') Bomba_Encender();
            else if (comando != '\r' && comando != '\n') Bomba_Apagar();

            if (ADDR_USART2_SR->TXE)
                REG32(ADDR_USART2_BASE + USART_OFFSET_DR) = (uint8_t)comando;
        }
        Actualizar_Bomba();
    }
}
