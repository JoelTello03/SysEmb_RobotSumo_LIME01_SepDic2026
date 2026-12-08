/* Proyecto final - Sistemas Embebidos
 * Etapa 2 - Prueba de sentido de giro (ruedas elevadas)
 * Prueba independiente derivada del firmware original.
 */
#include <stdint.h>
#include "stm32f407g.h"

#define PWM_PERIODO 800U
#define INVERTIR_IZQ 0
#define INVERTIR_DER 1

/* Registros adicionales no definidos en la biblioteca */
#define REG32(a) (*(volatile uint32_t *)(a))
#define ROB_TIM1_BASE 0x40010000UL
#define T1_CR1   ((volatile TIM_CR1_t *)(ROB_TIM1_BASE + TIM_OFFSET_CR1))
#define T1_CCMR1 ((volatile TIM_CCMR1_t *)(ROB_TIM1_BASE + TIM_OFFSET_CCMR1))
#define T1_CCER  ((volatile TIM_CCER_t *)(ROB_TIM1_BASE + TIM_OFFSET_CCER))
#define T1_PSC   ((volatile TIM_PSC_t *)(ROB_TIM1_BASE + TIM_OFFSET_PSC))
#define T1_ARR   ((volatile TIM_ARR_t *)(ROB_TIM1_BASE + TIM_OFFSET_ARR))
#define T1_CCR1  ((volatile TIM_CCR1_t *)(ROB_TIM1_BASE + TIM_OFFSET_CCR1))
#define T1_CCR2  REG32(ROB_TIM1_BASE + 0x38UL)
#define T1_BDTR  REG32(ROB_TIM1_BASE + 0x44UL)
#define T1_EGR   REG32(ROB_TIM1_BASE + TIM_OFFSET_EGR)

volatile uint32_t ticks_ms = 0;

static void Clock_Init(void)
{
    REG32(ADDR_RCC_BASE) |= 1U;
    while (!(REG32(ADDR_RCC_BASE) & 2U)) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~3U;
    while (REG32(ADDR_RCC_BASE + 0x08UL) & 12U) {}
    REG32(ADDR_RCC_BASE + 0x08UL) &= ~0xFCF0U;
}

static void GPIO_Init(void)
{
    ADDR_RCC_AHB1ENR->gpioe_en = 1;
    ADDR_RCC_AHB1ENR->gpioa_en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_AHB1ENR);

    /* STBY y direcciones inicialmente en cero */
    ADDR_GPIOE_ODR->odr14 = 0;
    ADDR_GPIOE_ODR->odr8 = 0;
    ADDR_GPIOE_ODR->odr10 = 0;
    ADDR_GPIOE_ODR->odr12 = 0;
    ADDR_GPIOE_ODR->odr13 = 0;

    REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_OTYPER) &= ~(0x7FU << 8);
    ADDR_GPIOE_PUPDR->pupdr14 = 2;
    ADDR_GPIOE_MODER->moder14 = 1;
    ADDR_GPIOE_MODER->moder8 = 1;
    ADDR_GPIOE_MODER->moder10 = 1;
    ADDR_GPIOE_MODER->moder12 = 1;
    ADDR_GPIOE_MODER->moder13 = 1;

    /* PE9 = TIM1_CH1, PE11 = TIM1_CH2 */
    ADDR_GPIOE_AFRH->AFRH9 = 1;
    ADDR_GPIOE_AFRH->AFRH11 = 1;
    ADDR_GPIOE_MODER->moder9 = 2;
    ADDR_GPIOE_MODER->moder11 = 2;
}

static void PWM_Init(void)
{
    ADDR_RCC_APB2ENR->tim1_en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_APB2ENR);

    /* Reiniciar TIM1 para partir de valores conocidos */
    REG32(ADDR_RCC_BASE + 0x24UL) |= 1U;
    REG32(ADDR_RCC_BASE + 0x24UL) &= ~1U;

    T1_PSC->psc = 0;
    T1_ARR->arr_l = PWM_PERIODO - 1U;
    T1_CCR1->reg = 0;
    T1_CCR2 = 0;
    T1_CCMR1->cc1s = 0;
    T1_CCMR1->cc2s = 0;
    T1_CCMR1->oc1m = 6;
    T1_CCMR1->oc2m = 6;
    T1_CCMR1->oc1pe = 1;
    T1_CCMR1->oc2pe = 1;
    T1_CCER->cc1e = 1;
    T1_CCER->cc2e = 1;
    T1_BDTR = 1U << 15;
    T1_CR1->arpe = 1;
    T1_EGR = 1;
    T1_CR1->cen = 1;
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

static void Velocidad_Motores(uint8_t porcentaje)
{
    T1_CCR1->reg = (PWM_PERIODO * porcentaje) / 100U;
    T1_CCR2 = (PWM_PERIODO * porcentaje) / 100U;
}

static void Direccion(int8_t izq, int8_t der)
{
    if (INVERTIR_IZQ) izq = -izq;
    if (INVERTIR_DER) der = -der;

    ADDR_GPIOE_ODR->odr8 = (izq > 0);
    ADDR_GPIOE_ODR->odr10 = (izq < 0);
    ADDR_GPIOE_ODR->odr12 = (der > 0);
    ADDR_GPIOE_ODR->odr13 = (der < 0);
}

static void Detener(void)
{
    ADDR_GPIOE_ODR->odr14 = 0;
    Velocidad_Motores(0);
    Direccion(0, 0);
}

static void Esperar_ms(uint32_t tiempo)
{
    uint32_t inicio = ticks_ms;
    while ((ticks_ms - inicio) < tiempo)
    {
        if (ADDR_STK_CTRL->countflag) ticks_ms++;
    }
}

static void Probar_Direccion(int8_t izq, int8_t der)
{
    Detener();
    Esperar_ms(100);
    Direccion(izq, der);
    Velocidad_Motores(40);
    T1_EGR = 1;
    ADDR_GPIOE_ODR->odr14 = 1;
    Esperar_ms(700);
    Detener();
    Esperar_ms(500);
}

int main(void)
{
    Clock_Init();
    GPIO_Init();
    PWM_Init();
    SysTick_Init();
    Detener();
    Esperar_ms(2000);

    Probar_Direccion( 1,  1); /* Adelante */
    Probar_Direccion(-1, -1); /* Atras */
    Probar_Direccion(-1,  1); /* Izquierda */
    Probar_Direccion( 1, -1); /* Derecha */

    Detener();
    while (1) {}
}
