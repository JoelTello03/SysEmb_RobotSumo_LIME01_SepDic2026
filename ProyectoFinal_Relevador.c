/* Proyecto final - Sistemas Embebidos
 * STM32F407G-DISC1, 2 TB6612FNG, 4 motores, HC-05 y bomba de agua (PE15)
 */
#include <stdint.h>
#include "stm32f407g.h"

#define PWM_PERIODO 800U
#define TIMEOUT_MS 1000U
#define PAUSA_MS 100U
#define TIMEOUT_BOMBA_MS 1000U
#define INVERTIR_IZQ 0
#define INVERTIR_DER 1

/* 0: salida activa en HIGH; 1: salida activa en LOW. */
#define RELEVADOR_ACTIVO_LOW 0
#define BOMBA_ON  (RELEVADOR_ACTIVO_LOW ? 0U : 1U)
#define BOMBA_OFF (RELEVADOR_ACTIVO_LOW ? 1U : 0U)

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
volatile uint32_t ultimo_comando = 0;
volatile uint8_t velocidad = 40;
volatile char comando = 'S';
volatile char movimiento = 'S';
static uint32_t tiempo_cambio = 0;
static uint8_t motores_activos = 0;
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

static void GPIO_Init(void)
{
    ADDR_RCC_AHB1ENR->gpioe_en = 1;
    ADDR_RCC_AHB1ENR->gpioa_en = 1;
    (void)REG32(ADDR_RCC_BASE + RCC_OFFSET_AHB1ENR);

    /* STBY y direcciones en cero; salida de bomba inactiva. */
    ADDR_GPIOE_ODR->odr14 = 0;
    ADDR_GPIOE_ODR->odr15 = BOMBA_OFF;
    ADDR_GPIOE_ODR->odr8 = 0;
    ADDR_GPIOE_ODR->odr10 = 0;
    ADDR_GPIOE_ODR->odr12 = 0;
    ADDR_GPIOE_ODR->odr13 = 0;

    REG32(ADDR_GPIOE_BASE + GPIO_OFFSET_OTYPER) &= ~(0xFFU << 8);
    ADDR_GPIOE_PUPDR->pupdr14 = 2;
    ADDR_GPIOE_PUPDR->pupdr15 = RELEVADOR_ACTIVO_LOW ? 1U : 2U;
    ADDR_GPIOE_MODER->moder15 = 1;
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
    movimiento = 'S';
    motores_activos = 0;
    tiempo_cambio = ticks_ms;
}

/* PE15 controla la etapa de potencia, no la bomba ni la bobina directamente. */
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

static void Paro_General(void)
{
    Detener();
    Bomba_Apagar();
}

static void Actualizar_Bomba(void)
{
    if (bomba_activa &&
        (ticks_ms - ultimo_comando_bomba) >= TIMEOUT_BOMBA_MS)
    {
        Bomba_Apagar();
    }
}

static void Ejecutar_Comando(char dato)
{
    if (dato == 'W') { Bomba_Encender(); return; }
    if (dato == 'w') { Bomba_Apagar(); return; }
    if (dato == 'S') { Paro_General(); return; }

    if (dato >= '0' && dato <= '9')
    {
        velocidad = (uint8_t)((dato - '0') * 10);
        if (velocidad == 0) Detener();
        return;
    }
    if (dato == 'q') { velocidad = 100; return; }
    if (dato == '\r' || dato == '\n') return;

    if (velocidad != 0 &&
        (dato == 'F' || dato == 'B' || dato == 'L' || dato == 'R'))
    {
        if (dato != movimiento)
        {
            Detener();
            movimiento = dato;
        }
        ultimo_comando = ticks_ms;
    }
    else
    {
        Paro_General();
    }
}

static void Actualizar_Motores(void)
{
    if (movimiento == 'S') return;

    if ((ticks_ms - ultimo_comando) >= TIMEOUT_MS)
    {
        Detener();
        return;
    }

    if (!motores_activos)
    {
        if ((ticks_ms - tiempo_cambio) < PAUSA_MS) return;

        switch (movimiento)
        {
            case 'F': Direccion( 1,  1); break;
            case 'B': Direccion(-1, -1); break;
            case 'L': Direccion(-1,  1); break;
            case 'R': Direccion( 1, -1); break;
            default: Detener(); return;
        }

        Velocidad_Motores(velocidad);
        T1_EGR = 1;
        ADDR_GPIOE_ODR->odr14 = 1;
        motores_activos = 1;
    }
    else
    {
        Velocidad_Motores(velocidad);
    }
}

int main(void)
{
    Clock_Init();
    GPIO_Init();
    PWM_Init();
    USART2_Init();
    SysTick_Init();
    Paro_General();

    while (1)
    {
        if (ADDR_STK_CTRL->countflag) ticks_ms++;

        /* Lectura completa de SR y DR para limpiar errores UART */
        uint32_t estado = REG32(ADDR_USART2_BASE + USART_OFFSET_SR);
        if (estado & 0x0FU)
        {
            (void)REG32(ADDR_USART2_BASE + USART_OFFSET_DR);
            Paro_General();
        }
        else if (estado & (1U << 5))
        {
            comando = (char)(uint8_t)ADDR_USART2_DR->DR;
            Ejecutar_Comando(comando);

            /* Eco para verificar la comunicacion desde Android */
            if (ADDR_USART2_SR->TXE)
                REG32(ADDR_USART2_BASE + USART_OFFSET_DR) = (uint8_t)comando;
        }

        Actualizar_Motores();
        Actualizar_Bomba();
    }
}
