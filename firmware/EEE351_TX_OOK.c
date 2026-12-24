#include "stm32f10x.h"

#define TX_CONTINUOUS     1
#define TX_TEST_PATTERN   2
#define TX_ASCII_FRAME    3
#ifndef TX_MODE
#define TX_MODE           TX_ASCII_FRAME
#endif
#if TX_MODE != TX_CONTINUOUS && TX_MODE != TX_TEST_PATTERN && TX_MODE != TX_ASCII_FRAME
#error Select a supported TX_MODE
#endif

#define HCLK_HZ           72000000U
#define PWM_HZ            100000U
#define PWM_TICKS         (HCLK_HZ / PWM_HZ)
#define WAKE_TICK_HZ      1000000U
#define WAKE_US           2000U
#define COAST_GUARD_US    1000U
#define SYSTICK_PER_US    (HCLK_HZ / 8U / 1000000U)
#define PA_PWM_FIELDS     0xFFU           /* PA0 and PA1 CRL fields */
#define PA_PWM_GPIO       0x22U           /* 2 MHz general-purpose push-pull */
#define PA_PWM_AF         0xAAU           /* 2 MHz alternate-function push-pull */
#define PA_PWM_RESET      (GPIO_BSRR_BR0 | GPIO_BSRR_BR1)

enum { STOPPED = 0, RUNNING = 1, CLOCK_ERROR = 2, WAKING = 3,
       COASTING = 4, TIMING_ERROR = 5 };

volatile uint32_t pwm_status = STOPPED;
volatile uint32_t pwm_pclk1_hz;
volatile uint32_t pwm_timer_hz;

static uint32_t interval_start;
static uint32_t coast_end_state;

static uint32_t ElapsedTicks(uint32_t since)
{
    /* SysTick counts down and wraps at 24 bits, about 1.86 s at 9 MHz. */
    return (since - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk;
}

static void LoadTimer(TIM_TypeDef *timer)
{
    timer->SR = 0U;
    timer->EGR = TIM_EGR_UG;
    while ((timer->SR & TIM_SR_UIF) == 0U) {
        /* Wait for UG to reset CNT and load the preloads before proceeding. */
    }
    timer->SR = 0U;
}

#if TX_MODE != TX_CONTINUOUS
#define OOK_BIT_HZ        1000U
#define OOK_BIT_US        (1000000U / OOK_BIT_HZ)
#define OOK_PERIODS       (PWM_HZ / OOK_BIT_HZ)
#define DMA_ERROR         (DMA_ISR_TEIF2 | DMA_ISR_TEIF6)

#if TX_MODE == TX_TEST_PATTERN
static const uint8_t ook_bytes[] = { 0xAAU };
#ifndef OOK_GAP_BITS
#define OOK_GAP_BITS      4U                  /* Extra LOW bits between patterns. */
#endif
#else
/* Preamble, sync byte, then the ASCII payload. Each byte goes MSB first. */
static const uint8_t ook_bytes[] = {0xAAU, 0xD5U, 'A', 'L', 'P', 'E', ' ', ' '};
#ifndef OOK_GAP_BITS
#define OOK_GAP_BITS      16U                 /* Extra LOW bits between frames. */
#endif
#endif

#define OOK_DATA_BITS     (sizeof(ook_bytes) * 8U)
#define OOK_FRAME_BITS    (OOK_DATA_BITS + OOK_GAP_BITS)
typedef char OOK_FrameFitsDMA[(OOK_FRAME_BITS <= 65535U && OOK_GAP_BITS > 0U) ? 1 : -1];

static uint16_t ook_ccr1[OOK_FRAME_BITS];
static uint16_t ook_ccr2[OOK_FRAME_BITS];
static uint32_t ook_dma_remaining;
static uint32_t ook_last_update;

static uint32_t OOK_Bit(uint32_t index)
{
    if (index >= OOK_DATA_BITS) {
        return 0U;  /* Idle gap. */
    }
    return (ook_bytes[index / 8U] >> (7U - index % 8U)) & 1U;
}

static void OOK_Disarm(void)
{
    /* Reset the counter, trigger selection, flags and DMA request sources. */
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM3RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM3RST;
    DMA1_Channel6->CCR = 0U;
    DMA1_Channel2->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CGIF6 | DMA_IFCR_CGIF2;
}

static void OOK_Arm(void)
{
    const uint32_t dma_config = DMA_CCR1_DIR | DMA_CCR1_PSIZE_0 |
                                DMA_CCR1_MSIZE_0 | DMA_CCR1_PL | DMA_CCR1_CIRC |
                                DMA_CCR1_MINC | DMA_CCR1_EN;

    /* Bit 0 is preloaded in TIM2. Each DMA request queues the following bit. */
    for (uint32_t slot = 0U; slot < OOK_FRAME_BITS; ++slot) {
        const uint32_t bit = OOK_Bit((slot + 1U) % OOK_FRAME_BITS);
        ook_ccr1[slot] = bit ? PWM_TICKS / 2U : 0U;
        ook_ccr2[slot] = bit ? PWM_TICKS / 2U : PWM_TICKS;
    }
    __DMB();  /* Make the table stores visible before starting DMA. */

    OOK_Disarm();
    /* TIM3 overflows every 100 TIM2 updates. The wake overflow is update 1. */
    TIM3->PSC = 0U;
    TIM3->ARR = OOK_PERIODS - 1U;
    TIM3->CR2 = TIM_CR2_CCDS;  /* Route TIM3 updates to its CC DMA requests. */
    LoadTimer(TIM3);

    /* One DMA halfword per channel, one carrier period ahead of each bit. */
    DMA1_Channel6->CPAR = (uint32_t)&TIM2->CCR1;  /* TIM3_CH1 request */
    DMA1_Channel6->CMAR = (uint32_t)ook_ccr1;
    DMA1_Channel6->CNDTR = OOK_FRAME_BITS;
    DMA1_Channel2->CPAR = (uint32_t)&TIM2->CCR2;  /* TIM3_CH3 request */
    DMA1_Channel2->CMAR = (uint32_t)ook_ccr2;
    DMA1_Channel2->CNDTR = OOK_FRAME_BITS;
    DMA1_Channel6->CCR = dma_config;
    DMA1_Channel2->CCR = dma_config;

    ook_dma_remaining = OOK_FRAME_BITS;
    ook_last_update = SysTick->VAL;
    TIM3->DIER = TIM_DIER_CC1DE | TIM_DIER_CC3DE;
    TIM3->SMCR = TIM_SMCR_TS_0 | TIM_SMCR_SMS;  /* ITR1, external clock mode 1 */
    TIM3->CR1 = TIM_CR1_CEN;
}

static uint32_t OOK_TimingFault(void)
{
    if ((DMA1->ISR & DMA_ERROR) != 0U ||
        ElapsedTicks(ook_last_update) > (WAKE_US + 2U * OOK_BIT_US) * SYSTICK_PER_US) {
        return 1U;
    }
    /* CNT is 0 during the last period of a bit, when DMA fills the preloads. */
    if ((TIM3->SR & TIM_SR_UIF) != 0U && TIM3->CNT != 0U) {
        TIM3->SR = 0U;
        ook_dma_remaining = (ook_dma_remaining == 1U) ? OOK_FRAME_BITS : ook_dma_remaining - 1U;
        if (DMA1_Channel6->CNDTR != ook_dma_remaining ||
            DMA1_Channel2->CNDTR != ook_dma_remaining) {
            return 1U;
        }
        ook_last_update = SysTick->VAL;
    }
    return 0U;
}
#endif

static void PWM_Init(void)
{
    const uint32_t clock_mask = RCC_CFGR_SWS | RCC_CFGR_PLLSRC |
                                RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMULL |
                                RCC_CFGR_HPRE | RCC_CFGR_PPRE1;
    const uint32_t clock_config = RCC_CFGR_SWS_PLL | RCC_CFGR_PLLSRC_HSE |
                                  RCC_CFGR_PLLMULL9 | RCC_CFGR_HPRE_DIV1 |
                                  RCC_CFGR_PPRE1_DIV2;

    /* Enable the GPIO and remap clocks before touching those registers. */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    (void)RCC->APB2ENR;

    /* PA0, PA1 and PB0 start LOW. PB1 is an input with internal pull-down. */
    GPIOA->BSRR = PA_PWM_RESET;
    GPIOB->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BR1;
    GPIOA->CRL = (GPIOA->CRL & ~PA_PWM_FIELDS) | PA_PWM_GPIO;
    GPIOB->CRL = (GPIOB->CRL & ~0xFFU) | (0x2U << 0) | (0x8U << 4);

    /* Read back the clock tree set by the pack's SystemInit at reset. */
    if (HSE_VALUE * 9U != HCLK_HZ || (RCC->CFGR & clock_mask) != clock_config ||
        (RCC->CR & (RCC_CR_HSERDY | RCC_CR_PLLRDY)) != (RCC_CR_HSERDY | RCC_CR_PLLRDY)) {
        pwm_status = CLOCK_ERROR;
        return;
    }

    /* 8 MHz HSE x 9 = 72 MHz SYSCLK/HCLK. APB1 /2, then TIM2 x2. */
    pwm_pclk1_hz = (HSE_VALUE * 9U) / 2U;
    pwm_timer_hz = 2U * pwm_pclk1_hz;

    /* Use the default TIM2 pins and keep SWD available. */
    AFIO->MAPR &= ~(AFIO_MAPR_TIM2_REMAP | AFIO_MAPR_SWJ_CFG);
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    /* Upcounting, edge-aligned, ARR buffered, and counter disabled. */
    TIM2->CR1 = TIM_CR1_ARPE;
    /* OC1M[6:4]=110 (PWM1), OC2M[14:12]=111 (PWM2), both CCRs buffered. */
    TIM2->CCMR1 = (6U << 4) | (7U << 12) | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;

#if TX_MODE != TX_CONTINUOUS
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    (void)RCC->AHBENR;
    TIM2->CR2 = TIM_CR2_MMS_1;  /* Update event on TRGO. */
    DBGMCU->CR &= ~(DBGMCU_CR_DBG_TIM2_STOP | DBGMCU_CR_DBG_TIM3_STOP);
#endif

    /* HCLK / 8, free running with no interrupt, for debounce and coast timing. */
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;
}

static void Carrier_Prepare(uint32_t first_bit)
{
    /* PWM1 at 0 and PWM2 above ARR hold both outputs LOW during wake-up. */
    TIM2->PSC = pwm_timer_hz / WAKE_TICK_HZ - 1U;  /* 71 */
    TIM2->ARR = WAKE_US - 1U;
    TIM2->CCR1 = 0U;
    TIM2->CCR2 = WAKE_US;
    LoadTimer(TIM2);

    /* The wake-period overflow loads PSC, ARR and both compares together. */
    TIM2->PSC = 0U;
    TIM2->ARR = PWM_TICKS - 1U;  /* 719 */
    TIM2->CCR1 = first_bit ? PWM_TICKS / 2U : 0U;
    TIM2->CCR2 = first_bit ? PWM_TICKS / 2U : PWM_TICKS;
    TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    GPIOA->CRL = (GPIOA->CRL & ~PA_PWM_FIELDS) | PA_PWM_AF;
}

static void Start(void)
{
#if TX_MODE == TX_CONTINUOUS
    Carrier_Prepare(1U);
#else
    Carrier_Prepare(OOK_Bit(0U));
    /* Arm after the forced TIM2 update so it cannot shift the bit timing. */
    OOK_Arm();
#endif
    GPIOB->BSRR = GPIO_BSRR_BS0;
    TIM2->CR1 |= TIM_CR1_CEN;
    pwm_status = WAKING;
}

static void Carrier_Stop(void)
{
    /* Return both pins to LOW GPIO in one write before stopping TIM2. */
    GPIOA->BSRR = PA_PWM_RESET;
    GPIOA->CRL = (GPIOA->CRL & ~PA_PWM_FIELDS) | PA_PWM_GPIO;
    TIM2->CR1 = TIM_CR1_ARPE;
    TIM2->CCER = 0U;
#if TX_MODE != TX_CONTINUOUS
    OOK_Disarm();
#endif
}

static void BeginCoast(uint32_t next_state)
{
    Carrier_Stop();
    interval_start = SysTick->VAL;
    coast_end_state = next_state;
    pwm_status = COASTING;
}

int main(void)
{
    PWM_Init();

    while (1) {
        const uint32_t input = GPIOB->IDR & GPIO_IDR_IDR1;

        switch (pwm_status) {
        case STOPPED:
            if (input != 0U) {
                Start();
            }
            break;

        case WAKING:
        case RUNNING:
#if TX_MODE != TX_CONTINUOUS
            if (OOK_TimingFault() != 0U) {
                BeginCoast(TIMING_ERROR);
                break;
            }
#endif
            if (input == 0U) {
                BeginCoast(STOPPED);
            } else if (pwm_status == WAKING && (TIM2->SR & TIM_SR_UIF) != 0U) {
                pwm_status = RUNNING;
            }
            break;

        case COASTING:
            if (ElapsedTicks(interval_start) > COAST_GUARD_US * SYSTICK_PER_US) {
                GPIOB->BSRR = GPIO_BSRR_BR0;
                pwm_status = coast_end_state;
            }
            break;

        default:  /* A clock or OOK timing fault requires reset. */
            __WFI();
            break;
        }
    }
}
