#include "stm32f1xx.h"
#include "board.h"
#include "data_handler.h"

enum { CORE_HZ = 64000000, APB1_HZ = CORE_HZ / 2, UART_BAUD = 921600 };

void Board_InitClock(void) {
    /* 上电复位由内部 8 MHz 时钟启动。升频前先给 Flash 配置两个等待周期。 */
    FLASH->ACR = FLASH_ACR_PRFTBE | 2U;
    RCC->CFGR = RCC_CFGR_PLLMULL16 | RCC_CFGR_PPRE1_DIV2;
    RCC->CR |= RCC_CR_PLLON;                  /* HSI / 2 × 16 = 64 MHz */
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
    SystemCoreClock = CORE_HZ;
}

void Board_InitPins(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
    (void)RCC->APB2ENR;                        /* 时钟写入生效后再访问 GPIO。 */
    AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE; /* 保留 SWD 下载，串口和 TIM2 使用默认引脚。 */

    /* F103 的 CRL 中每个脚占四位。PA0、PA1 为定时器复用推挽（2 MHz），
     * PA2 是串口 TX 复用推挽（50 MHz），PA3 是串口 RX 浮空输入。 */
    uint32_t pins = GPIO_CRL_CNF0_1 | GPIO_CRL_MODE0_1
                  | GPIO_CRL_CNF1_1 | GPIO_CRL_MODE1_1
                  | GPIO_CRL_CNF2_1 | GPIO_CRL_MODE2
                  | GPIO_CRL_CNF3_0;
    GPIOA->CRL = (GPIOA->CRL & 0xFFFF0000U) | pins;
    GPIOB->BRR = GPIO_BRR_BR0;                 /* 沿用原台架的 PB0 初始低电平。 */
    GPIOB->CRL = (GPIOB->CRL & ~0xFU) | GPIO_CRL_MODE0_1;
}

void Board_InitUart(void) {
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    /* 16 倍采样时 BRR 的编码等于总线时钟 / 波特率，取最近整数。 */
    USART2->BRR = (APB1_HZ + UART_BAUD / 2) / UART_BAUD;
    USART2->CR2 = 0;                           /* 一个停止位。 */
    USART2->CR3 = 0;                           /* 无硬件流控。 */
    NVIC_SetPriority(USART2_IRQn, 5);
    USART2->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(USART2_IRQn);               /* 8 位、无奇偶校验，收到字节就进中断。 */
}

/* 启动文件的 USART2 向量直接指向这里。先读状态，再读数据，完成一次接收。 */
void USART2_IRQHandler(void) {
    uint32_t status = USART2->SR;
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    if (status & (USART_SR_RXNE | errors)) {
        uint8_t byte = (uint8_t)USART2->DR;
        if (status & errors) {
            Protocol_DiscardPartialFrame();
        } else {
            Protocol_ReceiveByte(byte);
        }
    }
}

void UART_SendText(const char *text) {
    while (*text) {
        while (!(USART2->SR & USART_SR_TXE)) { }
        USART2->DR = (uint8_t)*text++;
    }
    while (!(USART2->SR & USART_SR_TC)) { }     /* 最后一个停止位发完再返回。 */
}

void Board_WaitStartup(void) {
    /* SysTick 每毫秒置一次标志，仅用于启动等待。等待期间串口仍能响应接收中断。 */
    SysTick->LOAD = CORE_HZ / 1000U - 1U;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    for (unsigned ms = 0; ms < 1000; ++ms) {
        while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) { }
    }
    SysTick->CTRL = 0;
}
