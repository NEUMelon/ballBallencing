#include "stm32f103xb.h"
#include "control.c"
extern unsigned Image$$RW$$ZI$$Base[], Image$$RW$$ZI$$Limit[];
static volatile unsigned ticks, heartbeat;
static volatile uint8_t rx[512];
static unsigned rd, report_at, transmitting;
static uint16_t report[11];
void fail(void){
    __disable_irq();
    if(RCC->APB1ENR & RCC_APB1ENR_TIM2EN){
        TIM2->CCR1=1382; TIM2->CCR2=1323;
    }
    while(1)__NOP();
}
void systick(void){
    if(++ticks-heartbeat>48)fail();
}
static void init(void){
    /* Reset/halt then enter through the vector table. No writes to flash. */
    RCC->CR|=RCC_CR_HSION;
    while(!(RCC->CR&RCC_CR_HSIRDY)){}
    RCC->CFGR &= ~RCC_CFGR_SW;
    while(RCC->CFGR&RCC_CFGR_SWS){}
    RCC->CR &= ~RCC_CR_PLLON;
    while(RCC->CR&RCC_CR_PLLRDY){}
    FLASH->ACR=FLASH_ACR_PRFTBE|2;
    RCC->CFGR=RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLMULL16;
    RCC->CR|=RCC_CR_PLLON;
    while(!(RCC->CR&RCC_CR_PLLRDY)){}
    RCC->CFGR|=RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS)!=RCC_CFGR_SWS_PLL){}
    RCC->APB2ENR|=RCC_APB2ENR_IOPAEN;
    RCC->AHBENR|=RCC_AHBENR_DMA1EN;
    RCC->APB1ENR|=RCC_APB1ENR_TIM2EN|RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    GPIOA->BSRR=8;
    GPIOA->CRL=(GPIOA->CRL & 0xffff0000u)|0x8aaa; /* PA3 RX idle high */
    TIM2->CR1=0; TIM2->CCER=0;
    TIM2->PSC=63; TIM2->ARR=19999; TIM2->CCMR1=0x6868;
    TIM2->CCR1=pulse(0);TIM2->CCR2=pulse(1);
    TIM2->EGR=1; TIM2->CR1=0x81;
    USART2->CR1=0;
    USART2->BRR=278; /* 32 MHz / 115200 */
    DMA1_Channel6->CCR=0;
    DMA1_Channel6->CPAR=(uint32_t)&USART2->DR;
    DMA1_Channel6->CMAR=(uint32_t)rx;
    DMA1_Channel6->CNDTR=sizeof rx;
    DMA1_Channel6->CCR=DMA_CCR_MINC|DMA_CCR_CIRC|DMA_CCR_EN;
    USART2->CR3=USART_CR3_DMAR|USART_CR3_EIE;
    USART2->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE;
    SysTick->LOAD=63999;SysTick->VAL=0;SysTick->CTRL=7;
}
static void write_pose(void){
    TIM2->CCR1=pulse(0);TIM2->CCR2=pulse(1);
    if(driven && !TIM2->CCER){
        /* Start the first pulse at a cycle boundary. */
        TIM2->CR1=0x80; TIM2->EGR=1; TIM2->CNT=19999;
        TIM2->CCER=0x11;TIM2->CR1=0x81;
    }
}
__attribute__((noinline)) void poll_once(void){
    unsigned now=ticks, head=(sizeof rx-DMA1_Channel6->CNDTR)&511;
    if(now-heartbeat>32 || (USART2->SR&15u) || (DMA1->ISR&DMA_ISR_TEIF6)
       || ((head-rd)&511)>360){
        (void)USART2->DR;
        rd=head;used=0;trip(WIRE);
    }
    heartbeat=now;
    /* Timeouts before new input, so buffered frames can't revive a dead run. */
    advance(now);
    unsigned budget=36;
    while(rd!=head && budget--){
        byte_in(rx[rd],now);rd=(rd+1)&511;
    }
    if(used&&now-byte_time>15){trip(WIRE);used=0;}
    write_pose();
    if(!transmitting && now-report_at>=50){
        report_at=now;
        report[0]=0x3143;report[1]=fault|(armed<<4)|(live<<5)|(driven<<6)|(loaded<<7)|(current<<8);
        report[2]=next_seq;report[3]=count;report[4]=clock_ms()/10;
        report[5]=servo(0);report[6]=servo(1);report[7]=pulse(0);report[8]=pulse(1);
        report[9]=now;report[10]=crc((uint8_t*)report,20);
        transmitting=sizeof report;
    }
    if(transmitting && (USART2->SR&USART_SR_TXE)){
        USART2->DR=((uint8_t*)report)[sizeof report-transmitting];
        transmitting--;
    }
}
#ifdef ON_CHIP_REPLAY
#include "chipcheck.h"
#endif
#ifdef PROBE_MODE
#include "probe.h"
#endif
void reset(void);
__attribute__((section("RESET"),used))
const uintptr_t vectors[76]={
    0x20005000,(uintptr_t)reset,[2 ... 14]=(uintptr_t)fail,
    [15]=(uintptr_t)systick,[16 ... 75]=(uintptr_t)fail
};
void reset(void){
    __disable_irq();
    SysTick->CTRL=0;
    SCB->VTOR=(uint32_t)vectors;
    __DSB();__ISB();
    for(volatile unsigned *p=Image$$RW$$ZI$$Base;p<Image$$RW$$ZI$$Limit;p++)*p=0;
    clear_route();init();__enable_irq();
#ifdef ON_CHIP_REPLAY
    chipcheck();
    for(;;)heartbeat=ticks;
#elif defined(PROBE_MODE)
    probe_loop();
#else
    for(;;)poll_once();
#endif
}

