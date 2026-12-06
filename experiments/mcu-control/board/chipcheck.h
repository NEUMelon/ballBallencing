/* Executes on the physical MCU. Timer channels OFF, incl. during output
 * calculations. No UART accepts arms. Times and positions come from the log. */
static void chipcheck(void){
    volatile uint32_t *r=(volatile uint32_t*)0x20000000;
    const uint16_t *p=(const uint16_t*)0x20003000;
    TIM2->CCER=0;
    DMA1_Channel6->CCR=0;USART2->CR1=0;
    for(unsigned j=0;j<16;j++)r[j]=0;
    r[0]=0xB4110001;
    unsigned kind0=p[0],n=p[1],m=p[2];
    if(kind0>3||n>NROUTE||!m||8+4*n+6*m>0x1800||
       crc((const uint8_t*)(p+4),4*n+6*m)!=p[3]){r[0]=0xB4110002;return;}
    r[1]=kind0;
    const int16_t *q=(const int16_t*)(p+4);
    command(1,0,n,0,0);command(2,1,kind0,0,0);
    for(unsigned i=0;i<n;i++)command(3,2+i,q[2*i],q[2*i+1],0);
    q+=2*n;
    command(4,next_seq,0x4250,1,0); /* exercise pulse arithmetic ONLY */
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0;DWT->CTRL|=1;
    unsigned i=0,start=ticks,prev=0,end=(uint16_t)q[3*(m-1)];
    r[6]=r[8]=2000;
    while(ticks-start<=end+180){
        unsigned t=ticks-start;
        heartbeat=ticks;
        if(t==prev&&i)continue;
        prev=t;
        uint32_t a=DWT->CYCCNT;
        unsigned old=last;
        advance(t);
        while(i<m && (uint16_t)q[3*i]<=t){
            command(5,next_seq,q[3*i+1],q[3*i+2],t);i++;
        }
        unsigned x=pulse(0), y=pulse(1);
        TIM2->CCR1=x;TIM2->CCR2=y;
        uint32_t cycles=DWT->CYCCNT-a;
        if(cycles>r[4])r[4]=cycles;
        if(last!=old){r[3]++;if(last-old>r[5])r[5]=last-old;}
        if(x<r[6])r[6]=x;if(x>r[7])r[7]=x;
        if(y<r[8])r[8]=y;if(y>r[9])r[9]=y;
        r[10]|=TIM2->CCER;
        if(!armed){r[11]=fault;r[12]=t-seen;break;}
    }
    r[2]=i;r[13]=clock_ms();r[14]=TIM2->CCR1;r[15]=TIM2->CCR2;
    r[0]=0xB4110003;
}
