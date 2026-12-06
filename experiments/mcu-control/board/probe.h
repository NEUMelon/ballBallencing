/* ST-LINK transport. The debugger posts whole packets in SRAM while the
 * CPU runs. No debugger halt, and no writes to Flash, required for commands. */
static void probe_loop(void){
    volatile uint32_t *box=(volatile uint32_t*)0x20000000;
    volatile uint8_t *data=(volatile uint8_t*)(box+32);
    unsigned prev=0, rise[2]={0,0}, edges[2]={0,0};
    USART2->CR1=0;DMA1_Channel6->CCR=0;
    GPIOA->CRL=(GPIOA->CRL&~0xff00u)|0x8800;GPIOA->BSRR=12;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CTRL|=1;
    for(int i=0;i<32;i++)box[i]=0;
    box[0]=0xb4110004;
    for(;;){
        /* Sample the output pads during stationary level before arming. */
        unsigned flags=GPIOA->IDR&3,cycle=DWT->CYCCNT;
        if(!armed&&driven&&flags!=prev){
            for(unsigned j=0;j<2;j++)if(((flags^prev)>>j)&1){
                if((flags>>j)&1){
                    box[17+j]=(cycle-rise[j])/64;rise[j]=cycle;
                }else{
                    box[15+j]=(cycle-rise[j])/64;box[19+j]=++edges[j];
                }
            }
        }
        prev=flags;
        unsigned t=ticks, n=box[1];
        if(!n&&heartbeat==t)continue;
        if(t-heartbeat>32)trip(TIMING);
        heartbeat=t;
        advance(t);
        if(n){
            if(n%12||n>384||(armed&&n>24))trip(WIRE);
            else for(unsigned j=0;j<n;j++)byte_in(data[j],t);
            box[1]=0;
        }
        write_pose();
        box[2]++;
        box[3]=fault|(armed<<4)|(live<<5)|(driven<<6)|(loaded<<7)|(current<<8);
        box[4]=next_seq;box[5]=count;box[6]=clock_ms();
        box[7]=TIM2->CCR1;box[8]=TIM2->CCR2;box[9]=TIM2->CCER;
        box[10]=t;box[11]=seen;box[12]=release;
        box[13]=(int32_t)(vel[0]*10);box[14]=(int32_t)(vel[1]*10);
        box[2]++;
    }
}
