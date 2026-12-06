#define BOARD_TRIAL
#include "../core.c"
/* One upload per run. Opcode, sequence, x, y, CRC are little-endian words.
 * A route ends in >=1s of zero targets. Transition while actively holding. */
static unsigned expected, segments, first[4], kind[4], current, deadline, settled;
static unsigned next_seq, loaded, driven, live, pending, intent;
#ifdef PROBE_MODE
static unsigned release;
#endif
enum { WIRE=6, SEQUENCE, ROUTE, START_FAULT };
static void trip(unsigned code){
    stop(code); loaded=pending=live=0; intent=0;
}
static int home_end(void){
    if(!segments || count<first[segments-1]+14)return 0;
    for(unsigned k=count-13;k<count;k++)if(route[k][0]||route[k][1])return 0;
    return 1;
}
static void command(unsigned op,unsigned seq,int x,int y,unsigned ms){
    if(op==0){trip(STOP);return;}
    if(op==1 && !armed && !pending && seq==0 && x>=14 && x<=NROUTE && y==0){
        clear_route(); expected=x;segments=current=settled=0;
        loaded=1;next_seq=1;return;
    }
    if(!loaded || seq!=next_seq){trip(SEQUENCE);return;}
    next_seq=(next_seq+1)&65535;
#ifdef PROBE_MODE
    if(op==6 && !pending && !armed && x==0x4250 && !y){
        driven=1;return;
    }
    if(op==7 && armed && x==0x4250 && !y){release=1;return;}
#endif
    if(op==2 && !pending && !armed && x>=0 && x<4 && y==0 && segments<4
       && (!segments||home_end())){
        first[segments]=count;kind[segments++]=x;return;
    }
    if(op==3 && !pending && !armed && segments && count<expected
       && (count!=first[segments-1]||(!x&&!y)) && append(x,y))return;
    if(op==4 && !pending && !armed && count==expected && home_end()
       && x==0x4250 && (y==0||y==1)){
        intent=y;pending=1;deadline=ms;return;
    }
    if(op==5 && pending && ms-deadline<=120){
        if(!arm(kind[0],ms,x,y)){trip(START_FAULT);return;}
        pending=0;live=intent;driven|=live;
#ifdef PROBE_MODE
        release=0;
#endif
        return;
    }
    if(op==5 && armed){
        observe(ms,x,y);
        if(!armed)trip(fault);
        return;
    }
    trip(ROUTE);
}
static void advance(unsigned ms){
    if(pending && ms-deadline>120)trip(TIMEOUT);
    if(!armed || ms-last<10)return;
    unsigned dt=ms-last;
    step(ms);
    if(!armed){trip(fault);return;}
#ifdef PROBE_MODE
    if(!release && phase>1.f)phase=1.f;
#endif
    if(current+1<segments){
        float gate=first[current+1]*INTERVAL;
        if(phase>=gate){
            phase=gate;
            if(pos[0]*pos[0]+pos[1]*pos[1]<81 &&
               vel[0]*vel[0]+vel[1]*vel[1]<81 && ms-seen<=100)
                settled+=dt;
            else settled=0;
            if(settled>=300){
                mode=kind[++current];settled=0;rate=1;
            }
        }
    }
}
/* Original servo.c adds +5.4 / -5.4 degrees. Mechanical level -16 / -10.5.
 * The precise pulse at level is 1382 / 1323 us. Absolute travel capped at 6 deg. */
static unsigned pulse(unsigned j){
    int angle=live&&armed?servo(j):0;
    if(angle>6000)angle=6000;
    if(angle< -6000)angle= -6000;
    return 500+((j?74100:79400)+angle)/90;
}
static unsigned crc(const uint8_t *b,unsigned n){
    unsigned a=65535;
    while(n--){
        a^=*b++<<8;
        for(int i=0;i<8;i++)a=((a<<1)^((a&32768)?0x1021:0))&65535;
    }
    return a;
}
static uint8_t msg[12];
static unsigned used,byte_time;
static unsigned word(unsigned k){return msg[k]|(msg[k+1]<<8);}
static void byte_in(unsigned b,unsigned ms){
    if(used && ms-byte_time>15){trip(WIRE);used=0;}
    byte_time=ms;
    if(!used && b!=0x42){if(loaded)trip(WIRE);return;}
    msg[used++]=(uint8_t)b;
    if(used==sizeof msg){
        used=0;
        if(word(0)!=0x5042||word(10)!=crc(msg,10)){trip(WIRE);return;}
        command(word(2),word(4),(int16_t)word(6),(int16_t)word(8),ms);
    }
}
