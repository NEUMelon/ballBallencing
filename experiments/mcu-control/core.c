/* Cortex-M3 shadow controller. No I/O, interrupts, heap, or PWM writes.
 * Single-threaded API, coords 0.1mm, wrapping monotonic clock in ms.
 * Targets loaded while disarmed, uniformly sampled every 40 ms.
 */
#include <stdint.h>
#ifdef BOARD_TRIAL
#ifndef NROUTE
#define NROUTE 1400
#endif
#define INTERVAL .08f
#define SPACING 34
#else
#define NROUTE 2400
#define INTERVAL .04f
#define SPACING 18
#endif
static int16_t route[NROUTE][2];
static unsigned count,mode,armed,last,seen;
static float pos[2],vel[2],bias[2],out[2],phase,rate;
static float clip(float x,float l,float h){return x<l?l:x>h?h:x;}
static float mag(float x){return x<0?-x:x;}
enum {OK=0,STOP,INPUT,TIMEOUT,TIMING,EDGE};
#ifdef BOARD_TRIAL
static unsigned fault;
#else
static unsigned fault=STOP;
#endif
static void stop(unsigned code){
    armed=0;fault=code;out[0]=out[1]=0;
}
void clear_route(void){stop(STOP);count=0;}
int append(int x,int y){
    if(armed || count>=NROUTE || x < -840 || x > 840 || y < -840 || y > 840){
        stop(INPUT);count=0;return 0;
    }
    int dx=count?x-route[count-1][0]:x, dy=count?y-route[count-1][1]:y;
    if(dx*dx+dy*dy>(count?SPACING*SPACING:0)){stop(INPUT);count=0;return 0;}
    route[count][0]=x;route[count++][1]=y;return 1;
}
int arm(unsigned kind,unsigned ms,int x,int y){
    if(armed||count<2||kind>3||x < -200||x>200||y < -200||y>200
       ||x*x+y*y>40000||route[count-1][0]||route[count-1][1]){
        stop(INPUT);return 0;
    }
    mode=kind; last=seen=ms;phase=0;rate=1;
    pos[0]=.1f*x;pos[1]=.1f*y;
    vel[0]=vel[1]=bias[0]=bias[1]=out[0]=out[1]=0;
    armed=1;fault=OK;return 1;
}
void observe(unsigned ms,int x,int y){
    if(!armed)return;
    unsigned gap=ms-seen;
    if(gap>150){stop(TIMEOUT);return;}
    if(x<=-1030||x>=1030||y<=-1030||y>=1030){stop(EDGE);return;}
    if(gap<24)return; /* Fit motion across short burst frames; do not refresh watchdog. */
    float p[2]={.1f*x,.1f*y};
    for(unsigned j=0;j<2;j++){
        float v=(p[j]-pos[j])*1000.f/gap;
        if(mag(v)>220){stop(INPUT);return;}
        vel[j]+=gap/(gap+32.f)*(v-vel[j]);
        pos[j]=p[j];
        if(mag(p[j]+.25f*vel[j])>=114){stop(EDGE);return;}
    }
    seen=ms;
}
static float ref(float t,unsigned j){
    float i=clip(t*(1.f/INTERVAL),0.f,(float)(count-1));
    unsigned n=(unsigned)i;
    if(n>=count-1)return 0;
    return .1f*(route[n][j]+(i-n)*(route[n+1][j]-route[n][j]));
}
unsigned state(void){return fault;}
int servo(unsigned j){return j>1?0:(int)(out[j]*1000.f);}
int clock_ms(void){return (int)(1000.f*phase);}
/* Gains from bench profiles. Feed-forward derivatives over 160ms either
 * side avoid differentiating the quantized path at the frame interval. */
static const float gains[4][10]={
#ifdef BOARD_TRIAL
 {1.34f,.75f,.50f,.17f,.05f,-.42f,.24f,-.04f,1.08f,1.16f},
 {1.52f,.76f,.46f,.18f,.08f,-.23f,.09f,.12f,1.15f,.98f},
 {1.70f,.74f,.36f,.25f,.12f,-.36f,.30f,-.19f,1.2f,1.24f},
 {1.74f,.73f,.43f,.18f,.06f,-.41f,.45f,-.06f,1.12f,1.24f}
#else
 {1.34f,.75f,.55f,.27f,.04f,-.56f,.61f,.03f,1.08f,1.16f},
 {1.52f,.76f,.40f,-.03f,.08f,-.23f,.09f,.12f,1.15f,.98f},
 {1.70f,.74f,.36f,.25f,.12f,-.36f,.30f,-.19f,1.2f,1.24f},
 {1.74f,.73f,.24f,-.05f,.12f,-.36f,.30f,-.19f,1.18f,1.24f}
#endif
};
static float axis(int j,float x,float y){
    return j?-.975f*x-.223f*y:-.233f*x+.973f*y;
}
void step(unsigned ms){
    if(!armed)return;
    if(ms-seen>150){stop(TIMEOUT);return;}
    unsigned dt=ms-last;
    if(dt>40){stop(TIMING);return;}
    if(!dt)return;
    last=ms;
    float h=.001f*dt;
    const float *g=gains[mode];
    float dx=ref(phase+.12f,0)-ref(phase-.12f,0);
    float dy=ref(phase+.12f,1)-ref(phase-.12f,1);
    float lag=((ref(phase,0)-pos[0])*dx+(ref(phase,1)-pos[1])*dy)
               /clip(mag(dx)+mag(dy),1.f,32.f);
    float want=mode<2?1.f:clip(1.f-.03f*(lag-3.f),.65f,1.f);
    rate+=clip(want-rate,-.5f*h,.35f*h);
    phase=clip(phase+h*rate,0.f,INTERVAL*(count-1)+1.f);
    float p[2],v[2],a[2],e[2];
    for(unsigned j=0;j<2;j++){
        float l=ref(phase-.16f,j),r=ref(phase+.16f,j);
        p[j]=ref(phase,j);
        v[j]=rate*(r-l)/.32f;
        a[j]=rate*rate*clip((r+l-2*p[j])/.0256f,-45,45);
        e[j]=p[j]-pos[j]-vel[j]*clip(.001f*(ms-seen),0,.06f);
    }
    for(unsigned j=0;j<2;j++){
        float error=axis(j,e[0],e[1]);
        float slope=g[2+j]+(g[4+j*2]*p[0]+g[5+j*2]*p[1])/30.f;
#ifdef TRIAL_BIAS
        /* Partial spatial correction estimated from live run 130109.
           Vanishes at center. Do not alter the reference or the score. */
        if (mode==0) slope+=TRIAL_BIAS*.134f*axis(j,-.10f*p[0]-.06f*p[1],
                                               -.05f*p[0]-.035f*p[1]);
        if (mode==1) slope-=TRIAL_BIAS*.016f*axis(j,p[0],p[1]);
#endif
        float drive=.1f*g[0]*error+.1f*g[1]*axis(j,g[8]*v[0]-vel[0],g[8]*v[1]-vel[1])
                    +g[9]*axis(j,a[0],a[1])/40.f+slope*clip(phase,0,1)+bias[j];
#ifdef BOARD_TRIAL
        /* Allow for corrections already sent while vision lags. Preserve
         * curvature feed-forward, steady tilt and full large-error braking. */
        float base=g[9]*axis(j,a[0],a[1])/40.f+slope*clip(phase,0,1)+bias[j]
                   +.1f*g[1]*(g[8]-1.f)*axis(j,v[0],v[1]);
        float settling=clip((20.f-mag(v[0])-mag(v[1]))/15.f,0,1);
        drive-=settling*clip(.24f*(out[j]-base),-.8f,.8f)*clip((32.f-mag(error))/12.f,0,1);
#endif
        if(mag(drive)<5.5f&&mag(error)>3&&mag(vel[0])+mag(vel[1])<30)
            bias[j]=clip(bias[j]+clip(.014f*error,-.5f,.5f)*h,-2.f,2.f);
        out[j]+=clip(clip(drive,-6,6)-out[j],-45*h,45*h);
    }
}
