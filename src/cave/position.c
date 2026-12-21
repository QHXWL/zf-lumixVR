/* Offline D7 position-field adapter. Only fields 5..13 are represented.
 * Omit header, mode flags, real-time scheduling and device I/O by design.
 * Normal coordinate branch, unit scale. Requires verified calibration before use.
 */
#include "direct.h"
static int32_t nearest(int64_t n,int32_t d) {return (int32_t)((n+(n<0?-d/2:d/2))/d);}
static int32_t read_s16(const uint8_t *b) {int32_t n=b[0]+256*b[1];return n>=32768?n-65536:n;}
static void put_s16(uint8_t *b,int32_t x) {b[0]=(uint8_t)x;b[1]=(uint8_t)((uint32_t)x>>8);}
int position_fields(const Target *t,const uint8_t steps[3],uint8_t fields[9]) {
    if (!t || !steps || !fields || t->clipped) return 0;
    for (int i=0;i<3;i++) if (!steps[i] || steps[i]>(i==2?121:127) ||
        t->q16[i]>19200*65536 || t->q16[i]<-19200*65536) return 0;
    for (int i=0;i<2;i++) {
        put_s16(fields+2*i,-nearest(t->q16[i],65536)); fields[4+i]=(uint8_t)(steps[i]*2);
    }
    put_s16(fields+6,nearest(-(int64_t)t->q16[2]*1024,15625*65536));
    fields[8]=(uint8_t)((steps[2]*32768u+15624u)/15625u);
    return 1;
}
/* Reference decoding for the selected branch. Roll bound is an input because
 * it depends on receiver state, measured stroke and calibration at 0x20635. */
int position_decode(const uint8_t fields[9],int limit,int32_t xyz[3],uint8_t steps[3]) {
    if (!fields || !xyz || !steps || limit<0 || limit>32767) return 0;
    for (int i=0;i<2;i++) {
        int v=-read_s16(fields+2*i);xyz[i]=v>19200?19200:v< -19200?-19200:v;
        steps[i]=fields[i+4]>>1;
    }
    int r=-15625*read_s16(fields+6);r=(r-(r<0?1023:0))/1024;
    xyz[2]=r>limit?limit:r< -limit?-limit:r;
    steps[2]=(uint8_t)((fields[8]*15625u)>>15);
    for (int i=0;i<3;i++) if(!steps[i]) steps[i]=1;
    return 1;
}
int32_t position_advance(int32_t x,int32_t target,uint8_t step) {
    int64_t delta=(int64_t)target-x;
    return delta>step?x+step:delta<-(int)step?x-step:target;
}
