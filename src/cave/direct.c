#include "direct.h"
#define RAIL (19200LL*65536)
#define ONE (1LL<<30)
void direct_reset(Direct *s) {
    if (!s) return;
    for (unsigned i=0;i<3;i++) for (unsigned j=0;j<3;j++) s->z[i][j]=0;
    s->valid=0; s->sequence=0;
}
/* Compute 1-exp(-2*pi*f/4000000) in Q30, f <= 20000 mHz. */
static int64_t loss(uint32_t f) {
    int64_t x=((int64_t)f*1686629713+500000)/1000000;
    int64_t t=x, y=x;
    for (int j=2;j<=5;j++) {
        t=(t*x+ONE*j/2)/(ONE*j);
        y+=(j&1)?t:-t;
    }
    return y;
}
static int64_t bound(int64_t x) {return x>RAIL ? RAIL : x< -RAIL ? -RAIL : x;}
int direct_tick(Direct *s,uint32_t seq,const int32_t v[3],const uint32_t fc[3][3],Target *o) {
    if (!o || !s || !v || !fc || s->valid>1 || (s->valid && seq!=s->sequence+1u)) goto invalid;
    for (unsigned i=0;i<3;i++) for (unsigned j=0;j<3;j++)
        if (!fc[i][j] || fc[i][j]>20000u || s->z[i][j]>32*RAIL || s->z[i][j]<-32*RAIL) goto invalid;
    o->clipped=0;
    for (unsigned i=0;i<3;i++) {
        int64_t delta=v[i];
        for (unsigned j=0;j<3;j++) {
            int64_t last=s->z[i][j], x=last+delta;
            int64_t leak=(x*loss(fc[i][j])+(x>=0 ? ONE/2 : -ONE/2))/ONE;
            s->z[i][j]=x-leak;
            delta=s->z[i][j]-last;
        }
        if (s->z[i][0]!=bound(s->z[i][0]) || s->z[i][2]!=bound(s->z[i][2])) o->clipped|=1u<<i;
        s->z[i][0]=bound(s->z[i][0]);
        o->q16[i]=(int32_t)bound(s->z[i][2]);
    }
    s->valid=1; s->sequence=seq;
    return 1;
invalid:
    direct_reset(s);
    if (o) {for(unsigned i=0;i<3;i++)o->q16[i]=0; o->clipped=0;}
    return 0;
}
