#include <random>
#include <stdio.h>
#include "flight.h"
int main(){std::mt19937 r(5);std::normal_distribution<float> g(0,.034f);std::uniform_real_distribution<float> u(0,1);int bad=0;
 ClimbFilter f;f.start(3000);double h=3000,sq=0;long n=0;for(long i=0;i<50*3600*10;i++){float dt=.02f+(u(r)<.02f?.02f*(int)(u(r)*20):0)+.002f*(u(r)-.5f);h+=dt*(i/90000%2?.5:-.5);f.add(h+g(r),dt);if(i%90000>2000){double e=f.climb-(i/90000%2?.5:-.5);sq+=e*e;n++;if(!(fabs(e)<.15))bad++;}}
 printf("10 h with missed readings: error %.3f m/s rms, %d bad\n",sqrt(sq/n),bad);
 f.start(1000);h=1000;for(int i=1;i<=100;i++){h+=.06;f.add(h+g(r),.02f);if(i%25==0)printf("restart in a 3 m/s climb, %.1f s: %.2f\n",i*.02,f.climb);}return bad;}
