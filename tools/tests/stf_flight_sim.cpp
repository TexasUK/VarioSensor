#include <random>
#include <vector>
#include <stdio.h>
#include "flight.h"
static std::mt19937 rng(3);static float gs(float s){return std::normal_distribution<float>(0,s)(rng);}
static float pa(float h){return 101325*powf(1-h/44330.77f,1/0.190263f);}
int main(){Polar p;p.fit(78.05f,-.79f,124.03f,-1.97f,170,-4.54f,170);
 for(double h0:{800.,3048.})for(double air:{0.,-1.5})for(double werr:{0.,2.}){ // werr: true wind drifts from the one found
  double lo=0,hi=0,mean=0,sd=0,turnLo=0,turnHi=0;long n=0;int R=20;double thin=0;
  for(int r=0;r<R;r++){FlightComputer c;c.setPolar(p);c.setMacCready(1.5f);double h=h0+300,hdg=0,V=23,wx=7.8,wy=4.5,a=0;std::vector<std::pair<double,double>>q;int k=0;long t=0;double l=1e9,g=0,tl=1e9,tg=0;
   auto run=[&](double secs,auto Vf,double turn,int m){for(int i=0;i<secs*50;i++){double V0=V;V=Vf(i*.02);double kk=1/sqrt(pa(h)/101325*288.15/(288.15-.0065*h));thin=kk;h+=(a-kk*p.sink(V*3.6/kk)-V*(V-V0)/.02/9.81)*.02;hdg+=turn*.02;t++;c.onPressure(pa(h)+gs(.4),.02);
    q.push_back({V*sin(hdg*.0174533)+wx,V*cos(hdg*.0174533)+wy});if(++k%10==0){auto z=q[q.size()>10?q.size()-10:0];double x=z.first+gs(.15),y=z.second+gs(.15);GpsFix f;f.speed=hypot(x,y)*3.6;f.track=fmod(atan2(x,y)/.0174533+360,360);f.clock=t/50;c.onGps(f,.2f);}
    double s=c.data().speedToFly;if(m==1&&i>1500){mean+=s;sd+=s*s;n++;}if(m==2){l=fmin(l,s);g=fmax(g,s);}if(m==3){tl=fmin(tl,s);tg=fmax(tg,s);}}};
   auto k1=[](double){return 23.;};auto fast=[](double){return 33.33;};
   run(40,k1,0,0);run(70,k1,16,0);run(20,[](double T){return fmin(33.33,23+T);},0,0);a=air;wx+=werr;run(60,fast,0,1);
   run(20,[](double T){return 33.33-(T<5?T/5:1)*9.72;},0,2);run(10,[](double T){return fmin(33.33,23.61+T);},0,0);run(40,fast,0,0);run(6,fast,15,3);run(15,fast,0,3);
   lo+=l/R;hi+=g/R;turnLo+=tl/R;turnHi+=tg/R;}
  mean/=n;sd=sqrt(sd/n-mean*mean);double b=1e9,bv=0;for(double v=p.vMin;v<170;v+=.05){double x=(1.5-air+thin*p.sink(v))/v;if(x<b){b=x;bv=v;}}
  printf("%5.0f ft air %4.1f wind error %.0f m/s: ideal %.0f kt, cruise %.0f +-%.1f, slowing down %.0f to %.0f, 90 deg turn %.0f to %.0f\n",h0/.3048,air,werr,bv*.54,mean*.54,sd*.54,lo*.54,hi*.54,turnLo*.54,turnHi*.54);}}
