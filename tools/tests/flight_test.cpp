#include <random>
#include <string>
#include "flight.h"
#include "files.h"
int bad=0;
#define CHECK(x) do{if(!(x)){printf("FAIL %d %s\n",__LINE__,#x);bad++;}}while(0)
static std::mt19937 rng(1); static float gs(float s){return std::normal_distribution<float>(0,s)(rng);}
static float pa(float h){return 101325*powf(1-h/44330.77f,1/0.190263f);}
struct Sim{ // true glider: heading, true airspeed, climb, in a wind; sensors with noise
 FlightComputer c;double h=200,t=0;float hdg=0,wx=0,wy=0;int k=0;float maxErr=0;double sq=0;int n=0;bool gps=true;
 void run(float secs,float tas,float climb,float turn,bool measure=false){for(int i=0;i<secs*50;i++){t+=.02;h+=climb*.02;hdg+=turn*.02f;c.onPressure(pa(h)+gs(.4f),.02f);
  if(measure){float e=c.data().vario-climb;sq+=e*e;n++;maxErr=fmaxf(maxErr,fabsf(e));}
  if(gps&&++k%10==0){float x=tas*sinf(hdg*.0174533f)+wx+gs(.15f),y=tas*cosf(hdg*.0174533f)+wy+gs(.15f);GpsFix f;f.speed=hypotf(x,y)*3.6f;f.track=f.speed>5?fmodf(atan2f(x,y)/.0174533f+360,360):NAN;f.clock=(int)t;c.onGps(f,.2f);}}}
};
int main(){
 Polar p;CHECK(plrLine("380,  0,  78.05,  -0.79, 124.03,  -1.97, 170.00,  -4.54,  17.50",p));CHECK(fabsf(p.sink(78.05f)-.79f)<.01f);
 CHECK(!plrLine("*ASK13 WinPilot POLAR file : MassDryGross[kg], x",p));CHECK(!plrLine("",p));CHECK(!plrLine("380,0,78,-0.8,124",p));CHECK(!plrLine("380,0,78,0.8,124,1.9,170,4.5,17",p));CHECK(plrLine("\xEF\xBB\xBF" "380,0,78.05,-0.79,124.03,-1.97,170,-4.54",p));
 char b[36];igcFix(b,{45296,51.999999,-0.5012345,1234.4f,1300,true});printf("%s\n",b);CHECK(std::string(b)=="B1234565200000N00030074WA0123401300");
 igcFix(b,{5,-33.5,151.25,-12,NAN,false});printf("%s\n",b);CHECK(std::string(b)=="B0000053330000S15115000EV-001200000");
 Sim s;s.c.setPolar(p);s.c.setMacCready(1.03f);
 // parked, 2 min
 s.run(120,0,0,0);s.run(60,0,0,0,true);printf("parked: vario noise %.3f m/s rms, worst %.2f\n",sqrt(s.sq/s.n),s.maxErr);CHECK(sqrt(s.sq/s.n)<.08);CHECK(!s.c.isFlying());
 // QNH while parked: no kick, and altitude follows
 float a0=s.c.data().altitude;s.c.setQnh(1001);s.maxErr=0;s.run(3,0,0,0,true);printf("QNH 1013 to 1001: altitude %+.0f m, vario moved at most %.2f m/s\n",s.c.data().altitude-a0,s.maxErr);CHECK(s.maxErr<.3f&&fabsf(s.c.data().altitude-a0+100)<8);s.c.setQnh(1013);CHECK(fabsf(s.c.data().altitude-200)<3);
 // take-off into a wind from 240 deg at 9 m/s
 s.wx=9*sinf(60*.0174533f);s.wy=9*cosf(60*.0174533f);s.hdg=240;s.run(5,26,2,0);CHECK(s.c.isFlying());s.run(25,26,2,0);CHECK(!s.c.data().circling);CHECK(isnan(s.c.data().tas)&&isnan(s.c.data().windFrom));CHECK(s.c.data().flightTime>20);
 float stf=s.c.data().speedToFly;printf("speed to fly before any wind: %.0f km/h\n",stf);CHECK(stf>90&&stf<100);
 // climb response
 s.run(20,24,0,0);float t63=0;for(int i=0;i<200;i++){s.run(.02f,24,3,0);if(!t63&&s.c.data().vario>1.9f)t63=(i+1)*.02f;}printf("vario reaches 63%% of a 3 m/s step in %.2f s\n",t63);CHECK(t63>.4f&&t63<1.6f);
 // a gentle 90 degree turn is not circling, thermalling is
 s.run(6,26,-1,15);bool c1=s.c.data().circling;s.run(10,26,-1,0);CHECK(!c1&&!s.c.data().circling);
 float tc=0;for(int i=0;i<400&&!s.c.data().circling;i++){s.run(.1f,23,2,16);tc+=.1f;}printf("circling noticed after %.1f s\n",tc);CHECK(tc<14);
 s.run(60,23,2,16);auto d=s.c.data();printf("wind %.0f deg %.1f km/h (true 240, 32.4), TAS %.1f (82.8)\n",d.windFrom,d.windSpeed,d.tas);CHECK(fabsf(d.windFrom-240)<5&&fabsf(d.windSpeed-32.4f)<3&&fabsf(d.tas-82.8f)<5);CHECK(fabsf(d.average-2)<.15f);
 float to=0;for(int i=0;i<400&&s.c.data().circling;i++){s.run(.1f,30,-1.3f,0);to+=.1f;}printf("leaving noticed after %.1f s\n",to);CHECK(to<16);
 s.run(40,32,-1.6f,0);d=s.c.data();float up=-1.6f+p.sink(d.ias);printf("cruise TAS %.0f (115), IAS %.0f, STF %.0f, by hand %.0f\n",d.tas,d.ias,d.speedToFly,p.speedToFly(1.03f,up));CHECK(fabsf(d.tas-115.2f)<4&&d.ias<d.tas&&fabsf(d.speedToFly-p.speedToFly(1.03f,up))<4);
 // left hand circles too, in a different wind: settles on the new one
 s.wx=-5;s.wy=0;s.run(150,23,1,-18);d=s.c.data();printf("new wind %.0f deg %.1f km/h (true 90, 18)\n",d.windFrom,d.windSpeed);CHECK(d.circling&&fabsf(d.windFrom-90)<10&&fabsf(d.windSpeed-18)<4);
 // GPS lost, vario carries on
 s.gps=false;s.c.onGpsLost();s.run(10,23,2,0);d=s.c.data();CHECK(!d.gpsFix&&isnan(d.track)&&isnan(d.tas)&&fabsf(d.vario-2)<.3f&&s.c.isFlying()&&d.clock==-1);s.gps=true;
 // wave: hardly any ground speed for 10 minutes, climbing; still flying
 s.wx=0;s.wy=-26;s.hdg=0;s.run(600,26,1,0);CHECK(s.c.isFlying());
 // landed
 s.wx=s.wy=0;s.run(50,0,0,0);CHECK(s.c.isFlying());s.run(30,0,0,0);CHECK(!s.c.isFlying()&&s.c.data().flightTime==-1);
 // power up in flight
 Sim r;r.h=1500;r.c.setPolar(p);r.run(1,30,-1,0);CHECK(fabsf(r.c.data().altitude-1500)<3);r.run(4,30,-1,0);CHECK(r.c.isFlying()&&fabsf(r.c.data().vario+1)<.3f);
 // bad readings
 float v=r.c.data().vario;r.c.onPressure(0,.02f);r.c.onPressure(NAN,.02f);CHECK(r.c.data().vario==v);
 printf("flight: %d failures\n",bad);return bad;}
