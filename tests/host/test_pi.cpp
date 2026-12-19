#include "S886_Observed_3Mode_Limiter.ino"
#include <cmath>
#include <cstdio>
#include <algorithm>
void feed(Port &p,uint8_t* f,int n){
 f[n-1]=checksum(f,n-1);
 for(int i=0;i<n;i++){p.rx.push_back(f[i]);loop();}
}
void speed(uint16_t t){
 uint8_t c[14]={2,14,1,0,128,0,0,0,uint8_t(t>>8),uint8_t(t),0,0,255,0};
 size_t start=Serial.tx.size();feed(controller,c,14);
 assert(Serial.tx.size()==start+14);
 for(int i=0;i<14;i++)assert(Serial.tx[start+i]==c[i]);
}
uint16_t drive(int mode,uint16_t gas){
 uint8_t d[20]={1,20,1,2,uint8_t(mode*5),192,30,0,100,1,5,0,100,8,1,34,uint8_t(gas>>8),uint8_t(gas),72,0};
 size_t start=controller.tx.size();feed(Serial,d,20);
 auto p=controller.tx.data()+start;
 assert(controller.tx.size()==start+20&&p[19]==checksum(p,19));
 for(int i=0;i<19;i++){if(i!=16&&i!=17)assert(p[i]==d[i]);}
 assert(be16(p+16)<=gas);
 return be16(p+16);
}
uint16_t ticks(double v){
 return uint16_t(std::min(31456.0,std::max(1.0, std::round(2872.7/std::max(v,0.0914)))));
}
void plant(int mode,double gain,double tau,double load){
 disarm();lastMode=255;displaySeen=false;
 clockMs+=100;speed(31456);drive(mode,0);assert(armed);
 double v=0,lo=1e6,hi=0;uint16_t out=0;unsigned cuts=0;
 for(unsigned i=0;i<800;i++){
   clockMs+=100;speed(ticks(v));uint16_t before=out;out=drive(mode,MAX_GAS[mode]);
   assert(out<=MAX_GAS[mode]&&out<=before+RISE_RATE[mode]*0.1+1.01);
   if(rawSpeed>=LIMIT[mode])assert(out==0);
   if(v>LIMIT[mode]&&out==0)cuts++;
   // Illustrative first-order plant, NOT an identified scooter model.
   v=std::max(0.0, v+0.1*(gain*out - v - load)/tau);
   if(i>=700){lo=std::min(lo,v);hi=std::max(hi,v);}
 }
 printf("Synthetic mode %d (gain %.3f, tau %.1f, load %.1f): last 10s speed %.2f..%.2f km/h, overspeed cut samples %u\n",mode,gain,tau,load,lo,hi,cuts);
 assert(std::abs(v-SETPOINT[mode])<1.0);
}
int main(){
 setup();clockMs=1;
 assert(drive(1,300)==0);
 for(int mode=1;mode<=3;mode++){
    clockMs+=100;speed(6000);assert(drive(mode,MAX_GAS[mode])==0);
    clockMs+=100;speed(6000);drive(mode,0);assert(armed);
    clockMs+=100;speed(6000);auto v=drive(mode,MAX_GAS[mode]);assert(v>0&&v<=RISE_RATE[mode]*0.1+1);
    auto repeat=drive(mode,MAX_GAS[mode]);assert(repeat<=v);
    clockMs+=100;speed(ticks(LIMIT[mode]+1));assert(drive(mode,MAX_GAS[mode])==0&&armed);
    clockMs+=100;speed(6000);assert(drive(mode,MAX_GAS[mode])>0&&armed);
    assert(drive(mode,0)==0&&integral==0);
    clockMs+=400;loop();assert(!armed&&ledValue==HIGH);
    speed(6000);assert(drive(mode,MAX_GAS[mode])==0);
 }
 for(int mode=1;mode<=3;mode++){plant(mode,0.045,1.5,0);plant(mode,0.045,3.0,2.0);}
 clockMs+=100;speed(6000);drive(3,0);
 clockMs+=100;speed(6000);drive(3,1000);assert(armed);
 controller.overflowFlag=true;loop();assert(!armed);
 speed(0);assert(drive(3,0)==0&&!armed);
 puts("PASS: packet preservation, PI ramp bounds, no rise without fresh response, user release, overspeed cut, stale feedback, neutral rearm, synthetic plant convergence.");
}
