#include "../hexapod-pico/motion.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

Packet parse(const char *s) {
  Packet p;
  assert(decodePacket(s,strlen(s),p));
  return p;
}
int main(){
  Packet p;
  for(auto bad:{"","F","MF1013850","MX0503850","MF0193850","MF0203450",
                "MF0204450","MF0203851","MF0203819","MF0003850","MF02a3850","S\n","MF0553850X"})
    assert(!decodePacket(bad,strlen(bad),p));
  assert(!decodePacket("MF0\0" "53850",9,p));
  auto fast=parse("MF1003850"), slow=parse("MR0203520");
  const auto stop=parse("T"),stand=parse("S"),disconnect=parse("X");
  for(uint32_t start:{0u,UINT32_MAX-150u}){
    Control c;
    c.receive(fast,start);assert(!c.goal.walking());
    c.receive(stand,start);c.receive(fast,start);
    for(int i=1;i<=30;i++){c.receive(fast,start+i*100);assert(c.goal.walking());}
    c.expire(start+3349);assert(c.goal.walking());
    c.expire(start+3350);assert(!c.armed && c.goal.action=='S');
    c.receive(fast,start+3400);assert(!c.goal.walking());
    c.receive(stand,start+3500);c.receive(slow,start+3550);
    c.receive(stop,start+3551);assert(c.goal.action=='S'&&c.armed);
    c.receive(fast,start+3600);c.receive(disconnect,start+3601);
    assert(!c.armed&&!c.goal.walking());
    c.receive(stand,start+3700);c.receive(fast,start+3800);
    c.receive(fast,start+4150);assert(!c.armed);
    Rail r;
    r.sample(5.9f,start);r.sample(6.8f,start+299);assert(!r.locked);
    r.sample(5.8f,start+400);r.sample(5.9f,start+699);assert(!r.locked);
    r.sample(5.8f,start+700);assert(r.locked);
    r.sample(6.8f,start+800);assert(r.locked);
  }
  Motion boot;
  for(int i=0;i<60;i++){
    assert(boot.starting()); boot.startFrame();
    if(i<30)assert(boot.joint[1].tibia==0);
  }
  assert(!boot.starting());
  for(auto j:boot.joint)assert(j.femur==20&&j.tibia==65);
  for(auto pose:{"Z","C","S"}){
    for(int i=0;i<30;i++)boot.frame(parse(pose));
    assert(fabs(boot.joint[0].tibia-(*pose=='Z'?0:*pose=='C'?70:65))<.01);
  }
  Motion a,b;
  for(int i=0;i<15;i++){a.frame(fast);b.frame(slow);}
  assert(fabs(a.phase-.25)<.0001&&fabs(b.phase-.05)<.0001);
  assert(b.height==35 && b.stride==35);
  for(int i=0;i<15;i++)b.frame(slow);
  assert(b.stride==20);
  int count=0, clipped=0, longest=0;
  for(char cmd:"FBLRGHJK"){
    if(!cmd)break;
    Move m; assert(cmd_to_move(cmd,m));
    for(int h=35;h<=43;h++)for(int s=20;s<=50;s++){
      Motion robot;
      for(int frame=0;frame<120;frame++){
        auto prev=robot;
        robot.frame(Packet{cmd,100,h,s});
        for(int leg=0;leg<6;leg++){
          float u,v;leg_signs(leg,m.translate,m.rotate,u,v);
          auto f=cycle_foot(leg_phase(leg,frame/120.f),u,v,s,-h);
          float d=hypotf(hypotf(f.x,f.y)-L_COXA,f.z);
          assert(d>=30 && d<=120);
          auto j=inverse_kinematics(f.x,f.y,f.z);
          assert(std::isfinite(j.coxa+j.femur+j.tibia));
          if(fabs(j.coxa)>35||fabs(j.femur)>65||fabs(j.tibia)>80)clipped++;
          auto x=robot.joint[leg],y=prev.joint[leg];
          assert(fabs(x.coxa-y.coxa)<=3.001 && fabs(x.femur-y.femur)<=3.001 && fabs(x.tibia-y.tibia)<=3.001);
          count++;
        }
        Motion copy=robot;
        int n=0;
        do{
          copy.frame(stand);assert(!copy.walking);n++;
          bool done=true;
          for(auto x:copy.joint) if(fabs(x.coxa)>.01||fabs(x.femur-20)>.01||fabs(x.tibia-65)>.01)done=false;
          if(done)break;
          assert(n<35);
        }while(true);
        if(n>longest)longest=n;
      }
    }
  }
  printf("%d targets, %d clipped, longest simulated walk-to-stand %d frames\n",count,clipped,longest);
  fflush(stdout);assert(!clipped);
}
