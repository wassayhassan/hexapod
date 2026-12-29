// Servo2040 v2. Core 1 parses UART. Core 0 owns servos, ADC and telemetry.
#include "motion.h"
#include "pico/mutex.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cctype>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/uart.h"

#include "servo2040.hpp"
#include "analog.hpp"
#include "analogmux.hpp"

using namespace servo;
using namespace pimoroni;

// ─────────────────────────────────────────────
// UART link to the ESP32 — UART1 on GP20 (TX) / GP21 (RX)
// ─────────────────────────────────────────────
#define LINK_UART   uart1
#define LINK_TX_PIN 20
#define LINK_RX_PIN 21
#define LINK_BAUD   115200

// ─────────────────────────────────────────────
// HARDWARE
// ─────────────────────────────────────────────
// ServoCluster: PIO0, state-machine 0, start pin SERVO_1, 18 servos.
ServoCluster cluster(pio0, 0, servo2040::SERVO_1, servo2040::NUM_SERVOS);

// Power sensing through the shared ADC + analog mux.
Analog cur_adc(servo2040::SHARED_ADC, servo2040::CURRENT_GAIN,
               servo2040::SHUNT_RESISTOR, servo2040::CURRENT_OFFSET);
Analog vol_adc(servo2040::SHARED_ADC, servo2040::VOLTAGE_GAIN);
AnalogMux mux(servo2040::ADC_ADDR_0, servo2040::ADC_ADDR_1, servo2040::ADC_ADDR_2,
              PIN_UNUSED, servo2040::SHARED_ADC);

// ─────────────────────────────────────────────
mutex_t guard;
Control control;
static uint32_t nowMs(){return uint32_t(time_us_64()/1000);}

void core1_main(){
  char line[9];
  size_t n=0;
  while(true){
    char c=uart_getc(LINK_UART);
    if(c!='\n'){
      if(n<sizeof line) line[n++]=c;
      else n=sizeof line+1; // discard overlong frames through next newline
      continue;
    }
    Packet p;
    if(n>sizeof line || !decodePacket(line,n,p)) p=Packet{};
    n=0;
    mutex_enter_blocking(&guard);
    control.receive(p,nowMs());
    mutex_exit(&guard);
  }
}

int main(){
  mutex_init(&guard);
  uart_init(LINK_UART,LINK_BAUD);
  gpio_set_function(LINK_TX_PIN,GPIO_FUNC_UART);
  gpio_set_function(LINK_RX_PIN,GPIO_FUNC_UART);
  if(!cluster.init()) return 1;
  cluster.disable_all();
  multicore_launch_core1(core1_main);
  Motion motion;
  Rail rail;
  bool active=false;
  uint32_t lastReport=nowMs()-250;
  while(true){
    auto next=make_timeout_time_ms(FRAME_MS);
    mux.select(servo2040::VOLTAGE_SENSE_ADDR);
    sleep_us(10);
    float volts=vol_adc.read_voltage();
    rail.sample(volts,nowMs());
    mutex_enter_blocking(&guard);
    control.expire(nowMs());
    if(rail.locked || (!active && rail.low)) control.stopLink();
    if(motion.starting() && control.armed) control.goal=Packet{'S'};
    Control live=control;
    mutex_exit(&guard);
    if(rail.locked){
      if(active) cluster.disable_all();
      active=false;
    } else if(active || live.armed){
      if(!active) { cluster.enable_all(false); active=true; }
      if(motion.starting()) { if(live.armed) motion.startFrame(); }
      else motion.frame(live.goal);
      for(int i=0;i<6;i++){
        const auto &a=motion.joint[i];
        cluster.value(LEG_CHANNELS[i][0],a.coxa,false);
        cluster.value(LEG_CHANNELS[i][1],a.femur,false);
        cluster.value(LEG_CHANNELS[i][2],a.tibia,false);
      }
      cluster.load();
    }
    if(uint32_t(nowMs()-lastReport)>=250){
      lastReport=nowMs();
      mux.select(servo2040::CURRENT_SENSE_ADDR);
      sleep_us(10);
      float amps=cur_adc.read_current();
      char line[64];
      snprintf(line,sizeof line,"V2:%s\nPWR:%.2f,%.2f,%.2f\n",
        rail.locked?"LOCK":!live.armed?"IDLE":motion.starting()?"RISING":live.goal.walking()?"MOVE":"READY",
        volts,amps,volts*amps);
      uart_puts(LINK_UART,line);
    }
    sleep_until(next);
  }
}
