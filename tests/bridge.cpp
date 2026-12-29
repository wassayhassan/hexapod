// Compile the actual BLE callbacks in a fake transport. No hardware access.
#include <string>
#include <cassert>
#include <iostream>
#include <atomic>
using String=std::string;
struct Port{
  String buf;
  void print(String s){buf+=s;}
  void println(String){}
} Serial2,Serial;
struct BLECharacteristic {
  String packet;
  String getValue(){return packet;}
  void setValue(uint8_t*,size_t){}
  void notify(){}
};
struct BLEServer {BLEServer* getAdvertising(){return this;} void start(){}};
struct BLECharacteristicCallbacks{virtual void onWrite(BLECharacteristic*)=0;};
struct BLEServerCallbacks{virtual void onConnect(BLEServer*)=0;virtual void onDisconnect(BLEServer*)=0;};
#include "callbacks.inc"

int main(){
  RxCallbacks r; BLECharacteristicCallbacks &rx=r;
  ServerCallbacks s; BLEServerCallbacks &con=s;
  BLEServer server;
  BLECharacteristic ch;
  Control c;
  uint32_t now=0;
  auto replay=[&](const String &expected){
    assert(Serial2.buf==expected+"\n");
    Packet p;
    assert(decodePacket(Serial2.buf.c_str(),Serial2.buf.size()-1,p));
    c.receive(p,now);
    Serial2.buf.clear();
  };
  auto write=[&](String text,String expected){
    ch.packet=text;rx.onWrite(&ch);replay(expected);
  };
  con.onConnect(&server);
  write("S","S");
  write("MF1003850","MF1003850");
  assert(c.goal.walking());
  now=100;write("MR0604320","MR0604320");assert(c.goal.speed==60);
  now=110;con.onDisconnect(&server);replay("X");assert(!c.armed&&!c.goal.walking());
  write("S","X");assert(!c.armed);
  con.onConnect(&server);write("S","S");write("F","X");assert(!c.armed);
  write("S","S");write("MF1003850\nS","X");assert(!c.armed);
  std::cout<<"ESP32 callback and control integration checks passed\n";
}
