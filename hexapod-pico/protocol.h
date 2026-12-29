#pragma once
#include <stdint.h>
#include <string.h>

// A motion packet is exactly nine ASCII bytes, e.g. MF0753850.
// All fields are checked on both boards. Poses are single bytes.
struct Packet {
  char action = 'X';
  int speed = 0, height = 38, stride = 50;
  bool walking() const { return speed != 0; }
};
inline bool decodePacket(const char *s, size_t n, Packet &out) {
  if (!s || !n || memchr(s,0,n)) return false;
  if (n == 1 && strchr("SZCXT",s[0])) {
    out = Packet{};
    out.action = s[0];
    return true;
  }
  if (n != 9 || s[0]!='M' || !strchr("FBRLGHJK",s[1])) return false;
  for (size_t i=2;i<n;i++) if (s[i]<'0'||s[i]>'9') return false;
  int speed=(s[2]-'0')*100+(s[3]-'0')*10+s[4]-'0';
  int height=(s[5]-'0')*10+s[6]-'0', stride=(s[7]-'0')*10+s[8]-'0';
  if(speed<20||speed>100||height<35||height>43||stride<20||stride>50) return false;
  out = Packet{s[1],speed,height,stride};
  return true;
}
