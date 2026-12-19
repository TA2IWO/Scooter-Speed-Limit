#pragma once
#include <stdint.h>
#include <deque>
#include <vector>
#include <cassert>
#define OUTPUT 1
#define LOW 0
#define HIGH 1
struct Port {
 unsigned long baud=0; std::deque<int> rx; std::vector<uint8_t> tx;
 bool overflowFlag=false;
 void begin(unsigned long b){baud=b;}
 int available(){return rx.size();}
 int availableForWrite(){return 64;}
 bool overflow(){bool b=overflowFlag;overflowFlag=false;return b;}
 int read(){if(rx.empty())return -1;int b=rx.front();rx.pop_front();return b;}
 void write(uint8_t b){tx.push_back(b);}
 void write(const uint8_t *p,int n){for(int i=0;i<n;i++)tx.push_back(p[i]);}
};
using AltSoftSerial=Port;
Port Serial;
uint32_t clockMs=0;
uint32_t millis(){return clockMs;}
int ledValue=0;
void pinMode(int,int){}
void digitalWrite(int,int v){ledValue=v;}
