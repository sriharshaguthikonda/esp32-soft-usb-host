/* Pure Xbox 360 wired 20-byte report -> 16-byte BLE HID payload.
 * Shared by ESP-IDF firmware and native host regression tests. GPL-3.0. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

static unsigned le16(const uint8_t *p) {return p[0]|((unsigned)p[1]<<8);}
static void put16(uint8_t *p,unsigned v) {p[0]=v&255;p[1]=v>>8;}
static uint16_t axis(uint16_t raw,bool invert)
{
    int32_t v=(int16_t)raw;
    return (uint16_t)(invert ? 32767-v : v+32768);
}
static void neutral(uint8_t out[16])
{
    memset(out,0,16);
    for(int i=0;i<8;i+=2) put16(out+i,32768);
    put16(out+2,32767); put16(out+6,32767); // match inverted 0-input axes
}
static bool translate(const uint8_t *d,int n,uint8_t out[16])
{
    if(n!=20 || d[0]!=0 || d[1]!=20) return false;
    neutral(out);
    put16(out,axis(le16(d+6),false)); put16(out+2,axis(le16(d+8),true));
    put16(out+4,axis(le16(d+10),false)); put16(out+6,axis(le16(d+12),true));
    put16(out+8,((unsigned)d[4]*1023+127)/255);
    put16(out+10,((unsigned)d[5]*1023+127)/255);
    unsigned b=le16(d+2), ob=0;
    static const uint16_t in[]={0x1000,0x2000,0x4000,0x8000,0x0100,0x0200,0x0020,0x0010,0x0400,0x0040,0x0080};
    static const uint16_t dst[]={1,2,8,16,64,128,0x400,0x800,0x1000,0x2000,0x4000};
    for(unsigned i=0;i<sizeof(in)/sizeof(in[0]);++i) if(b&in[i]) ob|=dst[i];
    static const uint8_t hats[16]={0,1,5,0,7,8,6,0,3,2,4,0,0,0,0,0};
    out[12]=hats[b&15]; put16(out+13,ob);
    return true;
}
