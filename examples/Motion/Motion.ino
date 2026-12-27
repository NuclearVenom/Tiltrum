// Uno R3 recorded-data bench. No motors. Send one request and await reply.
// Poll the UART directly to leave more flash for commissioning.
#include <Arduino.h>
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error This serial bench sketch requires a 16 MHz ATmega328P.
#endif
#pragma GCC optimize ("Os","no-inline","no-ipa-cp")
#include <Tiltrum.h>
tw::MotionDrive session;
void setup() {
    UCSR0B=0;
    UCSR0A=0;
    UBRR0=3; // 16 MHz / (16 * (3+1)) = 250000 baud
    UCSR0C=_BV(UCSZ01)|_BV(UCSZ00);
    UCSR0B=_BV(RXEN0)|_BV(TXEN0);
}
static void sendByte(uint8_t b){
    while(!(UCSR0A&_BV(UDRE0))){}
    UDR0=b;
}
static void sendFloat(const float &x){
    const uint8_t* bytes=reinterpret_cast<const uint8_t*>(&x);
    for(uint8_t i=0;i<4;i++)sendByte(bytes[i]);
}
static int readByte(){
    uint32_t start=millis();
    while(!(UCSR0A&_BV(RXC0)))if(millis()-start>=1000UL)return -1;
    uint8_t error=UCSR0A&(_BV(FE0)|_BV(DOR0)|_BV(UPE0));
    int value=UDR0;
    return error?-1:value;
}
static bool receiveBlock(void* dst,uint8_t n){
    uint8_t *p=(uint8_t*)dst;
    for(uint8_t i=0;i<n;i++){
        int b=readByte();
        if(b<0){session.abort();return false;}
        p[i]=uint8_t(b);
    }
    return true;
}
// Replay recorded frames only. This blocking serial protocol has no live
// sensor timing enforcement. Do NOT connect a motor driver to this example.
void loop(){
    if(!(UCSR0A&_BV(RXC0)))return;
    int op=readByte();
    if(op=='L'&&session.status()==tw::MotionDrive::Off){
        tw::Length profile{};
        if(receiveBlock(&profile,4))session.begin(profile);
    }else if(op=='D' || op=='B' || op=='T'){
        float frame[8]={};
        bool fresh=receiveBlock(frame,op=='D'?32:24);
        if(fresh&&op=='D')session.request(frame[6],frame[7]);
        if(fresh&&op=='B')session.brake();
        auto pair=session.tick(frame[0],frame[1],frame[2],frame[3],frame[4],frame[5],fresh);
        sendFloat(pair.left);sendFloat(pair.right);
    }else if(op=='X')session.disarm();
    else session.abort();
    sendByte(uint8_t(session.status()));
}
