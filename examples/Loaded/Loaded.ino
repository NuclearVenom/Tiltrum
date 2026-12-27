// Uno R3 recorded-data bench. No motors. Send one request and await reply.
// Poll the UART directly to leave more flash for commissioning.
#include <Arduino.h>
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error This serial bench sketch requires a 16 MHz ATmega328P.
#endif
#pragma GCC optimize ("Os","no-inline","no-ipa-cp")
#include <Tiltrum.h>
tw::LoadedCheck session;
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
// Send only recorded test data. The fixture status byte is simulated here.
// Never connect this blocking serial example to a motor driver.
void loop(){
    if(!(UCSR0A&_BV(RXC0)))return;
    int op=readByte();
    if(op=='L'){
        tw::Length p{};
        tw::LoadLimits caps{};
        uint16_t empty,load,radius;
        uint8_t cargo,checked;
        if(receiveBlock(&p,4)&&receiveBlock(&caps,2)&&receiveBlock(&cargo,1)&&
            receiveBlock(&empty,2)&&receiveBlock(&load,2)&&receiveBlock(&radius,2)&&receiveBlock(&checked,1))
            session.begin(p,caps,tw::Cargo(cargo),empty,load,radius,checked==1);
    }else if(op=='A'){
        int stage=readByte();
        int verified=readByte();
        session.arm(tw::LoadedCheck::Stage(stage),verified==1);
    }else if(op=='T'&&session.running()){
        float s[6]={};
        bool ok=receiveBlock(s,sizeof s);
        auto u=session.tick(s[0],s[1],s[2],s[3],s[4],s[5],ok);
        sendFloat(u.left);sendFloat(u.right);
    }else if(op=='P'){
        int disarmed=readByte();
        int verified=readByte();
        tw::Center c;
        bool pass=session.finish(c,disarmed==1,verified==1);
        sendByte(pass);sendFloat(c.forward);sendFloat(c.up);sendFloat(c.body);
    }else session.abort();
    sendByte(uint8_t(session.failure()));
    sendByte(uint8_t(session.stage()));
}
