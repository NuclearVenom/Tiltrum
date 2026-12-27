// Uno R3 recorded-data bench. No motors. Send one request and await reply.
// Poll the UART directly to leave more flash for commissioning.
#include <Arduino.h>
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error This serial bench sketch requires a 16 MHz ATmega328P.
#endif
#pragma GCC optimize ("Os","no-inline","no-ipa-cp")
#include <Tiltrum.h>
tw::CapacityCheck session;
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
void loop(){
    if(!(UCSR0A&_BV(RXC0)))return;
    int op=readByte();
    if(op=='L'){
        tw::Length p{};
        if(receiveBlock(&p,4))session.begin(p);
    }else if(op=='+')session.arm(tw::CapacityCheck::Front);
    else if(op=='-')session.arm(tw::CapacityCheck::Back);
    else if(op=='T' && session.running()){
        float s[6]={};
        bool ok=receiveBlock(s,sizeof s);
        auto u=session.tick(s[0],s[1],s[2],s[3],s[4],s[5],ok);
        sendFloat(u.left);sendFloat(u.right);
    }else if(op=='P' && session.stage()==tw::CapacityCheck::Done){
        tw::Length value;tw::LoadLimits caps;
        if(session.publish(value,caps)){
            sendFloat(value.metres);sendByte(caps.centered);sendByte(caps.shifting);
        }else session.abort();
    }else if(op=='G' && session.stage()==tw::CapacityCheck::Done){
        uint16_t empty=0;tw::Length value;tw::LoadLimits caps;
        if(receiveBlock(&empty,2) && session.publish(value,caps)){
            uint16_t a=caps.grams(tw::Cargo::Centered,empty);
            uint16_t b=caps.grams(tw::Cargo::Shifting,empty);
            sendByte(a);sendByte(a>>8);sendByte(b);sendByte(b>>8);
        }else session.abort();
    }else session.abort();
    sendByte(uint8_t(session.stage()));
}
