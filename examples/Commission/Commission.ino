// Uno R3 recorded-data bench. No motors. Send one request and await reply.
// Poll the UART directly to leave more flash for commissioning.
#include <Arduino.h>
#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error This serial bench sketch requires a 16 MHz ATmega328P.
#endif
#pragma GCC optimize ("Os","no-inline","no-ipa-cp")
#include <Tiltrum.h>
tw::SingleCommission session;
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
void loop() {
    if (!(UCSR0A&_BV(RXC0)))return;
    int op=readByte();
    if (op=='F') session.arm(tw::SingleCommission::Fit);
    else if (op=='+') session.arm(tw::SingleCommission::Front);
    else if (op=='-') session.arm(tw::SingleCommission::Back);
    else if (op=='R') sendByte(session.recoveryUsed());
    else if (op=='T' && session.running()) {
        float s[6]={};
        bool ok=true;
        for(uint8_t i=0;i<sizeof s;++i){
            int b=readByte();
            if(b<0){ok=false;break;}
            reinterpret_cast<uint8_t*>(s)[i]=uint8_t(b);
        }
        auto m=session.tick(s[0],s[1],s[2],s[3],s[4],s[5],ok);
        sendFloat(m.left);sendFloat(m.right);
    } else if (op=='P' && session.stage()==tw::SingleCommission::Done) {
        tw::Length learned={};
        if (session.publish(learned)) sendFloat(learned.metres);
        else session.abort();
    } else session.abort();
    sendByte(uint8_t(session.stage()));
}
