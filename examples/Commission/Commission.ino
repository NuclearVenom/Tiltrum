// Recorded-data bench only. This example has no motor outputs.
// Send one operation at a time. See the library README for the binary format.
#include <Arduino.h>
#pragma GCC optimize ("Os","no-inline","no-ipa-cp")
#include <Tiltrum.h>
tw::SingleCommission session;

void setup() { Serial.begin(250000); }
void loop() {
    if (!Serial.available()) return;
    int op=Serial.read();
    if (op=='F') session.arm(tw::SingleCommission::Fit);
    else if (op=='+') session.arm(tw::SingleCommission::Front);
    else if (op=='-') session.arm(tw::SingleCommission::Back);
    else if (op=='T' && session.running()) {
        float s[6]={};
        bool ok=Serial.readBytes((char*)s,sizeof s)==sizeof s;
        auto m=session.tick(s[0],s[1],s[2],s[3],s[4],s[5],ok);
        Serial.write((const uint8_t*)&m.left,4);
        Serial.write((const uint8_t*)&m.right,4);
    } else if (op=='P' && session.stage()==tw::SingleCommission::Done) {
        tw::Length learned={};
        if (session.publish(learned)) Serial.write((const uint8_t*)&learned,4);
        else session.abort();
    } else session.abort();
    Serial.write((uint8_t)session.stage());
}
