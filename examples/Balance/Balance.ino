// Recorded-data bench only. No motor outputs. A valid four-byte profile must
// be loaded with P before T. Do not use blocking serial I/O in a motor loop.
#include <Arduino.h>
#include <Tiltrum.h>
tw::SingleDrive drive;
bool valid=false;
void setup() { Serial.begin(250000); }
void loop() {
    if (!Serial.available()) return;
    int op=Serial.read();
    if (op=='P') {
        tw::Length p={};
        valid=Serial.readBytes((char*)&p,sizeof p)==sizeof p && drive.begin(p);
    } else if (op=='T' && valid) {
        float s[6]={};
        valid=Serial.readBytes((char*)s,sizeof s)==sizeof s;
        for (int j=0;j<6;++j) valid=valid && isfinite(s[j]);
        float motors[2]={};
        if (valid) {
            auto u=drive.update(s[0],s[1],s[2],s[3],s[4],s[5]);
            motors[0]=u.left; motors[1]=u.right;
        }
        Serial.write((const uint8_t*)motors,sizeof motors);
    } else valid=false;
    Serial.write(valid?1:0);
}
