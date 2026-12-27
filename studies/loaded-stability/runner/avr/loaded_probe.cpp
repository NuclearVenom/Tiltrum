#include "../src/Loaded.h"
using namespace tw;
struct __attribute__((packed)) Data {
    Length p;LoadLimits caps;Cargo kind;uint16_t empty,load,radius;uint8_t verified;
};
static_assert(sizeof(Data)==14,"wire size");
volatile float input[6],output[2];
volatile uint8_t status;
volatile uint8_t payload[14];
volatile uint8_t result[15];
LoadedCheck robot;
int main(){
    asm volatile("break" ::: "memory");
    Data d;for(uint8_t i=0;i<14;i++)reinterpret_cast<uint8_t*>(&d)[i]=payload[i];
    status=!robot.begin(d.p,d.caps,d.kind,d.empty,d.load,d.radius,d.verified);
    for(uint16_t i=0;i<6400;++i){
        asm volatile("break" ::: "memory");
        if(i==0||i==1200||i==2400||i==4400)robot.arm(i==0?robot.EmptyFront:i==1200?robot.EmptyBack:i==2400?robot.LoadedFront:robot.LoadedBack,true);
        auto m=robot.tick(input[0],input[1],input[2],input[3],input[4],input[5],true);
        output[0]=m.left;output[1]=m.right;
    }
    asm volatile("break" ::: "memory");
    Center c;
    result[0]=robot.finish(c,true,true);
    for(uint8_t j=0;j<12;j++)result[j+1]=reinterpret_cast<uint8_t*>(&c)[j];
    result[13]=robot.failure();result[14]=robot.stage();
    asm volatile("break" ::: "memory");
}
