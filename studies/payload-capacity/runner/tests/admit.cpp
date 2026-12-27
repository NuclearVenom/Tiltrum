// Replay the firmware's admission check without ever reading the trial outcome.
#include "../src/Capacity.h"
#include <iostream>
using namespace tw;
int main(){
    int c,s,kind,verified;
    uint32_t q;
    while(std::cin>>c>>s>>kind>>q>>verified){
        LoadLimits l{uint8_t(c),uint8_t(s)};
        if(!l.valid() || kind<1 || kind>2)return 2;
        std::cout<<l.allowsFraction(Cargo(kind),q,verified)<<'\n';
    }
}
