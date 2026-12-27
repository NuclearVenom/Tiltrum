#pragma once
#include "Single.h"
#include "Evidence.h"
#ifdef __AVR__
#include <avr/pgmspace.h>
#define TW_ROM PROGMEM
#else
#define TW_ROM
#endif
namespace tw {
// Estimates for supervised proof tests of this exact chassis. No certification.
// Codes are percentages of the measured empty mass, including both wheels.
enum class Cargo : uint8_t {Unknown, Centered, Shifting};
struct LoadLimits {
    uint8_t centered,shifting;
    bool valid()const{return centered<=80 && shifting<=centered && centered%20==0 && shifting%20==0;}
    uint8_t percent(Cargo type)const{
        if(!valid())return 0;
        return type==Cargo::Centered?centered:type==Cargo::Shifting?shifting:0;
    }
    // The caller must independently check loaded geometry, floor, battery,
    // actuator health, fixture, measurement uncertainty and hard safety limits.
    uint16_t grams(Cargo type,uint32_t emptyG)const{
        if(emptyG<452 || emptyG>18480)return 0;
        return uint16_t((emptyG*percent(type))/100UL);
    }
    bool allows(Cargo type,uint32_t emptyG,uint32_t loadG,bool conditionsVerified)const{
        return conditionsVerified && loadG>0 && loadG<=grams(type,emptyG);
    }
    // Fraction of empty mass in ten-thousandths. Round requested loads UP.
    bool allowsFraction(Cargo type,uint32_t request,bool conditionsVerified)const{
        return conditionsVerified && request>0 && request<=100UL*percent(type);
    }
};
static_assert(sizeof(LoadLimits)==2,"expected two policy bytes");
namespace evidence_model {
struct Node{uint16_t split;uint8_t feature,right;};
#include "LoadModel.inc"
inline uint16_t wordAt(const uint16_t* p){
#ifdef __AVR__
    return pgm_read_word(p);
#else
    return *p;
#endif
}
inline uint8_t byteAt(const uint8_t* p){
#ifdef __AVR__
    return pgm_read_byte(p);
#else
    return *p;
#endif
}
inline LoadLimits infer(const Features& input){
    uint16_t risk[8]={};
    for(uint8_t t=0;t<sizeof(roots)/sizeof(*roots);++t){
        uint16_t idx=wordAt(roots+t);
        while(true){
            const Node* p=nodes+idx;
            uint8_t f=byteAt(&p->feature);
            uint16_t k=wordAt(&p->split);
            if(f==255){
                for(uint8_t j=0;j<8;++j)risk[j]+=byteAt(&loss[k][j]);
                break;
            }
            idx+=input.q[f]<=k?1:byteAt(&p->right);
        }
    }
    LoadLimits caps={};
    for(uint8_t k=0;k<4 && risk[k]<=maxCentered;++k){
        caps.centered+=20;
        if(risk[k+4]<=maxShifting)caps.shifting+=20;
    }
    return caps;
}
}
// This separate stage accepts a length candidate from SingleFit or a previously
// approved profile. It must pass both signed releases before it publishes.
// Only call publish() while the motor hardware is disarmed.
class CapacityCheck {
public:
    enum Stage : uint8_t {Idle,WaitFront,Front,WaitBack,Back,Done,Failed};
    struct Output{float left,right;};
private:
    SingleDrive drive;
    Release release;
    Evidence front,back;
    Length length{};
    Stage state=Idle;
public:
    Stage stage()const{return state;}
    bool running()const{return state==Front||state==Back;}
    void abort(){state=Failed;}
    bool begin(Length p) {
        if(state!=Idle || !p.valid()){abort();return false;}
        length=p;state=WaitFront;return true;
    }
    bool arm(Stage s){
        if(!((state==WaitFront&&s==Front)||(state==WaitBack&&s==Back)) ||
           !drive.begin(length)){abort();return false;}
        release=Release{}; state=s;return true;
    }
    Output tick(float pitch,float rate,float speed,float pos,float z,float yaw,bool healthy){
        if(!healthy){abort();return {};}
        if(!running())return {};
        if(!(fabsf(pitch)<.35f && fabsf(rate)<8 && fabsf(speed)<2.5f && fabsf(pos)<.50f &&
           isfinite(z) && isfinite(yaw))){abort();return {};}
        const auto m=drive.update(pitch,rate,speed,pos,z,yaw);
        Evidence& e=state==Front?front:back;
        e.sample(release.ticks,pitch,rate,speed,pos,z,m.common,drive.driveMargin(),drive.driveResponse());
        int sign=state==Front?1:-1;
        release.observe(pitch,rate,speed,pos,drive.warning());
        if(release.fault || release.sign!=sign){abort();return {};}
        if(release.ticks==1200){
            if(!release.passed(sign))abort();
            else state=state==Front?WaitBack:Done;
            return {};
        }
        return {m.left,m.right};
    }
    bool publish(Length &out,LoadLimits &policy)const{
        out={};policy={};
        if(state!=Done || !length.valid())return false;
        Features f;f.compose(front,back,length.metres);
        out=length;policy=evidence_model::infer(f);
        return policy.valid();
    }
};
}
#undef TW_ROM
