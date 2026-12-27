#pragma once
#include "Balance.h"
namespace tw {
enum ReferenceKind {PID=11,LQR=12,RLS=13};
struct Gains {float p,d,v,x,i,act,alpha,lambda,p0,power,mix;};
#include "Tuned.inc"
// All reference controllers take the same six calibrated sensor values.
// PID is an outer position PID on x,v and integral, then pitch PD.
// LQR uses an augmented nominal plant with a drive lag and position integral.
// RLS estimates normalized pitch stiffness and torque response every 30 ms.
template<bool use,class A,class B> struct Select{typedef A type;};
template<class A,class B> struct Select<false,A,B>{typedef B type;};
template<int kind> struct Reference {
    Gains k=kind==PID?PID_gains:kind==LQR?LQR_gains:RLS_gains;
    typedef Controller<Fixed>::Motors Motors;
    float integral=0,u=0,act=0,heading=0,rate=0,slip=0,diff=0,cap=0;
    bool awake=false;
    // Conditional RLS substate. Empty template specialization below avoids
    // storing these fields for nonadaptive builds.
    struct Model {
        float a=1,b=1,p=0,q=0,r=0,omega=0,old=0,drive=0,prev=0,ang=0;
        float scale=1,rateScale=1;
        uint8_t ticks=0;
        uint16_t updates=0;
        void update(float th,float w,float effort,const Gains& k){
            ang+=th;omega+=w;drive+=effort;
            if(++ticks<6)return;
            ticks=0;
            float wc=omega*(1.f/6),uc=drive*(1.f/6);
            float y=wc-old,x=.4f*ang,z=-.66f*(uc+prev);
            omega=drive=ang=0;old=wc;prev=uc;
            if(fabsf(y)>3.f || fabsf(y)<.025f || fabsf(z)<.06f || fabsf(w)>7.f)return;
            if(!updates)p=r=k.p0;
            ++updates;
            float h=p*x+q*z,j=q*x+r*z;
            float inv=1.f/(k.lambda+x*h+z*j);
            float err=clip(y-a*x-b*z,-.9f,.9f);
            a=clip(a+h*inv*err,.12f,5.f);
            b=clip(b+j*inv*err,.12f,5.f);
            // Symmetric RLS rank-one update. Rescale the whole matrix when
            // excitation of one direction is weak, retaining definiteness.
            float t=1.f/k.lambda;
            p=(p-h*h*inv)*t;q=(q-h*j*inv)*t;r=(r-j*j*inv)*t;
            if(!(p>0 && r>0 && p*r>q*q)){p=r=k.p0;q=0;}
            if(p+r>400){t=400.f/(p+r);p*=t;q*=t;r*=t;}
            // Certainty-equivalent gain schedule. The proportional channel
            // compensates gravity variation, damping tracks input effectiveness.
            float gain=clip(1.f/(1.f+k.power*(b-1.f)),.32f,2.6f);
            rateScale+=.32f*(gain-rateScale);
            scale+=.32f*(clip(gain*(1.f+k.mix*(a-1.f)),.35f,2.7f)-scale);
        }
    };
    struct Empty{};
    typename Select<kind==RLS,Model,Empty>::type model;
    static float clip(float x,float a,float b){return x<a?a:x>b?b:x;}
    static float soft(float x,float d){return x>0? (x>d?x-d:0):(x < -d?x+d:0);}
    Motors update(float th,float w,float v,float x,float z,float enc){
        rate+=.32f*(z-rate);heading+=.005f*z;
        float residual=enc-heading;
        heading+=.006f*clip(residual,-.04f,.04f);
        if(fabsf(rate)>.026f || fabsf(heading)>.009f)awake=true;
        float change=residual-diff;diff+=.21f*change;
        float e=fabsf(soft(change,.011f)),risk=clip(68.f*e,0,1);
        slip=risk>slip?risk:.94f*slip;
        if(u*v>0)v=soft(v,4.5f*e);
        act+=k.alpha*(u-act);
        if(fabsf(u)<.98f || x*u<0)integral=clip(integral+.005f*x*k.i,-.25f*k.p,.25f*k.p);
        float prop=1,der=1;
        adapt(model,th+integral/k.p,w,prop,der);
        float pos=k.x*x+k.v*v+integral;
        if(kind!=LQR)pos=clip(pos,-.30f*k.p,.30f*k.p);
        float effort=prop*(k.p*th+pos)+der*k.d*w+k.act*act;
        if(cap<1.f){
            if(cap==0)cap=.20f;
            else{cap+=.045f;if(cap>.25f && th*w>.00045f)cap+=.38f;}
        }
        float bound=clip(1.f-.90f*slip,0,cap);
        u=clip(effort,-bound,bound);
        float turn=awake? (1-slip)*clip(-(.967742f*soft(heading,.002f)+.177419f*soft(rate,.008f)),-.17f,.17f):0;
        return Controller<Fixed>::allocate(u,turn);
    }
private:
    void adapt(Empty&,float,float,float&,float&){}
    void adapt(Model& m,float th,float w,float& s,float& d){m.update(th,w,act,k);s=m.scale;d=m.rateScale;}
};
}
