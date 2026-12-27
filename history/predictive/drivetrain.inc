// Linear velocities in m/s. Rotor motion is referred through the gear ratio
// and scaled by wheel radius. A high-ratio reducer reacts torque through
// the casing at the output contact. Plastic gear impacts conserve momentum.
const double sa=std::sin(p[incline]),ca=std::cos(p[incline]),
   R=p[rotor]*M,half_gap=.5*p[lash]*r,normal=M*g*ca;
double rotor_v=0,gap=0,contact=0,slack_time=0;
int touches=0; bool slipping=false,clipped=false; double collision=0;
inline bool detailed(double cmd,double t,double dtp,double frac) {
    auto l=cargo(p,t+dtp*.5);
    auto &v=s;
    double P=(t>=3. && t<3.10) ? p[impulse]*10 : 0;
    double sn=std::sin(v.th),cs=std::cos(v.th),sinr=sn*ca+cs*sa,cosr=cs*ca-sn*sa;
    double a=H*sinr+pl*l.d*cosr, b=H*cosr-pl*l.d*sinr;
    double J=J0+pl*l.d*l.d, inv=1./(M*J-b*b);
    double drive=std::round(cmd*255.)/255.;
    double headroom=p[voltage]-p[sag]*std::abs(v.trq)/p[torque];
    double back=rotor_v/p[free_speed];
    double req=std::copysign(std::max(0.,std::abs(drive)-p[dead])/(1.-p[dead]),drive);
    clipped=(req>headroom-back || req< -headroom-back);
    req=clamp(clamp(req,-headroom-back,headroom-back),-1.,1.);
    v.trq+=frac*(p[torque]*req-v.trq);
    // Implicit dry friction in the motor, excluding the contact impulse.
    double rv=rotor_v+dtp*(v.trq/r-p[viscous]*rotor_v*M)/R;
    rv=std::copysign(std::max(0.,std::abs(rv)-dtp*p[coulomb]*p[torque]/(r*R)),rv);
    double Fx=P-M*g*sa-.045*M*v.v +a*v.w*v.w+pl*(2*sinr*l.vd*v.w-cosr*l.ad);
    double T=g*(H*sn+pl*l.d*cs)+P*p[height]*cosr-pl*(2*l.d*l.vd*v.w+p[ph]*l.ad);
    double vx=v.v+dtp*(J*Fx-b*T)*inv, om=v.w+dtp*(M*T-b*Fx)*inv;
    // Rolling drag at the tire, regularized near zero (0.025 m/s).
    double yv=v.ys-dtp*normal*p[rolling]/W*clamp(v.ys/.025,-1.,1.);
    double A=1/R+1/W+r*r*M*inv, B=1/W-r*b*inv, C=1/W+J*inv;
    double u=rv-yv+r*om, slip=yv-vx;
    double mu=p[grip]*(v.x>p[edge]?p[patch]:1.);
    double cap=mu*normal*dtp;
    double friction=slip/C;
    double desired=gap+dtp*(u+B*friction);
    double wall=clamp(desired,-half_gap,half_gap);
    double mesh=(desired-wall)/(dtp*(A-B*B/C));
    friction=(slip+B*mesh)/C;
    // If sticking is impossible, resolve the gear impulse with sliding friction.
    double sticklimit=slipping ? cap*p[kinetic] : cap;
    slipping=std::abs(friction)>sticklimit;
    if(slipping) {
        friction=std::copysign(cap*p[kinetic],friction);
        desired=gap+dtp*(u+B*friction);
        mesh=(desired-clamp(desired,-half_gap,half_gap))/(dtp*A);
    }
    collision=0;
    if(contact==0 && mesh!=0) {
        touches++;
        collision=.5*u*u/A; // Approach energy proxy for the gear coordinate
    }
    contact=mesh/dtp;
    if(mesh==0) slack_time+=dtp;
    v.v=vx+(J*friction+b*r*mesh)*inv;
    v.w=om+(-b*friction-M*r*mesh)*inv;
    v.ys=yv+(mesh-friction)/W;
    rotor_v=rv-mesh/R;
    gap+=dtp*(rotor_v-v.ys+r*v.w);
    v.x+=dtp*v.v; v.y+=dtp*v.ys; v.th+=dtp*v.w;
    v.motor_delta=gap-initial_gap;
    return slipping;
}
