#include "flight.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace fpvd {
namespace {
using std::clamp;
double square(double x) { return x*x; }

std::vector<Box> buildField() {
    std::vector<Box> boxes;
    for (const auto& g : gates) {
        const auto color = 0xe9471bu;
        for (double side : {-1.,1.}) {
            const double y = g.y+(aperture+.13)*side;
            boxes.push_back({{g.x,y,-g.height/2},{.18,.13,g.height/2},color});
            boxes.push_back({{g.x,y,-.16},{.45,.34,.16},0x283741});
        }
        boxes.push_back({{g.x,g.y,-g.height-.14},{.18,aperture+.26,.14},color});
    }
    // Ledge and two open sheds. The rendered columns and roofs are the colliders.
    boxes.push_back({{27,13,-.85},{6,3,.85},0x878986});
    for (auto center : {Vec{49,21,0},Vec{86,-22,0}}) {
        for (double x : {-9.,0.,9.})
            for (double y : {-5.,5.})
                boxes.push_back({center+Vec{x,y,-3},{.23,.23,3},0x405362});
        boxes.push_back({center+Vec{0,0,-6.2},{10,6,.2},0x344858});
        boxes.push_back({center+Vec{0,0,-6.48},{10,6,.08},0xd76a37});
    }
    for (int i=0;i<7;++i) {
        boxes.push_back({{12.+i*18,-15.-i%3*4,-1.3},{3.1,1.2,1.3},
                         i%2 ? 0xae512dU : 0x285c69U});
    }
    return boxes;
}

// True swept sphere against a box. Split at face planes so the squared
// distance on each subinterval is quadratic, including near corners.
bool hit(Vec a, Vec b, const Box& box) {
    const Vec p = a-box.center, v = b-a;
    const double start[]{p.x,p.y,p.z}, delta[]{v.x,v.y,v.z};
    const double extent[]{box.half.x,box.half.y,box.half.z};
    double times[8] = {0,1};
    int n=2;
    for (int i=0;i<3;++i) {
        if (std::abs(start[i]) > extent[i]+Quad::radius+std::abs(delta[i])) return false;
        if (delta[i] == 0) continue;
        for (double sign : {-1.,1.}) {
            const auto t = (sign*extent[i]-start[i])/delta[i];
            if (t>0 && t<1) times[n++]=t;
        }
    }
    std::sort(times,times+n);
    for (int j=1;j<n;++j) {
        const double lo=times[j-1], hi=times[j], mid=(lo+hi)*.5;
        double av=0, vv=0;
        for (int i=0;i<3;++i) {
            double x=start[i]+delta[i]*mid;
            if (std::abs(x)<=extent[i]) continue;
            av+=(start[i]-std::copysign(extent[i],x))*delta[i];
            vv+=square(delta[i]);
        }
        const auto t=vv ? clamp(-av/vv,lo,hi) : mid;
        double d2=0;
        for (int i=0;i<3;++i)
            d2+=square(std::max(0.,std::abs(start[i]+delta[i]*t)-extent[i]));
        if (d2<=square(Quad::radius)) return true;
    }
    return false;
}
}

const std::vector<Box>& field() {
    static const auto boxes = buildField();
    return boxes;
}

double Vec::norm() const { return std::sqrt(dot(*this)); }
Vec Attitude::rotate(Vec a) const {
    return a + v.cross(a*w + v.cross(a))*2.;
}
void Attitude::advance(Vec bodyRates, double dt) {
    const auto half=bodyRates*(.5*dt);
    const Vec next = v + half*w + v.cross(half);
    w-=v.dot(half);
    const double inv=1./std::sqrt(w*w+next.dot(next));
    w*=inv;
    v=next*inv;
}

Sticks mapInput(const Axes& values, const Mapping& mapping) {
    auto channel=[&](int i) {
        int m=mapping[i];
        if (!m || m < -8 || m > 8) return 0.;
        return values[std::abs(m)-1]*(m<0 ? -.001 : .001);
    };
    return {(channel(0)+1)*.5,channel(1),channel(2),channel(3),false};
}

bool ActualRate::valid() const {
    return center>=0 && center<=maximum && maximum<=2000 &&
           center%10==0 && maximum%10==0 && expo>=0 && expo<=100;
}

double ActualRate::degrees(double stick) const {
    // Actual Rates (Betaflight 4.5.2). The nonlinear part blends a
    // quadratic and a sixth power of the absolute stick deflection.
    const double u=std::clamp(stick,-1.,1.);
    const double a=std::abs(u);
    const double shape=1.+.01*expo*(square(square(a))-1.);
    return u*(center+(maximum-center)*a*shape);
}

void Quad::step(Sticks s) {
    if (crashed) return;
    // Provisional 5-inch X frame. Keep the controller independent of the
    // force calculation so logged commands can replace the native mixer.
    constexpr Vec inertia{.003,.0034,.0054};
    constexpr double yawArm=.016;
    const Vec local=attitude.inverse(velocity);
    const Vec down=attitude.inverse({0,0,1});
    double throttle=clamp(s.throttle,0.,1.);
    if (s.assist) {
        // Keyboard trainer commands horizontal velocity in heading axes.
        const double roll=clamp((s.roll*12.-local.y)*.115,-.50,.50);
        const double pitch=clamp((s.pitch*12.+local.x)*.115,-.50,.50);
        targetRates.x=6*(roll-std::atan2(down.y,down.z));
        targetRates.y=6*(pitch+std::asin(clamp(down.x,-1.,1.)));
        targetRates.z=s.yaw*1.65;
        const auto climb=(throttle-.5)*7.;
        throttle=hover*(1.+.40*(climb+velocity.z))/std::max(.65,down.z);
        if (grounded && climb<=0) throttle=0;
    } else {
        targetRates=Vec{profile[0].degrees(s.roll),profile[1].degrees(s.pitch),
                        profile[2].degrees(s.yaw)}*(std::numbers::pi/180.);
    }
    const Vec error=targetRates-rates;
    const double roll=inertia.x*45*error.x/(4*arm);
    const double pitch=inertia.y*45*error.y/(4*arm);
    const double yaw=inertia.z*25*error.z/(4*yawArm);
    // Front-right, rear-right, rear-left, front-left.
    const double mix[]{-roll+pitch+yaw,-roll-pitch-yaw,roll-pitch+yaw,roll+pitch-yaw};
    double load=0;
    for (auto m:motors) load+=m*m*m;
    voltage=25.2-.85*load;
    const double limit=peakThrust*square(voltage/25.2);
    const auto [minimum,maximum]=std::minmax_element(mix,mix+4);
    const double scale=std::min(1.,limit/std::max(.001,*maximum-*minimum));
    const double base=std::max(-*minimum*scale,std::min(limit-*maximum*scale,
                                   throttle*(s.assist ? peakThrust : limit)));
    collective=base/limit;
    Rotors f{};
    for (int i=0;i<4;++i) {
        const double command=std::sqrt(clamp((base+mix[i]*scale)/peakThrust,0.,1.));
        auto& speed=motors[i];
        const double tau=command>speed ? .026 : .018;
        speed+=(command-speed)*(1.-std::exp(-dt/tau));
        f[i]=peakThrust*square(speed);
    }
    Vec drag{}, dragMoment{};
    airflow(f,drag,dragMoment);
    const double thrust=f[0]+f[1]+f[2]+f[3];
    Vec torque{arm*(-f[0]-f[1]+f[2]+f[3]),arm*(f[0]-f[1]-f[2]+f[3]),
               yawArm*(f[0]-f[1]+f[2]-f[3])};
    torque=torque+dragMoment-rates.cross({rates.x*inertia.x,rates.y*inertia.y,rates.z*inertia.z});
    rates=rates+Vec{torque.x/inertia.x,torque.y/inertia.y,torque.z/inertia.z}*dt;
    attitude.advance(rates,dt);
    const Vec force=attitude.rotate(drag-Vec{0,0,thrust});
    const auto previous=position;
    // Static friction holds a parked quad in wind until the horizontal
    // load exceeds the available ground reaction or the quad lifts.
    const bool parked=grounded && position.z>=-radius && velocity.dot(velocity)<1e-10 &&
        std::hypot(force.x,force.y)<.6*(mass*gravity+force.z);
    velocity=velocity+(force*(1./mass)+Vec{0,0,gravity})*dt;
    if (parked) velocity.x=velocity.y=0;
    position=position+velocity*dt;
    grounded=position.z>=-radius;
    if (grounded) {
        position.z=-radius;
        if (velocity.z>3.5 || down.z<.80 || velocity.norm()>7.) crashed=true;
        velocity={velocity.x*.987,velocity.y*.987,0};
        rates={};
        attitude={attitude.w,{0,0,attitude.v.z}};
        if (std::abs(attitude.w)+std::abs(attitude.v.z)<1e-9) attitude={};
        attitude.advance({},0.);
    }
    for (const auto& box : field()) {
        if (hit(previous,position,box)) { crashed=true; position=previous; break; }
    }
    if (!crashed && passed<int(gates.size())) {
        const auto gate=gates[passed];
        if (previous.x<gate.x && position.x>=gate.x &&
            std::abs(position.y-gate.y)<aperture-radius && -position.z<gate.height-radius)
            ++passed;
    }
}
}
