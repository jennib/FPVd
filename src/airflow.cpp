#include "flight.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace fpvd {
namespace {
constexpr double r=FlightState::propRadius;
constexpr double armLength=FlightState::arm;
constexpr std::array<Vec,4> offsets{{
    {armLength,armLength,0},{-armLength,armLength,0},
    {-armLength,-armLength,0},{armLength,-armLength,0}
}};
double sq(double value) { return value*value; }
double smooth(double x) {
    x=std::clamp(x,0.,1.);
    return x*x*(3-2*x);
}

// A bounded near-surface approximation. Blend the footprint across edges
// instead of switching the entire aircraft to a different lift coefficient.
double ground(Vec hub,Vec axis,double lateralSpeed2) {
    constexpr double reach=4*r;
    if (axis.z<=0) return 0;
    auto gain=[](double clearance) {
        return clearance<0 ? 0. : .15*sq(std::max(0.,1.-clearance/reach));
    };
    double best=gain(-hub.z);
    for (const auto& b:field()) {
        const double h=b.center.z-b.half.z-hub.z;
        if (h<0 || h>=reach) continue;
        const double dx=b.half.x-std::abs(hub.x-b.center.x);
        const double dy=b.half.y-std::abs(hub.y-b.center.y);
        if (dx<=-r || dy<=-r) continue;
        const double coverage=smooth(.5+.5*dx/r)*smooth(.5+.5*dy/r);
        best=std::max(best,coverage*gain(h));
    }
    return best*sq(axis.z)/(1.+lateralSpeed2/16.);
}
}

void Quad::airflow(Rotors& thrust) {
    groundGain={};
    wakeLoss={};
    if (!propwash) active=phase=nextWake=0;
    if (!propwash && !groundEffect) return;
    const auto axis=attitude.rotate({0,0,1});
    const auto transverse=velocity-axis*velocity.dot(axis);
    const double side2=transverse.dot(transverse);
    std::array<Vec,4> hubs;
    Rotors entry{};
    bool descending=false;
    for (int i=0;i<4;++i) {
        hubs[i]=position+attitude.rotate(offsets[i]);
        if (groundEffect) groundGain[i]=ground(hubs[i],axis,side2);
        // Static thrust already includes steady induced flow. Only apply a
        // history correction to rotors moving back into disturbed air.
        const double axial=velocity.dot(axis)+rates.cross(offsets[i]).z;
        entry[i]=smooth((axial-.4)/2.6);
        descending|=entry[i]>0;
    }
    if (propwash && descending) {
        Rotors exposure{};
        for (int n=0;n<active;++n) {
            const auto& w=wakes[(nextWake+int(wakes.size())-1-n)%wakes.size()];
            const double age=(n*emitEvery+phase+1)*dt;
            if (age<.01) continue;
            const double alignment=axis.dot(w.direction);
            if (alignment<=0) continue;
            // Advect a compact wake in world space. Older slices spread and
            // fade. No procedural shake or random rotational disturbance.
            const double strength=alignment*smooth((age-.01)/.025)*sq(1-age/.30);
            for (int j=0;j<4;++j) {
                const double speed=w.speed[j];
                if (speed<.1) continue;
                const double travel=age*.60*speed;
                const Vec center=w.hubs[j]+w.direction*travel;
                const double width=r*1.45+.27*travel;
                const double depth=r*1.25+.28*travel;
                for (int i=0;i<4;++i) {
                    if (!entry[i]) continue;
                    const Vec delta=hubs[i]-center;
                    const double axial=delta.dot(w.direction);
                    if (std::abs(axial)>=depth) continue;
                    const double side=std::max(0.,delta.dot(delta)-sq(axial));
                    const double d2=side/sq(width)+sq(axial/depth);
                    if (d2<1) exposure[i]+=speed*strength*sq(1-d2);
                }
            }
        }
        for (int i=0;i<4;++i)
            wakeLoss[i]=.22*entry[i]*exposure[i]/(22.+exposure[i]);
    }
    for (int i=0;i<4;++i) thrust[i]*=(1+groundGain[i])*(1-wakeLoss[i]);
    if (propwash && ++phase==emitEvery) {
        phase=0;
        auto& w=wakes[nextWake];
        w.hubs=hubs;
        w.direction=axis;
        constexpr double denom=2*1.225*std::numbers::pi*r*r;
        for (int i=0;i<4;++i) w.speed[i]=std::sqrt(thrust[i]/denom);
        nextWake=(nextWake+1)%int(wakes.size());
        active=std::min(active+1,int(wakes.size()));
    }
}

void DropTest::prepare(Quad& quad) {
    const bool groundEnabled=quad.groundEffect, washEnabled=quad.propwash;
    quad={};
    quad.groundEffect=groundEnabled;
    quad.propwash=washEnabled;
    quad.position={0,0,-12};
    quad.grounded=false;
    quad.velocity.x=.9;
    quad.motors.fill(std::sqrt(Quad::hover));
}

Sticks DropTest::command(unsigned ms) {
    if (ms<500) return {.157};
    if (ms<1350) return {.075};
    if (ms<1900) return {.26};
    return {.157};
}
}
