#include "flight.hpp"
#include <cmath>
#include <iostream>
#include <cstdlib>

using namespace fpvd;
static void check(bool ok,const char* description) {
    if (!ok) { std::cerr<<"FAILED: "<<description<<'\n'; std::exit(1); }
}
int main() {
    auto radio=mapInput({200,-750,-1000,0,0,300},defaultMapping);
    check(radio.throttle==0 && radio.roll==.2 && radio.pitch==-.75 &&
          radio.yaw==.3 && !radio.assist,"channel mapping");
    check(mapInput({-500},{-1,2,3,4}).throttle==.75,"reverse throttle");
    Quad q;
    for (int i=0;i<500;++i) q.step({});
    check(q.grounded && !q.crashed && q.velocity.norm()==0,"rest");
    q.position.z=-30;
    q.step({});
    check(std::abs(q.velocity.z-Quad::gravity*Quad::dt)<1e-10,"free fall");
    q.position.z=-30;
    q.velocity={};
    q.motors.fill(std::sqrt(Quad::hover));
    const Sticks trim{Quad::hover*std::pow(25.2/(25.2-3.4*std::pow(Quad::hover,1.5)),2)};
    for (int i=0;i<4000;++i) q.step(trim);
    check(std::abs(q.position.z+30)<1e-8 && q.rates.norm()<1e-10,"steady hover");
    q.velocity={12,0,0};
    q.step({});
    check(q.motors[0]>0 && q.motors[0]<std::sqrt(Quad::hover),"spool down");
    for (int i=0;i<250;++i) q.step({});
    check(q.velocity.x>10 && q.velocity.x<12 && q.velocity.z>1.8,"coast and drop");
    for (auto stick : {Sticks{.4,1},Sticks{.4,0,-1},Sticks{.4,0,0,1}}) {
        Quad drone;
        drone.position.z=-100;
        for (int i=0;i<300;++i) drone.step(stick);
        check(drone.rates.dot({stick.roll,stick.pitch,stick.yaw})>4.,"rate sign");
        check(std::abs(drone.attitude.rotate({1,0,0}).norm()-1)<1e-12,"unit orientation");
    }
    // Acro maintains the bank after stick release. No hidden auto-level.
    Quad bank;
    bank.position.z=-40;
    bank.attitude.advance({.5,0,0},1.);
    for (int i=0;i<1000;++i) bank.step(trim);
    check(bank.attitude.rotate({0,0,1}).y<-.45 && bank.velocity.y>4,"bank");
    q={};
    q.position={17.5,0,-2};
    q.velocity={20,0,0};
    for (int i=0;i<50;++i) q.step({});
    check(!q.crashed && q.passed==1,"clean gap");
    q={};
    q.position={17.5,2.63,-2};
    q.velocity={1000,0,0}; // stress test crossing an entire post in a step
    q.step({});
    check(q.crashed && !q.passed,"swept collision");
    q={};
    q.position.z=-.2;
    q.velocity.z=5;
    for (int i=0;i<30;++i) q.step({});
    check(q.crashed,"hard landing");
    std::cout<<"Flight checks passed\n";
}
