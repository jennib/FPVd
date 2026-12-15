#include "flight.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace fpvd;
static void check(bool condition,const char* message) {
    if (!condition) { std::cerr<<"FAILED: "<<message<<'\n'; std::exit(1); }
}

static Quad hoverAt(Vec p) {
    Quad q;
    q.position=p;
    q.grounded=false;
    q.motors.fill(std::sqrt(Quad::hover));
    return q;
}

static double maxRotor(const Rotors& a) {
    return *std::max_element(a.begin(),a.end());
}

int main() {
    const Sticks hover{.5,0,0,0,true};
    auto low=hoverAt({0,0,-.15});
    auto high=hoverAt({0,0,-1.});
    auto middle=hoverAt({0,0,-.20});
    low.step(hover);
    middle.step(hover);
    high.step(hover);
    check(low.groundGain[0]>middle.groundGain[0] && middle.groundGain[0]>0 &&
          high.groundGain[0]==0,"lift fades with height");
    check(low.rates.norm()<1e-10 && low.velocity.z<high.velocity.z,"flat ground symmetry");

    auto edge=hoverAt({27,10,-1.86});
    auto control=edge;
    control.groundEffect=false;
    auto opposite=hoverAt({27,16,-1.86});
    edge.step(hover);
    control.step(hover);
    opposite.step(hover);
    check(edge.groundGain[0]>0 && edge.groundGain[1]>0 &&
          edge.groundGain[2]==0 && edge.groundGain[3]==0,"ledge affects two hubs");
    check(edge.rates.x<0 && std::abs(edge.rates.x+opposite.rates.x)<1e-10 &&
          control.rates.norm()<1e-10,"opposite ledges produce opposite roll");
    std::cout<<"Ledge, M1 / M3 gain: "<<100*edge.groundGain[0]<<"% / "
             <<100*edge.groundGain[2]<<"%\n";

    auto stationary=hoverAt({0,0,-40});
    for (int i=0;i<500;++i) stationary.step(hover);
    check(maxRotor(stationary.wakeLoss)==0,"no double counting in hover");
    auto descent=stationary;
    descent.velocity.z=4.5;
    auto clean=descent;
    clean.propwash=false;
    auto repeat=descent;
    auto moving=descent;
    moving.velocity.x=18;
    double peak=0,movingPeak=0;
    for (int i=0;i<250;++i) {
        const Sticks cmd{.157};
        descent.step(cmd);
        clean.step(cmd);
        moving.step(cmd);
        repeat.step(cmd);
        check(descent.wakeLoss==repeat.wakeLoss,"repeatability");
        check(maxRotor(clean.wakeLoss)==0,"wake disabled");
        peak=std::max(peak,maxRotor(descent.wakeLoss));
        movingPeak=std::max(movingPeak,maxRotor(moving.wakeLoss));
    }
    check(peak>.01 && peak<=.22 && peak>movingPeak,"descent through wake versus clean air");
    check(descent.velocity.z>clean.velocity.z && descent.rates.norm()<1e-8,
          "axial wake reduces thrust without artificial spin");
    std::cout<<"Straight descent, peak wake loss: "<<100*peak
             <<"%, fast traverse: "<<100*movingPeak<<"%\n";
    auto banked=stationary;
    banked.velocity={.9,0,4.5};
    double pitch=0;
    for (int i=0;i<300;++i) {
        banked.step({.157});
        pitch=std::max(pitch,std::abs(banked.rates.y));
    }
    check(pitch>1e-4 && std::abs(banked.rates.x)<1e-7,"asymmetric wake loading");
    banked={};
    banked.position.z=-10;
    banked.velocity.z=4.5;
    banked.step({.157});
    check(maxRotor(banked.wakeLoss)==0,"reset clears old wakes");
    std::cout<<"Drifting descent, peak pitch rate: "<<pitch<<" rad/s\n";
    Quad drop, reference;
    reference.propwash=false;
    DropTest::prepare(drop);
    DropTest::prepare(reference);
    peak=0;
    for (unsigned t=0;t<DropTest::durationMs;++t) {
        drop.step(DropTest::command(t));
        reference.step(DropTest::command(t));
        peak=std::max(peak,maxRotor(drop.wakeLoss));
    }
    std::cout<<"Drop test, peak loss: "<<peak*100
             <<"%, final clearance with wake: "<<-drop.position.z-Quad::radius
             <<" m, without: "<<-reference.position.z-Quad::radius<<" m\n";
    check(!drop.crashed && !reference.crashed && !drop.grounded &&
          drop.position.z>reference.position.z && peak>.01,"drop test comparison");
}
