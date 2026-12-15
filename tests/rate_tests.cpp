#include "flight.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>

using namespace fpvd;
namespace {
void check(bool ok,const char* description) {
    if (!ok) { std::cerr<<"FAILED: "<<description<<'\n'; std::exit(1); }
}
}
int main() {
    // Reference points from Betaflight 4.5.2 Actual Rates at half stick.
    check(ActualRate{}.degrees(.5)==185.,"default half stick");
    check(ActualRate{70,670,50}.degrees(-.5)==-114.6875,"50% expo");
    check(ActualRate{70,670,100}.degrees(.5)==44.375,"100% expo");
    check(ActualRate{200,200,80}.degrees(.25)==50,"linear when center equals max");
    check(!ActualRate{80,70,0}.valid() && !ActualRate{70,671,20}.valid() &&
          !ActualRate{-10,670,100}.valid() && !ActualRate{0,2010,0}.valid() &&
          !ActualRate{0,2000,101}.valid() && !ActualRate{70,670,-1}.valid(),"invalid settings");
    for (int expo=0;expo<=100;++expo) {
        ActualRate r{120,2000,expo};
        check(r.valid() && r.degrees(0)==0 && r.degrees(1.1)==2000 &&
              r.degrees(-1)==-2000,"endpoints");
        check(std::abs(r.degrees(1e-7)/1e-7-120)<.001,"center sensitivity");
        double last=0.;
        for (int i=1;i<=1000;++i) {
            const double x=i*.001,v=r.degrees(x);
            check(v>=last && v==-r.degrees(-x),"monotonic and symmetric");
            last=v;
        }
    }
    Quad tuned,standard;
    tuned.profile={ActualRate{70,670,50},ActualRate{120,820,0},ActualRate{100,500,100}};
    const auto profile=tuned.profile;
    DropTest::prepare(tuned);
    DropTest::prepare(standard);
    check(tuned.profile==profile,"profile survives drop initialization");
    for (int i=0;i<300;++i) {
        const Sticks trainer{.5,.2,-.25,.3,true};
        tuned.step(trainer);
        standard.step(trainer);
        check(tuned.motors==standard.motors,"trainer independent of Acro rates");
    }
    tuned.step({.4,-.5,.5,1});
    const Vec expected=Vec{-114.6875,235.,500.}*(std::numbers::pi/180.);
    check((tuned.targetRates-expected).norm()<1e-10,"independent axis targets");
    check((tuned.rates-expected).norm()>1.,"target does not override physical response");
    Quad slow,fast;
    slow.position.z=fast.position.z=-60;
    slow.profile[0].expo=100;
    for (int i=0;i<300;++i) {
        slow.step({.4,.5});
        fast.step({.4,.5});
    }
    check(slow.rates.x>0 && fast.rates.x>slow.rates.x*3,"expo changes simulated rotation");
    std::cout<<"Acro rates checks passed\n";
}
