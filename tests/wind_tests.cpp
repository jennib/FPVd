#include "flight.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace fpvd;
static void check(bool ok,const char* description) {
    if (!ok) { std::cerr<<"FAILED: "<<description<<'\n'; std::exit(1); }
}

static Quad runDrop(Wind weather) {
    Quad q;
    q.weather=weather;
    DropTest::prepare(q);
    for (unsigned i=0;i<DropTest::durationMs;++i) q.step(DropTest::command(i));
    check(!q.crashed && q.weather.seed==weather.seed,"drop preserves weather");
    return q;
}

int main() {
    const Wind steady{Wind::Mode::Steady,90};
    const Wind gusts{Wind::Mode::Gusts,90,7};
    const Wind other{Wind::Mode::Gusts,90,17};
    const auto calm=runDrop({});
    const auto right=runDrop(steady);
    const auto left=runDrop({Wind::Mode::Steady,270});
    const auto gust=runDrop(gusts);
    const auto repeated=runDrop(gusts);
    check(std::abs(calm.position.y)<1e-9 && std::abs(-calm.position.z-Quad::radius-6.99405)<1e-4,
          "calm preserves previous drop");
    check(right.position.y>.05 && std::abs(right.position.y+left.position.y)<1e-8,
          "mirrored crosswinds");
    check((gust.position-repeated.position).norm()==0 && gust.wakeLoss==repeated.wakeLoss,
          "deterministic gust replay");
    check((gust.position-runDrop(other).position).norm()>.01,"different seeds");
    for (int i=-100;i<100;++i) {
        const Vec p{1,2,-3};
        const double t=i*.125;
        const Vec a=gusts.sample(p,t);
        const Vec b=gusts.sample(p+Vec{0,3,0},t+.5);
        check((a-b).norm()<1e-10,"front travels at six meters per second");
    }
    Quad parked;
    parked.weather=gusts;
    for (int i=0;i<5000;++i) parked.step({});
    check(parked.position.y==0 && parked.position.x==0,"resting friction");

    // A uniform change of reference frame must leave aerodynamic loads and
    // wake encounters unchanged. Start away from the ground and structures.
    Quad still, moving;
    still.position.z=moving.position.z=-40;
    still.velocity.z=moving.velocity.z=4.2;
    moving.weather=steady;
    moving.velocity.y=4;
    double peak=0;
    for (int i=0;i<500;++i) {
        still.step({.157});
        moving.step({.157});
        peak=std::max(peak,still.wakeLoss[0]);
        check(std::abs(still.wakeLoss[0]-moving.wakeLoss[0])<1e-10,
              "wake moves with surrounding air");
    }
    check(peak>.01 && std::abs(moving.position.y-2)<1e-9 &&
          std::abs(still.position.z-moving.position.z)<1e-9,"air-relative drag");
    std::cout<<"Drop test rightward drift (m): calm "<<calm.position.y
             <<", right "<<right.position.y<<", left "<<left.position.y
             <<", gust seed 7 "<<gust.position.y<<'\n';
}
