#include "motor_sound.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace fpvd {
namespace {
constexpr double tau=2*std::numbers::pi;
constexpr double maxWake=.22;
std::uint64_t quantize(double x,double scale) {
    return std::uint64_t(std::clamp(x,0.,1.)*scale+.5);
}
}

std::uint64_t SoundInput::pack() const {
    auto bits=quantize(volume,255)<<56;
    for (int i=0;i<4;++i)
        bits|=(quantize(speeds[i],1023) | (quantize(wake[i]/maxWake,15)<<10))<<(14*i);
    return bits;
}
SoundInput SoundInput::unpack(std::uint64_t bits) {
    SoundInput result;
    result.volume=double(bits>>56)/255.;
    for (int i=0;i<4;++i) {
        result.speeds[i]=double(bits&1023)/1023.;
        result.wake[i]=double((bits>>10)&15)*maxWake/15.;
        bits>>=14;
    }
    return result;
}

double MotorSound::noise() {
    random^=random<<13;
    random^=random>>17;
    random^=random<<5;
    return double(random)/2147483648.-1.;
}

void MotorSound::render(SoundInput input,std::span<float> stereo) {
    // Smooth changes between updates, including pausing and loss of focus.
    // A continuous shaft phase keeps the blade and motor harmonics in sync.
    for (std::size_t n=0;n+1<stereo.size();n+=2) {
        gain+=std::clamp(input.volume-gain,-1./288,1./288);
        if (gain==0 && input.volume==0) {
            stereo[n]=stereo[n+1]=0;
            continue;
        }
        double left=0,right=0;
        for (int i=0;i<4;++i) {
            auto& r=rotors[i];
            r.speed+=.006*(input.speeds[i]-r.speed);
            r.roughness+=.003*(input.wake[i]/maxWake-r.roughness);
            // Filtered broadband air noise, with extra flutter in disturbed flow.
            const double white=noise();
            r.rumble+=.036*(white-r.rumble);
            r.hiss+=.39*(white-r.hiss);
            r.wander+=.001*(white-r.wander);
            const double flutter=1.+r.wander*(.24+1.45*r.roughness);
            r.phase+=r.speed*(referenceRpm/60)/rate*flutter;
            r.phase-=std::floor(r.phase);
            const double shaft=tau*r.phase;
            const double blade=shaft*blades;
            const double tone=.26*std::sin(shaft)+.42*std::sin(blade)+
                .14*std::sin(2*blade+.5)+.085*std::sin(7*shaft)+.055*std::sin(3*blade);
            const double air=(r.hiss-r.rumble)*(.48+.55*r.roughness)
                +r.rumble*(1.35+3.*r.roughness);
            const double signal=r.speed*(.6+.4*r.speed)*
                (tone*(1.+r.rumble*(.45+1.5*r.roughness))+air);
            // Motors 1 and 2 are on the right of the camera.
            left+=signal*(i<2 ? .64 : 1.);
            right+=signal*(i<2 ? 1. : .64);
        }
        stereo[n]=float(std::tanh(left*gain*.30));
        stereo[n+1]=float(std::tanh(right*gain*.30));
    }
}
}
