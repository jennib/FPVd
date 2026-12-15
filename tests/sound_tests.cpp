#include "motor_sound.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <numbers>
#include <string_view>

using namespace fpvd;
namespace {
void check(bool ok,const char* what) {
    if (!ok) { std::cerr<<"FAILED: "<<what<<'\n'; std::exit(1); }
}
double energy(std::span<const float> samples,int channel) {
    double sum=0;
    for (std::size_t i=channel;i<samples.size();i+=2) sum+=samples[i]*samples[i];
    return sum;
}
double tone(std::span<const float> samples,double hz) {
    double a=0,b=0;
    for (std::size_t i=1;i<samples.size();i+=2) {
        const double angle=2*std::numbers::pi*hz*double(i/2)/MotorSound::rate;
        a+=samples[i]*std::cos(angle);
        b+=samples[i]*std::sin(angle);
    }
    return std::hypot(a,b);
}

void preview() {
    // Generate a WAV from an actual simulated takeoff, turn and throttle cut.
    Quad q;
    MotorSound audio;
    std::ofstream wav("motor-preview.wav",std::ios::binary);
    const auto word=[&](unsigned number,int bytes) {
        for (int i=0;i<bytes;++i) wav.put(char((number>>(i*8))&255));
    };
    constexpr unsigned duration=5000,frames=MotorSound::rate/1000;
    constexpr unsigned length=duration*frames*4;
    wav<<"RIFF"; word(length+36,4); wav<<"WAVEfmt "; word(16,4);
    word(1,2); word(2,2); word(MotorSound::rate,4); word(MotorSound::rate*4,4);
    word(4,2); word(16,2); wav<<"data"; word(length,4);
    for (unsigned ms=0;ms<duration;++ms) {
        Sticks s{ms<1100 ? .85 : .5,0,0,ms>=1400 && ms<2200 ? .7 : 0,true};
        if (ms>=2600 && ms<3400) s={.075};
        if (ms>=3400 && ms<3900) s={.35};
        q.step(s);
        check(!q.crashed,"preview trajectory");
        std::array<float,frames*2> buffer;
        audio.render({q.motors,q.wakeLoss,ms<4950 ? .5 : 0},buffer);
        for (float x:buffer) word(unsigned(std::lround(x*32767)),2);
    }
    wav.close();
    check(bool(wav),"WAV output");
}
}
int main(int argc,char** argv) {
    const SoundInput state{{0,.25,.75,1},{0,.05,.1,.22},.5};
    const auto copy=SoundInput::unpack(state.pack());
    for (int i=0;i<4;++i) {
        check(std::abs(copy.speeds[i]-state.speeds[i])<.0005,"speed message");
        check(std::abs(copy.wake[i]-state.wake[i])<.008,"wake message");
    }
    check(std::abs(copy.volume-state.volume)<.002,"volume message");
    std::vector<float> data(MotorSound::rate/2);
    MotorSound synth;
    synth.render({},data);
    check(energy(data,0)+energy(data,1)==0,"silent start");
    for (int i=0;i<4;++i) {
        SoundInput one;
        one.volume=.6;
        one.speeds[i]=.4;
        synth=MotorSound{};
        synth.render(one,data);
        double left=energy(data,0),right=energy(data,1);
        check(i<2 ? right>left*2 : left>right*2,"stereo rotor placement");
    }
    SoundInput motor{{.4},{},.6};
    synth=MotorSound{};
    synth.render(motor,data);
    // At 40% speed 1080 Hz is also the second harmonic (nominally 1/3
    // of the fundamental). Allow for broadband noise and pitch variation.
    const auto ratio=tone(data,540)/tone(data,1080);
    check(ratio>2 && ratio<4,"blade tone and second harmonic at 40 percent");
    motor.speeds[0]=.8;
    synth.render(motor,data);
    check(tone(data,1080)>4*tone(data,540),"blade tone at 80 percent");
    motor.volume=0;
    synth.render(motor,data);
    check(energy(std::span(data).subspan(600),0)==0,"mute ramp");
    synth=MotorSound{};
    synth.render({{1,1,1,1},{},1},data);
    const auto clean=energy(data,0)+energy(data,1);
    synth=MotorSound{};
    synth.render({{1,1,1,1},{.22,.22,.22,.22},1},data);
    check(energy(data,0)+energy(data,1)>clean*1.2,"wake noise at fixed rotor speeds");
    for (float x:data) check(std::isfinite(x) && std::abs(x)<=1,"level bound");
    if (argc==2 && std::string_view(argv[1])=="--preview") preview();
    std::cout<<"Motor audio checks passed\n";
}
