#include "flight.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <string_view>

// A repeatable assisted test pilot. Geometry, motors, controls and collision
// detection are shared with the interactive build. This is not flight data.
int main(int argc,char** argv) {
    using namespace fpvd;
    const bool csv=argc==2 && std::string_view(argv[1])=="--csv";
    if (argc>1 && !csv) { std::cerr<<"Usage: fpvd-flight-check [--csv]\n"; return 2; }
    if (csv) std::cout<<"time_ms,x_m,y_m,height_m,vx,vy,vz_down,roll_rad_s,pitch_rad_s,"
                        "yaw_rad_s,volts,m1,m2,m3,m4,gates,crash\n";
    Quad q;
    int tick=0;
    const auto start=std::chrono::steady_clock::now();
    for (;tick<21000 && !q.crashed;++tick) {
        double y=q.passed<int(gates.size()) ? gates[q.passed].y : 0;
        Sticks s{.5+std::clamp((2.+q.position.z)*.28,-.4,.4),
                 std::clamp((y-q.position.y)*.12,-.52,.52),
                 tick>=1200 && q.passed<int(gates.size()) ? -.65 : 0,0,true};
        q.step(s);
        if (csv && (tick%10==9 || q.crashed)) {
            std::cout<<tick+1<<','<<q.position.x<<','<<q.position.y<<','<<-q.position.z
                     <<','<<q.velocity.x<<','<<q.velocity.y<<','<<q.velocity.z
                     <<','<<q.rates.x<<','<<q.rates.y<<','<<q.rates.z<<','<<q.voltage;
            for (auto speed:q.motors) std::cout<<','<<speed;
            std::cout<<','<<q.passed<<','<<q.crashed<<'\n';
        }
    }
    const auto elapsed=std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-start).count();
    std::cerr<<tick<<" steps, "<<q.passed<<"/"<<gates.size()<<" gates, "
             <<(q.crashed ? "crashed" : "clear")<<", "<<elapsed<<" ms wall time\n";
    return (q.passed==int(gates.size()) && !q.crashed) ? 0 : 1;
}
