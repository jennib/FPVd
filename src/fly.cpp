#include "audio.hpp"
#include "radio.hpp"
#include "view.hpp"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

namespace {
using namespace fpvd;
using namespace std::chrono;
struct Session {
    std::mutex lock;
    Screen screen;
    Audio audio;
    Quad model;
    std::array<bool,256> held{};
    std::vector<Radio> radios;
    Mapping mapping=defaultMapping;
    std::filesystem::path rateFile;
    int device=-1;
    std::vector<BYTE> packet;
    bool received{};
    double manual{};
    double peakLoss{};
    struct Record {
        unsigned ms,late;
        Sticks sticks;
        FlightState q;
    };
    // Fixed storage keeps allocations and file I/O out of the simulation loop.
    std::vector<Record> history = std::vector<Record>(6000);
    std::size_t records{};

    void save(const std::filesystem::path& folder) {
        if (!records) { screen.notice=L"No samples to save yet."; return; }
        pause();
        const auto id=std::to_wstring(duration_cast<microseconds>(
            system_clock::now().time_since_epoch()).count());
        std::error_code ec;
        std::filesystem::create_directories(folder,ec);
        std::ofstream out(folder/(L"flight-"+id+L".csv"));
        out.precision(10);
        out<<"time_ms,late_steps,trainer,throttle,roll,pitch,yaw,x_m,y_m,height_m,"
             "vx,vy,vz_down,qw,qx,qy,qz,roll_rad_s,pitch_rad_s,yaw_rad_s,"
             "volts,m1,m2,m3,m4,gates,crash,ground_enabled,wake_enabled,"
             "ground1,ground2,ground3,ground4,wake1,wake2,wake3,wake4,drop_test,"
             "wind_mode,wind_toward_deg,wind_seed,wind_x_mps,wind_y_mps,air_speed_mps,"
             "target_roll_rad_s,target_pitch_rad_s,target_yaw_rad_s,"
             "roll_center_dps,roll_max_dps,roll_expo_pct,pitch_center_dps,pitch_max_dps,"
             "pitch_expo_pct,yaw_center_dps,yaw_max_dps,yaw_expo_pct\n";
        for (auto i=records-std::min(records,history.size());i<records;++i) {
            const auto& [ms,late,s,q]=history[i%history.size()];
            auto vec=[&](Vec v){out<<','<<v.x<<','<<v.y<<','<<v.z;};
            out<<ms<<','<<late<<','<<s.assist<<','<<s.throttle<<','<<s.roll<<','
               <<s.pitch<<','<<s.yaw;
            vec({q.position.x,q.position.y,-q.position.z});
            vec(q.velocity);
            out<<','<<q.attitude.w;
            vec(q.attitude.v);
            vec(q.rates);
            out<<','<<q.voltage;
            for (auto m:q.motors) out<<','<<m;
            out<<','<<q.passed<<','<<q.crashed<<','<<q.groundEffect<<','<<q.propwash;
            for (auto v:q.groundGain) out<<','<<v;
            for (auto v:q.wakeLoss) out<<','<<v;
            out<<','<<screen.dropTest<<','<<int(q.weather.mode)<<','<<q.weather.heading
               <<','<<q.weather.seed<<','<<q.wind.x<<','<<q.wind.y
               <<','<<(q.velocity-q.wind).norm();
            vec(q.targetRates);
            for (const auto& r:q.profile) out<<','<<r.center<<','<<r.maximum<<','<<r.expo;
            out<<'\n';
        }
        out.close();
        screen.notice=out ? L"Saved flights / flight-"+id+L".csv" : L"Cannot write flight log.";
    }

    SoundInput soundInput() const {
        const bool live=screen.running && !screen.paused && !screen.quad.crashed && !screen.muted;
        return {screen.quad.motors,screen.quad.wakeLoss,live ? screen.volume*.01 : 0.};
    }
    void loadRates() {
        std::ifstream file(rateFile);
        std::error_code ec;
        if (!file && !std::filesystem::exists(rateFile,ec) && !ec) return;
        RateProfile profile{};
        for (auto& rate:profile) {
            if (!(file>>rate.center>>rate.maximum>>rate.expo) || !rate.valid()) {
                screen.notice=L"Cannot read rates.txt. Using current rates.";
                return;
            }
        }
        file>>std::ws;
        if (!file.eof() || file.bad()) {
            screen.notice=L"Unexpected data in rates.txt. Using current rates.";
            return;
        }
        screen.quad.profile=model.profile=profile;
    }
    bool storeRates() const {
        if (rateFile.empty()) return false;
        auto temp=rateFile;
        temp+=L"."+std::to_wstring(GetCurrentProcessId())+L".tmp";
        std::ofstream file(temp);
        if (!file) return false;
        for (const auto& r:screen.editor.draft)
            file<<r.center<<' '<<r.maximum<<' '<<r.expo<<'\n';
        file.close();
        if (file && MoveFileEx(temp.c_str(),rateFile.c_str(),MOVEFILE_REPLACE_EXISTING)) return true;
        DeleteFile(temp.c_str());
        return false;
    }
    void editRates(unsigned key) {
        auto& e=screen.editor;
        if (key==VK_ESCAPE || key==VK_F4) { e={}; return; }
        if (key==VK_RETURN) {
            if (!storeRates()) { e.error=L"Cannot save rates.txt. Check folder access."; return; }
            screen.quad.profile=model.profile=e.draft;
            screen.notice=L"Acro rates saved. "+std::wstring(screen.assist ?
                L"Press M to switch to Acro." : L"Space to start.");
            e={};
            return;
        }
        if (key==VK_TAB) e.axis=(e.axis+1)%3;
        if (key==VK_UP || key==VK_DOWN) e.field=(e.field+(key==VK_UP ? 2 : 1))%3;
        if (key==VK_BACK) e.draft={};
        if (key!=VK_LEFT && key!=VK_RIGHT) return;
        auto& r=e.draft[e.axis];
        const int step=(key==VK_LEFT ? -1 : 1)*(held[VK_SHIFT] ? 10 : 1);
        if (e.field==0) r.center=std::clamp(r.center+10*step,0,r.maximum);
        if (e.field==1) r.maximum=std::clamp(r.maximum+10*step,r.center,2000);
        if (e.field==2) r.expo=std::clamp(r.expo+step,0,100);
    }
    void reset() {
        held={};
        manual=0;
        records=0;
        peakLoss=0;
        screen.dropTest=false;
        screen.editor={};
        screen.running=screen.paused=screen.help=false;
        screen.notice.clear();
        model={};
        model.profile=screen.quad.profile;
        model.groundEffect=screen.quad.groundEffect;
        model.propwash=screen.quad.propwash;
        model.weather=screen.quad.weather;
        model.wind=model.weather.sample(model.position,0.);
        screen.quad=model;
        screen.elapsed=screen.late=0;
        screen.sticks={};
        audio.publish(soundInput());
    }
    void select(int index) {
        reset();
        device=index;
        received=false;
        screen.radio=device>=0;
        screen.assist=!screen.radio;
        screen.device=screen.radio ? radios[device].name : L"KEYBOARD";
    }
    void scan() {
        radios=devices();
        select(-1);
    }
    void receive(HRAWINPUT handle) {
        if (device<0) return;
        UINT bytes{};
        if (GetRawInputData(handle,RID_INPUT,nullptr,&bytes,sizeof(RAWINPUTHEADER))!=0 ||
            bytes<sizeof(RAWINPUTHEADER)) return;
        packet.resize(bytes);
        if (GetRawInputData(handle,RID_INPUT,packet.data(),&bytes,sizeof(RAWINPUTHEADER))!=bytes)
            return;
        auto* event=reinterpret_cast<RAWINPUT*>(packet.data());
        auto& radio=radios[device];
        if (event->header.dwType!=RIM_TYPEHID || event->header.hDevice!=radio.device) return;
        auto& hid=event->data.hid;
        for (DWORD i=0;i<hid.dwCount;++i)
            received |= radio.decode(reinterpret_cast<char*>(hid.bRawData+i*hid.dwSizeHid),
                                     hid.dwSizeHid);
    }
    void pause() {
        held={};
        if (screen.running) screen.paused=true;
        audio.publish(soundInput());
    }
    void press(unsigned key) {
        if (key>=held.size()) return;
        if (screen.editor.open) {
            if (key==VK_SHIFT) held[key]=true;
            editRates(key);
            return;
        }
        held[key]=true;
        if (key=='R') { reset(); return; }
        if (key=='V' || key==VK_PRIOR || key==VK_NEXT) {
            if (key=='V') screen.muted=!screen.muted;
            else {
                screen.volume=std::clamp(screen.volume+(key==VK_PRIOR ? 10 : -10),0,100);
                screen.muted=false;
            }
            audio.publish(soundInput());
            return;
        }
        if (key==VK_F3) { screen.diagnostics=!screen.diagnostics; return; }
        if (key==VK_F5) {
            wchar_t exe[MAX_PATH]{};
            if (GetModuleFileName(nullptr,exe,MAX_PATH)<MAX_PATH) {
                screen.help=false;
                save(std::filesystem::path(exe).parent_path()/L"flights");
            }
            return;
        }
        if (key==VK_F1) { pause(); screen.help=!screen.help; return; }
        if (screen.help || screen.quad.crashed) return;
        if (key==VK_F4 && !screen.running) {
            held={};
            screen.editor.open=true;
            screen.editor.draft=model.profile;
            return;
        }
        if (key==VK_F6 && !screen.running) {
            reset();
            DropTest::prepare(model);
            screen.quad=model;
            screen.dropTest=screen.diagnostics=screen.running=true;
            return;
        }
        if (key==VK_SPACE) {
            if (screen.dropTest && screen.elapsed>=DropTest::durationMs) return;
            if (device>=0 && !screen.running &&
                (!received || mapInput(radios[device].state,mapping).throttle>.08)) {
                screen.notice=L"Move radio sticks and lower throttle. Check radio mapping in README.";
                return;
            }
            if (screen.running && !screen.paused) pause();
            else { screen.running=true; screen.paused=false; screen.notice.clear(); }
        }
        if (!screen.running) {
            auto& wind=model.weather;
            if (key==VK_F2) wind.mode=Wind::Mode((int(wind.mode)+1)%3);
            if (key==VK_OEM_COMMA) wind.heading=(wind.heading+315)%360;
            if (key==VK_OEM_PERIOD) wind.heading=(wind.heading+45)%360;
            if (key=='N') wind.seed=wind.seed%999+1;
            model.wind=wind.sample(model.position,0.);
            screen.quad=model;
            if (key=='G') screen.quad.groundEffect=model.groundEffect=!model.groundEffect;
            if (key=='P') screen.quad.propwash=model.propwash=!model.propwash;
            if (key=='M' && !screen.radio) screen.assist=!screen.assist;
            if (key==VK_TAB) {
                select(device+1<int(radios.size()) ? device+1 : -1);
                if (radios.empty()) screen.notice=L"No radio detected. Connect in USB joystick mode.";
            }
        }
        if (key=='H') manual=.157;
        if (key==VK_OEM_4 || key==VK_OEM_6)
            screen.tilt=std::clamp(screen.tilt+(key==VK_OEM_4 ? -5 : 5),0,60);
        if (key==VK_OEM_MINUS || key==VK_OEM_PLUS)
            screen.fov=std::clamp(screen.fov+(key==VK_OEM_MINUS ? -5 : 5),70,140);
    }
    Sticks controls() {
        if (device>=0) return mapInput(radios[device].state,mapping);
        auto input=[&](int plus,int minus){return double(held[plus])-double(held[minus]);};
        const auto climb=input('W','S');
        double throttle=.5+climb*.5;
        if (!screen.assist) {
            manual=std::clamp(manual+climb*.40*Quad::dt,0.,1.);
            throttle=manual;
        }
        const auto scale=screen.assist ? .78 : .22;
        return {throttle,scale*input(VK_RIGHT,VK_LEFT),scale*input(VK_DOWN,VK_UP),
                (screen.assist ? 1. : .32)*input('D','A'),screen.assist};
    }
    void step() {
        screen.sticks=screen.dropTest ? DropTest::command(screen.elapsed) : controls();
        model.step(screen.sticks);
        screen.quad=model;
        audio.publish(soundInput());
        ++screen.elapsed;
        if (screen.dropTest) {
            for (double loss:model.wakeLoss) peakLoss=std::max(peakLoss,loss);
            if (screen.elapsed==DropTest::durationMs) {
                pause();
                wchar_t result[128];
                swprintf_s(result,L"Peak wash   %.1f%%     /     Height   %.2f m     /     Right drift   %+.2f m",
                           100*peakLoss,-model.position.z-Quad::radius,model.position.y);
                screen.notice=result;
            }
        }
        if (screen.elapsed%10==0 || screen.quad.crashed) {
            history[records%history.size()]={screen.elapsed,screen.late,screen.sticks,screen.quad};
            ++records;
        }
    }
    void run(std::stop_token stop) {
        // Fixed simulation time independent of presentation. Bound the catch-up
        // interval after a debugger stop or system suspend.
        HANDLE timer=CreateWaitableTimerEx(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                           TIMER_ALL_ACCESS);
        auto next=steady_clock::now();
        while (!stop.stop_requested()) {
            const auto now=steady_clock::now();
            if (now<next) {
                LARGE_INTEGER delay{};
                delay.QuadPart=-std::max(1LL,duration_cast<nanoseconds>(next-now).count()/100);
                if (timer && SetWaitableTimer(timer,&delay,0,nullptr,nullptr,FALSE))
                    WaitForSingleObject(timer,10);
                else std::this_thread::sleep_until(next);
                continue;
            }
            std::lock_guard guard(lock);
            if (!screen.running || screen.paused || screen.quad.crashed) {
                next=now+4ms;
                continue;
            }
            if (now-next>100ms) {
                pause();
                screen.notice=L"Long scheduling gap. Simulation paused.";
                continue;
            }
            if (now-next>=1ms) ++screen.late;
            step();
            next+=1ms;
        }
        if (timer) CloseHandle(timer);
    }
};

LRESULT CALLBACK handle(HWND window,UINT msg,WPARAM w,LPARAM l) {
    auto* app=reinterpret_cast<Session*>(GetWindowLongPtr(window,GWLP_USERDATA));
    if (msg==WM_NCCREATE) {
        app=static_cast<Session*>(reinterpret_cast<CREATESTRUCT*>(l)->lpCreateParams);
        SetWindowLongPtr(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(app));
    }
    if (!app) return DefWindowProc(window,msg,w,l);
    if (msg==WM_DESTROY) { PostQuitMessage(0); return 0; }
    if (msg==WM_KEYDOWN && w==VK_ESCAPE && !app->screen.editor.open) {
        if (!(l & (1LL<<30))) DestroyWindow(window);
        return 0;
    }
    {
        std::lock_guard guard(app->lock);
        switch (msg) {
            case WM_KILLFOCUS: app->pause(); return 0;
            case WM_INPUT_DEVICE_CHANGE: app->scan(); return 0;
            case WM_INPUT: app->receive(reinterpret_cast<HRAWINPUT>(l)); break;
            case WM_LBUTTONDOWN: {
                RECT area{};
                GetClientRect(window,&area);
                const auto key=app->screen.editor.click(short(LOWORD(l)),short(HIWORD(l)),
                                                        area.right,area.bottom);
                if (key) app->editRates(key);
                return 0;
            }
            case WM_KEYDOWN:
                if (!(l & (1LL<<30)) || (app->screen.editor.open && (w==VK_LEFT || w==VK_RIGHT)))
                    app->press(unsigned(w));
                return 0;
            case WM_KEYUP: if (w<256) app->held[w]=false; return 0;
            case WM_ERASEBKGND: return 1;
        }
    }
    return DefWindowProc(window,msg,w,l);
}

void loadMapping(Session& app) {
    wchar_t exe[MAX_PATH]{};
    if (GetModuleFileName(nullptr,exe,MAX_PATH)>=MAX_PATH) return;
    app.rateFile=std::filesystem::path(exe).parent_path()/L"rates.txt";
    std::ifstream file(app.rateFile.parent_path()/L"radio.txt");
    if (!file) return;
    bool seen[9]{};
    for (int& channel : app.mapping) {
        if (!(file>>channel) || channel==0 || channel>8 || channel< -8 || seen[std::abs(channel)])
            throw std::runtime_error("radio.txt needs four unique axes from 1 to 8, optionally negative.");
        seen[std::abs(channel)]=true;
    }
}
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR args,int show) {
    const bool smoke=std::wstring_view(args)==L"--smoke";
    SetProcessDPIAware();
    try {
        Session app;
        if (std::wstring_view(args)==L"--audio-check") {
            std::jthread sound([&](std::stop_token stop) {app.audio.run(stop);});
            for (int n=0;n<100 && !app.audio.available();++n) std::this_thread::sleep_for(20ms);
            return app.audio.available() ? 0 : 13;
        }
        WNDCLASS cls{};
        cls.hInstance=instance;
        cls.lpszClassName=L"FPVd.Flight";
        cls.lpfnWndProc=handle;
        cls.hCursor=LoadCursor(nullptr,IDC_ARROW);
        if (!RegisterClass(&cls)) return 1;
        RECT size{0,0,1280,720};
        AdjustWindowRect(&size,WS_OVERLAPPEDWINDOW,FALSE);
        const int width=smoke ? size.right-size.left :
            std::min(int(size.right-size.left),GetSystemMetrics(SM_CXSCREEN)-60);
        const int height=smoke ? size.bottom-size.top :
            std::min(int(size.bottom-size.top),GetSystemMetrics(SM_CYSCREEN)-100);
        HWND window=CreateWindow(cls.lpszClassName,L"FPVd   /   South Field   /   Rates",WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT,CW_USEDEFAULT,width,height,nullptr,nullptr,instance,&app);
        if (!window) return 2;
        View view(window,smoke);
        if (smoke) {
            view.draw(app.screen);
            app.press(VK_SPACE); app.press('W');
            for (int i=0;i<650;++i) app.step();
            if (app.screen.quad.position.z> -1 || app.screen.quad.crashed) return 3;
            if (app.soundInput().volume<=0 || app.soundInput().speeds!=app.model.motors) return 14;
            app.press('V');
            if (app.soundInput().volume!=0) return 15;
            app.press(VK_NEXT);
            if (app.screen.volume!=30 || app.soundInput().volume<=0) return 16;
            SendMessage(window,WM_KILLFOCUS,0,0);
            if (app.soundInput().volume!=0 || !app.screen.paused) return 17;
            app.press(VK_SPACE);
            view.draw(app.screen,true);
            app.press(VK_F3);
            view.draw(app.screen);
            app.save("test-output");
            if (!app.screen.paused || app.records!=65 ||
                !app.screen.notice.starts_with(L"Saved")) return 6;
            app.press('R');
            if (app.screen.running || !app.screen.quad.grounded) return 4;
            if (app.screen.volume!=30 || app.soundInput().volume!=0) return 18;
            app.press(VK_PRIOR);
            if (app.screen.volume!=40) return 19;
            app.press('P');
            app.press(VK_F6);
            for (unsigned i=0;i<DropTest::durationMs;++i) app.step();
            if (!app.screen.paused || app.peakLoss!=0) return 7;
            app.press('R');
            if (app.model.propwash || app.screen.dropTest) return 8;
            app.press('P');
            app.press(VK_F6);
            for (unsigned i=0;i<DropTest::durationMs;++i) app.step();
            view.draw(app.screen);
            if (!app.screen.paused || app.peakLoss<=0 || app.model.crashed) return 9;
            app.press('R');
            app.press(VK_F2); app.press(VK_F2);
            app.press(VK_OEM_COMMA); app.press(VK_OEM_PERIOD);
            app.press('N');
            app.press('R');
            if (app.model.weather.mode!=Wind::Mode::Gusts || app.model.weather.seed!=2 ||
                app.model.weather.heading!=90) return 10;
            app.press(VK_F6);
            for (unsigned i=0;i<DropTest::durationMs;++i) app.step();
            if (app.model.position.y<=0 || app.model.crashed) return 11;
            view.draw(app.screen,true);
            app.save("test-output");
            if (!app.screen.notice.starts_with(L"Saved")) return 12;
            app.press(VK_F4);
            if (app.screen.editor.open) return 20;
            app.press('R');
            app.rateFile=L"test-output/rates-smoke.txt";
            app.press(VK_F4);
            app.press(VK_SPACE);
            if (!app.screen.editor.open || app.screen.running) return 21;
            app.press(VK_DOWN); app.press(VK_RIGHT);
            SendMessage(window,WM_KEYDOWN,VK_ESCAPE,0);
            if (app.screen.editor.open || app.model.profile!=RateProfile{}) return 22;
            app.press('M');
            app.press(VK_F4); app.press(VK_DOWN);
            app.press(VK_SHIFT); app.press(VK_RIGHT); app.press(VK_DOWN);
            for (int i=0;i<5;++i) app.press(VK_RIGHT);
            SendMessage(window,WM_KEYUP,VK_SHIFT,0);
            view.draw(app.screen,true);
            // Exercise the same controls using client-space mouse events.
            SendMessage(window,WM_LBUTTONDOWN,0,MAKELPARAM(379,189));
            SendMessage(window,WM_LBUTTONDOWN,0,MAKELPARAM(564,406));
            SendMessage(window,WM_LBUTTONDOWN,0,MAKELPARAM(993,596));
            const RateProfile custom{ActualRate{70,770,50},ActualRate{70,670,1},ActualRate{}};
            if (app.screen.editor.open || app.model.profile!=custom) return 23;
            app.press('R');
            if (app.model.profile!=custom) return 24;
            app.model.profile={};
            app.loadRates();
            if (app.model.profile!=custom) return 25;
            app.press(VK_SPACE); app.press(VK_RIGHT);
            for (int i=0;i<20;++i) app.step();
            if (app.model.targetRates.x<=0 || app.model.targetRates.y!=0) return 26;
            app.save("test-output");
            app.press('R');
            std::ofstream(app.rateFile)<<"10 20 0\n20 10 0\n70 670 0\n";
            app.loadRates();
            if (app.model.profile!=custom || app.screen.notice.empty()) return 27;
            app.press(VK_F4); app.press(VK_BACK); app.press(VK_RETURN);
            if (app.model.profile!=RateProfile{}) return 28;
            app.press(VK_F4); app.press(VK_TAB);
            if (app.screen.editor.axis!=1) return 29;
            if (app.screen.editor.click(650,610,1100,800)!=VK_ESCAPE) return 30;
            return 0;
        }
        loadMapping(app);
        app.scan();
        app.loadRates();
        if (!registerRadios(window)) app.screen.notice=L"USB unavailable. Using keyboard.";
        ShowWindow(window,show);
        std::jthread sound([&](std::stop_token stop) {app.audio.run(stop);});
        std::jthread physics([&](std::stop_token stop) {app.run(stop);});
        MSG msg{};
        int fps=0,frames=0;
        auto mark=steady_clock::now();
        for (;;) {
            while (PeekMessage(&msg,nullptr,0,0,PM_REMOVE)) {
                if (msg.message==WM_QUIT) return 0;
                TranslateMessage(&msg);
                DispatchMessage(&msg);
            }
            if (IsIconic(window)) { WaitMessage(); continue; }
            Screen copy;
            {
                std::lock_guard guard(app.lock);
                copy=app.screen;
                if (copy.radio && !copy.running) copy.sticks=app.controls();
            }
            copy.fps=fps;
            copy.soundReady=app.audio.available();
            view.draw(copy);
            ++frames;
            const auto now=steady_clock::now();
            if (now-mark>=500ms) {
                fps=int(frames/duration<double>(now-mark).count()+.5);
                frames=0;
                mark=now;
            }
            if (!copy.running || copy.paused || copy.quad.crashed)
                MsgWaitForMultipleObjects(0,nullptr,FALSE,30,QS_ALLINPUT);
        }
    } catch (const std::exception& e) {
        if (smoke) std::ofstream("flight-error.txt")<<e.what();
        else MessageBoxA(nullptr,e.what(),"FPVd Flight",MB_ICONERROR);
        return 5;
    }
}
