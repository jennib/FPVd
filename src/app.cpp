#include "radio.hpp"
#include "msp.hpp"
#include <commdlg.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <string>

namespace {
using namespace fpvd;
using namespace std::chrono;
namespace fs = std::filesystem;

Micros now() { return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count(); }
std::wstring ms(Micros t) {
    wchar_t text[48];
    swprintf_s(text, L"%.2f", double(t) / 1000.);
    return text;
}

constexpr auto background = RGB(12,18,26), panel = RGB(22,31,43);
constexpr auto ink = RGB(236,242,249), muted = RGB(151,172,191);
constexpr auto accent = RGB(78,224,194), rule = RGB(49,65,81);
constexpr auto amber = RGB(255,182,92), blue = RGB(124,177,255);
constexpr wchar_t const* labels[] = {L"X", L"Y", L"Z", L"Rx", L"Ry", L"Rz", L"Slider", L"Dial"};
constexpr wchar_t const* actions[] = {L"D   Device", L"R   Record", L"P   Replay",
                                       L"O   Open CSV", L"B   Probe", L"C   Clear"};
constexpr unsigned keys[] = {'D','R','P','O','B','C'};

// Paint into a persistent back buffer. Timing ends when BitBlt returns.
struct Canvas {
    HDC dc = CreateCompatibleDC(nullptr);
    HBITMAP bitmap{};
    HGDIOBJ original = GetCurrentObject(dc, OBJ_BITMAP);
    HFONT body{}, label{}, title{}, value{}, number{};
    int w{}, h{};
    ~Canvas() { clear(); DeleteDC(dc); }
    void clear() {
        SelectObject(dc, original);
        if (bitmap) DeleteObject(bitmap);
        for (auto font : {body, label, title, value, number}) if (font) DeleteObject(font);
    }
    int x(int i) const { return MulDiv(i,w,960); }
    int y(int i) const { return MulDiv(i,h,630); }
    void size(HDC target, int width, int height) {
        if (w == width && h == height) return;
        clear();
        w = width;
        h = height;
        bitmap = CreateCompatibleBitmap(target,w,h);
        SelectObject(dc, bitmap);
        SetBkMode(dc,TRANSPARENT);
        auto font = [&](int points, int weight, const wchar_t* family) {
            return CreateFont(-std::min(x(points),y(points)),0,0,0,weight,FALSE,FALSE,FALSE,
                DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,
                DEFAULT_PITCH,family);
        };
        body = font(17,500,L"Segoe UI");
        label = font(14,600,L"Segoe UI");
        title = font(29,700,L"Segoe UI");
        value = font(29,600,L"Consolas");
        number = font(16,500,L"Consolas");
    }
    void box(int l,int t,int r,int b,COLORREF color) {
        RECT rect{x(l),y(t),x(r),y(b)};
        SetDCBrushColor(dc,color);
        FillRect(dc,&rect,static_cast<HBRUSH>(GetStockObject(DC_BRUSH)));
    }
    void text(int l,int t,int r,int b,const std::wstring& str,HFONT font,
              COLORREF color=ink,UINT align=DT_LEFT) {
        RECT rect{x(l),y(t),x(r),y(b)};
        const auto old = SelectObject(dc,font);
        SetTextColor(dc,color);
        DrawText(dc,str.c_str(),-1,&rect,DT_VCENTER|DT_SINGLELINE|DT_NOPREFIX|DT_END_ELLIPSIS|align);
        SelectObject(dc,old);
    }
};

struct Frame {
    Micros dispatch;
    Micros elapsed;
    unsigned reports;
    bool marker;
};

struct Lab {
    HWND window{};
    Canvas g;
    std::vector<Radio> radios;
    int selected = -1;
    unsigned axis = 0;
    Axes input{};
    std::vector<BYTE> packet;
    std::vector<Sample> samples;
    std::vector<Frame> frames;
    std::vector<Micros> recent;
    std::size_t cursor{};
    unsigned pending{}, total{}, paints{};
    bool recording{}, playing{}, marker{}, smoke{};
    Micros start{}, last{}, lastStats{}, first{};
    Stats stats;
    std::future<Probe> probe;
    std::wstring message = L"Press Space for a test pulse, or move the selected radio axis.";
    std::wstring sitl = L"Ready to probe";
    std::wstring source = L"Keyboard test";
    COLORREF sitlColor = muted;
    fs::path directory;

    void refresh() { InvalidateRect(window,nullptr,FALSE); }
    void resetStats() {
        recent.clear();
        total = pending = paints = 0;
        last = first = lastStats = 0;
        stats = {};
    }
    void choose(int index) {
        if (recording || playing) return;
        selected = index;
        input = {};
        marker = false;
        source = selected < 0 ? L"Keyboard test" : radios[selected].name;
        message = selected < 0 ? L"Hold Space to light the marker. Press R to record." :
            L"Move an axis past +50%. Press D to switch inputs.";
        resetStats();
        refresh();
    }
    void scan() {
        if (recording) stop();
        if (playing) playing = false;
        radios = devices();
        choose(radios.empty() || smoke ? -1 : 0);
    }
    void setInput(const Axes& values) {
        input = values;
        marker = input[axis] >= 500;
        refresh();
    }
    void sample(Micros t,const Axes& values) {
        if (playing) return;
        if (!total) first = t;
        last = t;
        ++total;
        ++pending;
        setInput(values);
        if (recording) {
            if (samples.size() >= maxSamples-1 || t-start >= maxDuration) stop();
            else samples.push_back({t-start,values});
        }
    }
    void raw(HRAWINPUT handle) {
        const auto t = now();
        if (selected < 0 || playing) return;
        UINT bytes{};
        if (GetRawInputData(handle,RID_INPUT,nullptr,&bytes,sizeof(RAWINPUTHEADER)) != 0 ||
            bytes < sizeof(RAWINPUTHEADER)) return;
        packet.resize(bytes);
        if (GetRawInputData(handle,RID_INPUT,packet.data(),&bytes,sizeof(RAWINPUTHEADER)) != bytes)
            return;
        auto* data = reinterpret_cast<RAWINPUT*>(packet.data());
        auto& radio = radios[selected];
        if (data->header.dwType != RIM_TYPEHID || data->header.hDevice != radio.device) return;
        const auto& hid = data->data.hid;
        for (DWORD i=0; i<hid.dwCount; ++i) {
            auto* report = reinterpret_cast<char*>(data->data.hid.bRawData + i*hid.dwSizeHid);
            if (radio.decode(report,hid.dwSizeHid)) sample(t,radio.state);
        }
    }
    void record() {
        resetStats();
        frames.clear();
        samples.clear();
        samples.reserve(maxSamples);
        frames.reserve(maxSamples);
        start = now();
        samples.push_back({0,input});
        recording = true;
        message = L"Recording " + source + L"   /   R to save in captures";
    }
    void stop() {
        recording = false;
        samples.push_back({std::min(now()-start,maxDuration),input});
        try {
            fs::create_directories(directory);
            const auto id = std::to_wstring(duration_cast<microseconds>(
                system_clock::now().time_since_epoch()).count());
            const auto stem = (selected < 0 ? L"keyboard-" : L"radio-") + id;
            std::ofstream file(directory/(stem+L".csv"));
            writeCapture(file,samples);
            file.close();
            std::ofstream timings(directory/(stem+L".frames.csv"));
            timings << "dispatch_us,dispatch_to_blit_us,reports,axis,marker\n";
            for (const auto& f : frames)
                timings << f.dispatch << ',' << f.elapsed << ',' << f.reports << ','
                        << axis+1 << ',' << f.marker << '\n';
            timings.close();
            if (!file || !timings) throw std::runtime_error("write failure");
            message = L"Saved captures / " + stem + L".csv and frame timings";
        } catch (const std::exception&) {
            message = L"Save failed. Check write access beside FPVd.exe. Replay is still available.";
        }
    }
    void play() {
        if (samples.empty()) { message = L"Record a run first or open an input CSV."; return; }
        resetStats();
        playing = true;
        cursor = 0;
        start = now();
        message = L"Replay at original speed   /   P to stop";
        tick();
    }
    void open() {
        wchar_t path[MAX_PATH]{};
        OPENFILENAME ofn{};
        ofn.lStructSize = sizeof(ofn);
        ofn.hwndOwner = window;
        ofn.lpstrFile = path;
        ofn.nMaxFile = MAX_PATH;
        ofn.lpstrInitialDir = directory.c_str();
        ofn.lpstrFilter = L"Input capture (*.csv)\0*.csv\0\0";
        ofn.Flags = OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR;
        if (!GetOpenFileName(&ofn)) return;
        try {
            if (fs::file_size(path) > 48*1024*1024) throw std::runtime_error("too large");
            std::ifstream file{fs::path(path)};
            samples = readCapture(file);
            play();
        } catch (const std::exception&) {
            message = L"Invalid input CSV. Choose a keyboard or radio file, not a .frames.csv file.";
        }
    }
    void key(unsigned k,bool down) {
        if (k == VK_SPACE && selected == -1 && !playing) {
            Axes test{};
            test[axis] = down ? 1000 : 0;
            sample(now(),test);
        }
        if (!down) return;
        if (k == 'B' && !probe.valid()) {
            sitl = L"Checking...";
            sitlColor = muted;
            probe = std::async(std::launch::async,[] { return probeBetaflight(); });
        } else if (playing) {
            if (k == 'P') { playing = false; message = L"Replay stopped"; setInput({}); }
        } else if (k == 'R') {
            if (recording) stop(); else record();
        } else if (!recording) {
            if (k == 'D') choose(selected+1 < int(radios.size()) ? selected+1 : -1);
            if (k == 'C') resetStats();
            if (k == 'O') open();
            if (k == 'P') play();
            if (k >= '1' && k <= '8') {
                axis = k-'1';
                setInput(input);
                resetStats();
            }
        }
        refresh();
    }
    void tick() {
        const auto t = now();
        if (probe.valid() && probe.wait_for(0ms) == std::future_status::ready) {
            auto result = probe.get();
            sitl.assign(result.detail.begin(),result.detail.end());
            sitlColor = result.connected ? accent : amber;
            refresh();
        }
        if (recording && t-start >= maxDuration) { stop(); refresh(); }
        if (playing) {
            auto end = fpvd::advance(samples,cursor,t-start);
            if (end > cursor) setInput(samples[end-1].axes);
            cursor = end;
            if (cursor == samples.size()) {
                playing = false;
                setInput(selected < 0 ? Axes{} : radios[selected].state);
                message = L"Replay complete   /   " + std::to_wstring(cursor) + L" samples";
            }
        }
        if (t-lastStats >= 250000) {
            lastStats = t;
            stats = summarize(recent);
            refresh();
        }
    }
    void paint(HDC dc);
};

void Lab::paint(HDC dc) {
    RECT rect{};
    GetClientRect(window,&rect);
    if (rect.right <= 0 || rect.bottom <= 0) return;
    g.size(dc,rect.right,rect.bottom);
    g.box(0,0,960,630,background);
    g.box(24,23,30,54,accent);
    g.text(43,12,155,63,L"FPVd",g.title);
    g.text(144,16,370,61,L"INPUT LAB    /    01",g.label,muted);
    const auto status = recording ? amber : playing ? blue : accent;
    g.text(360,16,803,61,playing ? L"Recorded input" : source,g.body,ink,DT_RIGHT);
    g.box(824,24,936,53,rule);
    g.text(824,24,936,53,recording ? L"RECORDING" : playing ? L"REPLAY" : L"LIVE",
           g.label,status,DT_CENTER);

    g.box(24,76,511,365,panel);
    g.text(44,86,255,119,L"INPUT CHANNELS",g.label);
    g.text(230,86,490,119,L"1 - 8    Select axis",g.label,muted,DT_RIGHT);
    for (unsigned i=0; i<input.size(); ++i) {
        const int y = 135+28*i;
        const auto color = axis == i ? accent : blue;
        g.text(44,y-12,68,y+12,std::to_wstring(i+1),g.number,axis == i ? accent : muted);
        g.text(72,y-12,130,y+12,labels[i],g.label,axis == i ? accent : ink);
        g.box(138,y-3,418,y+3,rule);
        const int p = 278 + input[i]*140/1000;
        g.box(std::min(p,278),y-3,std::max(p,278),y+3,color);
        g.box(277,y-7,279,y+7,muted);
        g.box(p-2,y-6,p+2,y+6,color);
        g.text(422,y-12,490,y+12,std::to_wstring(input[i]/10)+L"%",g.number,color,DT_RIGHT);
    }
    g.box(527,76,936,365,panel);
    g.text(546,86,756,119,L"OPTICAL MARKER",g.label);
    g.text(680,86,916,119,std::wstring(labels[axis])+L"   >=   +50%",g.number,accent,DT_RIGHT);
    g.box(547,123,916,321,marker ? RGB(255,255,255) : RGB(0,0,0));
    g.text(547,325,916,358,marker ? L"ON" : L"OFF",g.label,marker ? accent : muted,DT_CENTER);

    g.box(24,381,936,475,panel);
    const auto rate = total > 1 && last > first
        ? std::to_wstring(1000000LL*(total-1)/(last-first)) + L" Hz" : L"--";
    auto metric = [&](int n, const wchar_t* name, const std::wstring& v) {
        const int l = 44+n*226;
        if (n) g.box(l-15,399,l-14,458,rule);
        g.text(l,392,l+205,418,name,g.label,muted);
        g.text(l,419,l+205,464,v,g.value);
    };
    metric(0,L"MEAN HID RATE", selected < 0 || playing ? L"--" : rate);
    metric(1,playing ? L"REPLAY SAMPLES" : L"INPUTS / PAINTS",
           std::to_wstring(playing ? cursor : total)+L" / "+
           std::to_wstring(playing ? samples.size() : paints));
    metric(2,L"TO BLIT   /   P50",!lastStats || recent.empty() ? L"--" : ms(stats.median)+L" ms");
    metric(3,L"TO BLIT   /   P99",!lastStats || recent.empty() ? L"--" : ms(stats.p99)+L" ms");
    g.text(25,481,936,510,L"Software timing only     /     Latest input dispatch to GDI copy. "
           L"Excludes USB, queued input and display scanout.",g.label,muted);
    g.text(25,512,612,552,message,g.body);
    g.text(610,512,934,552,L"MSP   /   "+sitl,g.label,sitlColor,DT_RIGHT);
    for (int i=0;i<6;++i) {
        const int l = 24+i*154;
        g.box(l,568,l+142,609,i == 1 && recording ? amber : rule);
        const wchar_t* label = i == 1 && recording ? L"R   Save" :
                               i == 2 && playing ? L"P   Stop" : actions[i];
        g.text(l,568,l+142,609,label,g.body,i == 1 && recording ? background : ink,DT_CENTER);
    }
    if (BitBlt(dc,0,0,g.w,g.h,g.dc,0,0,SRCCOPY) && pending) {
        const auto elapsed = now()-last;
        if (recent.size() < 2048) recent.push_back(elapsed);
        else recent[paints%2048] = elapsed;
        if (recording) frames.push_back({last-start,elapsed,pending,marker});
        ++paints;
        pending = 0;
    }
}

LRESULT CALLBACK handle(HWND window,UINT msg,WPARAM w,LPARAM l) {
    auto* app = reinterpret_cast<Lab*>(GetWindowLongPtr(window,GWLP_USERDATA));
    if (msg == WM_NCCREATE) {
        app = static_cast<Lab*>(reinterpret_cast<CREATESTRUCT*>(l)->lpCreateParams);
        app->window = window;
        SetWindowLongPtr(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(app));
    }
    if (!app) return DefWindowProc(window,msg,w,l);
    switch (msg) {
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO*>(l)->ptMinTrackSize = {800,555};
        return 0;
    case WM_INPUT:
        app->raw(reinterpret_cast<HRAWINPUT>(l));
        break; // Foreground raw input requires DefWindowProc cleanup.
    case WM_INPUT_DEVICE_CHANGE: app->scan(); return 0;
    case WM_KILLFOCUS:
        if (app->selected < 0 && app->marker) app->key(VK_SPACE,false);
        if (app->recording) app->stop();
        return 0;
    case WM_KEYDOWN:
        if (!(l & (1LL << 30))) app->key(static_cast<unsigned>(w),true);
        return 0;
    case WM_KEYUP: app->key(static_cast<unsigned>(w),false); return 0;
    case WM_LBUTTONDOWN: {
        auto& g = app->g;
        const int x = LOWORD(l), y = HIWORD(l);
        if (y >= g.y(568) && y < g.y(609)) {
            for (int i=0;i<6;++i)
                if (x >= g.x(24+i*154) && x < g.x(166+i*154)) app->key(keys[i],true);
        }
        if (x >= g.x(24) && x <= g.x(511) && y >= g.y(121) && y < g.y(345))
            app->key('1'+(MulDiv(y,630,g.h)-121)/28,true);
        return 0;
    }
    case WM_TIMER: app->tick(); return 0;
    case WM_PAINT: {
        PAINTSTRUCT ps{};
        auto dc = BeginPaint(window,&ps);
        app->paint(dc);
        EndPaint(window,&ps);
        return 0;
    }
    case WM_DESTROY:
        if (app->recording) app->stop();
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProc(window,msg,w,l);
}

// Exercise the actual window procedure, drawing code and recorder without
// opening a visible window or requiring a connected controller.
int smokeTest(Lab& app) {
    const auto window = app.window;
    auto dc = GetDC(window);
    SendMessage(window,WM_KEYDOWN,'R',0);
    SendMessage(window,WM_KEYDOWN,VK_SPACE,0);
    app.paint(dc);
    bool ok = app.marker && GetPixel(app.g.dc,app.g.x(700),app.g.y(200)) == RGB(255,255,255);
    SendMessage(window,WM_KEYUP,VK_SPACE,0);
    app.paint(dc);
    ok &= !app.marker && GetPixel(app.g.dc,app.g.x(700),app.g.y(200)) == 0;
    SendMessage(window,WM_KEYDOWN,'R',0);
    ok &= app.frames.size() == 2 && app.samples.size() == 4 && app.message.starts_with(L"Saved");
    app.play();
    app.start -= maxDuration;
    app.tick();
    ok &= !app.playing && app.cursor == 4;
    ReleaseDC(window,dc);
    DestroyWindow(window);
    return ok ? 0 : 1;
}
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR args,int show) {
    SetProcessDPIAware();
    Lab app;
    app.smoke = std::wstring_view(args) == L"--smoke";
    wchar_t path[MAX_PATH]{};
    if (GetModuleFileName(nullptr,path,MAX_PATH) >= MAX_PATH) return 1;
    app.directory = fs::path(path).parent_path() / (app.smoke ? L"test-output" : L"captures");
    WNDCLASS cls{};
    cls.hInstance = instance;
    cls.lpfnWndProc = handle;
    cls.hCursor = LoadCursor(nullptr,IDC_ARROW);
    cls.lpszClassName = L"FPVd.InputLab";
    if (!RegisterClass(&cls)) return 1;
    RECT size{0,0,960,630};
    AdjustWindowRect(&size,WS_OVERLAPPEDWINDOW,FALSE);
    auto window = CreateWindow(cls.lpszClassName,L"FPVd   /   Input Lab",WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,CW_USEDEFAULT,size.right-size.left,size.bottom-size.top,
        nullptr,nullptr,instance,&app);
    if (!window) return 1;
    app.scan();
    if (app.smoke) return smokeTest(app);
    if (!registerRadios(window)) app.message = L"Raw input unavailable. Use D for keyboard test.";
    ShowWindow(window,show);
    SetTimer(window,1,10,nullptr);
    MSG msg{};
    while (GetMessage(&msg,nullptr,0,0) > 0) {
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }
    return 0;
}
