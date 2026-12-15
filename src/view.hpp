#pragma once
#include "flight.hpp"
#include <windows.h>
#include <memory>
#include <string>

namespace fpvd {
struct RateEditor {
    bool open{};
    int axis{},field{};
    RateProfile draft{};
    std::wstring error;
    // Returns the matching keyboard command for adjustments and actions.
    unsigned click(int px,int py,int width,int height);
};
struct Screen {
    FlightState quad;
    RateEditor editor;
    bool running{}, paused{}, assist=true, help{}, radio{}, diagnostics{};
    bool dropTest{};
    bool muted{}, soundReady{};
    int volume=40;
    int tilt=0, fov=100, fps=0;
    unsigned elapsed{}, late{};
    Sticks sticks{};
    std::wstring device=L"KEYBOARD", notice;
};
class View {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    View(HWND window,bool software);
    ~View();
    void draw(const Screen& screen,bool save=false);
};
}
