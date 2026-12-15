#pragma once
#include "capture.hpp"
#include <windows.h>
#include <hidsdi.h>
#include <string>

namespace fpvd {
struct Radio {
    HANDLE device{};
    std::wstring name;
    std::vector<BYTE> descriptor;
    std::vector<HIDP_VALUE_CAPS> caps;
    Axes state{};
    bool decode(char* report, ULONG size);
};
std::vector<Radio> devices();
bool registerRadios(HWND window);
}
