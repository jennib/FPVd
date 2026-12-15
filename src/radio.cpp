#include "radio.hpp"

namespace fpvd {
bool registerRadios(HWND window) {
    const RAWINPUTDEVICE requests[] = {
        {1, 4, RIDEV_DEVNOTIFY, window}, // joystick
        {1, 5, RIDEV_DEVNOTIFY, window}, // gamepad
        {1, 8, RIDEV_DEVNOTIFY, window}  // multi-axis controller
    };
    return RegisterRawInputDevices(requests, 3, sizeof(RAWINPUTDEVICE)) != FALSE;
}

std::vector<Radio> devices() {
    std::vector<Radio> radios;
    UINT n{};
    if (GetRawInputDeviceList(nullptr, &n, sizeof(RAWINPUTDEVICELIST)) != 0) return radios;
    std::vector<RAWINPUTDEVICELIST> list(n);
    const auto count = GetRawInputDeviceList(list.data(), &n, sizeof(RAWINPUTDEVICELIST));
    if (count == UINT(-1)) return radios;
    list.resize(count);
    for (const auto& item : list) {
        if (item.dwType != RIM_TYPEHID) continue;
        RID_DEVICE_INFO info{};
        UINT size = info.cbSize = sizeof(info);
        if (GetRawInputDeviceInfo(item.hDevice, RIDI_DEVICEINFO, &info, &size) == UINT(-1))
            continue;
        const auto& d = info.hid;
        if (d.usUsagePage != 1 || (d.usUsage != 4 && d.usUsage != 5 && d.usUsage != 8))
            continue;
        size = 0;
        if (GetRawInputDeviceInfo(item.hDevice, RIDI_PREPARSEDDATA, nullptr, &size) != 0 ||
            !size) continue;
        Radio radio;
        radio.device = item.hDevice;
        radio.descriptor.resize(size);
        if (GetRawInputDeviceInfo(item.hDevice, RIDI_PREPARSEDDATA,
                                  radio.descriptor.data(), &size) == UINT(-1)) continue;
        const auto desc = reinterpret_cast<PHIDP_PREPARSED_DATA>(radio.descriptor.data());
        HIDP_CAPS caps{};
        if (HidP_GetCaps(desc, &caps) != HIDP_STATUS_SUCCESS || !caps.NumberInputValueCaps)
            continue;
        radio.caps.resize(caps.NumberInputValueCaps);
        if (HidP_GetValueCaps(HidP_Input, radio.caps.data(), &caps.NumberInputValueCaps,
                              desc) != HIDP_STATUS_SUCCESS) continue;
        radio.caps.resize(caps.NumberInputValueCaps);
        wchar_t name[64];
        swprintf_s(name, L"USB HID   %04X / %04X", d.dwVendorId, d.dwProductId);
        radio.name = name;
        radios.push_back(std::move(radio));
    }
    return radios;
}

bool Radio::decode(char* report, ULONG size) {
    bool found = false;
    auto desc = reinterpret_cast<PHIDP_PREPARSED_DATA>(descriptor.data());
    for (const auto& c : caps) {
        if (c.UsagePage != 1 || !c.IsAbsolute) continue;
        const auto first = c.IsRange ? c.Range.UsageMin : c.NotRange.Usage;
        const auto last = c.IsRange ? c.Range.UsageMax : first;
        for (USHORT usage = 0x30; usage <= 0x37; ++usage) {
            if (usage < first || usage > last) continue;
            ULONG raw{};
            if (HidP_GetUsageValue(HidP_Input, 1, c.LinkCollection, usage, &raw, desc,
                                   report, size) != HIDP_STATUS_SUCCESS) continue;
            state[usage-0x30] = normalizeAxis(raw, c.BitSize, c.LogicalMin, c.LogicalMax);
            found = true;
        }
    }
    return found;
}
}
