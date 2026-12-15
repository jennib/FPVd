#include "audio.hpp"
#include <windows.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <wrl/client.h>
#include <thread>

namespace fpvd {
using Microsoft::WRL::ComPtr;

bool Audio::stream(std::stop_token stop) {
    struct Event {
        HANDLE handle=CreateEvent(nullptr,FALSE,FALSE,nullptr);
        ~Event() { if (handle) CloseHandle(handle); }
    } event;
    ComPtr<IMMDeviceEnumerator> devices;
    ComPtr<IMMDevice> endpoint;
    ComPtr<IAudioClient> client;
    ComPtr<IAudioRenderClient> output;
    if (!event.handle || FAILED(CoCreateInstance(__uuidof(MMDeviceEnumerator),nullptr,
        CLSCTX_ALL,IID_PPV_ARGS(&devices))) ||
        FAILED(devices->GetDefaultAudioEndpoint(eRender,eConsole,&endpoint)) ||
        FAILED(endpoint->Activate(__uuidof(IAudioClient),CLSCTX_ALL,nullptr,
                                  reinterpret_cast<void**>(client.GetAddressOf())))) return false;
    WAVEFORMATEX format{WAVE_FORMAT_IEEE_FLOAT,2,MotorSound::rate,MotorSound::rate*8,8,32,0};
    constexpr DWORD flags=AUDCLNT_STREAMFLAGS_EVENTCALLBACK|AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM|
                          AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
    UINT32 capacity{};
    if (FAILED(client->Initialize(AUDCLNT_SHAREMODE_SHARED,flags,0,0,&format,nullptr)) ||
        FAILED(client->GetBufferSize(&capacity)) ||
        FAILED(client->SetEventHandle(event.handle)) ||
        FAILED(client->GetService(IID_PPV_ARGS(&output)))) return false;
    BYTE* bytes{};
    if (FAILED(output->GetBuffer(capacity,&bytes)) ||
        FAILED(output->ReleaseBuffer(capacity,AUDCLNT_BUFFERFLAGS_SILENT)) ||
        FAILED(client->Start())) return false;
    MotorSound synth;
    int timeouts=0;
    while (!stop.stop_requested()) {
        const auto wait=WaitForSingleObject(event.handle,100);
        if (wait==WAIT_TIMEOUT && ++timeouts<10) continue;
        timeouts=0;
        UINT32 padding{};
        if (wait!=WAIT_OBJECT_0 || FAILED(client->GetCurrentPadding(&padding))) break;
        if (padding>=capacity) continue;
        const UINT32 frames=capacity-padding;
        if (FAILED(output->GetBuffer(frames,&bytes))) break;
        auto state=SoundInput::unpack(message.load(std::memory_order_relaxed));
        synth.render(state,{reinterpret_cast<float*>(bytes),frames*2u});
        if (FAILED(output->ReleaseBuffer(frames,0))) break;
        ready=true;
    }
    ready=false;
    client->Stop();
    return stop.stop_requested();
}

void Audio::run(std::stop_token stop) {
    if (FAILED(CoInitializeEx(nullptr,COINIT_MULTITHREADED))) return;
    while (!stop.stop_requested() && !stream(stop)) {
        // Flight remains available with no audio device or after unplugging one.
        for (int n=0;n<20 && !stop.stop_requested();++n)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    CoUninitialize();
}
}
