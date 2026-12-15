#include "view.hpp"
#include "shader.hpp"
#include <d3d11.h>
#include <d3dcompiler.h>
#include <d2d1.h>
#include <dwrite.h>
#include <wrl/client.h>
#include <cmath>
#include <fstream>
#include <numbers>
#include <stdexcept>

namespace fpvd {
using Microsoft::WRL::ComPtr;
namespace {
void check(HRESULT hr) {
    if (FAILED(hr)) {
        char message[80];
        sprintf_s(message,"Graphics initialization or drawing failed (0x%08X).",unsigned(hr));
        throw std::runtime_error(message);
    }
}
struct V4 {
    float x,y,z,w;
    V4(Vec v,double a=0) : x(float(v.x)),y(float(v.y)),z(float(v.z)),w(float(a)) {}
};
struct Vertex {
    float x,y,z;
    V4 color;
    Vertex(Vec p, V4 c):x(float(p.x)),y(float(p.y)),z(float(p.z)),color(c) {}
};
std::vector<Vertex> scene() {
    std::vector<Vertex> mesh;
    auto face=[&](Vec a,Vec b,Vec c,Vec d,V4 color) {
        for (auto p:{a,b,c,a,c,d}) mesh.emplace_back(p,color);
    };
    face({-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0},V4({}));
    face({-3000,-3000,0},{3000,-3000,0},{3000,3000,0},{-3000,3000,0},V4({},2));
    auto box=[&](Box b,bool shadow) {
        const Vec c{double(b.color>>16)/255,double((b.color>>8)&255)/255,
                    double(b.color&255)/255};
        auto slab=[&](Vec p,Vec u,Vec v,double brightness) {
            face(p,p+u,p+u+v,p+v,V4(c*brightness,1));
            if (!shadow) return;
            auto project=[](Vec point) {
                return Vec{point.x+point.z*1.35,point.y-point.z*.6,-.002};
            };
            face(project(p),project(p+u),project(p+u+v),project(p+v),V4({},3));
        };
        const Vec x{2*b.half.x,0,0},y{0,2*b.half.y,0},z{0,0,2*b.half.z};
        const auto lo=b.center-b.half;
        slab(lo,x,y,1.13); slab(lo+z,x,y,.52);
        slab(lo,x,z,.97); slab(lo+y,x,z,.71);
        slab(lo,y,z,.83); slab(lo+x,y,z,1.08);
    };
    for (const auto& b:field()) {
        box(b,true);
        if (b.half.y==1.2) {
            for (int j=-9;j<=9;++j)
                box({b.center+Vec{j*.31,1.2,0},{.036,.01,1.25},b.color},false);
        }
    }
    for (auto gate:gates) {
        for (auto side:{-1.,1.}) {
            const double y=gate.y+side*(aperture+.13);
            for (double h:{.6,1.,gate.height-.6,gate.height-1.})
                box({{gate.x,y,-h},{.183,.133,.105},0xfff7e6},false);
        }
        for (int j=-4;j<=4;++j)
            box({{gate.x,gate.y+j*.55,-gate.height-.14},{.184,.19,.144},
                 j%2==0 ? 0xfff7e6u : 0x232f35u},false);
        for (int i=-2;i<=2;++i) {
            const Vec mid{gate.x+i*2.,gate.y,-.006};
            for (double s:{-1.,1.}) {
                const Vec start=mid+Vec{-.4,s*.6,0};
                face(start,mid,mid+Vec{.21,0,0},start+Vec{.21,0,0},V4({1,.91,.68},1));
            }
        }
    }
    return mesh;
}

ComPtr<ID3DBlob> compile(const char* entry,const char* model) {
    ComPtr<ID3DBlob> code,errors;
    HRESULT hr=D3DCompile(shaderSource,sizeof(shaderSource)-1,nullptr,nullptr,nullptr,
                          entry,model,D3DCOMPILE_OPTIMIZATION_LEVEL3,0,&code,&errors);
    if (FAILED(hr) && errors)
        throw std::runtime_error(static_cast<const char*>(errors->GetBufferPointer()));
    check(hr);
    return code;
}
}

struct View::Impl {
    HWND window;
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> context;
    ComPtr<IDXGISwapChain> swap;
    ComPtr<ID3D11RenderTargetView> target;
    ComPtr<ID3D11DepthStencilView> depth;
    ComPtr<ID3D11Buffer> vertices,camera;
    ComPtr<ID3D11VertexShader> vs;
    ComPtr<ID3D11PixelShader> ps;
    ComPtr<ID3D11InputLayout> layout;
    ComPtr<ID3D11RasterizerState> raster;
    ComPtr<ID3D11DepthStencilState> depthState;
    ComPtr<ID2D1Factory> d2d;
    ComPtr<ID2D1RenderTarget> overlay;
    ComPtr<ID2D1SolidColorBrush> brush;
    ComPtr<IDWriteFactory> write;
    ComPtr<IDWriteTextFormat> normal,bold,large;
    UINT count{},width{},height{};

    Impl(HWND hwnd,bool software):window(hwnd) {
        DXGI_SWAP_CHAIN_DESC desc{};
        desc.BufferDesc.Format=DXGI_FORMAT_B8G8R8A8_UNORM;
        desc.SampleDesc.Count=1;
        desc.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT;
        desc.BufferCount=2;
        desc.OutputWindow=hwnd;
        desc.Windowed=TRUE;
        desc.SwapEffect=DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL;
        auto create=[&](D3D_DRIVER_TYPE driver){
            return D3D11CreateDeviceAndSwapChain(nullptr,driver,nullptr,
                D3D11_CREATE_DEVICE_BGRA_SUPPORT,nullptr,0,D3D11_SDK_VERSION,&desc,
                &swap,&device,nullptr,&context);
        };
        if (software || FAILED(create(D3D_DRIVER_TYPE_HARDWARE)))
            check(create(D3D_DRIVER_TYPE_WARP));
        ComPtr<IDXGIDevice1> dx;
        check(device.As(&dx));
        check(dx->SetMaximumFrameLatency(1));
        auto v=compile("vs","vs_5_0"),p=compile("ps","ps_5_0");
        check(device->CreateVertexShader(v->GetBufferPointer(),v->GetBufferSize(),nullptr,&vs));
        check(device->CreatePixelShader(p->GetBufferPointer(),p->GetBufferSize(),nullptr,&ps));
        const D3D11_INPUT_ELEMENT_DESC elements[]{
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,0,D3D11_INPUT_PER_VERTEX_DATA,0},
            {"COLOR",0,DXGI_FORMAT_R32G32B32A32_FLOAT,0,12,D3D11_INPUT_PER_VERTEX_DATA,0}};
        check(device->CreateInputLayout(elements,2,v->GetBufferPointer(),v->GetBufferSize(),&layout));
        auto data=scene();
        count=UINT(data.size());
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth=count*sizeof(Vertex);
        bd.Usage=D3D11_USAGE_IMMUTABLE;
        bd.BindFlags=D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA init{data.data(),0,0};
        check(device->CreateBuffer(&bd,&init,&vertices));
        bd.ByteWidth=4*sizeof(V4);
        bd.Usage=D3D11_USAGE_DEFAULT;
        bd.BindFlags=D3D11_BIND_CONSTANT_BUFFER;
        check(device->CreateBuffer(&bd,nullptr,&camera));
        D3D11_RASTERIZER_DESC rd{};
        rd.CullMode=D3D11_CULL_NONE;
        rd.FillMode=D3D11_FILL_SOLID;
        rd.DepthClipEnable=TRUE;
        check(device->CreateRasterizerState(&rd,&raster));
        D3D11_DEPTH_STENCIL_DESC dd{};
        dd.DepthEnable=TRUE;
        dd.DepthWriteMask=D3D11_DEPTH_WRITE_MASK_ALL;
        dd.DepthFunc=D3D11_COMPARISON_LESS_EQUAL;
        check(device->CreateDepthStencilState(&dd,&depthState));
        check(D2D1CreateFactory(D2D1_FACTORY_TYPE_SINGLE_THREADED,d2d.GetAddressOf()));
        check(DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED,__uuidof(IDWriteFactory),
            reinterpret_cast<IUnknown**>(write.GetAddressOf())));
        auto font=[&](auto& format,float size,DWRITE_FONT_WEIGHT weight){
            check(write->CreateTextFormat(L"Segoe UI",nullptr,weight,DWRITE_FONT_STYLE_NORMAL,
                DWRITE_FONT_STRETCH_NORMAL,size,L"en-US",&format));
            format->SetParagraphAlignment(DWRITE_PARAGRAPH_ALIGNMENT_CENTER);
            format->SetWordWrapping(DWRITE_WORD_WRAPPING_NO_WRAP);
        };
        font(normal,16,DWRITE_FONT_WEIGHT_MEDIUM);
        font(bold,16,DWRITE_FONT_WEIGHT_BOLD);
        font(large,27,DWRITE_FONT_WEIGHT_BOLD);
    }

    void resize(UINT w,UINT h) {
        if (w==width && h==height) return;
        width=w; height=h;
        context->ClearState();
        brush.Reset(); overlay.Reset(); target.Reset(); depth.Reset();
        check(swap->ResizeBuffers(0,w,h,DXGI_FORMAT_UNKNOWN,0));
        ComPtr<ID3D11Texture2D> image;
        check(swap->GetBuffer(0,IID_PPV_ARGS(&image)));
        check(device->CreateRenderTargetView(image.Get(),nullptr,&target));
        ComPtr<IDXGISurface> surface;
        check(image.As(&surface));
        const auto props=D2D1::RenderTargetProperties(D2D1_RENDER_TARGET_TYPE_DEFAULT,
            D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM,D2D1_ALPHA_MODE_IGNORE),96,96);
        check(d2d->CreateDxgiSurfaceRenderTarget(surface.Get(),&props,&overlay));
        check(overlay->CreateSolidColorBrush(D2D1::ColorF(0xffffff),&brush));
        D3D11_TEXTURE2D_DESC ds{};
        ds.Width=w; ds.Height=h; ds.ArraySize=ds.MipLevels=ds.SampleDesc.Count=1;
        ds.Format=DXGI_FORMAT_D32_FLOAT; ds.BindFlags=D3D11_BIND_DEPTH_STENCIL;
        ComPtr<ID3D11Texture2D> buffer;
        check(device->CreateTexture2D(&ds,nullptr,&buffer));
        check(device->CreateDepthStencilView(buffer.Get(),nullptr,&depth));
    }
    void render(const Screen& s) {
        const auto& q=s.quad;
        double k=1/std::tan(s.fov*std::numbers::pi/360.);
        double tilt=s.tilt*std::numbers::pi/180.;
        auto a=q.attitude;
        const V4 data[]{
            V4(q.position,k),V4(a.rotate({cos(tilt),0,-sin(tilt)}),k*width/height),
            V4(a.rotate({0,1,0})),V4(a.rotate({sin(tilt),0,cos(tilt)}))};
        context->UpdateSubresource(camera.Get(),0,nullptr,data,0,0);
        context->OMSetRenderTargets(1,target.GetAddressOf(),depth.Get());
        context->ClearDepthStencilView(depth.Get(),D3D11_CLEAR_DEPTH,1,0);
        context->OMSetDepthStencilState(depthState.Get(),0);
        D3D11_VIEWPORT vp{0,0,float(width),float(height),0,1};
        context->RSSetViewports(1,&vp);
        context->RSSetState(raster.Get());
        const UINT stride=sizeof(Vertex),offset=0;
        context->IASetVertexBuffers(0,1,vertices.GetAddressOf(),&stride,&offset);
        context->IASetInputLayout(layout.Get());
        context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        context->VSSetConstantBuffers(0,1,camera.GetAddressOf());
        context->VSSetShader(vs.Get(),nullptr,0);
        context->PSSetShader(ps.Get(),nullptr,0);
        context->Draw(count,0);
        context->OMSetRenderTargets(0,nullptr,nullptr);
    }
    void hud(const Screen& s);
    void saveFrame();
};

namespace {
float hudScale(int width,int height) {
    return std::min(width/1100.f,height/640.f);
}
}

unsigned RateEditor::click(int px,int py,int width,int height) {
    if (!open || width<=0 || height<=0) return 0;
    const float k=hudScale(width,height);
    const float dx=(px-width*.5f)/k,dy=(py-height*.5f)/k;
    for (int i=0;i<3;++i) {
        if (dy>=-172 && dy<=-132 && std::abs(dx+362-i*130.f)<=60) axis=i;
        if (dx>=-422 && dx<=-42 && std::abs(dy+83-i*62.f)<=27) {
            field=i;
            if (std::abs(dx+204)<=23) return VK_LEFT;
            if (std::abs(dx+68)<=23) return VK_RIGHT;
        }
    }
    if (dy>=187 && dy<=233) {
        if (dx>=211 && dx<=418) return VK_RETURN;
        if (error.empty() && dx>=34 && dx<=166) return VK_ESCAPE;
        if (error.empty() && dx>=-422 && dx<=-186) return VK_BACK;
    }
    return 0;
}

void View::Impl::hud(const Screen& s) {
    const FlightState& q=s.quad;
    const float k=hudScale(width,height);
    const float w=width/k,h=height/k,x=w/2,y=h/2;
    static constexpr unsigned navy=0x101f2c,white=0xffffff,mint=0x61f6cf,gold=0xffc36c;
    overlay->BeginDraw();
    overlay->SetTransform(D2D1::Matrix3x2F::Scale(k,k));
    auto rect=[&](float l,float t,float r,float b,unsigned col=navy,float opacity=.86f) {
        brush->SetColor(D2D1::ColorF(col,opacity));
        overlay->FillRectangle({l,t,r,b},brush.Get());
    };
    auto text=[&](float cx,float cy,const std::wstring& line,unsigned col=white,int size=1) {
        auto font=size==2 ? large.Get() : size==1 ? bold.Get() : normal.Get();
        font->SetTextAlignment(DWRITE_TEXT_ALIGNMENT_CENTER);
        brush->SetColor(D2D1::ColorF(col));
        overlay->DrawText(line.c_str(),UINT(line.size()),font,
            D2D1::RectF(cx-520,cy-23,cx+520,cy+23),brush.Get());
    };
    wchar_t line[160];
    if (s.editor.open) {
        const auto& e=s.editor;
        const auto& rate=e.draft[e.axis];
        const auto& saved=q.profile[e.axis];
        constexpr unsigned dim=0xa7bdce,grid=0x344c60;
        rect(0,0,w,h,0x051421,.55f);
        rect(x-460,y-254,x+460,y+254,navy,.98f);
        rect(x-460,y-254,x-455,y+254,mint,1);
        text(x-308,y-215,L"Acro  /  Actual Rates",white,2);
        text(x+286,y-214,s.assist ? L"TRAINER    /    M for Acro after saving" :
             L"ACRO    /    NATIVE CONTROLLER",s.assist ? gold : mint,0);
        const wchar_t* names[]{L"ROLL",L"PITCH",L"YAW"};
        for (int i=0;i<3;++i) {
            const float cx=x-362+i*130.f;
            rect(cx-60,y-172,cx+60,y-132,i==e.axis ? mint : grid,1);
            text(cx,y-152,names[i],i==e.axis ? navy : white);
        }
        const wchar_t* labels[]{L"Center sensitivity",L"Max rate",L"Expo"};
        const int values[]{rate.center,rate.maximum,rate.expo};
        for (int i=0;i<3;++i) {
            const float cy=y-83+i*62.f;
            const bool active=i==e.field;
            rect(x-422,cy-27,x-42,cy+27,active ? 0x234556 : 0x192e3f,1);
            if (active) rect(x-422,cy-27,x-418,cy+27,mint,1);
            text(x-318,cy,labels[i],active ? mint : white);
            swprintf_s(line,L"%d%s",values[i],i==2 ? L"%" : L" °/s");
            text(x-136,cy,line);
            text(x-204,cy,L"‹",active ? mint : dim,2);
            text(x-68,cy,L"›",active ? mint : dim,2);
        }
        text(x-232,y+108,L"Tab   Axis       ↑ ↓   Field       ← →   Adjust",white,0);
        text(x-232,y+138,L"Hold Shift for 10× steps",dim,0);

        // One scale for both curves keeps the comparison meaningful as max changes.
        const int ceiling=std::max(100,((std::max(rate.maximum,saved.maximum)+99)/100)*100);
        const float l=x+53,r=x+411,t=y-111,b=y+85;
        text(x+118,y-152,L"Stick travel",white);
        text(x+270,y-152,L"Saved",dim,0);
        text(x+371,y-152,L"Preview",mint);
        auto point=[&](double u,double dps) {
            return D2D1::Point2F(l+float(u)*(r-l),b-float(dps/ceiling)*(b-t));
        };
        auto draw=[&](D2D1_POINT_2F p,D2D1_POINT_2F end,unsigned color,float weight) {
            brush->SetColor(D2D1::ColorF(color));
            overlay->DrawLine(p,end,brush.Get(),weight);
        };
        for (int i=0;i<=4;++i) {
            const float cx=l+(r-l)*i*.25f,cy=b-(b-t)*i*.25f;
            draw({cx,t},{cx,b},grid,1);
            draw({l,cy},{r,cy},grid,1);
            text(cx,b+20,std::to_wstring(25*i)+L"%",dim,0);
            if (i%2==0) text(l-35,cy,std::to_wstring(ceiling*i/4),dim,0);
        }
        auto curve=[&](const ActualRate& profile,unsigned color,bool dashed) {
            auto previous=point(0,0);
            for (int i=1;i<=160;++i) {
                const double u=i/160.;
                const auto p=point(u,profile.degrees(u));
                if (!dashed || i%6<3) draw(previous,p,color,dashed ? 2.f : 3.f);
                previous=p;
            }
        };
        curve(saved,dim,true);
        curve(rate,mint,false);
        const double sticks[]{s.sticks.roll,s.sticks.pitch,s.sticks.yaw};
        const double u=s.radio ? sticks[e.axis] : .5;
        const double request=rate.degrees(u);
        const auto p=point(std::abs(u),std::abs(request));
        draw({p.x,b},p,gold,1.5f);
        brush->SetColor(D2D1::ColorF(gold));
        overlay->FillEllipse(D2D1::Ellipse(p,5,5),brush.Get());
        swprintf_s(line,L"%s   %.0f%%     /     %.1f °/s",s.radio ? L"Radio" : L"Half stick",u*100,request);
        text(x+229,y+138,line,gold);
        rect(x-422,y+168,x+418,y+169,grid,1);
        if (e.error.empty()) {
            text(x-304,y+210,L"Backspace   Reset all axes",dim,0);
            text(x+100,y+210,L"Esc   Cancel");
        } else text(x-178,y+210,e.error,gold);
        rect(x+211,y+187,x+418,y+233,mint,1);
        text(x+314,y+210,L"Enter    Save rates",navy);
        check(overlay->EndDraw());
        return;
    }
    rect(20,20,295,66);
    rect(20,20,25,66,mint,1);
    text(71,43,L"FPVd",white,2);
    text(196,43,s.dropTest ? L"DROP TEST   /   AUTO" :
        s.assist ? L"TRAINER   /   NATIVE" : L"ACRO   /   NATIVE",mint);
    rect(x-80,20,x+80,66);
    text(x,43,L"GATES    "+std::to_wstring(q.passed)+L"  /  5");
    rect(w-295,20,w-20,66);
    swprintf_s(line,L"%02u:%02u    /    %s    /    %.1f V",
        s.elapsed/60000,(s.elapsed/1000)%60,
        s.fps ? (std::to_wstring(s.fps)+L" FPS").c_str() : L"-- FPS",q.voltage);
    text(w-157,43,line);
    rect(x-9,y-1,x+9,y+1,navy);
    rect(x-1,y-9,x+1,y+9,navy);
    rect(x-6,y-.7f,x+6,y+.7f,white,1);
    rect(x-.7f,y-6,x+.7f,y+6,white,1);

    rect(20,h-70,383,h-20);
    swprintf_s(line,L"%.1f m     /     %.1f km/h     /     %.0f%% THR",
        std::max(0.,-q.position.z-Quad::radius),q.velocity.norm()*3.6,q.collective*100);
    text(201,h-45,line);
    rect(20,h-24,20+363*float(q.collective),h-20,mint,1);
    rect(w-383,h-70,w-20,h-20);
    swprintf_s(line,L"TILT  %d°     /     FOV  %d°     /     F1   HELP",s.tilt,s.fov);
    text(w-201,h-45,line);
    const auto mode=q.weather.mode;
    const auto speed=q.wind.norm();
    rect(x-148,h-70,x+148,h-20);
    if (mode==Wind::Mode::Calm) {
        text(x,h-45,s.running ? L"WIND    /    CALM" : L"F2    Wind     /     CALM",mint);
    } else {
        // Project the direction of travel onto a heading-up compass.
        const auto forward=q.attitude.rotate({1,0,0});
        const double bearing=std::atan2(q.wind.y,q.wind.x)-std::atan2(forward.y,forward.x);
        float dx=float(std::sin(bearing)),dy=-float(std::cos(bearing));
        const float cx=x-119,cy=h-45;
        auto point=[&](float along,float across=0.f) {
            return D2D1::Point2F(cx+along*dx-across*dy,cy+along*dy+across*dx);
        };
        brush->SetColor(D2D1::ColorF(mint));
        overlay->DrawLine(point(-12),point(12),brush.Get(),2.5f);
        for (float sign : {-1.f,1.f})
            overlay->DrawLine(point(12),point(3,sign*7),brush.Get(),2.5f);
        swprintf_s(line,L"%s    %.1f m/s    /    %03u°",
            mode==Wind::Mode::Gusts ? L"GUSTS" : L"STEADY",speed,q.weather.heading);
        text(x+17,h-45,line);
    }
    if (!s.running && !s.help) {
        rect(w-350,79,w-20,mode==Wind::Mode::Gusts ? 176.f : 146.f);
        text(w-185,98,L"F2    Calm   /   Steady   /   Gusts",mint);
        swprintf_s(line,L",   .     Toward %03u° from launch",q.weather.heading);
        text(w-185,128,line,white,0);
        if (mode==Wind::Mode::Gusts)
            text(w-185,157,L"N     Gust pattern "+std::to_wstring(q.weather.seed),gold,0);
    }
    if (!s.help && (!s.running || s.paused || s.diagnostics || s.muted)) {
        const float row=s.running ? 80.f : mode==Wind::Mode::Gusts ? 186.f : 156.f;
        rect(w-350,row,w-20,row+40);
        swprintf_s(line,L"V   %s     /     Motors   %d%%",s.muted ? L"Unmute" : L"Mute",s.volume);
        text(w-185,row+20,s.soundReady ? line : L"Audio output unavailable",
             s.soundReady && !s.muted ? white : gold,0);
    }
    if (s.diagnostics && !s.help) {
        rect(20,80,325,400);
        text(172,102,L"FLIGHT DATA     /     F5   SAVE",mint);
        const auto& u=s.sticks;
        swprintf_s(line,L"T %.2f     R %+.2f    P %+.2f    Y %+.2f",u.throttle,u.roll,u.pitch,u.yaw);
        text(172,134,line,white,0);
        swprintf_s(line,L"Rates    %+ld    %+ld    %+ld  °/s",
                   std::lround(q.rates.x*57.29578),std::lround(q.rates.y*57.29578),
                   std::lround(q.rates.z*57.29578));
        text(172,162,line,white,0);
        for (int j=0;j<4;++j) {
            float l=42+j*68.f;
            rect(l,184,l+53,225,0x405261);
            rect(l,225-41*float(q.motors[j]),l+53,225,mint);
            text(l+26,237,L"M"+std::to_wstring(j+1),white,0);
        }
        swprintf_s(line,L"Steps late by 1 ms or more     %u",s.late);
        text(172,266,line,s.late ? gold : white,0);
        auto airRow=[&](float yPos,const wchar_t* name,bool enabled,const Rotors& values) {
            swprintf_s(line,L"%s     %.1f    %.1f    %.1f    %.1f %%",name,
                100*values[0],100*values[1],100*values[2],100*values[3]);
            text(172,yPos,enabled ? std::wstring(line) : std::wstring(name)+L"    OFF",
                 enabled ? mint : gold,0);
        };
        airRow(294,L"Lift +",q.groundEffect,q.groundGain);
        airRow(321,L"Wash -",q.propwash,q.wakeLoss);
        swprintf_s(line,L"Air   %.1f m/s     /     Pattern   %u",
                   (q.velocity-q.wind).norm(),q.weather.seed);
        text(172,350,line,white,0);
        swprintf_s(line,L"Target    %+ld    %+ld    %+ld  °/s",
                   std::lround(q.targetRates.x*57.29578),std::lround(q.targetRates.y*57.29578),
                   std::lround(q.targetRates.z*57.29578));
        text(172,379,line,gold,0);
    }
    if (!s.running || s.paused || q.crashed || s.help) {
        const auto top=s.help ? y-202 : h-256;
        const auto bottom=s.help ? y+202 : h-93;
        rect(x-337,top,x+337,bottom,navy,.94f);
        rect(x-337,top,x-332,bottom,q.crashed ? gold : mint,1);
        if (s.help) {
            text(x,top+32,L"Flight controls",white,2);
            text(x,top+72,L"W / S   Climb or descend       A / D   Yaw       Arrows   Pitch and roll");
            text(x,top+104,L"Space   Start or pause      R   Reset      F1   Close help");
            text(x,top+136,L"Before flight     M   Mode     Tab   Device     F4   Acro rates");
            text(x,top+168,L"Acro keyboard      W / S   Adjust throttle      H   Hover preset");
            text(x,top+200,L"[  ]   Camera tilt      -  +   Field of view      Esc   Exit");
            text(x,top+232,s.device,mint);
            text(x,top+265,L"F3   Diagnostics       F5   Pause and save the last 60 seconds",white,0);
            text(x,top+302,L"Before starting      G   Ground effect      P   Propwash      F6   Drop test",mint,0);
            text(x,top+335,L"F2   Wind mode      ,  .   Wind direction      N   Gust pattern",white,0);
            text(x,top+368,L"V   Mute or unmute      Page Up / Down   Motor volume",white,0);
        } else {
            text(x,top+29,q.crashed ? L"Contact   /   R to reset" :
                s.dropTest && s.elapsed>=DropTest::durationMs ? L"Drop complete   /   R to reset" :
                s.paused ? L"Paused   /   Space to resume" : L"South Field   /   Space to start",
                q.crashed ? gold : white,2);
            text(x,top+69,s.notice.empty() ?
                (s.radio ? s.device+L"     /     Acro" :
                 s.assist ? L"W / S   Climb or descend       A / D   Yaw       Arrows   Pitch and roll" :
                 L"W / S   Adjust throttle       A / D   Yaw       Arrows   Pitch and roll")
                 : s.notice,mint);
            text(x,top+102,s.running ? L"F3   Flight data        F5   Save telemetry        F1   Help" :
                L"R   Reset      M   Mode      Tab   Device      F3   Data      F4   Acro rates",white,0);
            text(x,top+134,std::wstring(s.running ? L"" : L"G   ")+L"Ground effect  "+
                (q.groundEffect ? L"ON" : L"OFF")+(s.running ? L"       " : L"       P   ")+
                L"Propwash  "+(q.propwash ? L"ON" : L"OFF")+
                (s.running ? L"" : L"       F6   Drop test"),gold,0);
        }
    } else if (q.passed==int(gates.size())) {
        rect(x-128,82,x+128,121);
        text(x,101,L"Course clear    /    R to reset",mint);
    }
    check(overlay->EndDraw());
}

void View::Impl::saveFrame() {
    ComPtr<ID3D11Texture2D> back,readable;
    check(swap->GetBuffer(0,IID_PPV_ARGS(&back)));
    D3D11_TEXTURE2D_DESC d{};
    back->GetDesc(&d);
    d.Usage=D3D11_USAGE_STAGING;
    d.BindFlags=d.MiscFlags=0;
    d.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
    check(device->CreateTexture2D(&d,nullptr,&readable));
    context->CopyResource(readable.Get(),back.Get());
    D3D11_MAPPED_SUBRESOURCE pixels{};
    check(context->Map(readable.Get(),0,D3D11_MAP_READ,0,&pixels));
    BITMAPINFOHEADER info{};
    info.biSize=sizeof(info); info.biWidth=LONG(width); info.biHeight=-LONG(height);
    info.biPlanes=1; info.biBitCount=32;
    BITMAPFILEHEADER file{};
    file.bfType=0x4D42; file.bfOffBits=sizeof(file)+sizeof(info);
    file.bfSize=file.bfOffBits+width*height*4;
    std::ofstream out("flight-smoke.bmp",std::ios::binary);
    out.write(reinterpret_cast<const char*>(&file),sizeof(file));
    out.write(reinterpret_cast<const char*>(&info),sizeof(info));
    for (UINT j=0;j<height;++j)
        out.write(static_cast<const char*>(pixels.pData)+j*pixels.RowPitch,width*4);
    context->Unmap(readable.Get(),0);
    out.close();
    if (!out) throw std::runtime_error("Could not save test frame.");
}

View::View(HWND window,bool software):impl(std::make_unique<Impl>(window,software)) {}
View::~View()=default;
void View::draw(const Screen& screen,bool save) {
    RECT r{};
    GetClientRect(impl->window,&r);
    if (!r.right || !r.bottom) return;
    impl->resize(r.right,r.bottom);
    impl->render(screen);
    impl->hud(screen);
    if (save) impl->saveFrame();
    check(impl->swap->Present(1,0));
}
}
