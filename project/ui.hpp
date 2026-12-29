#pragma once

#include "file.hpp"
#include "imgui.h"
#include "implot.h"
#include <algorithm>
#include <cmath>

namespace sdr::ui {

constexpr ImVec4 rgb(int r, int g, int b, float a = 1) {
    return {r/255.f, g/255.f, b/255.f, a};
}
constexpr auto navy = rgb(23, 33, 54), ink = rgb(30, 43, 66), muted = rgb(89, 106, 130);
constexpr auto paper = rgb(255,255,255), canvas = rgb(241,244,249), line = rgb(216,224,234);
constexpr auto orange = rgb(255, 119, 65), rust = rgb(181, 66, 22), blue = rgb(42, 91, 209);
constexpr auto green = rgb(0, 122, 91), red = rgb(185, 43, 48);
constexpr auto trace_i = rgb(44, 99, 215), trace_q = rgb(226, 86, 27);
constexpr auto filter_i = rgb(5, 151, 129), filter_q = rgb(139, 77, 201);
constexpr float gap = 12, bar_height = 58;
inline ImFont *bold = nullptr, *brand = nullptr, *mono = nullptr;

inline ImFont* font(const char* name, const char* fallback, float size) {
    auto& io = ImGui::GetIO();
    for (auto path : {name, fallback}) {
        File f(std::fopen(path, "rb"));
        if (f) return io.Fonts->AddFontFromFileTTF(path, size, nullptr, io.Fonts->GetGlyphRangesCyrillic());
    }
    return io.FontDefault ? io.FontDefault : io.Fonts->AddFontDefault();
}

inline void setup() {
    auto &io = ImGui::GetIO();
    io.FontDefault = font("/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
                          "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 17);
    constexpr auto heavy = "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf";
    constexpr auto alternative = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf";
    bold = font(heavy, alternative, 17);
    brand = font(heavy, alternative, 23);
    mono = font("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
                "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf", 15);
    ImGui::StyleColorsLight();
    auto& style = ImGui::GetStyle();
    style.WindowPadding = {14,12};
    style.ItemSpacing = {9,9};
    style.FramePadding = {9,6};
    style.ChildRounding = 9;
    style.FrameRounding = 5;
    style.PopupRounding = 7;
    style.GrabRounding = 4;
    style.ScrollbarRounding = 5;
    style.ScrollbarSize = 10;
    style.WindowBorderSize = 0;
    style.GrabMinSize = 9;
    auto c = style.Colors;
    c[ImGuiCol_Text] = ink;
    c[ImGuiCol_TextDisabled] = muted;
    c[ImGuiCol_WindowBg] = canvas;
    c[ImGuiCol_ChildBg] = c[ImGuiCol_PopupBg] = paper;
    c[ImGuiCol_Separator] = c[ImGuiCol_Border] = line;
    c[ImGuiCol_FrameBg] = c[ImGuiCol_ScrollbarBg] = canvas;
    c[ImGuiCol_FrameBgHovered] = rgb(229,236,248);
    c[ImGuiCol_FrameBgActive] = rgb(214,227,249);
    c[ImGuiCol_Button] = c[ImGuiCol_Header] = rgb(231,237,246);
    c[ImGuiCol_ButtonHovered] = c[ImGuiCol_HeaderHovered] = rgb(212,224,243);
    c[ImGuiCol_ButtonActive] = c[ImGuiCol_HeaderActive] = rgb(193,212,241);
    c[ImGuiCol_CheckMark] = c[ImGuiCol_PlotHistogram] = blue;
    c[ImGuiCol_SliderGrab] = orange;
    c[ImGuiCol_SliderGrabActive] = rust;
    c[ImGuiCol_ScrollbarGrab] = rgb(186,197,215);
    ImPlot::StyleColorsLight();
    auto& p = ImPlot::GetStyle();
    p.PlotPadding = {17,9};
    p.PlotMinSize = {100,90};
    p.LegendPadding = {5,4};
    p.LegendInnerPadding = {6,3};
    p.LineWeight = 1.35f;
    p.Colors[ImPlotCol_FrameBg] = paper;
    p.Colors[ImPlotCol_PlotBg] = rgb(250,252,255);
    p.Colors[ImPlotCol_PlotBorder] = p.Colors[ImPlotCol_LegendBorder] = line;
    p.Colors[ImPlotCol_AxisGrid] = rgb(122,145,176,.26f);
    p.Colors[ImPlotCol_AxisText] = muted;
    p.Colors[ImPlotCol_LegendText] = ink;
    p.Colors[ImPlotCol_LegendBg] = rgb(255,255,255,.94f);
}

inline void title(const char* label) {
    ImGui::PushFont(bold);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::PopFont();
}
inline void section(const char* label) {
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::PushFont(bold);
    ImGui::TextUnformatted(label);
    ImGui::PopFont();
}
template<class... Args>
void metric(const char* label, const char* format, Args... args) {
    char value[96];
    std::snprintf(value,sizeof(value),format,args...);
    const float end = ImGui::GetCursorPosX()+ImGui::GetContentRegionAvail().x;
    ImGui::TextDisabled("%s",label);
    const float label_width = ImGui::CalcTextSize(label).x;
    ImGui::PushFont(mono);
    const float x = end - ImGui::CalcTextSize(value).x;
    if (x > ImGui::GetCursorPosX() + label_width + 4) {
        ImGui::SameLine(0,0);
        ImGui::SetCursorPosX(x);
    }
    ImGui::TextUnformatted(value);
    ImGui::PopFont();
}
inline bool primary(const char* label, float width = -1) {
    ImGui::PushStyleColor(ImGuiCol_Button, orange);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, rgb(255,145,91));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, rgb(251,106,46));
    ImGui::PushStyleColor(ImGuiCol_Text, navy);
    ImGui::PushFont(bold);
    bool pressed = ImGui::Button(label, {width,32});
    ImGui::PopFont();
    ImGui::PopStyleColor(4);
    return pressed;
}

inline int choice(const char* a, const char* b, int selected, float width) {
    int result = -1;
    ImGui::BeginGroup();
    ImGui::PushFont(bold);
    for (int i=0; i<2; ++i) {
        if (i) ImGui::SameLine(0,2);
        const bool on = selected == i;
        ImGui::PushStyleColor(ImGuiCol_Text, on ? paper : muted);
        ImGui::PushStyleColor(ImGuiCol_Button, on ? navy : canvas);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, on ? ink : line);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, on ? navy : line);
        if (ImGui::Button(i ? b : a, {std::floor((width-2)*.5f),31})) result = i;
        ImGui::PopStyleColor(4);
    }
    ImGui::PopFont();
    ImGui::EndGroup();
    return result;
}

inline void tab(const char* label, int i, int& page, float w, float h, bool dark) {
    const auto at = ImGui::GetCursorScreenPos();
    if (ImGui::InvisibleButton(label, {w,h})) page = i;
    auto* d = ImGui::GetWindowDrawList();
    const bool active = i == page;
    if (ImGui::IsItemHovered()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        d->AddRectFilled(at,{at.x+w,at.y+h},ImGui::GetColorU32(dark ? rgb(37,50,73) : canvas),4);
    }
    ImGui::PushFont(bold);
    const auto size = ImGui::CalcTextSize(label);
    const auto color = dark ? (active ? paper : rgb(183,197,219)) : (active ? navy : muted);
    d->AddText({at.x+(w-size.x)*.5f, at.y+(h-size.y)*.5f},ImGui::GetColorU32(color),label);
    ImGui::PopFont();
    if (active) d->AddRectFilled({at.x+5,at.y+h-3},{at.x+w-5,at.y+h},ImGui::GetColorU32(orange),2);
}

enum Page { Overview, Scope, Symbols, Spectrum, Diagnostics };

inline void header(int& page, const char* status, bool warning) {
    constexpr float reserve = 255;
    auto* v = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(v->WorkPos);
    ImGui::SetNextWindowSize(v->WorkSize);
    ImGui::Begin("##studio",nullptr,ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse);
    auto* d = ImGui::GetWindowDrawList();
    const float w = v->WorkSize.x;
    const bool small = w < 1120;
    d->PushClipRectFullScreen();
    d->AddRectFilled(v->WorkPos,{v->WorkPos.x+w,v->WorkPos.y+bar_height},ImGui::GetColorU32(navy));
    d->PopClipRect();
    const auto x = v->WorkPos.x+16, y = v->WorkPos.y+12;
    d->AddRectFilled({x,y},{x+34,y+34},ImGui::GetColorU32(orange),9);
    const float bars[] = {4,9,16,10,6};
    for (int j=0; j<5; ++j) {
        const float u = x+7+5*j;
        d->AddLine({u,y+17-bars[j]*.7f},{u,y+17+bars[j]*.7f},ImGui::GetColorU32(navy),3);
    }
    d->AddText(brand,23,{x+44,y+5},ImGui::GetColorU32(paper),"PlutoSDR");
    const char* tabs[] = {"Обзор", small ? "Сигнал" : "Осциллограмма", "Созвездие", "Спектр", "Журнал"};
    float pos = small ? 170 : 202;
    for (int i=0; i<IM_ARRAYSIZE(tabs); ++i) {
        ImGui::SetCursorPos({pos,0});
        const float tw = bold->CalcTextSizeA(17,1000,0,tabs[i]).x + (small ? 20 : 34);
        tab(tabs[i],i,page,tw,bar_height,true);
        pos += tw;
    }
    const float end = w-16-reserve;
    const float start = end-ImGui::CalcTextSize(status).x-16;
    if (start > pos+10) {
        d->AddCircleFilled({v->WorkPos.x+start-11,y+17},4,ImGui::GetColorU32(warning?orange:rgb(72,218,165)));
        d->AddText({v->WorkPos.x+start,y+8},ImGui::GetColorU32(paper),status);
    }
    ImGui::SetCursorPos({w-16-reserve,13});
}

inline void toolbar() {
    ImGui::SetCursorPos({14,bar_height+gap});
    ImGui::BeginChild("##toolbar",{0,57},true,ImGuiWindowFlags_NoScrollbar);
}
inline void end_toolbar() {
    ImGui::EndChild();
    ImGui::SetCursorPosY(bar_height+57+gap*2);
}

inline void footer(const char* status, const char* format) {
    const auto* v = ImGui::GetMainViewport();
    ImGui::SetCursorPos({16,v->WorkSize.y-28});
    float width = v->WorkSize.x - 32;
    const float right = ImGui::CalcTextSize(format).x;
    const float room = width-right-16;
    ImGui::PushClipRect(ImGui::GetCursorScreenPos(),{v->WorkPos.x+16+room,v->WorkPos.y+v->WorkSize.y},true);
    ImGui::TextDisabled("%s",status);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s",status);
    ImGui::PopClipRect();
    ImGui::SetCursorPos({16+width-right,v->WorkSize.y-28});
    ImGui::TextDisabled("%s",format);
    ImGui::End();
}

inline ImVec2 content_size() {
    auto size = ImGui::GetContentRegionAvail();
    size.y -= 27;
    return size;
}

inline void iq_limits(double radius) {
    static double aspect = 1;
    const double x = radius*std::max(1.0,aspect);
    const double y = radius*std::max(1.0,1.0/aspect);
    ImPlot::SetupAxesLimits(-x,x,-y,y,ImGuiCond_Always);
    const ImVec2 pixels = ImPlot::GetPlotSize();
    if (pixels.x>0 && pixels.y>0) aspect = pixels.x/pixels.y;
}

inline void right(float width) {
    ImGui::SameLine(ImGui::GetWindowWidth()-ImGui::GetStyle().WindowPadding.x-width);
}

template<class Draw>
void charts(int page, ImVec2 size, Draw draw) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg,canvas);
    ImGui::BeginChild("##charts",size,false,ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleColor();
    auto plot = [&](int id, ImVec2 area) {
        ImGui::PushID(id);
        ImGui::BeginChild("##plot",area,true,ImGuiWindowFlags_NoScrollbar);
        draw(id);
        ImGui::EndChild();
        ImGui::PopID();
    };
    if (page == Overview) {
        float h = std::floor((size.y-gap)*.48f);
        plot(Scope,{0,h});
        ImGui::SetCursorPosY(h+gap);
        plot(Symbols,{std::floor((size.x-gap)*.43f),0});
        ImGui::SameLine(0,gap);
        plot(Spectrum,{0,0});
    } else plot(page,{0,0});
    ImGui::EndChild();
    ImGui::SameLine(0,gap);
}

}
