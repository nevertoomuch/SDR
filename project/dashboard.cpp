#include "radio.hpp"
#include "ui.hpp"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#ifdef SDR_HARDWARE
#include <SoapySDR/Logger.h>
#endif

#include <arpa/inet.h>
#include <cstdio>
#include <cstring>
#include <deque>
#include <thread>

namespace sdr {
namespace {
using namespace modem;

std::mutex log_mutex;
std::deque<std::string> events;

void log_event(const std::string &message) {
    std::lock_guard<std::mutex> lock(log_mutex);
    events.push_back(message);
    if (events.size() > 100) events.pop_front();
}

struct Run {
    std::unique_ptr<Monitor> data;
    std::thread worker;
    Options settings;
    std::string status;

    ~Run() { stop(); }
    bool busy() const { return worker.joinable(); }
    void stop() {
        if (!busy()) return;
        data->stop = true;
        worker.join();
        update_status();
    }
    void update_status() {
        if (!data) return;
        std::string message;
        {
            std::lock_guard<std::mutex> lock(data->mutex);
            message.swap(data->notice);
        }
        if (busy() && data->finished) worker.join();
        if (!busy()) {
            if (!data->error.empty()) message = data->error;
            else if (!data->result.empty()) message = data->result;
            else if (data->stop) message = "Остановлено";
        }
        if (!message.empty() && message != status) {
            status = message;
            log_event(status);
        }
    }

    void start(const Options &options, Sync sync, float gain, float amplitude,
               const std::string &pcm = {}) {
        stop();
        settings = options;
        data = std::make_unique<Monitor>(options);
        data->gardner = sync.gardner;
        data->coarse = sync.coarse;
        data->costas = sync.costas;
        data->gain = gain;
        data->amplitude = amplitude;
        if (!pcm.empty()) status = "Чтение " + pcm;
        else if (!options.demo) status = "PlutoSDR  /  " + options.uri;
        else status = options.e2e ? "Передача через модель канала" : "Симуляция TX и RX без плат";
        log_event(status);
        worker = std::thread([this, pcm] {
            auto &m = *data;
            try {
                if (!pcm.empty()) read_pcm(pcm.c_str(), settings, m);
                else if (!settings.demo) run_radio(settings, m);
                else if (settings.e2e) simulate_transfer(settings, m);
                else simulate_modem(settings, m);
            } catch (const std::exception &e) {
                m.error = e.what();
            }
            m.finished = true;
        });
    }
};

enum Panel { FramePanel, SyncPanel, PcmPanel, DevicePanel };

struct Workspace {
    Options options;
    Sync sync;
    Run live, pcm;
    std::string loaded_path;
    bool show_pcm = false, paused = false, corrected = true;
    bool send_file = false;
    int panel = FramePanel;
    float tx_gain = -10, rx_gain = 40, amplitude = 2000;
    float time_window = 25, radius = .15f;
    double tx_mhz = 800, rx_mhz = 800;
    char message[4096]{}, input[4096]{}, output[4096]{}, uri[256]{}, path[4096] = "rx_recv.pcm";

    explicit Workspace(const Options &initial) : options(initial) {
        send_file = !initial.input.empty();
        tx_mhz = rx_mhz = initial.frequency / 1e6;
        if (initial.e2e) {
            radius = .30f;
            time_window = 5;
        } else if (!initial.demo) {
            amplitude = 3200;
            panel = DevicePanel;
        }
        std::snprintf(message, sizeof(message), "%s", initial.message.c_str());
        std::snprintf(input, sizeof(input), "%s", initial.input.c_str());
        std::snprintf(output, sizeof(output), "%s", initial.output.c_str());
        std::snprintf(uri, sizeof(uri), "%s", initial.uri.c_str());
    }

    void start() {
        auto &o = options;
        o.frequency = (o.tx ? tx_mhz : rx_mhz) * 1e6;
        if (o.e2e) {
            o.message = message;
            o.input = send_file && (o.demo || o.tx) ? input : "";
            o.output = o.demo && !send_file ? "" : output;
        }
        paused = show_pcm = false;
        live.start(o, sync, o.tx ? tx_gain : rx_gain, amplitude);
    }

    void load_pcm() {
        pcm.start(options, sync, 0, 0, loaded_path);
        show_pcm = true;
    }

    void set_sync() {
        if (live.busy()) {
            live.data->gardner = sync.gardner;
            live.data->coarse = sync.coarse;
            live.data->costas = sync.costas;
        }
        if (show_pcm) load_pcm();
    }
};

static void draw_time_plot(const PlotSnapshot& s, bool show_matched, double window_ms) {
    if (ImPlot::BeginPlot("##time", ImVec2(-1, -1))) {
        ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Horizontal);
        ImPlot::SetupAxes("Время с начала потока, мс", ImGui::GetWindowHeight()<250 ? "ADU" : "Амплитуда, ADU");
        ImPlot::SetupAxisLimits(ImAxis_Y1, -3400, 3400, ImGuiCond_Once);
        if (!s.ms.empty()) {
            double now_ms = s.ms.back();
            double xmin = std::max(0.0, now_ms - window_ms);
            double xmax = std::max(window_ms, now_ms);
            ImPlot::SetupAxisLimits(ImAxis_X1, xmin, xmax, ImGuiCond_Always);
            ImPlot::SetNextLineStyle(ui::trace_i);
            ImPlot::PlotLine("I", s.ms.data(), s.raw_i.data(), (int)s.ms.size());
            ImPlot::SetNextLineStyle(ui::trace_q);
            ImPlot::PlotLine("Q", s.ms.data(), s.raw_q.data(), (int)s.ms.size());
            if (show_matched && s.has_rx) {
                ImPlot::SetNextLineStyle(ui::filter_i);
                ImPlot::PlotLine("I (фильтр /10)", s.ms.data(), s.filt_i.data(), (int)s.ms.size());
                ImPlot::SetNextLineStyle(ui::filter_q);
                ImPlot::PlotLine("Q (фильтр /10)", s.ms.data(), s.filt_q.data(), (int)s.ms.size());
            }
        }
        ImPlot::EndPlot();
    }
}

static void draw_polar_plot(const PlotSnapshot& s, double radius, const ImVec4& dots_color, const char *label) {
    if (ImPlot::BeginPlot("##polar", ImVec2(-1, -1), ImPlotFlags_Equal)) {
        ImPlot::SetupAxes("I", "Q");
        ui::iq_limits(radius);
        constexpr int circle_n = 96;
        double angles_x[circle_n+1], angles_y[circle_n+1];
        const double pi = 3.14159265358979323846;
        for (int ring = 1; ring <= 3; ring++) {
            for (int j = 0; j <= circle_n; j++) {
                double a = 2.0*pi*j/circle_n;
                angles_x[j] = (radius*ring/3.0)*std::cos(a);
                angles_y[j] = (radius*ring/3.0)*std::sin(a);
            }
            ImPlot::SetNextLineStyle(ui::rgb(178,195,220),1);
            if (ring == 1) ImPlot::PlotLine("##ring1", angles_x, angles_y, circle_n+1);
            if (ring == 2) ImPlot::PlotLine("##ring2", angles_x, angles_y, circle_n+1);
            if (ring == 3) ImPlot::PlotLine("##ring3", angles_x, angles_y, circle_n+1);
        }
        double hz[2] = {-radius, radius};
        double zero[2] = {0,0};
        ImPlot::SetNextLineStyle(ui::rgb(120,147,185),1.2f);
        ImPlot::PlotLine("##real_axis", hz, zero, 2);
        ImPlot::SetNextLineStyle(ui::rgb(120,147,185),1.2f);
        ImPlot::PlotLine("##imag_axis", zero, hz, 2);
        if (!s.sym_i.empty()) {
            ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 3.0f, dots_color, 0.0f, dots_color);
            ImPlot::PlotScatter(label, s.sym_i.data(), s.sym_q.data(), (int)s.sym_i.size());
        }
        ImPlot::EndPlot();
    }
}

static void draw_waterfall(const PlotSnapshot& s, int palette, double gamma, float db_min, float db_max) {
    static const ImPlotColormap colormaps[] = {
        ImPlotColormap_Viridis, ImPlotColormap_Plasma,
        ImPlotColormap_Hot, ImPlotColormap_Jet,
        ImPlotColormap_Cool, ImPlotColormap_Greys
    };
    palette = std::max(0, std::min(palette, 5));
    std::vector<double> pixels(s.waterfall_db.size(), 0.0);
    const double denom = std::max(1.0, (double)db_max - (double)db_min);
    for (size_t i = 0; i < pixels.size(); ++i) {
        double value = ((double)s.waterfall_db[i] - db_min) / denom;
        value = std::max(0.0, std::min(1.0, value));
        pixels[i] = std::pow(value, gamma);
    }
    ImPlot::PushColormap(colormaps[palette]);
    if (ImPlot::BeginPlot("##waterfall", ImVec2(-1, -1))) {
        ImPlot::SetupAxes("Частота от LO, МГц", "Строка");
        const int rows = s.waterfall_filled;
        ImPlot::SetupAxesLimits(-0.5, 0.5, 0, std::max(rows, 1), ImGuiCond_Always);
        if (rows)
            ImPlot::PlotHeatmap("##wf_cells", pixels.data(), rows,
                FFT_SIZE, 0.0, 1.0, nullptr,
                ImPlotPoint(-0.5, 0), ImPlotPoint(0.5, rows));
        ImPlot::EndPlot();
    }
    ImPlot::PopColormap();
}

static void draw_text_tx(Workspace &app) {
    ImGui::TextUnformatted("Сообщение TX");
    ImGui::InputTextMultiline("##TextTX", app.message, sizeof(app.message), {-1, 86});
    const std::string draft(app.message);
    ImGui::Text("UTF-8: %zu / %d байт", draft.size(), TEXT_MAX);
    if (draft.size() > TEXT_MAX) ImGui::TextColored(ui::rust, "Сократите сообщение");
    const bool ready = app.live.busy() && (app.options.demo || app.live.data->connected);
    ImGui::BeginDisabled(!ready || app.paused || !valid_text(draft));
    if (ui::primary("Передавать")) {
        app.options.message = draft;
        app.live.data->request_text(draft);
    }
    ImGui::EndDisabled();
    ImGui::BeginDisabled(app.options.message.empty());
    if (ImGui::Button("Остановить повторы", {-1,0})) {
        app.options.message.clear();
        if (ready) app.live.data->request_text("");
    }
    ImGui::EndDisabled();
    if (!ready) ImGui::TextDisabled("Ожидание подключения TX");
    else if (app.options.message.empty()) ImGui::TextDisabled("Текст не передаётся");
    else ImGui::TextWrapped("Повтор TX: %s",app.options.message.c_str());
}

static void draw_text_rx(const PlotSnapshot& s, bool pcm) {
    ImGui::TextUnformatted(pcm ? "Последний текст из PCM" : "Последний текст RX");
    if (s.decoded.frames) {
        ImGui::TextColored(ui::green,
            "#%u  |  %zu байт  |  CRC OK", unsigned(s.decoded.message_id), s.decoded.message.size());
        ImGui::TextWrapped("%s", s.decoded.message.c_str());
        if (ImGui::Button("Копировать текст", ImVec2(-1,0)))
            ImGui::SetClipboardText(s.decoded.message.c_str());
    } else {
        ImGui::TextWrapped("Ожидание кадра с Баркером и верной CRC.");
    }
    ImGui::Text("Кадры OK: %zu | Отброшено: %zu", s.decoded.frames, s.decoded.rejected);
}


static void draw_bits(const std::string& bits, const std::string& reference = {}) {
    ImGui::PushFont(ui::mono);
    const float cell = ImGui::CalcTextSize("00000000").x;
    const int cols = std::max(1,int((ImGui::GetContentRegionAvail().x+8)/(cell+8)));
    for (size_t j=0; j<bits.size(); j+=8) {
        if ((j/8)%cols) ImGui::SameLine(0,8);
        const bool error = !reference.empty() && bits.compare(j,8,reference,j,8);
        ImGui::TextColored(error ? ui::red : ui::ink, "%.8s", bits.c_str()+j);
    }
    ImGui::PopFont();
}

static void draw_frame(Workspace &app, const PlotSnapshot &s) {
    const bool demo = app.options.demo;
    const bool pcm = app.show_pcm;
    const bool rx = pcm || !app.options.tx;
    const auto &shown = pcm ? app.pcm.settings : app.options;
    const bool text = !shown.pattern;
    const bool qpsk = shown.qpsk;
    if (text && !pcm) {
        if (!demo) ImGui::TextWrapped("На TX и RX должны совпадать частота и модуляция.");
        if (demo || app.options.tx) draw_text_tx(app);
    }
    if (rx) {
        if (text && (pcm || s.has_rx)) draw_text_rx(s,pcm);
        const auto& f = s.decoded;
        if (ImGui::CollapsingHeader("RX: декодированные биты",
                text ? 0 : ImGuiTreeNodeFlags_DefaultOpen)) {
            if (!f.frames) ImGui::TextWrapped("Ожидание пакета с кодом Баркера-13...");
            else {
                if (text) {
                    ImGui::Text("Биты сообщения: %zu",8*f.message.size());
                    std::string payload;
                    for (unsigned char c : f.message)
                        for (int j=7; j>=0; --j) payload += char('0'+((c>>j)&1));
                    draw_bits(payload);
                } else {
                    ImGui::TextColored(f.errors_to_local_pattern ? ui::red : ui::green,
                                       "Ошибок %d / %d", f.errors_to_local_pattern,N);
                    ImGui::SameLine();
                    ImGui::TextDisabled("Принято %zu бит", f.bits.size());
                    draw_bits(f.bits,local_bits());
                }
                ImGui::Separator();
                ui::metric("Начало пакета","IQ %zu",f.start_sample);
                ui::metric("Сигнал / пауза","%.1f x",f.on_off_ratio);
                ui::metric("Баркер-13","%.3f / 1.0",f.barker_correlation);
                ui::metric("Поправка","%+.2f IQ",f.barker_offset);
                ui::metric("CFO","%+.1f Гц",f.coarse_cfo_hz);
                ImGui::TextDisabled("Последний обнаруженный пакет");
            }
        }
        ImGui::Spacing();
    }
    if (ImGui::CollapsingHeader("TX: биты и пауза", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (text) {
            ImGui::TextWrapped("UTF-8 до %d байт + заголовок и CRC", TEXT_MAX);
            ImGui::TextDisabled("Повтор до остановки или замены");
        } else {
            ImGui::TextDisabled("Локальный шаблон  /  tx_bits.h");
            draw_bits(local_bits());
        }
        const int length = packet_samples(qpsk, text);
        ui::metric("Биты / символы","%d / %d",bit_count(text),symbol_count(qpsk,text));
        ui::metric("Баркер / всего символов","%d / %d",BARKER_SIZE,frame_symbol_count(qpsk,text));
        if (!text && qpsk && N % 2) ImGui::TextWrapped("Последний QPSK-символ дополнен нулём");
        ui::metric("Пакет / пауза","%d / %d IQ",length,length);
    }
}

static void draw_sync(Workspace &app, const PlotSnapshot &s) {
    const auto& f = s.decoded;
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,ImVec2(8,5));
    ui::section("Символьная синхронизация");
    if (ImGui::Checkbox("Gardner TED",&app.sync.gardner)) app.set_sync();
    ui::metric("SPS / Kp / Ki","%d / %.3f / %.5f",SPS,TIMING_KP,TIMING_KI);
    ui::metric("Строб","%.4f",f.strobe_phase);
    ui::metric("Ошибка TED","%+.6f",f.timing_error);
    ui::section("Начальная синхронизация");
    ui::metric("Порог Баркера-13","%.2f",BARKER_THRESHOLD);
    if (f.frames) {
        ui::metric("Корреляция","%.3f",f.barker_correlation);
        ui::metric("Поправка","%+.2f IQ",f.barker_offset);
        ui::metric("Фаза Баркера","%+.1f°",f.barker_phase_deg);
    }
    ui::section("Частотная синхронизация");
    if (ImGui::Checkbox("Грубая CFO (FFT)", &app.sync.coarse)) app.set_sync();
    if (ImGui::Checkbox("Точная (Costas PLL)", &app.sync.costas)) app.set_sync();
    ui::metric("Kp / Ki","%.3f / %.4f",COSTAS_KP,COSTAS_KI);
    if (f.frames) {
        ui::metric("Грубая CFO","%+.2f Гц",f.coarse_cfo_hz);
        ui::metric("Поправка Costas","%+.2f Гц",f.residual_cfo_hz);
        ui::metric("Фаза Костаса","%+.3f рад",f.phase_rad);
        ui::metric("PED","%+.6f",f.costas_error);
        if (ImGui::GetContentRegionAvail().y >= ImGui::GetTextLineHeight())
            ImGui::TextDisabled("Последний найденный пакет");
    } else ImGui::TextDisabled("Ожидание пакета RX");
    ImGui::PopStyleVar();
}

static void draw_pcm(Workspace &app) {
    auto &pcm = app.pcm;
    ui::section("Открыть PCM");
    ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##path", "Путь к PCM", app.path, sizeof(app.path));
    ImGui::BeginDisabled(pcm.busy() || !app.path[0]);
    if (ui::primary("Прочитать PCM")) {
        app.loaded_path = app.path;
        app.load_pcm();
    }
    ImGui::EndDisabled();
    if (ImGui::Button("Показать LIVE", {-1,0})) app.show_pcm = false;
    if (pcm.data) {
        ImGui::Text("PCM: %zu / %zu IQ", pcm.data->current.load(), pcm.data->total.load());
        ImGui::TextWrapped("%s", pcm.status.c_str());
    }
    ImGui::TextDisabled("Формат: int16 I,Q");
    ImGui::TextWrapped("Выберите модуляцию и тип данных записи. При смене синхронизации запись обновится автоматически.");
}

static void draw_levels(Workspace &app) {
    const auto &o = app.options;
    auto &live = app.live;
    ui::section("Частота и усиление");
    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x-115);
    ImGui::BeginDisabled(o.e2e && live.busy());
    for (bool tx : {true,false}) {
        auto &mhz = tx ? app.tx_mhz : app.rx_mhz;
        if (ImGui::InputDouble(tx ? "TX, МГц" : "RX, МГц", &mhz, 1, 10, "%.3f",
                               ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            mhz = std::clamp(mhz, 70., 6000.);
            if (live.busy() && tx == o.tx) live.data->frequency = mhz * 1e6;
        }
    }
    ImGui::EndDisabled();
    float &gain = o.tx ? app.tx_gain : app.rx_gain;
    if (ImGui::SliderFloat(o.tx ? "TX, дБ" : "RX, дБ", &gain, o.tx ? -89 : 0, o.tx ? 0 : 70, "%.1f")
        && live.busy()) live.data->gain = gain;
    if (o.tx && ImGui::SliderFloat("Амплитуда", &app.amplitude, 0, 3200, "%.0f")
        && live.busy()) live.data->amplitude = app.amplitude;
    ImGui::PopItemWidth();
}

static bool valid_uri(const char *uri) {
    if (!uri[0]) return false;
    if (std::strncmp(uri, "ip:", 3)) return true;
    in_addr address{};
    return inet_pton(AF_INET, uri+3, &address) == 1;
}

static void draw_device(Workspace &app) {
    auto &live = app.live;
    ui::title("Подключение SDR");
    if (ImGui::RadioButton("USB", !std::strncmp(app.uri,"usb:",4))) std::strcpy(app.uri,"usb:");
    ImGui::SameLine();
    if (ImGui::RadioButton("IP", !std::strncmp(app.uri,"ip:",3))) std::strcpy(app.uri,"ip:192.168.3.1");
    ImGui::SetNextItemWidth(-46);
    ImGui::InputText("URI", app.uri, sizeof(app.uri));
    ImGui::Checkbox("Direct (SDR Gadget)", &app.options.direct);
    if (!valid_uri(app.uri)) ImGui::TextWrapped("Введите URI, например ip:192.168.3.1");
    ImGui::BeginDisabled(!valid_uri(app.uri));
    if (ui::primary(live.busy() ? "Переподключить" : "Подключить")) {
        app.options.uri = app.uri;
        app.start();
    }
    ImGui::EndDisabled();
    if (live.busy()) {
        ImGui::TextWrapped("%s",live.settings.uri.c_str());
    }
    if (!live.busy() && live.data && !live.data->error.empty())
        ImGui::TextWrapped("%s", live.data->error.c_str());
    draw_levels(app);
}

static void draw_transfer(Workspace &app) {
    auto &o = app.options;
    auto &live = app.live;
    const auto *m = live.data.get();
    const float w = ImGui::GetContentRegionAvail().x;
    ui::title(o.demo ? "Передача данных" : o.tx ? "Передача E2E" : "Приём E2E");
    ImGui::BeginDisabled(live.busy());
    if (o.demo || o.tx) {
        int type = ui::choice("Текст","Файл / фото", app.send_file, w);
        if (type >= 0) app.send_file = type == 1;
        ImGui::SetNextItemWidth(-1);
        if (app.send_file) {
            ImGui::InputTextWithHint("##input","Путь к файлу",app.input,sizeof(app.input));
            ImGui::TextDisabled("Или перетащите файл в окно");
        } else ImGui::InputTextWithHint("##message","Сообщение",app.message,sizeof(app.message));
    }
    if (!o.tx) {
        if (!o.demo || app.send_file) {
            ImGui::TextUnformatted("Сохранить как");
            ImGui::SetNextItemWidth(-1);
            ImGui::InputTextWithHint("##output","received.bin",app.output,sizeof(app.output));
        }
        ImGui::TextDisabled("Пропуск символов преамбулы");
        int skip = ui::choice("L = 1","L = 2",o.pilot_skip-1,w);
        if (skip >= 0) o.pilot_skip = skip+1;
    }
    ImGui::EndDisabled();
    if (m && !live.busy()) {
        ui::section("Последний запуск");
        ImGui::PushStyleColor(ImGuiCol_Text, m->error.empty() ? ui::green : ui::red);
        ImGui::TextWrapped("%s", live.status.c_str());
        ImGui::PopStyleColor();
    }
    if (m && m->total) {
        const size_t total = m->total, current = m->current;
        ImGui::ProgressBar(float(current)/total, {-1,9}, "");
        ui::metric("Пакеты","%zu / %zu",current,total);
        if (o.tx) ui::metric("Проход","%zu",m->pass.load());
        else {
            ui::metric("Восстановлено","%zu",m->repaired.load());
            ui::metric("Отклонено","%zu",m->rejected.load());
            ui::metric("Сдвиг","%+.1f Гц",m->offset_hz.load());
        }
    }
    if (!o.tx) {
        ui::section("Обработка RX");
        ImGui::Checkbox("Коррекция на графике", &app.corrected);
    }
    if (!o.demo) draw_levels(app);
}

static void draw_debug(const Workspace &app, const PlotSnapshot &s) {
    auto &o = app.show_pcm ? app.pcm.settings : app.options;
    const auto &f = s.decoded;
    ui::title("Диагностика потока");
    ui::metric("Режим", "%s", app.show_pcm ? "PCM" : o.demo ? "DEMO" : o.tx ? "TX" : "RX");
    ui::metric("Fs / SPS","%.0f kS/s / %d",FS/1000.,SPS);
    if (o.demo && !app.show_pcm) ui::metric("Сдвиг / шум","%+.0f Гц / %.0f ADU",o.offset,o.noise);
    if (!o.demo) ui::metric("TX / RX, МГц","%.3f / %.3f",app.tx_mhz,app.rx_mhz);
    ui::metric("Буферы / отсчёты IQ","%zu / %zu",s.buffers,s.samples);
    ui::metric("Пик / RMS, ADU","%.0f / %.1f",s.peak,s.rms);
    ui::metric("Строки STFT","%d / %d",s.waterfall_filled,WATERFALL_ROWS);
    ui::metric("Интерфейс","%.1f FPS",ImGui::GetIO().Framerate);
    if (f.frames) {
        ui::metric("Кадры / отклонено","%zu / %zu",f.frames,f.rejected);
        ui::metric("Выбрано символов","%zu",f.frames*f.synced_symbols.size());
        ui::metric("Gardner / строб","%+.6f / %.4f",f.timing_error,f.strobe_phase);
        ui::metric("FFT / Costas, Гц","%+.1f / %+.1f",f.coarse_cfo_hz,f.residual_cfo_hz);
        ui::metric("Costas PED","%+.5f",f.costas_error);
        if (o.pattern) draw_bits(f.bits,local_bits());
    }
    if (!o.demo && !o.e2e && !o.tx && !app.show_pcm)
        ImGui::TextWrapped("RX сохраняет первые 4,8 с в rx_recv.pcm, символы — в symbols.txt.");
    ui::section("Журнал событий");
    ImGui::BeginChild("##EventLog",{0,std::max(115.f,ImGui::GetContentRegionAvail().y)},true);
    {
        std::lock_guard<std::mutex> lock(log_mutex);
        for (const auto &line : events) ImGui::TextWrapped("%s", line.c_str());
    }
    ImGui::EndChild();
}

static void draw_channel(Workspace &app, bool compact) {
    auto &o = app.options;
    float offset = o.offset, noise = o.noise;
    const float rec = compact ? 86 : 158;
    const float space = ImGui::GetContentRegionAvail().x - (o.e2e ? 0 : rec + ui::gap);
    const float width = (space - ui::gap) * .5f;
    ImGui::SetNextItemWidth(width);
    if (ImGui::SliderFloat("##offset", &offset, -10000, 10000, "Сдвиг %+.0f Гц")) {
        o.offset = offset;
        if (app.live.busy()) app.live.data->offset = offset;
    }
    ImGui::SameLine(0,ui::gap);
    ImGui::SetNextItemWidth(width);
    if (ImGui::SliderFloat("##noise", &noise, 0, o.e2e ? 180 : 1400, "Шум %.0f ADU")) {
        o.noise = noise;
        if (app.live.busy()) app.live.data->noise = noise;
    }
    if (o.e2e) return;
    ImGui::SameLine(0,ui::gap);
    ImGui::BeginDisabled(app.paused || !app.live.busy());
    if (ImGui::Button(compact ? "Запись" : "Записать RX в PCM",{rec,31})) app.live.data->record = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Записать RX в PCM");
    ImGui::EndDisabled();
}

static void draw_toolbar(Workspace &app, bool compact) {
    auto &o = app.options;
    const bool old_tx = o.tx, old_pattern = o.pattern, old_qpsk = o.qpsk;
    ui::toolbar();
    ImGui::BeginDisabled(o.e2e && app.live.busy());
    if (!o.demo || !o.e2e) {
        int stream = ui::choice("RX","TX",app.show_pcm ? -1 : int(o.tx),compact ? 90 : 116);
        if (stream >= 0) {
            o.tx = stream == 1;
            app.show_pcm = false;
        }
        ImGui::SameLine(0,ui::gap);
    }
    if (o.e2e) {
        ui::title(o.demo ? "E2E   /   Симуляция" : "E2E   /   PlutoSDR");
        ImGui::SameLine(0,18);
        ImGui::TextDisabled("BPSK   ·   CRC32");
    } else {
        const int mod = ui::choice("BPSK","QPSK",o.qpsk,compact ? 132 : 158);
        if (mod >= 0) o.qpsk = mod == 1;
        ImGui::SameLine(0,ui::gap);
        int source = ui::choice("tx_bits.h","Текст",!o.pattern,compact ? 152 : 182);
        if (source >= 0) {
            o.pattern = source == 0;
            app.panel = FramePanel;
        }
    }
    ImGui::SameLine(0,ui::gap);
    if (o.demo) draw_channel(app,compact);
    else if (o.e2e) {
        ImGui::TextUnformatted("URI");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        ImGui::InputText("##uri",app.uri,sizeof(app.uri));
    } else {
        ImGui::TextDisabled("TX %.3f МГц    RX %.3f МГц",app.tx_mhz,app.rx_mhz);
    }
    ImGui::EndDisabled();
    ui::end_toolbar();
    if (old_pattern != o.pattern || old_qpsk != o.qpsk || (!o.demo && old_tx != o.tx)) {
        if (!o.demo && !o.e2e) o.message.clear();
        const bool reload = app.show_pcm;
        if (app.live.busy()) app.start();
        else {
            app.live.data.reset();
            app.live.status.clear();
        }
        if (reload) app.load_pcm();
    }
}

static void draw_inspector(Workspace &app, const PlotSnapshot &s, float height) {
    auto &o = app.options;
    ImGui::BeginChild(o.e2e ? "##transfer" : "##inspector",{0,height},true);
    if (o.e2e) {
        draw_transfer(app);
        ImGui::EndChild();
        return;
    }
    const char* panels[] = {"Кадр",o.demo ? "Синхронизация" : "Синхр.", "PCM","SDR"};
    const float cell = std::floor(ImGui::GetContentRegionAvail().x/(o.demo ? 4 : 4.2f));
    for (int i=0; i<(o.demo?3:4); ++i) {
        if (i) ImGui::SameLine(0,0);
        ui::tab(panels[i],i,app.panel,i==1 ? cell*(o.demo?2:1.2f) : cell,32,false);
    }
    ImGui::Separator();
    ImGui::PushID(app.panel);
    ImGui::BeginChild("##details",{0,0});
    const auto &shown = app.show_pcm ? app.pcm.settings : o;
    ImGui::PushFont(ui::bold);
    ImGui::TextColored(ui::blue,"%s  /  %s",app.show_pcm ? "PCM" : o.tx ? "TX" : "RX",
                       shown.qpsk ? "QPSK" : "BPSK");
    ImGui::PopFont();
    ImGui::SameLine(0,16);
    if (o.tx && !app.show_pcm) ImGui::TextDisabled("Символы: %zu",s.sym_i.size());
    else ImGui::TextDisabled("Кадры: %zu",s.decoded.frames);
    if (s.decoded.frames && app.panel != FramePanel) {
        if (shown.pattern)
            ImGui::TextColored(s.decoded.errors_to_local_pattern ? ui::red : ui::green,
                               "Ошибок %d / %d",s.decoded.errors_to_local_pattern,N);
        else ImGui::TextColored(ui::green,"CRC OK");
    }
    if (app.show_pcm && app.panel != PcmPanel && ImGui::Button("Показать LIVE",{-1,0}))
        app.show_pcm = false;
    switch (app.panel) {
        case FramePanel: draw_frame(app,s); break;
        case SyncPanel: draw_sync(app,s); break;
        case PcmPanel: draw_pcm(app); break;
        case DevicePanel: draw_device(app); break;
    }
    ImGui::EndChild();
    ImGui::PopID();
    ImGui::EndChild();
}

static void draw_action(Workspace &app) {
    auto &o = app.options;
    auto &live = app.live;
    if (o.e2e) {
        if (live.busy()) {
            ImGui::BeginDisabled(live.data->stop);
            if (ui::primary("Остановить",140)) live.data->stop = true;
            ImGui::EndDisabled();
        } else {
            const bool missing_input = app.send_file ? !app.input[0] : !app.message[0];
            const bool need_output = !o.tx && (!o.demo || app.send_file);
            ImGui::BeginDisabled(((o.demo || o.tx) && missing_input) ||
                                 (need_output && !app.output[0]) || (!o.demo && !valid_uri(app.uri)));
            if (ui::primary(o.demo ? "Передать" : o.tx ? "Запустить TX" : "Запустить RX",140)) {
                o.uri = app.uri;
                app.start();
            }
            ImGui::EndDisabled();
        }
    } else if (o.demo) {
        if (ui::primary(app.paused ? "Продолжить" : "Пауза",140)) {
            app.paused = !app.paused;
            if (live.data) live.data->pause = app.paused;
        }
    } else if (live.busy()) {
        if (ui::primary("Отключить",140)) {
            live.stop();
            o.message.clear();
        }
    } else if (ui::primary("Настройки SDR",140)) app.panel = DevicePanel;
}

static const char *status_label(const Workspace &app) {
    const auto &live = app.live;
    if (app.show_pcm) return "PCM";
    if (live.busy()) {
        if (live.data->stop) return "Остановка...";
        if (!app.options.demo && !live.data->connected) return "Подключение...";
        if (app.options.e2e) return app.options.tx || app.options.demo ? "Передача" : "Приём";
        if (app.paused) return "Пауза";
        return app.options.demo ? "Симуляция" : "Подключено";
    }
    if (live.data && !live.data->error.empty()) return "Ошибка";
    if (live.data && !live.data->result.empty()) return "Готово";
    return app.options.demo ? "Готово" : "Нет подключения";
}

}

int run_dashboard(Options options, bool autostart) {
#ifdef SDR_HARDWARE
    if (!options.demo) SoapySDR_registerLogHandler([](const SoapySDRLogLevel, const char* message) {
        if (message) log_event(std::string("SoapySDR: ") + message);
    });
#endif
    if (!glfwInit()) {
        fprintf(stderr, "Cannot initialize GLFW. Check DISPLAY/Wayland/X11.\n");
        return EXIT_FAILURE;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    GLFWwindow* window = glfwCreateWindow(1400, 880, "PlutoSDR  /  Анализ сигнала", nullptr, nullptr);
    if (!window) {
        fprintf(stderr, "Cannot create GLFW window.\n");
        glfwTerminate();
        return EXIT_FAILURE;
    }
    glfwSetWindowSizeLimits(window, 900, 600, GLFW_DONT_CARE, GLFW_DONT_CARE);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ui::setup();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    Options other;
    other.gui = true;
    other.demo = options.demo;
    other.e2e = !options.e2e;
    other.pattern = other.demo && !other.e2e;
    other.noise = other.e2e ? 45 : 90;
    if (!other.e2e) other.message.clear();
    Workspace modem_view(options.e2e ? other : options);
    Workspace transfer_view(options.e2e ? options : other);
    Workspace *active = options.e2e ? &transfer_view : &modem_view;
    if (autostart || (options.demo && !options.e2e)) active->start();

    std::string dropped;
    glfwSetWindowUserPointer(window, &dropped);
    glfwSetDropCallback(window, [](GLFWwindow *w, int n, const char **files) {
        if (n) *static_cast<std::string *>(glfwGetWindowUserPointer(w)) = files[0];
    });
    bool show_matched = true;
    int palette = 0;
    const char* palette_names[] = {"Viridis", "Plasma", "Hot", "Jet", "Cool", "Greys"};
    float gamma = 1.0f;
    float db_min = -100.0f, db_max = -25.0f;
    ImVec4 dots_color = ui::rgb(234, 84, 25, .86f);
    int page = ui::Overview;

    while (!glfwWindowShouldClose(window) && !interrupted) {
        glfwPollEvents();
        active->live.update_status();
        active->pcm.update_status();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        const bool compact = ImGui::GetMainViewport()->WorkSize.x < 1150;
        const bool was_e2e = active->options.e2e;
        const bool can_switch = !active->live.busy() || (options.demo && !was_e2e);
        ui::header(page,status_label(*active),active->paused);
        ImGui::BeginDisabled(!can_switch);
        if (ImGui::Button(was_e2e ? "Модем" : "E2E", {105,32})) {
            active = was_e2e ? &modem_view : &transfer_view;
            if (options.demo) {
                if (modem_view.live.busy()) modem_view.live.data->pause = !was_e2e || modem_view.paused;
                else if (was_e2e) modem_view.start();
            }
        }
        ImGui::EndDisabled();
        if (!can_switch && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("Остановите активный поток, чтобы сменить режим");
        ImGui::SameLine(0,10);
        auto &app = *active;
        if (!dropped.empty()) {
            if (app.options.e2e && !app.live.busy() && (app.options.demo || app.options.tx)) {
                std::snprintf(app.input,sizeof(app.input),"%s",dropped.c_str());
                app.send_file = true;
            }
            dropped.clear();
        }
        draw_action(app);
        draw_toolbar(app,compact);
        const bool tx = app.options.tx && !app.show_pcm;
        const auto &run = app.show_pcm ? app.pcm : app.live;
        PlotSnapshot s;
        if (run.data) s = (tx ? run.data->tx : run.data->rx).snapshot(app.corrected);
        const auto area = ui::content_size();
        const float side = std::clamp(area.x*.257f,310.f,390.f);
        const ImVec2 charts_size{area.x-side-ui::gap,area.y};
        if (page == ui::Diagnostics) {
            ImGui::BeginChild("##debug",charts_size,true);
            draw_debug(app,s);
            ImGui::EndChild();
            ImGui::SameLine(0,ui::gap);
        } else ui::charts(page,charts_size,[&](int chart) {
            const float w = ImGui::GetContentRegionAvail().x;
            if (chart == ui::Scope) {
                ui::title("Сигнал I/Q");
                if (!s.ms.empty() && w > 680) {
                    ImGui::SameLine(0,15);
                    ImGui::TextDisabled("%.3f мс",s.ms.back());
                }
                ui::right(319);
                ImGui::Checkbox("Фильтр",&show_matched);
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Показывать согласованный фильтр RX");
                ImGui::SameLine();
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderFloat("##time_window",&app.time_window,2,120,"Окно %.0f мс");
                draw_time_plot(s,show_matched,app.time_window);
            } else if (chart == ui::Symbols) {
                ui::title(w < 300 ? "IQ" : "Созвездие");
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Радиус = |IQ|, угол = arg(I+jQ). RX после синхронизации, TX до канала.");
                ui::right(std::min(205.f,w-(w<300?38.f:104.f)));
                ImGui::ColorEdit4("##dot_color",&dots_color.x,ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_AlphaBar);
                ImGui::SameLine();
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderFloat("##polar",&app.radius,.005f,5.f,"%.3f",ImGuiSliderFlags_Logarithmic);
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Полярный масштаб");
                const char *label = s.corrected ? (app.corrected ? "После коррекции" : "До коррекции") : "Символы";
                draw_polar_plot(s,app.radius,dots_color,label);
            } else {
                ui::title(w < 375 ? "STFT" : "Спектр  /  STFT");
                ui::right(w < 310 ? 108 : 212);
                if (w >= 310) {
                    ImGui::SetNextItemWidth(95);
                    ImGui::Combo("##palette",&palette,palette_names,IM_ARRAYSIZE(palette_names));
                    ImGui::SameLine();
                }
                if (ImGui::Button("Настроить",{108,0})) ImGui::OpenPopup("##colors");
                if (ImGui::BeginPopup("##colors")) {
                    ImGui::PushItemWidth(180);
                    ImGui::Combo("Палитра", &palette, palette_names, IM_ARRAYSIZE(palette_names));
                    ImGui::SliderFloat("Гамма", &gamma, 0.2f, 3.0f, "%.2f");
                    ImGui::SliderFloat("Нижний dB", &db_min, -150.0f, -20.0f, "%.0f");
                    ImGui::SliderFloat("Верхний dB", &db_max, -90.0f, 0.0f, "%.0f");
                    if (db_max < db_min + 5.0f) db_max = db_min + 5.0f;

                    ImGui::PopItemWidth();
                    ImGui::EndPopup();
                }
                draw_waterfall(s,palette,gamma,db_min,db_max);
            }
        });

        draw_inspector(app,s,area.y);
        const auto &current = app.show_pcm ? app.pcm : app.live;
        const auto status = current.status.substr(0,current.status.find('\n'));
        char summary[192];
        std::snprintf(summary,sizeof(summary),compact ?
                      "%s  ·  CS16  /  1 Мвыб/с  /  %d SPS  ·  Пик %.0f  ·  RMS %.1f" :
                      "%s   ·   CS16   /   1 Мвыб/с   /   %d SPS   ·   Пик %.0f   ·   RMS %.1f",
                      app.show_pcm ? "PCM" : tx ? "TX" : "RX",SPS,s.peak,s.rms);
        ui::footer(status.c_str(),summary);

        ImGui::Render();
        int fw, fh;
        glfwGetFramebufferSize(window, &fw, &fh);
        glViewport(0, 0, fw, fh);
        glClearColor(0.050f, 0.063f, 0.088f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return EXIT_SUCCESS;
}

}
