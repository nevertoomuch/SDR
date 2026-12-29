#include "radio.hpp"
#include "file.hpp"
#include "transfer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace sdr {
namespace {

class Channel {
public:
    void apply(int16_t *iq, size_t count, double offset_hz, double noise_stddev);
private:
    IQ rotation = std::polar(1.0, 0.7);
    std::mt19937 rng{2026};
    std::normal_distribution<double> gaussian{0.0, 1.0};
};

void Channel::apply(int16_t *iq, size_t count, double offset_hz, double noise_stddev) {
    const IQ step = std::polar(1.0, 6.283185307179586 * offset_hz / FS);
    auto sample = [&](double x) {
        if (noise_stddev > 0) x += noise_stddev * gaussian(rng);
        return int16_t(std::clamp(x, -32768., 32767.));
    };
    for (size_t j = 0; j < count; ++j) {
        const IQ z = IQ(iq[2*j], iq[2*j+1]) * rotation;
        iq[2*j] = sample(z.real());
        iq[2*j+1] = sample(z.imag());
        rotation *= step;
    }
    rotation /= std::abs(rotation);
}

}

#ifdef SDR_GUI
bool simulate_modem(const Options &o, Monitor &m) {
    using namespace std::chrono;
    const modem::Mode mode{o.qpsk, o.pattern};
    modem::Transmitter tx(mode, o.message);
    modem::Decoder rx(mode);
    Channel channel;
    std::array<int16_t, 1920> data{};
    constexpr size_t count = data.size()/2;
    rx.feed(data.data(), 377, m.sync_settings());
    m.rx.update(data.data(), 377, &rx.latest());
    File capture;
    size_t remaining = 0;
    char path[] = "demo-XXXXXX.pcm";
    auto next = steady_clock::now();
    auto notify = [&](std::string value) {
        std::lock_guard<std::mutex> lock(m.mutex);
        m.notice = std::move(value);
    };
    while (!m.stopping()) {
        if (m.pause) {
            std::this_thread::sleep_for(milliseconds(15));
            next = steady_clock::now();
            continue;
        }
        if (!mode.pattern) m.update_text(tx);
        tx.fill(data.data(), count, m.amplitude);
        m.tx.update(data.data(), count, nullptr, mode.packet_samples());
        channel.apply(data.data(), count, m.offset, m.noise);
        rx.feed(data.data(), count, m.sync_settings());
        m.rx.update(data.data(), count, &rx.latest());

        if (m.record.exchange(false) && !capture) {
            std::strcpy(path, "demo-XXXXXX.pcm");
            int fd = mkstemps(path, 4);
            if (fd >= 0) capture.reset(fdopen(fd, "wb"));
            if (capture) remaining = 24 * mode.packet_samples();
            else {
                if (fd >= 0) { close(fd); std::remove(path); }
                notify("Не удалось создать файл PCM");
            }
        }
        if (capture) {
            const size_t n = std::min(count, remaining);
            if (std::fwrite(data.data(), 2*sizeof(int16_t), n, capture.get()) != n) {
                capture.reset();
                std::remove(path);
                notify("Ошибка записи PCM");
            } else if ((remaining -= n) == 0) {
                if (std::fclose(capture.release())) {
                    std::remove(path);
                    notify("Ошибка сохранения PCM");
                } else notify(std::string("Запись RX сохранена: ") + path);
            }
        }
        next += microseconds(count);
        std::this_thread::sleep_until(next);
    }
    if (capture) {
        capture.reset();
        std::remove(path);
        m.result = "Запись PCM прервана";
    }
    return true;
}
#endif

bool simulate_transfer(const Options &o, Monitor &m) {
    using namespace transfer;
    try {
        if (!o.output.empty() && access(o.output.c_str(), F_OK) == 0)
            throw std::runtime_error("Файл уже существует. Выберите новое имя.");
        const bool text = o.input.empty();
        Sender tx(text ? Bytes(o.message.begin(), o.message.end()) : load(o.input), text);
        Receiver rx(o.pilot_skip);
        Channel channel;
        std::array<int16_t, 8192> iq{};
        m.total = tx.count();
        for (size_t i = 0; i < tx.frames() && !rx.done(); ++i) {
            if (m.stopping()) return false;
            iq.fill(0);
            tx.modulate(i, iq.data() + 2 * 103, 400);
            channel.apply(iq.data(), iq.size()/2, o.offset, o.noise);
            rx.push(iq.data(), iq.size()/2);
            m.current = rx.received;
            m.repaired = rx.repaired;
            m.rejected = rx.rejected;
            m.offset_hz = rx.hz;
#ifdef SDR_GUI
            if (o.gui && (i % 16 == 0 || rx.done())) {
                m.rx.update(iq.data(), iq.size()/2);
                if (!rx.after.empty()) m.rx.constellation(rx.before, rx.after);
            }
#endif
        }
        if (!rx.done() || tx.data != rx.data || tx.text != rx.text)
            throw std::runtime_error("Приём не завершён. Уменьшите шум или частотное смещение.");
        if (!o.output.empty()) save(o.output, rx.data);
        char info[150];
        std::snprintf(info, sizeof(info), "CRC32 %08X OK · %zu байт · Пакеты %zu · CFO %+.1f Гц",
                      rx.id, rx.data.size(), rx.count(), rx.hz);
        m.result = info;
        if (text) m.result += "\n" + std::string(rx.data.begin(), rx.data.end());
        if (!o.output.empty()) m.result += "\n" + o.output;
        std::printf("%s\n", m.result.c_str());
        return true;
    } catch (const std::exception &e) {
        m.error = e.what();
        std::fprintf(stderr, "%s\n", e.what());
        return false;
    }
}
}
