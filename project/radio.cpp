#include "radio.hpp"

#include "modem.hpp"
#include "file.hpp"
#include "transfer.hpp"

#include <optional>
#include <stdexcept>
#include <unistd.h>

#ifdef SDR_HARDWARE
#include <SoapySDR/Device.h>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Formats.h>
#endif

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace sdr {
namespace {

#ifdef SDR_HARDWARE
constexpr long long NS_PER_SAMPLE = 1000;
constexpr long TIMEOUT_US = 1000000;

bool write_buffer(SoapySDRDevice *sdr, SoapySDRStream *stream,
                  const std::vector<int16_t> &buffer, long long time_ns) {
    const void *buffers[] = {buffer.data()};
    int flags = SOAPY_SDR_HAS_TIME;
    const size_t count = buffer.size() / 2;
    const int written = SoapySDRDevice_writeStream(
        sdr, stream, buffers, count, &flags, time_ns, TIMEOUT_US);
    if (written == static_cast<int>(count)) return true;
    if (written < 0) std::fprintf(stderr, "TX: %s\n", SoapySDR_errToStr(written));
    else std::fprintf(stderr, "TX: записано %d из %zu отсчётов\n", written, count);
    return false;
}

void apply_gain(SoapySDRDevice *sdr, int direction, Monitor &m, double &applied) {
    const double requested = m.gain.load();
    if (requested == applied) return;
    if (SoapySDRDevice_setGain(sdr, direction, 0, requested) != 0) {
        std::fprintf(stderr, "Усиление: %s\n", SoapySDRDevice_lastError());
        m.gain = applied;
        return;
    }
    applied = requested;
}

bool packet_tx(SoapySDRDevice *sdr, SoapySDRStream *stream, size_t mtu,
               const transfer::Sender &tx, Monitor &m, double gain, bool gui) {
    constexpr size_t guard = 100;
    constexpr size_t slot = guard + transfer::SAMPLES + guard;
    if (mtu < slot) throw std::runtime_error("Для E2E нужен MTU от 4040 отсчётов");
    std::vector<int16_t> buf(2 * mtu);
    m.total = tx.frames();
    std::printf("TX: %zu байт, CRC32 %08x, BPSK. Повтор до остановки.\n", tx.data.size(), tx.id);
    long long t = SoapySDRDevice_getHardwareTime(sdr, nullptr) + 10000000;
    size_t f = 0;
    while (!m.stopping()) {
        apply_gain(sdr, SOAPY_SDR_TX, m, gain);
        for (size_t j = 0; j + slot <= mtu; j += slot) {
            if (f == 0) {
                ++m.pass;
                if (m.pass == 1 || tx.frames() > 100)
                    std::printf("TX: проход %zu, %zu кадров\n", m.pass.load(), tx.frames());
            }
            tx.modulate(f, buf.data() + 2 * (j + guard), m.amplitude.load());
            m.current = ++f;
            if (f == tx.frames()) f = 0;
        }
        if (!write_buffer(sdr, stream, buf, t)) throw std::runtime_error("Ошибка передачи E2E");
        t += mtu * NS_PER_SAMPLE;
#ifdef SDR_GUI
        if (gui) m.tx.update(buf.data(), mtu);
#else
        (void)gui;
#endif
    }
    return true;
}

bool packet_rx(SoapySDRDevice *sdr, SoapySDRStream *stream, size_t mtu,
               const Options &o, Monitor &m, double gain) {
    transfer::Receiver rx(o.pilot_skip);
    std::vector<int16_t> buf(2 * mtu);
    std::printf("RX: ожидаю пакеты E2E, BPSK...\n");
    int last_percent = -1;
    while (!m.stopping() && !rx.done()) {
        apply_gain(sdr, SOAPY_SDR_RX, m, gain);
        void *buffers[] = {buf.data()};
        int flags = 0;
        long long time_ns = 0;
        const int n = SoapySDRDevice_readStream(
            sdr, stream, buffers, mtu, &flags, &time_ns, TIMEOUT_US);
        if (!n || n == SOAPY_SDR_TIMEOUT) continue;
        if (n == SOAPY_SDR_OVERFLOW) { rx.discontinuity(); continue; }
        if (n < 0) throw std::runtime_error(std::string("RX: ") + SoapySDR_errToStr(n));
        rx.push(buf.data(), n);
        m.total = rx.count();
        m.current = rx.received;
        m.repaired = rx.repaired;
        m.rejected = rx.rejected;
        m.offset_hz = rx.hz;
        if (rx.count()) {
            int percent = int(rx.received * 100 / rx.count());
            if (percent != last_percent) {
                std::printf("RX: %d%%  %zu/%zu  CFO %+.1f Hz  восстановлено %zu\n",
                            percent, rx.received, rx.count(), rx.hz, rx.repaired);
                last_percent = percent;
            }
        }
#ifdef SDR_GUI
        if (o.gui) {
            m.rx.update(buf.data(), n);
            if (!rx.after.empty()) m.rx.constellation(rx.before, rx.after);
        }
#endif
    }
    if (!rx.done()) {
        std::fprintf(stderr, "Приём прерван. Файл не сохранён.\n");
        return o.gui;
    }
    transfer::save(o.output, rx.data);
    m.result = "CRC32 OK · " + std::to_string(rx.data.size()) + " байт · " + o.output;
    if (rx.text) {
        std::string preview(rx.data.begin(), rx.data.begin() + std::min<size_t>(512, rx.data.size()));
        for (char &c : preview) if ((unsigned char)c < 32 || c == 127) c = ' ';
        m.result += "\n" + preview;
    }
    std::printf("%s\nCRC32 %08x\n", m.result.c_str(), rx.id);
    return true;
}

void tune(SoapySDRDevice *sdr, int direction, Monitor &m, double &frequency) {
    const double next = m.frequency.load();
    if (next == frequency) return;
    if (SoapySDRDevice_setFrequency(sdr, direction, 0, next, nullptr) != 0)
        throw std::runtime_error(SoapySDRDevice_lastError());
    frequency = next;
}

bool transmit(SoapySDRDevice *sdr, SoapySDRStream *stream, size_t mtu,
              const Options &o, Monitor &m, double gain) {
    const modem::Mode mode{o.qpsk, o.pattern};
    modem::Transmitter tx(mode, o.message);
    size_t to_record = 16 * mode.packet_samples();
    File recording;
    if (!o.gui) {
        recording.reset(std::fopen("txdata.pcm", "wb"));
        if (!recording) std::perror("txdata.pcm");
    }
    double frequency = o.frequency;
    std::vector<int16_t> buf(2 * mtu);
    while (!m.stopping()) {
        apply_gain(sdr, SOAPY_SDR_TX, m, gain);
        tune(sdr, SOAPY_SDR_TX, m, frequency);
        if (!o.pattern) m.update_text(tx);
        tx.fill(buf.data(), mtu, m.amplitude.load());
        if (recording) {
            const size_t count = std::min(to_record, mtu);
            if (std::fwrite(buf.data(), 2 * sizeof(int16_t), count, recording.get()) != count) {
                std::perror("txdata.pcm");
                recording.reset();
            }
            to_record -= count;
            if (!to_record) recording.reset();
        }
        for (size_t sent = 0; sent < mtu && !m.stopping();) {
            const void *buffers[] = {buf.data() + 2 * sent};
            int flags = 0;
            const int n = SoapySDRDevice_writeStream(sdr, stream, buffers, mtu - sent,
                                                     &flags, 0, TIMEOUT_US);
            if (n == SOAPY_SDR_TIMEOUT) continue;
            if (n <= 0) throw std::runtime_error(n ? SoapySDR_errToStr(n) : "TX: 0 IQ");
            sent += n;
        }
#ifdef SDR_GUI
        if (o.gui) m.tx.update(buf.data(), mtu, nullptr, mode.packet_samples());
#endif
    }
    return true;
}

#endif

class Capture {
    modem::Decoder rx;
    Monitor &m;
    const Options &o;
    SymbolFile symbols;
public:
    Capture(const Options &options, Monitor &monitor)
        : rx({options.qpsk, options.pattern}), m(monitor), o(options) {}
    void discontinuity() {
        rx.discontinuity();
#ifdef SDR_GUI
        m.rx.discontinuity();
#endif
    }
    void feed(const int16_t *data, size_t n, bool save = true) {
        const auto &f = rx.latest();
        const size_t frames = f.frames;
        const auto id = f.message_id;
        rx.feed(data, n, m.sync_settings(), save ? symbols.get() : nullptr);
        if (std::ferror(symbols.get())) throw std::runtime_error("Ошибка записи символов");
        if (frames != f.frames && (!frames || id != f.message_id || (o.pattern && f.frames % 100 == 0))) {
            if (o.pattern)
                std::printf("RX: %s  ошибок %d/%zu", f.bits.c_str(), f.errors_to_local_pattern, f.bits.size());
            else std::printf("RX #%u CRC16 OK: %s", unsigned(f.message_id), f.message.c_str());
            std::printf("   Баркер %.3f   CFO %+.1f Гц, остаток %+.1f Гц\n",
                        f.barker_correlation, f.coarse_cfo_hz, f.residual_cfo_hz);
        }
#ifdef SDR_GUI
        if (o.gui) m.rx.update(data, n, &f);
#endif
    }
    bool finish() {
        const auto &f = rx.latest();
        if (!f.frames) {
            m.error = "Кадры не найдены. Проверьте частоту, модуляцию и режим текста или битов.";
            std::fprintf(stderr, "%s\n", m.error.c_str());
            return false;
        }
        symbols.save();
        m.result = "Принято кадров " + std::to_string(f.frames) + " · symbols.txt";
        return true;
    }
};

#ifdef SDR_HARDWARE
bool receive(SoapySDRDevice *sdr, SoapySDRStream *stream, size_t mtu,
             const Options &o, Monitor &m, double gain) {
    Capture capture(o, m);
    File file(std::fopen("rx_recv.pcm", "wb"));
    if (!file) throw std::runtime_error("Не удалось открыть rx_recv.pcm");
    std::vector<int16_t> buffer(2 * mtu);
    double frequency = o.frequency;
    size_t remaining = o.gui ? 5000 * mtu : size_t(5 * FS);
    while (!m.stopping()) {
        apply_gain(sdr, SOAPY_SDR_RX, m, gain);
        if (frequency != m.frequency.load()) {
            tune(sdr, SOAPY_SDR_RX, m, frequency);
            capture.discontinuity();
        }
        void *buffers[] = {buffer.data()};
        int flags = 0;
        long long time_ns = 0;
        const int n = SoapySDRDevice_readStream(
            sdr, stream, buffers, mtu, &flags, &time_ns, TIMEOUT_US);
        if (!n || n == SOAPY_SDR_TIMEOUT) continue;
        if (n == SOAPY_SDR_OVERFLOW) { capture.discontinuity(); continue; }
        if (n < 0) throw std::runtime_error(SoapySDR_errToStr(n));
        const size_t save = std::min<size_t>(remaining, n);
        if (save && std::fwrite(buffer.data(), 2 * sizeof(int16_t), save, file.get()) != save)
            throw std::runtime_error("Ошибка записи rx_recv.pcm");
        remaining -= save;
        capture.feed(buffer.data(), n, !o.gui || save > 0);
    }
    if (std::fclose(file.release())) throw std::runtime_error("Ошибка записи rx_recv.pcm");
    return capture.finish();
}

#endif
} // namespace

bool read_pcm(const char *path, const Options &o, Monitor &m) {
    try {
        File file(std::fopen(path, "rb"));
        if (!file) throw std::runtime_error(std::string("Не удалось открыть ") + path);
#ifdef SDR_GUI
        if (o.gui) {
            if (std::fseek(file.get(), 0, SEEK_END)) throw std::runtime_error("Ошибка чтения PCM");
            const long bytes = std::ftell(file.get());
            constexpr long pair_bytes = 2 * sizeof(int16_t);
            if (bytes <= 0 || bytes % pair_bytes)
                throw std::runtime_error("PCM пуст или содержит неполную пару IQ");
            const long skip = std::max(0L, bytes / pair_bytes - 5000000L);
            if (std::fseek(file.get(), skip * pair_bytes, SEEK_SET))
                throw std::runtime_error("Ошибка перемещения в PCM");
            m.total = bytes / pair_bytes - skip;
            modem::Decoder rx({o.qpsk, o.pattern});
            std::array<int16_t, 1920> data{};
            const auto sync = m.sync_settings();
            while (!m.stopping() && m.current < m.total) {
                const size_t n = std::fread(data.data(), pair_bytes, data.size()/2, file.get());
                if (!n) throw std::runtime_error("Ошибка чтения PCM");
                rx.feed(data.data(), n, sync);
                m.rx.update(data.data(), n, &rx.latest());
                m.current += n;
            }
            m.result = std::string("PCM загружен: ") + path;
            return !m.stopping();
        }
#endif
        Capture capture(o, m);
        std::array<int16_t, 8192> buf;
        while (!m.stopping()) {
            const size_t bytes = std::fread(buf.data(), 1, sizeof buf, file.get());
            if (!bytes) break;
            if (bytes % (2 * sizeof(int16_t))) throw std::runtime_error("Неполная пара I/Q");
            capture.feed(buf.data(), bytes / (2 * sizeof(int16_t)));
        }
        if (std::ferror(file.get())) throw std::runtime_error("Ошибка чтения PCM");
        if (m.stopping()) return false;
        return capture.finish();
    } catch (const std::exception &e) {
        m.error = e.what();
        std::fprintf(stderr, "%s\n", e.what());
        return false;
    }
}

#ifndef SDR_HARDWARE
bool run_radio(const Options &, Monitor &m) {
    m.error = "Сборка без SoapySDR. Используйте ./main demo или ./main --e2e-demo";
    std::fprintf(stderr, "%s\n", m.error.c_str());
    return false;
}
#else
bool run_radio(const Options &o, Monitor &m) {
    if (o.tx && !o.e2e && !o.pattern && !(o.gui && o.message.empty()) && !modem::valid_text(o.message)) {
        m.error = "Укажите текст UTF-8 длиной от 1 до 128 байт";
        std::fprintf(stderr, "%s\n", m.error.c_str());
        return false;
    }
    std::optional<transfer::Sender> tx;
    try {
        if (o.e2e && o.tx) {
            if (o.input.empty())
                tx.emplace(transfer::Bytes(o.message.begin(), o.message.end()), true);
            else tx.emplace(transfer::load(o.input), false);
        } else if (o.e2e && access(o.output.c_str(), F_OK) == 0) {
            throw std::runtime_error("Файл уже существует. Выберите новый путь: " + o.output);
        }
    } catch (const std::exception &e) {
        m.error = e.what();
        std::fprintf(stderr, "%s\n", e.what());
        return false;
    }
    SoapySDRKwargs args{};
    SoapySDRKwargs_set(&args, "driver", "plutosdr");
    SoapySDRKwargs_set(&args, "uri", o.uri.c_str());
    if (o.direct) SoapySDRKwargs_set(&args, "direct", "1");
    SoapySDRKwargs_set(&args, "loopback", "0");
    auto *sdr = SoapySDRDevice_make(&args);
    SoapySDRKwargs_clear(&args);
    if (!sdr) {
        m.error = std::string("PlutoSDR: ") + SoapySDRDevice_lastError();
        std::fprintf(stderr, "%s\n", m.error.c_str());
        return false;
    }

    const int direction = o.tx ? SOAPY_SDR_TX : SOAPY_SDR_RX;
    const size_t channel = 0;
    const double gain = m.gain.load();
    bool ok = false;
    if (SoapySDRDevice_setSampleRate(sdr, direction, channel, FS) == 0 &&
        SoapySDRDevice_setFrequency(sdr, direction, channel, o.frequency, nullptr) == 0 &&
        SoapySDRDevice_setGain(sdr, direction, channel, gain) == 0) {
        auto *stream = SoapySDRDevice_setupStream(
            sdr, direction, SOAPY_SDR_CS16, &channel, 1, nullptr);
        if (stream) {
            const size_t mtu = o.gui && !o.e2e ? 960 : SoapySDRDevice_getStreamMTU(sdr, stream);
            if (mtu && SoapySDRDevice_activateStream(sdr, stream, 0, 0, 0) == 0) {
                m.connected = true;
                std::printf("%s %.0f MHz, MTU %zu\n", o.tx ? "TX" : "RX", o.frequency / 1e6, mtu);
                try {
                    if (o.e2e)
                        ok = tx ? packet_tx(sdr, stream, mtu, *tx, m, gain, o.gui)
                                : packet_rx(sdr, stream, mtu, o, m, gain);
                    else
                        ok = o.tx ? transmit(sdr, stream, mtu, o, m, gain)
                                  : receive(sdr, stream, mtu, o, m, gain);
                } catch (const std::exception &e) {
                    m.error = e.what();
                    std::fprintf(stderr, "%s\n", e.what());
                }
                SoapySDRDevice_deactivateStream(sdr, stream, 0, 0);
                m.connected = false;
            } else {
                m.error = "Ошибка активации потока или нулевой MTU.";
                std::fprintf(stderr, "%s\n", m.error.c_str());
            }
            SoapySDRDevice_closeStream(sdr, stream);
        } else {
            m.error = std::string("setupStream: ") + SoapySDRDevice_lastError();
            std::fprintf(stderr, "%s\n", m.error.c_str());
        }
    } else {
        m.error = std::string("Настройка PlutoSDR: ") + SoapySDRDevice_lastError();
        std::fprintf(stderr, "%s\n", m.error.c_str());
    }
    SoapySDRDevice_unmake(sdr);
    return ok;
}

#endif
} // namespace sdr
