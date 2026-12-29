#include "transfer.hpp"
#include "file.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>


namespace sdr::transfer {
namespace {
constexpr double TAU = 6.283185307179586;
constexpr uint32_t FLAG = 1u << 31;
constexpr size_t chunks(size_t n) { return std::max<size_t>(1, (n + CHUNK - 1) / CHUNK); }
constexpr size_t groups(size_t n) { return (n + GROUP - 1) / GROUP; }
constexpr double pilot(size_t n) {
    return (0xd391c5a7u >> (n % PILOT)) & 1 ? -1.0 : 1.0;
}

void put32(Bytes &b, uint32_t v) {
    for (int i = 3; i >= 0; --i) b.push_back(uint8_t(v >> (8 * i)));
}
uint32_t get32(const uint8_t *b) {
    return (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3];
}

void whiten(Bytes &b) {
    uint32_t x = 0x692abf17;
    for (auto &v : b) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        v ^= uint8_t(x);
    }
}
}

uint32_t crc32(const Bytes &bytes) {
    uint32_t c = ~0u;
    for (uint8_t v : bytes) {
        c ^= v;
        for (int i = 0; i < 8; ++i) c = (c >> 1) ^ ((c & 1) ? 0xedb88320u : 0u);
    }
    return ~c;
}

Bytes load(const std::string &path) {
    File f(std::fopen(path.c_str(), "rb"));
    if (!f) throw std::runtime_error("Не удалось открыть " + path);
    Bytes b;
    uint8_t block[16384];
    while (size_t n = std::fread(block, 1, sizeof block, f.get())) {
        if (b.size() + n > MAX_SIZE) throw std::runtime_error("Файл больше 16 МиБ");
        b.insert(b.end(), block, block + n);
    }
    if (std::ferror(f.get())) throw std::runtime_error("Ошибка чтения " + path);
    return b;
}

void save(const std::string &path, const Bytes &data) {
    File f(std::fopen(path.c_str(), "wbx"));
    if (!f) throw std::runtime_error("Нельзя создать " + path + ". Выберите новый путь.");
    const bool ok = data.empty() || std::fwrite(data.data(), 1, data.size(), f.get()) == data.size();
    if (std::fclose(f.release()) || !ok) {
        std::remove(path.c_str());
        throw std::runtime_error("Ошибка записи " + path);
    }
}

Sender::Sender(Bytes input, bool is_text)
    : data(std::move(input)), id(crc32(data)), text(is_text) {
    if (data.size() > MAX_SIZE) throw std::runtime_error("Лимит 16 МиБ");
}
size_t Sender::count() const { return chunks(data.size()); }
size_t Sender::frames() const { return count() + groups(count()); }

void Sender::modulate(size_t frame, int16_t *iq, double amplitude) const {
    const size_t group = frame / (GROUP + 1);
    const size_t first = group * GROUP, end = std::min(first + GROUP, count());
    const size_t index = first + frame % (GROUP + 1);
    const bool repair = index == end;
    Bytes b;
    b.reserve(WIRE);
    put32(b, id);
    put32(b, uint32_t(data.size()) | (text ? FLAG : 0));
    put32(b, repair ? (FLAG | uint32_t(group)) : uint32_t(index));
    b.resize(12 + CHUNK);
    for (size_t k = repair ? first : index; k < (repair ? end : index + 1); ++k)
        for (size_t j = 0; j < CHUNK && k * CHUNK + j < data.size(); ++j)
            b[12 + j] ^= data[k * CHUNK + j];
    put32(b, crc32(b));
    whiten(b);
    auto symbol = [&](double sign) {
        for (int j = 0; j < SPS; ++j) {
            *iq++ = int16_t(amplitude * sign);
            *iq++ = 0;
        }
    };
    for (size_t j = 0; j < PREAMBLE; ++j) symbol(pilot(j));
    for (uint8_t v : b)
        for (int i = 7; i >= 0; --i) symbol((v >> i) & 1 ? -1 : 1);
}

void Receiver::accept(const Bytes &b) {
    const uint32_t checksum = get32(b.data()), info = get32(b.data() + 4);
    const uint32_t seq = get32(b.data() + 8);
    const bool is_text = info & FLAG, repair = seq & FLAG;
    const size_t length = info & ~FLAG, index = seq & ~FLAG;
    const size_t total = chunks(length), group = repair ? index : index / GROUP;
    if (length > MAX_SIZE || index >= (repair ? groups(total) : total)) return;
    if (!count()) {
        id = checksum;
        text = is_text;
        data.resize(length);
        seen.resize(total);
        have_parity.resize(groups(total));
        parity.resize(groups(total) * CHUNK);
    }
    if (checksum != id || length != data.size() || text != is_text) return;
    const size_t p = group * CHUNK;
    if (repair) {
        std::copy_n(b.begin() + 12, CHUNK, parity.begin() + p);
        have_parity[group] = true;
    } else if (!seen[index]) {
        std::copy_n(b.begin() + 12, std::min(CHUNK, length - index * CHUNK),
                    data.begin() + index * CHUNK);
        seen[index] = true;
        ++received;
    }
    if (have_parity[group]) {
        const size_t first = group * GROUP, end = std::min(first + GROUP, total);
        size_t missing = end;
        for (size_t k = first; k < end; ++k) {
            if (seen[k]) continue;
            if (missing != end) return;
            missing = k;
        }
        if (missing != end) {
            for (size_t j = 0; j < CHUNK && missing * CHUNK + j < length; ++j) {
                uint8_t v = parity[p + j];
                for (size_t k = first; k < end; ++k)
                    if (k != missing && k * CHUNK + j < length) v ^= data[k * CHUNK + j];
                data[missing * CHUNK + j] = v;
            }
            seen[missing] = true;
            ++received;
            ++repaired;
        }
    }
    if (done() && crc32(data) != id)
        throw std::runtime_error("Не совпала CRC32 файла. Повторите приём.");
}

bool Receiver::decode(const IQ *s) {
    IQ known[PREAMBLE];
    for (size_t n = 0; n < PREAMBLE; ++n) known[n] = s[n * SPS] * pilot(n);
    double step = 0;
    for (size_t lag : {size_t(1), size_t(6), PILOT}) {
        IQ corr{};
        for (size_t n = pilot_skip; n + lag < PREAMBLE; ++n)
            corr += known[n + lag] * std::conj(known[n]);
        step += std::arg(corr * std::polar(1.0, -step * lag)) / lag;
    }
    IQ channel{};
    for (size_t n = pilot_skip; n < PREAMBLE; ++n)
        channel += known[n] * std::polar(1.0, -step * n);
    double phase = std::arg(channel) + step * PREAMBLE;
    const double level = std::abs(channel) / (PREAMBLE - pilot_skip);
    if (level < 1e-8) return false;

    Bytes b(WIRE);
    std::array<IQ, 8 * WIRE> corrected;
    for (size_t n = 0; n < corrected.size(); ++n) {
        const IQ z = s[(PREAMBLE + n) * SPS] * std::polar(1.0, -phase);
        corrected[n] = z;
        if (z.real() < 0) b[n / 8] |= 0x80 >> (n % 8);
        const double err = std::clamp((z.real() < 0 ? -1 : 1) * z.imag() / level, -1.0, 1.0);
        step += 0.001 * err;
        phase += step + 0.08 * err;
    }
    whiten(b);
    const auto crc = get32(b.data() + WIRE - 4);
    b.resize(WIRE - 4);
    if (crc32(b) != crc) return false;
    hz = step * (FS / SPS) / TAU;
    after.assign(corrected.begin(), corrected.end());
    before.resize(after.size());
    for (size_t n = 0; n < before.size(); ++n) before[n] = s[(PREAMBLE + n) * SPS];
    accept(b);
    return true;
}

void Receiver::discontinuity() { pending.clear(); }

void Receiver::push(const int16_t *iq, size_t count) {
    if (done()) return;
    pending.reserve(pending.size() + count);
    for (size_t n = 0; n < count; ++n) pending.emplace_back(iq[2*n], iq[2*n+1]);
    if (pending.size() < SAMPLES) return;
    std::vector<IQ> matched(pending.size() - SPS + 1);
    IQ sum{};
    for (size_t i = 0; i < pending.size(); ++i) {
        sum += pending[i];
        if (i >= SPS) sum -= pending[i - SPS];
        if (i >= SPS - 1) matched[i - SPS + 1] = sum / 32768.0;
    }
    auto score = [&](size_t i) {
        IQ cross{};
        double energy = 0, first = 0;
        IQ prev = matched[i] * pilot(0);
        for (size_t j = 1; j < PREAMBLE; ++j) {
            const IQ cur = matched[i + j*SPS] * pilot(j);
            cross += cur * std::conj(prev);
            energy += std::norm(cur);
            if (j == PILOT - 1) first = energy;
            prev = cur;
        }
        if (first < 0.2 * energy || first > 0.8 * energy) return 0.0;
        const double other = energy + std::norm(matched[i]) - std::norm(prev);
        return std::norm(cross) / (energy * other + 1e-15);
    };
    size_t i = 0;
    while (i + SAMPLES + SPS <= pending.size() && !done()) {
        if (score(i) < 0.50) { i += 3; continue; }
        size_t best = i;
        double peak = 0;
        for (size_t j = i; j <= i + SPS; ++j) {
            const double q = score(j);
            if (q > peak) { best = j; peak = q; }
        }
        if (decode(matched.data() + best)) i = best + SAMPLES;
        else { ++rejected; i = best + SPS; }
    }
    pending.erase(pending.begin(), pending.begin() + i);
}

}
