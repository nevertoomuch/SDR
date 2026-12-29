#pragma once

#include "dsp.hpp"
#include <cstdint>
#include <string>

namespace sdr::transfer {

using Bytes = std::vector<uint8_t>;
constexpr size_t CHUNK = 24, GROUP = 8, MAX_SIZE = 16 * 1024 * 1024;
constexpr size_t PILOT = 32, PREAMBLE = 2 * PILOT, WIRE = 12 + CHUNK + 4;
constexpr size_t SAMPLES = (PREAMBLE + 8 * WIRE) * SPS;

uint32_t crc32(const Bytes &bytes);
Bytes load(const std::string &path);
void save(const std::string &path, const Bytes &data);

struct Sender {
    Sender(Bytes input, bool text);
    size_t count() const;
    size_t frames() const;
    void modulate(size_t frame, int16_t *iq, double amplitude) const;
    Bytes data;
    uint32_t id;
    bool text;
};

struct Receiver {
    explicit Receiver(int skip = 2) : pilot_skip(skip == 1 ? 1 : 2) {}
    void push(const int16_t *iq, size_t count);
    void discontinuity();
    size_t count() const { return seen.size(); }
    bool done() const { return count() && received == count(); }
    Bytes data;
    bool text = false;
    size_t received = 0, rejected = 0, repaired = 0;
    uint32_t id = 0;
    double hz = 0;
    std::vector<IQ> before, after;
private:
    size_t pilot_skip;
    std::vector<IQ> pending;
    std::vector<bool> seen, have_parity;
    Bytes parity;
    bool decode(const IQ *symbols);
    void accept(const Bytes &packet);
};

}