#pragma once

#include <array>
#include <complex>
#include <cstddef>
#include <vector>

namespace sdr {

using IQ = std::complex<double>;
inline constexpr double FS = 1e6;
inline constexpr int SPS = 10;

void fft(std::vector<IQ> &a);
bool export_symbols(const char *path);

}
