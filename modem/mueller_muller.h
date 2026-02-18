#pragma once
#include <vector>
#include <complex>

class MuellerMuller {
public:
    // sps: samples per symbol
    // max_syms: output cap per call (prevents runaway)
    // gain: loop gain (small ~1e-4 to 1e-2 depending on scaling)
    MuellerMuller(int sps, int max_syms, float gain);

    std::vector<std::complex<float>> process(const std::vector<std::complex<float>>& in);

private:
    int sps;
    int max_syms;
    float gain;

    // timing phase accumulator in samples
    float mu;
    // last decided symbol (hard decision) and previous
    std::complex<float> last_sym;
    std::complex<float> last_dec;

    static std::complex<float> interp_linear(const std::vector<std::complex<float>>& x, float t);
    static std::complex<float> slicer_bpsk(const std::complex<float>& x);
};
