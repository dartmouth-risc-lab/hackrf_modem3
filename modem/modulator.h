#pragma once
#include <vector>
#include <complex>
#include <cstdint>

class BPSKModulator {
public:
    BPSKModulator(int sps = 8, double alpha = 0.35, int span = 6);

    std::vector<std::complex<float>> modulate(const std::vector<uint8_t>& bits);
    std::vector<uint8_t> differential_encode(const std::vector<uint8_t>& bits);

private:
    int sps;
    double alpha;
    int span;
    std::vector<double> rrc_taps;

    void generate_rrc();
};
