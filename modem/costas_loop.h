#pragma once
#include <vector>
#include <complex>

class CostasLoop {
public:
    CostasLoop(float loop_bw = 0.01f, float damping = 0.707f)
        : phase(0.0f), freq(0.0f), loop_bw(loop_bw), damping(damping) {
        update_gains();
    }

    std::vector<std::complex<float>> process(const std::vector<std::complex<float>>& in);

private:
    float phase;
    float freq;
    float loop_bw, damping;
    float alpha, beta;

    void update_gains();
};
