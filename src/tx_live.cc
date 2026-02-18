// src/tx_live.cc
#include <iostream>
#include <vector>
#include <complex>
#include <csignal>
#include <atomic>
#include <thread>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <libhackrf/hackrf.h>
#include "modem/modulator.h"
#include "modem/packetizer.h"

// HackRF TX plumbing
static volatile bool stop_tx = false;
static std::vector<std::complex<float>> tx_waveform;
static std::atomic<size_t> tx_index(0);

static int tx_callback(hackrf_transfer* transfer) {
    int8_t* buf = reinterpret_cast<int8_t*>(transfer->buffer);
    size_t bytes = static_cast<size_t>(transfer->valid_length);
    size_t samples_needed = bytes / 2;

    size_t local_index = tx_index.load(std::memory_order_relaxed);
    size_t waveform_size = tx_waveform.size();
    if (waveform_size == 0) return 0;

    // We use a high scale to drive the AOM driver but keep it within DAC limits
    const float scale = 0.95f; 

    for (size_t i = 0; i < samples_needed; ++i) {
        if (local_index >= waveform_size) local_index = 0;

        // --- OPTICAL INTENSITY SHIFT ---
        // Take the Real part of the BPSK signal (-1.0 to 1.0)
        float s = tx_waveform[local_index].real();

        // Map [-1, 1] to [0, 1] for Intensity Modulation (AOM power)
        // This ensures phase flips result in intensity changes the APD can see.
        float intensity = (s + 1.0f) * 0.5f;
        float ic = std::max(0.0f, std::min(1.0f, intensity * scale));

        // Output to HackRF DAC (I only, Q=0)
        buf[2*i]   = static_cast<int8_t>(std::lrint(ic * 127.0f));
        buf[2*i+1] = 0; 

        ++local_index;
    }

    tx_index.store(local_index, std::memory_order_relaxed);
    return 0;
}

static void sigint_handler(int) { stop_tx = true; }

int main(int argc, char** argv) {
    std::cout << "[TX_LIVE] Starting Optical BPSK Intensity Modulator...\n";

    const int sps = 8;
    const double rolloff = 0.35;
    const int span = 6;
    const uint32_t sample_rate = 2000000;
    uint64_t freq_hz = 40000000ULL; // Default 40MHz for AOM center freq
    uint32_t txvga = 47;           // Max gain for AOM drive

    // Build PN63 Preamble for compatibility with rx_view
    Packetizer pkt(PreambleType::PN63, 0); 
    std::string msg = "OPTICAL_BPSK_LIVE";
    std::vector<uint8_t> payload(256, 0xAA); 
    std::copy(msg.begin(), msg.end(), payload.begin());
    
    // Build bits using the standard robust framing
    // [preamble][len][seq][payload][crc]
    std::vector<uint8_t> bits;
    auto bytes = pkt.build_packet(payload);
    for(uint8_t b : bytes) {
        for(int i=7; i>=0; i--) bits.push_back((b>>i)&1);
    }

    // Modulate to standard BPSK (-1..1)
    BPSKModulator mod(sps, rolloff, span);
    tx_waveform = mod.modulate(bits);
    
    // Add gap (20ms) for APD/AGC recovery
    size_t gap = (sample_rate * 20) / 1000;
    tx_waveform.insert(tx_waveform.end(), gap, {0.0f, 0.0f});

    // HackRF Init
    if (hackrf_init() != HACKRF_SUCCESS) return 1;
    hackrf_device* device = nullptr;
    if (hackrf_open(&device) != HACKRF_SUCCESS) {
        std::cerr << "Failed to open HackRF. Check USB connection.\n";
        return 1;
    }

    hackrf_set_sample_rate(device, sample_rate);
    hackrf_set_freq(device, freq_hz);
    hackrf_set_txvga_gain(device, txvga);

    std::signal(SIGINT, sigint_handler);
    hackrf_start_tx(device, tx_callback, nullptr);

    std::cout << "[TX_LIVE] Frequency: " << (freq_hz/1e6) << " MHz | VGA: " << txvga << "\n";
    while (!stop_tx) std::this_thread::sleep_for(std::chrono::milliseconds(100));

    hackrf_stop_tx(device);
    hackrf_close(device);
    hackrf_exit();
    return 0;
}