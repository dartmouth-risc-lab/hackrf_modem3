// modem/packetizer.h
#pragma once
#include <vector>
#include <cstdint>
#include <cstdlib>

enum class PreambleType {
    ALT10,
    BARKER13,
    CUSTOM,
    PN63  // <--- ADDED THIS
};

class Packetizer {
public:
    Packetizer(PreambleType preamble_type = PreambleType::ALT10,
               size_t preamble_len = 32);

    std::vector<uint8_t> build_packet(const std::vector<uint8_t>& payload);
    std::vector<uint8_t> generate_preamble() const;

    uint16_t crc16_ccitt(const std::vector<uint8_t>& data) const;

private:
    PreambleType preamble_type;
    size_t preamble_len;

    std::vector<uint8_t> gen_alt10(size_t n) const;
    std::vector<uint8_t> gen_barker13() const;
    std::vector<uint8_t> gen_custom32() const;
    std::vector<uint8_t> gen_pn63() const; // <--- ADDED THIS
};

// Helper for quick lookups (optional)
inline std::vector<uint8_t> get_preamble_bits(PreambleType type) {
    switch (type) {
        case PreambleType::BARKER13:
            return {1,1,1,1,1,0,0,1,1,0,1,0,1};
        case PreambleType::ALT10:
            return {1,0,1,0,1,0,1,0,1,0};
        case PreambleType::CUSTOM:
            return {
                1,0,1,0,0,1,0,1,
                1,0,1,0,0,1,0,1,
                1,0,1,0,0,1,0,1,
                1,0,1,0,0,1,0,1
            };
        // PN63 is too long to hardcode inline comfortably, handled in .cc
        default:
            return {};
    }
}