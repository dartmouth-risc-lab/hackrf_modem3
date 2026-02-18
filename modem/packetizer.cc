// modem/packetizer.cc
#include "packetizer.h"
#include <iostream>

Packetizer::Packetizer(PreambleType type, size_t len)
    : preamble_type(type), preamble_len(len) {}

std::vector<uint8_t> Packetizer::generate_preamble() const {
    switch (preamble_type) {
        case PreambleType::ALT10:    return gen_alt10(preamble_len);
        case PreambleType::BARKER13: return gen_barker13();
        case PreambleType::CUSTOM:   return gen_custom32();
        case PreambleType::PN63:     return gen_pn63(); // <--- HOOKED UP
    }
    return {};
}

std::vector<uint8_t> Packetizer::gen_alt10(size_t n) const {
    std::vector<uint8_t> out;
    for(size_t i=0; i<n; i++) out.push_back(i%2==0 ? 1 : 0);
    return out;
}

std::vector<uint8_t> Packetizer::gen_barker13() const {
    return {1,1,1,1,1,0,0,1,1,0,1,0,1};
}

std::vector<uint8_t> Packetizer::gen_custom32() const {
    return {
        1,0,1,0,0,1,0,1, 1,0,1,0,0,1,0,1,
        1,0,1,0,0,1,0,1, 1,0,1,0,0,1,0,1
    };
}

// --- NEW PN63 GENERATOR ---
std::vector<uint8_t> Packetizer::gen_pn63() const {
    // LFSR Parameters for PN63 (Matches rx_view.cc)
    // Order=6, Poly=0x03 (x^6 + x + 1), Seed=0x2F
    const int order = 6;
    const uint32_t poly_mask = 0x03;
    const uint32_t seed = 0x2F;
    const int L = (1 << order) - 1;
    
    uint32_t reg = seed & ((1 << order) - 1);
    if (reg == 0) reg = 1;
    
    std::vector<uint8_t> out;
    out.reserve(L);
    
    for (int i = 0; i < L; i++) {
        uint8_t bit = reg & 1u;
        out.push_back(bit);
        
        uint32_t x = reg & poly_mask;
        // Manual parity calculation to avoid __builtin dependency issues
        uint32_t p = 0;
        while (x) { p ^= (x & 1); x >>= 1; }
        
        reg >>= 1;
        reg |= (p << (order - 1));
    }
    return out;
}

std::vector<uint8_t> Packetizer::build_packet(const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> pre = generate_preamble();
    std::vector<uint8_t> pkt = pre; // Preamble
    
    // Convert payload bytes to bits (MSB first)
    std::vector<uint8_t> pay_bits;
    for (uint8_t b : payload) {
        for (int i=7; i>=0; i--) pay_bits.push_back((b >> i) & 1);
    }
    
    // Append Length (16-bit BE)
    uint16_t len = (uint16_t)pay_bits.size();
    for(int i=15; i>=0; i--) pkt.push_back((len >> i) & 1);
    
    // Append SEQ (16-bit BE) - hardcoded 0 for simple OOK test
    uint16_t seq = 0; 
    for(int i=15; i>=0; i--) pkt.push_back((seq >> i) & 1);
    
    // Append Payload Bits
    pkt.insert(pkt.end(), pay_bits.begin(), pay_bits.end());
    
    // Calculate CRC16 (CCITT-False)
    // Need bytes for CRC calc
    std::vector<uint8_t> crc_data;
    // Header bytes (Len + Seq)
    crc_data.push_back((len >> 8) & 0xFF);
    crc_data.push_back(len & 0xFF);
    crc_data.push_back((seq >> 8) & 0xFF);
    crc_data.push_back(seq & 0xFF);
    crc_data.insert(crc_data.end(), payload.begin(), payload.end());
    
    uint16_t crc = crc16_ccitt(crc_data);
    
    // Append CRC (16-bit BE)
    for(int i=15; i>=0; i--) pkt.push_back((crc >> i) & 1);
    
    return pkt;
}

uint16_t Packetizer::crc16_ccitt(const std::vector<uint8_t>& data) const {
    uint16_t crc = 0xFFFF;
    for (uint8_t b : data) {
        crc ^= ((uint16_t)b << 8);
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else crc <<= 1;
        }
    }
    return crc;
}