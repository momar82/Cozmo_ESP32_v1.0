/*
 * CozmoVision.cpp
 *
 * Lightweight JPEGMinimizedGray half-scale decoder and Cozmo Light Cube marker detector.
 * Designed for ESP32 (ESP-WROOM-32) and unit-tested on PC.
 */
#include "CozmoVision.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace cozmovision {

namespace {

// Standard 324-byte Cozmo JPEGMinimizedGray header (from PyCozmo camera.py header50)
static const uint8_t MINIGRAY_HEADER[324] = {
    0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x01,
    0x00, 0x01, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43, 0x00, 0x10, 0x0B, 0x0C, 0x0E, 0x0C, 0x0A, 0x10,
    0x0E, 0x0D, 0x0E, 0x12, 0x11, 0x10, 0x13, 0x18, 0x28, 0x1A, 0x18, 0x16, 0x16, 0x18, 0x31, 0x23,
    0x25, 0x1D, 0x28, 0x3A, 0x33, 0x3D, 0x3C, 0x39, 0x33, 0x38, 0x37, 0x40, 0x48, 0x5C, 0x4E, 0x40,
    0x44, 0x57, 0x45, 0x37, 0x38, 0x50, 0x6D, 0x51, 0x57, 0x5F, 0x62, 0x67, 0x68, 0x67, 0x3E, 0x4D,
    0x71, 0x79, 0x70, 0x64, 0x78, 0x5C, 0x65, 0x67, 0x63, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x01, 0x28,
    0x01, 0x90, 0x01, 0x01, 0x11, 0x00, 0xFF, 0xC4, 0x00, 0xD2, 0x00, 0x00, 0x01, 0x05, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04,
    0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03,
    0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
    0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08,
    0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16,
    0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
    0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6,
    0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4,
    0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA,
    0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01,
    0x00, 0x00, 0x3F, 0x00
};

// Standard JPEG zigzag index -> natural (row * 8 + col)
static const uint8_t ZIGZAG_TO_NATURAL[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

// ---- Fast Huffman tables built once from MINIGRAY_HEADER -------------------
struct HuffTable {
    uint16_t minCode[17];
    int32_t  maxCode[17];
    int16_t  valPtr[17];
    uint8_t  symbols[162];
    bool     ready = false;

    void build(const uint8_t* counts16, const uint8_t* syms, int numSyms) {
        memcpy(symbols, syms, numSyms);
        uint32_t code = 0;
        int idx = 0;
        for (int len = 1; len <= 16; len++) {
            int cnt = counts16[len - 1];
            if (cnt > 0) {
                minCode[len] = static_cast<uint16_t>(code);
                valPtr[len]  = static_cast<int16_t>(idx);
                idx += cnt;
                code += cnt;
                maxCode[len] = static_cast<int32_t>(code - 1);
            } else {
                minCode[len] = 0;
                valPtr[len]  = 0;
                maxCode[len] = -1;
            }
            code <<= 1;
        }
        ready = true;
    }
};

static HuffTable gDcHuff;
static HuffTable gAcHuff;
static float     gHalfIdctW[4][4];  // Exact 2x2-averaged 8-point IDCT basis for u=0..3
static bool      gTablesInit = false;

static void initJpegTables() {
    if (gTablesInit) return;
    // DC table: MINIGRAY_HEADER[107..122] counts, [123..134] 12 syms
    gDcHuff.build(MINIGRAY_HEADER + 107, MINIGRAY_HEADER + 123, 12);
    // AC table: MINIGRAY_HEADER[136..151] counts, [152..313] 162 syms
    gAcHuff.build(MINIGRAY_HEADER + 136, MINIGRAY_HEADER + 152, 162);

    // Precompute exact 2x2-averaged 8-point IDCT weights for top-left 4x4 DCT coefficients:
    // For output half-scale pixel x in {0,1,2,3}, average 8-pt basis at i=2x and i=2x+1:
    //   C8(i, u) = (u==0 ? 1/sqrt(2) : 1) * 0.5 * cos((2*i + 1) * u * pi / 16)
    const double pi = 3.14159265358979323846;
    for (int x = 0; x < 4; x++) {
        for (int u = 0; u < 4; u++) {
            double alpha = (u == 0) ? (1.0 / sqrt(2.0)) : 1.0;
            double c0 = alpha * 0.5 * cos((2.0 * (2 * x)     + 1.0) * u * pi / 16.0);
            double c1 = alpha * 0.5 * cos((2.0 * (2 * x + 1) + 1.0) * u * pi / 16.0);
            gHalfIdctW[x][u] = static_cast<float>(0.5 * (c0 + c1));
        }
    }
    gTablesInit = true;
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len) : data_(data), len_(len) {}

    inline int getBit() {
        if (bitsLeft_ == 0) {
            if (pos_ >= len_) return -1;
            curByte_ = data_[pos_++];
            bitsLeft_ = 8;
        }
        bitsLeft_--;
        return (curByte_ >> bitsLeft_) & 1;
    }

    inline int getBits(int n) {
        int val = 0;
        for (int i = 0; i < n; i++) {
            int b = getBit();
            if (b < 0) return -1;
            val = (val << 1) | b;
        }
        return val;
    }

    inline int decodeHuff(const HuffTable& ht) {
        int32_t code = 0;
        for (int len = 1; len <= 16; len++) {
            int b = getBit();
            if (b < 0) return -1;
            code = (code << 1) | b;
            if (code <= ht.maxCode[len]) {
                int idx = ht.valPtr[len] + (code - ht.minCode[len]);
                return ht.symbols[idx];
            }
        }
        return -1;
    }

    inline int receiveExtend(int ssss) {
        if (ssss == 0) return 0;
        int v = getBits(ssss);
        if (v < 0) return 0;
        int thresh = 1 << (ssss - 1);
        if (v < thresh) {
            v -= (1 << ssss) - 1;
        }
        return v;
    }

private:
    const uint8_t* data_;
    size_t len_;
    size_t pos_ = 0;
    uint8_t curByte_ = 0;
    int bitsLeft_ = 0;
};

// ---- Precomputed 16x16 zero-mean normalized Cube 1/2/3 templates -----------
// Generated from pycozmo/cube_markers/{1,2,3}.png (middle [0.24..0.74] crop)
static const int8_t CUBE_TMPL[3][256] = {
    // Cube 1: Paperclip
    {
          39,  39,  33,   7,  -1,  21,  29,   0,  -6,  -3,  23,  39,  39,  39,  39,  39,
          39,  33,  -5, -32, -34, -24,  13,   7, -29, -34, -18,  25,  39,  39,  39,  39,
          32,  -5, -32, -33, -31, -34, -25,  13,   6, -29, -34, -17,  26,  39,  39,  39,
         -10, -32, -32,  -7,   9, -26, -34, -25,  13,   5, -29, -34, -16,  26,  39,  39,
         -34, -32,  -7,  32,  38,  14, -26, -34, -25,  13,   4, -29, -34, -16,  26,  39,
         -34,  -9,  32,  39,  39,  38,  14, -26, -34, -25,  13,   4, -29, -34, -16,  24,
         -34, -10,  32,  38,  36,  36,  35,  11, -28, -34, -24,  15,   4, -30, -34, -21,
         -34, -32,  -7,  28,   5, -13, -14, -15, -28, -34, -34, -24,  14,   2, -30, -34,
         -10, -32, -32,  -7,  20, -14, -33, -34, -34, -34, -34, -34, -24,  14,   2, -29,
          32,  -4, -32, -32,  -7,  20, -13, -33, -34, -29, -12, -10, -10,   1,  27,  -9,
          39,  33,  -4, -32, -32,  -7,  21, -11, -33, -31,   3,  34,  37,  35,   9, -27,
          39,  39,  33,  -4, -32, -32,  -7,  22, -11, -33, -29,   5,  34,  10, -28, -34,
          39,  39,  39,  33,  -4, -32, -32,  -7,  21, -12, -33, -29, -10, -28, -34, -25,
          39,  39,  39,  39,  32,  -6, -32, -32,  -7,  22, -13, -33, -34, -34, -21,  19,
          39,  39,  39,  39,  39,  32,  -7, -32, -32,  -5,  21, -10, -26, -16,  22,  38,
          39,  39,  39,  39,  39,  39,  31, -12, -34, -32,  -1,  31,  25,  32,  39,  39,
    },
    // Cube 2: Anglepoise Lamp
    {
          37,  37,  37,  35,  15,   0,  15,  35,  37,  32,   9,   1,  20,  36,  37,  37,
          37,  37,  35,   6, -29, -34, -28,   8,  30,  -4, -31, -34, -23,  16,  36,  37,
          37,  35,   5, -30, -34, -31, -34, -22, -10, -32, -34, -32, -35, -24,  16,  36,
          34,   5, -30, -34, -18,  11, -14, -21, -33, -34, -10,   8, -26, -34, -24,  13,
           1, -30, -34, -18,  23,  32,  -6, -33, -34,  -9,  29,  36,  14, -26, -34, -29,
         -33, -34, -18,  23,  32,  -2, -32, -34,  -9,  29,  37,  37,  36,  14, -25, -35,
         -34, -18,  24,  33,  -1, -32, -34, -10,  27,  32,  32,  32,  32,  31,   9, -27,
         -34,  -2,  34,  26, -21, -35, -32,   8,  20, -13, -19, -19, -19, -19, -20, -30,
         -35, -29,   6,  34,  17, -24, -34, -26,  11,   8, -29, -35, -35, -35, -35, -35,
         -23, -34, -30,   5,  34,  17, -24, -34, -26,  11,  10, -10, -17, -33, -35, -34,
          21, -18, -34, -30,   5,  34,  17, -24, -34, -26,  12,  26, -12, -34, -32,  -9,
          37,  23, -18, -34, -30,   5,  34,  18, -24, -34, -27, -18, -34, -32,  -4,  31,
          37,  37,  23, -19, -34, -29,   7,  34,  18, -23, -35, -35, -32,  -4,  32,  37,
          37,  37,  37,  22, -19, -34, -29,   6,  34,  18, -16, -22,   0,  32,  37,  37,
          37,  37,  37,  37,  22, -19, -34, -29,   6,  34,  32,  30,  35,  37,  37,  37,
          37,  37,  37,  37,  37,  20, -24, -35, -29,  11,  36,  37,  37,  37,  37,  37,
    },
    // Cube 3: Deli Slicer
    {
          41,  40,  18,  -3,  12,  37,  41,  41,  41,  41,  41,  41,  41,  41,  31,  31,
          40,  16, -23, -31, -27,   6,  38,  41,  41,  41,  41,  41,  41,  29,  -8,  19,
          12, -23, -31, -27, -30, -27,   6,  38,  41,  41,  41,  41,  29, -11, -27,  19,
         -27, -31, -19,  15, -10, -30, -27,   6,  39,  41,  41,  29, -11, -30, -24,  23,
         -31, -31, -10,  34,  31, -13, -31, -24,  27,  41,  29, -11, -30, -27,   9,  38,
          -7, -29, -29,  -4,  25, -12, -31, -24,  27,  28, -13, -30, -31, -22,  25,  41,
          34,  -3, -29, -29, -23, -30, -27,   5,  26, -13, -31, -29, -29, -31, -14,  26,
          34,  35,  -3, -29, -31, -30,   1,  24, -13, -31, -27,   6,   7, -26, -31, -19,
          -8,  30,  35,  -3, -29, -30,  -9, -14, -31, -27,   7,  38,  39,   9, -26, -31,
         -30, -11,  30,  35,  -3, -29, -31, -31, -27,   8,  38,  41,  41,  39,   9, -26,
         -31, -30, -11,  30,  22, -24, -31, -31, -16,  32,  41,  41,  41,  41,  34,  -9,
         -11, -30, -30, -14, -16, -31, -29, -30, -29,  -2,  35,  41,  41,  37,   3, -27,
          32,  -6, -30, -31, -31, -27,   6,  -4, -29, -29,  -2,  35,  37,   3, -28, -31,
          41,  21, -25, -31, -31, -20,  28,  35,  -3, -29, -29,  -4,   0, -28, -30, -14,
          27, -13, -31, -29, -30, -30, -11,  30,  35,  -3, -29, -30, -30, -30,  -9,  29,
         -16, -30, -29,   0, -12, -31, -30,  -8,  35,  34,  -9, -31, -31, -14,  29,  41,
    }
};

// Bilinear sample from 160x120 grayscale image
static inline float sampleGray(const uint8_t* gray, float fx, float fy) {
    if (fx < 0.0f) fx = 0.0f;
    if (fy < 0.0f) fy = 0.0f;
    if (fx > HALF_WIDTH - 1.001f)  fx = HALF_WIDTH - 1.001f;
    if (fy > HALF_HEIGHT - 1.001f) fy = HALF_HEIGHT - 1.001f;
    int x0 = static_cast<int>(fx);
    int y0 = static_cast<int>(fy);
    float dx = fx - x0;
    float dy = fy - y0;
    const uint8_t* row0 = gray + y0 * HALF_WIDTH;
    const uint8_t* row1 = row0 + HALF_WIDTH;
    float v0 = row0[x0] * (1.0f - dx) + row0[x0 + 1] * dx;
    float v1 = row1[x0] * (1.0f - dx) + row1[x0 + 1] * dx;
    return v0 * (1.0f - dy) + v1 * dy;
}

// Compute 16x16 normalized cross-correlation against Cube 1/2/3 across 8 symmetries
static void matchCubeTemplates(const uint8_t* gray, float x0, float y0, float w, float h,
                               int& bestCube, float& bestScore, float& secondScore) {
    // Check 5 slightly shifted interior crops (center + 4 bar-offset directions)
    static const float SHIFTS[5][2] = {
        { 0.00f,  0.00f },  // top/bottom face (no bar)
        { 0.00f, -0.045f }, // bar at bottom (upright side face)
        { 0.00f,  0.045f }, // bar at top (upside-down side face)
        {-0.045f, 0.00f },  // bar at right (sideways)
        { 0.045f, 0.00f }   // bar at left (sideways)
    };

    float cubeMax[3] = { -1.0f, -1.0f, -1.0f };
    float patch[256];

    for (int sh = 0; sh < 5; sh++) {
        float uStart = 0.24f + SHIFTS[sh][0];
        float vStart = 0.24f + SHIFTS[sh][1];
        float span   = 0.50f;

        float sum = 0.0f;
        for (int py = 0; py < 16; py++) {
            float fy = y0 + (vStart + ((py + 0.5f) / 16.0f) * span) * h;
            for (int px = 0; px < 16; px++) {
                float fx = x0 + (uStart + ((px + 0.5f) / 16.0f) * span) * w;
                float val = sampleGray(gray, fx, fy);
                patch[py * 16 + px] = val;
                sum += val;
            }
        }
        float mean = sum / 256.0f;
        float normSq = 0.0f;
        for (int i = 0; i < 256; i++) {
            patch[i] -= mean;
            normSq += patch[i] * patch[i];
        }
        if (normSq < 1e-2f) continue;
        float invNorm = 1.0f / (sqrtf(normSq) * 450.0f);

        for (int c = 0; c < 3; c++) {
            const int8_t* tmpl = CUBE_TMPL[c];
            for (int sym = 0; sym < 8; sym++) {
                bool flip = (sym & 4) != 0;
                int  rot  = sym & 3;
                float dot = 0.0f;
                for (int r = 0; r < 16; r++) {
                    for (int col = 0; col < 16; col++) {
                        int tc = flip ? (15 - col) : col;
                        int tr = r;
                        int sr, sc;
                        switch (rot) {
                            case 0: sr = tr;      sc = tc;      break;
                            case 1: sr = tc;      sc = 15 - tr; break;
                            case 2: sr = 15 - tr; sc = 15 - tc; break;
                            default: sr = 15 - tc; sc = tr;     break;
                        }
                        dot += patch[r * 16 + col] * static_cast<float>(tmpl[sr * 16 + sc]);
                    }
                }
                float ncc = dot * invNorm;
                if (ncc > cubeMax[c]) cubeMax[c] = ncc;
            }
        }
    }

    bestCube = 0;
    bestScore = -1.0f;
    secondScore = -1.0f;
    for (int c = 0; c < 3; c++) {
        if (cubeMax[c] > bestScore) {
            secondScore = bestScore;
            bestScore = cubeMax[c];
            bestCube = c + 1;
        } else if (cubeMax[c] > secondScore) {
            secondScore = cubeMax[c];
        }
    }
}

// Verify that candidate box (x0, y0, w, h) has a dark outer ring + bright inner margin + symbol
static bool verifyMarkerBox(const uint8_t* gray, float x0, float y0, float w, float h,
                            float& outContrast) {
    if (w < 10.0f || h < 10.0f || w > 125.0f || h > 110.0f) return false;
    float aspect = w / h;
    if (aspect < 0.50f || aspect > 1.95f) return false;
    if (x0 < 0.0f || y0 < 0.0f || x0 + w > HALF_WIDTH - 1.0f || y0 + h > HALF_HEIGHT - 1.0f) return false;

    // Sample 12 points along each of the 4 sides for:
    //   ring   at 0.045 inside box
    //   margin at 0.160 inside box
    float ringSum = 0.0f, marginSum = 0.0f;
    int ringN = 0, marginN = 0;
    constexpr int SAMPLES = 10;
    for (int i = 0; i < SAMPLES; i++) {
        float t = 0.22f + (0.56f * i) / (SAMPLES - 1);
        // Top, Bottom, Left, Right sides
        ringSum += sampleGray(gray, x0 + t * w, y0 + 0.045f * h);
        ringSum += sampleGray(gray, x0 + t * w, y0 + 0.955f * h);
        ringSum += sampleGray(gray, x0 + 0.045f * w, y0 + t * h);
        ringSum += sampleGray(gray, x0 + 0.955f * w, y0 + t * h);
        ringN += 4;

        marginSum += sampleGray(gray, x0 + t * w, y0 + 0.16f * h);
        marginSum += sampleGray(gray, x0 + t * w, y0 + 0.84f * h);
        marginSum += sampleGray(gray, x0 + 0.16f * w, y0 + t * h);
        marginSum += sampleGray(gray, x0 + 0.84f * w, y0 + t * h);
        marginN += 4;
    }

    float ringMean   = ringSum / ringN;
    float marginMean = marginSum / marginN;
    float contrast   = marginMean - ringMean;
    if (contrast < 16.0f) return false;

    // Also verify all 4 individual edges are noticeably darker than the inner margin
    float edgeMinContrast = 1e9f;
    for (int side = 0; side < 4; side++) {
        float rs = 0.0f;
        for (int i = 0; i < 6; i++) {
            float t = 0.25f + (0.50f * i) / 5.0f;
            float fx = (side < 2) ? (x0 + t * w) : (side == 2 ? x0 + 0.045f * w : x0 + 0.955f * w);
            float fy = (side >= 2) ? (y0 + t * h) : (side == 0 ? y0 + 0.045f * h : y0 + 0.955f * h);
            rs += sampleGray(gray, fx, fy);
        }
        float ec = marginMean - (rs / 6.0f);
        if (ec < edgeMinContrast) edgeMinContrast = ec;
    }
    if (edgeMinContrast < 10.0f) return false;

    // Verify the interior symbol area has real dark strokes (not an empty white square)
    float symSum = 0.0f, symSq = 0.0f, symMin = 255.0f;
    constexpr int G = 8;
    for (int py = 0; py < G; py++) {
        float fy = y0 + (0.24f + (0.52f * (py + 0.5f)) / G) * h;
        for (int px = 0; px < G; px++) {
            float fx = x0 + (0.24f + (0.52f * (px + 0.5f)) / G) * w;
            float v = sampleGray(gray, fx, fy);
            symSum += v;
            symSq  += v * v;
            if (v < symMin) symMin = v;
        }
    }
    float symMean = symSum / (G * G);
    float symVar  = symSq / (G * G) - symMean * symMean;
    float symStd  = (symVar > 0.0f) ? sqrtf(symVar) : 0.0f;
    if (symStd < 0.10f * contrast || (marginMean - symMin) < 15.0f) return false;

    outContrast = contrast;
    return true;
}

// Separable box mean into `meanOut` (160x120), using only a 120-byte column scratch buffer
static void boxMean(const uint8_t* gray, uint8_t* meanOut, int radius) {
    int win = 2 * radius + 1;

    // Horizontal pass -> meanOut
    for (int y = 0; y < HALF_HEIGHT; y++) {
        const uint8_t* row = gray + y * HALF_WIDTH;
        uint8_t* hrow = meanOut + y * HALF_WIDTH;
        int sum = 0;
        for (int dx = -radius; dx <= radius; dx++) {
            int sx = dx < 0 ? 0 : (dx >= HALF_WIDTH ? HALF_WIDTH - 1 : dx);
            sum += row[sx];
        }
        hrow[0] = static_cast<uint8_t>(sum / win);
        for (int x = 1; x < HALF_WIDTH; x++) {
            int rem = x - radius - 1;
            int add = x + radius;
            if (rem < 0) rem = 0;
            if (add >= HALF_WIDTH) add = HALF_WIDTH - 1;
            sum += static_cast<int>(row[add]) - static_cast<int>(row[rem]);
            hrow[x] = static_cast<uint8_t>(sum / win);
        }
    }

    // Vertical pass in-place using a 120-byte column copy
    uint8_t colIn[HALF_HEIGHT];
    for (int x = 0; x < HALF_WIDTH; x++) {
        for (int y = 0; y < HALF_HEIGHT; y++) {
            colIn[y] = meanOut[y * HALF_WIDTH + x];
        }
        int sum = 0;
        for (int dy = -radius; dy <= radius; dy++) {
            int sy = dy < 0 ? 0 : (dy >= HALF_HEIGHT ? HALF_HEIGHT - 1 : dy);
            sum += colIn[sy];
        }
        meanOut[x] = static_cast<uint8_t>(sum / win);
        for (int y = 1; y < HALF_HEIGHT; y++) {
            int rem = y - radius - 1;
            int add = y + radius;
            if (rem < 0) rem = 0;
            if (add >= HALF_HEIGHT) add = HALF_HEIGHT - 1;
            sum += static_cast<int>(colIn[add]) - static_cast<int>(colIn[rem]);
            meanOut[y * HALF_WIDTH + x] = static_cast<uint8_t>(sum / win);
        }
    }
}

}  // namespace

// ---- Public API ------------------------------------------------------------

bool minigrayToJpeg(const uint8_t* mini, size_t miniLen, int width, int height,
                    std::vector<uint8_t>& outJpeg) {
    if (!mini || miniLen < 2 || mini[0] != 0) {
        return false;
    }

    // Trim trailing 0xFF padding bytes
    size_t currLen = miniLen;
    while (currLen > 1 && mini[currLen - 1] == 0xFF) {
        currLen--;
    }
    if (currLen <= 1) return false;

    outJpeg.clear();
    outJpeg.reserve(sizeof(MINIGRAY_HEADER) + currLen + 64);
    outJpeg.insert(outJpeg.end(), MINIGRAY_HEADER, MINIGRAY_HEADER + sizeof(MINIGRAY_HEADER));

    // Patch height and width into SOF0 (bytes 0x5E..0x61)
    outJpeg[0x5E] = static_cast<uint8_t>((height >> 8) & 0xFF);
    outJpeg[0x5F] = static_cast<uint8_t>(height & 0xFF);
    outJpeg[0x60] = static_cast<uint8_t>((width >> 8) & 0xFF);
    outJpeg[0x61] = static_cast<uint8_t>(width & 0xFF);

    // Copy scan data (mini[1..currLen-1]) with 0xFF -> 0xFF 0x00 byte stuffing
    for (size_t i = 1; i < currLen; i++) {
        uint8_t b = mini[i];
        outJpeg.push_back(b);
        if (b == 0xFF) {
            outJpeg.push_back(0x00);
        }
    }
    outJpeg.push_back(0xFF);
    outJpeg.push_back(0xD9);
    return true;
}

bool decodeMiniGrayHalf(const uint8_t* mini, size_t miniLen, uint8_t* outGray160x120,
                        int width, int height, int* errInfo) {
    if (errInfo) *errInfo = 0;
    if (!mini || !outGray160x120 || miniLen < 2 || mini[0] != 0) {
        if (errInfo) *errInfo = -1;
        return false;
    }
    initJpegTables();

    // Keep full mini[1..miniLen-1] so trailing 0xFF padding bits at end of last MCU are never lost.
    const uint8_t* qtable = MINIGRAY_HEADER + 25;
    BitReader br(mini + 1, miniLen - 1);

    int blocksX = width / 8;
    int blocksY = height / 8;
    if (blocksX <= 0 || blocksY <= 0) {
        if (errInfo) *errInfo = -2;
        return false;
    }

    int dcPred = 0;
    float dct4[16];
    float tmp4[16];
    memset(outGray160x120, 128, HALF_PIXELS);

    int maxBx = (blocksX < 40) ? blocksX : 40;
    int maxBy = (blocksY < 30) ? blocksY : 30;

    for (int by = 0; by < blocksY; by++) {
        for (int bx = 0; bx < blocksX; bx++) {
            memset(dct4, 0, sizeof(dct4));

            // Decode DC coefficient
            int dcCat = br.decodeHuff(gDcHuff);
            if (dcCat < 0 || dcCat > 11) {
                if (errInfo) *errInfo = 10000 + (by * 100) + bx;
                // If we already decoded > 90% of the image, accept it gracefully
                return (by >= (blocksY * 9) / 10);
            }
            dcPred += br.receiveExtend(dcCat);
            dct4[0] = static_cast<float>(dcPred * static_cast<int>(qtable[0]));

            // Decode AC coefficients (k = 1..63)
            int k = 1;
            while (k < 64) {
                int rs = br.decodeHuff(gAcHuff);
                if (rs < 0) {
                    if (errInfo) *errInfo = 20000 + (by * 100) + bx;
                    return (by >= (blocksY * 9) / 10);
                }
                if (rs == 0x00) {
                    break;  // EOB
                }
                if (rs == 0xF0) {
                    k += 16;  // ZRL (16 zeros)
                    continue;
                }
                int run = (rs >> 4) & 0x0F;
                int ssss = rs & 0x0F;
                k += run;
                if (k >= 64) {
                    if (errInfo) *errInfo = 30000 + (by * 100) + bx;
                    return false;
                }
                int val = br.receiveExtend(ssss);
                uint8_t nat = ZIGZAG_TO_NATURAL[k];
                int v = nat >> 3;
                int u = nat & 7;
                if (u < 4 && v < 4) {
                    dct4[v * 4 + u] = static_cast<float>(val * static_cast<int>(qtable[k]));
                }
                k++;
            }

            if (bx >= maxBx || by >= maxBy) continue;

            // Separable 4x4 half-scale 2D IDCT:
            for (int v = 0; v < 4; v++) {
                const float* row = dct4 + v * 4;
                for (int x = 0; x < 4; x++) {
                    tmp4[v * 4 + x] =
                        row[0] * gHalfIdctW[x][0] +
                        row[1] * gHalfIdctW[x][1] +
                        row[2] * gHalfIdctW[x][2] +
                        row[3] * gHalfIdctW[x][3];
                }
            }
            int baseY = by * 4;
            int baseX = bx * 4;
            for (int y = 0; y < 4; y++) {
                uint8_t* dst = outGray160x120 + (baseY + y) * HALF_WIDTH + baseX;
                for (int x = 0; x < 4; x++) {
                    float sum =
                        tmp4[0 * 4 + x] * gHalfIdctW[y][0] +
                        tmp4[1 * 4 + x] * gHalfIdctW[y][1] +
                        tmp4[2 * 4 + x] * gHalfIdctW[y][2] +
                        tmp4[3 * 4 + x] * gHalfIdctW[y][3];
                    int pix = static_cast<int>(lroundf(sum + 128.0f));
                    if (pix < 0) pix = 0;
                    if (pix > 255) pix = 255;
                    dst[x] = static_cast<uint8_t>(pix);
                }
            }
        }
    }
    return true;
}

bool detectCube(const uint8_t* gray160x120, CubeDetection& out,
                int targetCubeId, bool strictTarget) {
    out = CubeDetection();
    if (!gray160x120) return false;

    // Ultra-compact fixed-size buffers:
    //   meanBuf : 19.2 KB (reused across both radii)
    //   darkBit :  2.4 KB (bit-packed dark mask)
    //   visBit  :  2.4 KB (bit-packed visited mask)
    //   ringQ   :  4.0 KB (circular BFS queue, max 2048 live frontier entries, zero realloc)
    // Total peak RAM: ~28 KB, zero dynamic growth possible!
    std::vector<uint8_t> meanBuf(HALF_PIXELS);
    std::vector<uint8_t> darkBit((HALF_PIXELS + 7) / 8);
    std::vector<uint8_t> visBit((HALF_PIXELS + 7) / 8);
    constexpr uint32_t RING_SIZE = 2048;
    constexpr uint32_t RING_MASK = RING_SIZE - 1;
    std::vector<uint16_t> ringQ(RING_SIZE);

    auto getBit = [](const std::vector<uint8_t>& bits, int idx) -> bool {
        return (bits[idx >> 3] & (1u << (idx & 7))) != 0;
    };
    auto setBit = [](std::vector<uint8_t>& bits, int idx) {
        bits[idx >> 3] |= static_cast<uint8_t>(1u << (idx & 7));
    };

    static const int RADII[2] = { 6, 3 };
    float bestRank = -1.0f;

    auto evaluateCandidate = [&](float x0, float y0, float w, float h) {
        float contrast = 0.0f;
        if (!verifyMarkerBox(gray160x120, x0, y0, w, h, contrast)) return;

        int cubeId = 0;
        float score = 0.0f;
        float second = 0.0f;
        matchCubeTemplates(gray160x120, x0, y0, w, h, cubeId, score, second);

        if (score < 0.42f) return;
        if (strictTarget && targetCubeId >= 1 && targetCubeId <= 3 && cubeId != targetCubeId) {
            return;
        }

        float rank = score;
        if (targetCubeId >= 1 && targetCubeId <= 3 && cubeId == targetCubeId) {
            rank += 0.35f;
        }
        rank += 0.002f * fminf(w, h);

        if (rank > bestRank) {
            bestRank = rank;
            out.found  = true;
            out.cubeId = cubeId;
            out.score  = score;
            out.x      = static_cast<int>(lroundf(x0));
            out.y      = static_cast<int>(lroundf(y0));
            out.w      = static_cast<int>(lroundf(w));
            out.h      = static_cast<int>(lroundf(h));
            float centerX = x0 + 0.5f * w;
            float centerY = y0 + 0.5f * h;
            out.cx     = (centerX - (HALF_WIDTH * 0.5f)) / (HALF_WIDTH * 0.5f);
            out.cy     = (centerY - (HALF_HEIGHT * 0.5f)) / (HALF_HEIGHT * 0.5f);
            float effPx = fmaxf(h, w * 0.90f);
            out.distMm = (effPx > 1.0f) ? (148.37f * 25.0f / effPx) : 999.0f;
        }
    };

    for (int rIdx = 0; rIdx < 2; rIdx++) {
        boxMean(gray160x120, meanBuf.data(), RADII[rIdx]);
        memset(darkBit.data(), 0, darkBit.size());
        for (int i = 0; i < HALF_PIXELS; i++) {
            int m = meanBuf[i];
            int thresh = (m * 11) / 100;
            if (thresh < 7) thresh = 7;
            if (static_cast<int>(gray160x120[i]) < m - thresh) {
                setBit(darkBit, i);
            }
        }

        // Pass A: Find dark-ring components (standard medium/far cubes)
        memset(visBit.data(), 0, visBit.size());
        for (int y = 1; y < HALF_HEIGHT - 1; y++) {
            for (int x = 1; x < HALF_WIDTH - 1; x++) {
                int startIdx = y * HALF_WIDTH + x;
                if (!getBit(darkBit, startIdx) || getBit(visBit, startIdx)) continue;

                uint32_t qHead = 0, qTail = 0;
                ringQ[qTail++ & RING_MASK] = static_cast<uint16_t>(startIdx);
                setBit(visBit, startIdx);

                int minX = x, maxX = x, minY = y, maxY = y;
                int count = 0;
                while (qHead != qTail) {
                    uint16_t cur = ringQ[qHead++ & RING_MASK];
                    int cx = cur % HALF_WIDTH;
                    int cy = cur / HALF_WIDTH;
                    count++;
                    if (cx < minX) minX = cx;
                    if (cx > maxX) maxX = cx;
                    if (cy < minY) minY = cy;
                    if (cy > maxY) maxY = cy;

                    const int nIdx[4] = {
                        (cx > 0) ? (cur - 1) : -1,
                        (cx + 1 < HALF_WIDTH) ? (cur + 1) : -1,
                        (cy > 0) ? (cur - HALF_WIDTH) : -1,
                        (cy + 1 < HALF_HEIGHT) ? (cur + HALF_WIDTH) : -1
                    };
                    for (int k = 0; k < 4; k++) {
                        int ni = nIdx[k];
                        if (ni >= 0 && getBit(darkBit, ni) && !getBit(visBit, ni)) {
                            setBit(visBit, ni);
                            if ((qTail - qHead) < RING_SIZE) {
                                ringQ[qTail++ & RING_MASK] = static_cast<uint16_t>(ni);
                            }
                        }
                    }
                }

                int bw = maxX - minX + 1;
                int bh = maxY - minY + 1;
                if (bw >= 11 && bh >= 11 && bw <= 115 && bh <= 105 &&
                    minX > 0 && maxX < HALF_WIDTH - 1 && minY > 0 && maxY < HALF_HEIGHT - 1) {
                    float fill = static_cast<float>(count) / static_cast<float>(bw * bh);
                    if (fill >= 0.12f && fill <= 0.80f) {
                        evaluateCandidate(static_cast<float>(minX), static_cast<float>(minY),
                                          static_cast<float>(bw), static_cast<float>(bh));
                    }
                }
            }
        }

        // Pass B: Find enclosed bright interior squares (close-up cubes where corners touch frame)
        memset(visBit.data(), 0, visBit.size());
        for (int y = 2; y < HALF_HEIGHT - 2; y++) {
            for (int x = 2; x < HALF_WIDTH - 2; x++) {
                int startIdx = y * HALF_WIDTH + x;
                if (getBit(darkBit, startIdx) || getBit(visBit, startIdx)) continue;

                uint32_t qHead = 0, qTail = 0;
                ringQ[qTail++ & RING_MASK] = static_cast<uint16_t>(startIdx);
                setBit(visBit, startIdx);

                int minX = x, maxX = x, minY = y, maxY = y;
                bool touchesEdge = false;
                bool overflowed = false;
                while (qHead != qTail) {
                    uint16_t cur = ringQ[qHead++ & RING_MASK];
                    int cx = cur % HALF_WIDTH;
                    int cy = cur / HALF_WIDTH;
                    if (cx < minX) minX = cx;
                    if (cx > maxX) maxX = cx;
                    if (cy < minY) minY = cy;
                    if (cy > maxY) maxY = cy;
                    if (cx == 0 || cx == HALF_WIDTH - 1 || cy == 0 || cy == HALF_HEIGHT - 1) {
                        touchesEdge = true;
                    }

                    const int nIdx[4] = {
                        (cx > 0) ? (cur - 1) : -1,
                        (cx + 1 < HALF_WIDTH) ? (cur + 1) : -1,
                        (cy > 0) ? (cur - HALF_WIDTH) : -1,
                        (cy + 1 < HALF_HEIGHT) ? (cur + HALF_WIDTH) : -1
                    };
                    for (int k = 0; k < 4; k++) {
                        int ni = nIdx[k];
                        if (ni >= 0 && !getBit(darkBit, ni) && !getBit(visBit, ni)) {
                            setBit(visBit, ni);
                            if ((qTail - qHead) < RING_SIZE) {
                                ringQ[qTail++ & RING_MASK] = static_cast<uint16_t>(ni);
                            } else {
                                overflowed = true;
                            }
                        }
                    }
                }

                if (touchesEdge || overflowed) continue;
                int iw = maxX - minX + 1;
                int ih = maxY - minY + 1;
                if (iw >= 9 && ih >= 9 && iw <= 95 && ih <= 90) {
                    float padX = iw * 0.14f;
                    float padY = ih * 0.14f;
                    evaluateCandidate(minX - padX, minY - padY,
                                      iw + 2.0f * padX, ih + 2.0f * padY);
                }
            }
        }
    }

    return out.found;
}

MotionResult detectMotion(const uint8_t* prevGray160x120, const uint8_t* currGray160x120,
                          uint8_t diffThresh) {
    MotionResult res;
    if (!prevGray160x120 || !currGray160x120) return res;

    int changed = 0, total = 0;
    int chL = 0, chC = 0, chR = 0;
    int totL = 0, totC = 0, totR = 0;
    float sumX = 0.0f, sumY = 0.0f;

    // Subsample 2x2 (80x60 = 4800 pixels) for <0.3 ms execution on ESP32
    for (int y = 2; y < HALF_HEIGHT - 2; y += 2) {
        const uint8_t* pRow = prevGray160x120 + y * HALF_WIDTH;
        const uint8_t* cRow = currGray160x120 + y * HALF_WIDTH;
        for (int x = 2; x < HALF_WIDTH - 2; x += 2) {
            total++;
            int region = (x < HALF_WIDTH / 3) ? 0 : (x < (2 * HALF_WIDTH) / 3 ? 1 : 2);
            if (region == 0) totL++;
            else if (region == 1) totC++;
            else totR++;

            int d = static_cast<int>(cRow[x]) - static_cast<int>(pRow[x]);
            if (d < 0) d = -d;
            if (d >= static_cast<int>(diffThresh)) {
                changed++;
                sumX += static_cast<float>(x);
                sumY += static_cast<float>(y);
                if (region == 0) chL++;
                else if (region == 1) chC++;
                else chR++;
            }
        }
    }

    if (total > 0) {
        res.ratio  = static_cast<float>(changed) / static_cast<float>(total);
        res.left   = totL > 0 ? static_cast<float>(chL) / static_cast<float>(totL) : 0.0f;
        res.center = totC > 0 ? static_cast<float>(chC) / static_cast<float>(totC) : 0.0f;
        res.right  = totR > 0 ? static_cast<float>(chR) / static_cast<float>(totR) : 0.0f;
        if (changed > 0) {
            float avgX = sumX / static_cast<float>(changed);
            float avgY = sumY / static_cast<float>(changed);
            res.cx = (avgX - HALF_WIDTH * 0.5f) / (HALF_WIDTH * 0.5f);
            res.cy = (avgY - HALF_HEIGHT * 0.5f) / (HALF_HEIGHT * 0.5f);
        }
        res.detected = (res.ratio >= 0.025f);
    }
    return res;
}

}  // namespace cozmovision
