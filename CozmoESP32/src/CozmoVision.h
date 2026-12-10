/*
 * CozmoVision.h
 *
 * Pure C++ (no Arduino dependencies) vision module for Anki Cozmo camera frames:
 *   1. minigrayToJpeg(): Converts Cozmo's JPEGMinimizedGray payload into standard JPEG bytes.
 *   2. decodeMiniGrayHalf(): Decodes 320x240 JPEGMinimizedGray directly into 160x120 grayscale
 *      using Cozmo's fixed Huffman/QTable and exact 4x4 half-scale IDCT.
 *   3. detectCube(): Detects Anki Cozmo Light Cube markers (Cube 1 Paperclip, Cube 2 Lamp,
 *      Cube 3 Deli Slicer) in a 160x120 grayscale frame, returning bounding box, normalized
 *      center offset, estimated distance in mm, and cube ID.
 */
#ifndef COZMO_VISION_H
#define COZMO_VISION_H

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace cozmovision {

constexpr int HALF_WIDTH  = 160;
constexpr int HALF_HEIGHT = 120;
constexpr int HALF_PIXELS = HALF_WIDTH * HALF_HEIGHT;  // 19,200 bytes

struct CubeDetection {
    bool  found   = false;
    int   cubeId  = 0;      // 1 = Paperclip, 2 = Anglepoise Lamp, 3 = Deli Slicer, 0 = generic
    float score   = 0.0f;   // Template normalized cross-correlation (0..1)
    int   x       = 0;      // Bounding box in 160x120 coords (multiply by 2 for 320x240)
    int   y       = 0;
    int   w       = 0;
    int   h       = 0;
    float cx      = 0.0f;   // Horizontal offset from center: -1.0 (far left) .. +1.0 (far right)
    float cy      = 0.0f;   // Vertical offset from center:   -1.0 (top)      .. +1.0 (bottom)
    float distMm  = 0.0f;   // Estimated distance from camera to marker in mm
};

// Converts Cozmo's JPEGMinimizedGray raw payload (mini[0] == 0) into a standard JPEG file.
bool minigrayToJpeg(const uint8_t* mini, size_t miniLen, int width, int height,
                    std::vector<uint8_t>& outJpeg);

// Decodes Cozmo's 320x240 (or 160x120) JPEGMinimizedGray directly into a 160x120 grayscale buffer.
// `outGray160x120` must hold at least HALF_PIXELS (19,200) bytes.
// Optional `errInfo` receives a diagnostic code on failure (0 = OK).
bool decodeMiniGrayHalf(const uint8_t* mini, size_t miniLen, uint8_t* outGray160x120,
                        int width = 320, int height = 240, int* errInfo = nullptr);

struct MotionResult {
    bool  detected = false;
    float ratio    = 0.0f;  // Fraction of changed pixels (0..1)
    float cx       = 0.0f;  // Horizontal centroid of motion (-1 left .. +1 right)
    float cy       = 0.0f;  // Vertical centroid of motion (-1 top .. +1 bottom)
    float left     = 0.0f;  // Motion ratio in left third
    float center   = 0.0f;  // Motion ratio in center third
    float right    = 0.0f;  // Motion ratio in right third
};

// Detects a Cozmo Light Cube marker in a 160x120 grayscale image.
// If `targetCubeId` is 1, 2, or 3, prefers/filters for that specific cube; 0 accepts any cube.
// If `strictTarget` is true and `targetCubeId` is 1..3, only accepts markers matching `targetCubeId`.
bool detectCube(const uint8_t* gray160x120, CubeDetection& out,
                int targetCubeId = 3, bool strictTarget = false);

// Fast zero-allocation motion detection between two 160x120 grayscale frames.
MotionResult detectMotion(const uint8_t* prevGray160x120, const uint8_t* currGray160x120,
                          uint8_t diffThresh = 24);

}  // namespace cozmovision

#endif  // COZMO_VISION_H
