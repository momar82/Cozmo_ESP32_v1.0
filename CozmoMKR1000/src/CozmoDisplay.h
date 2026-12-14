#pragma once

#include <stdint.h>
#include <stddef.h>
#include <vector>

// Built-in facial expressions for Cozmo's 128x32 OLED screen
enum CozmoFace {
    FACE_NEUTRAL,     // Classic curious Cozmo eyes
    FACE_HAPPY,       // Cheerful smiling arched eyes
    FACE_ANGRY,       // Fierce angled brow eyes
    FACE_SAD,         // Drooping sad eyes
    FACE_SURPRISED,   // Wide open round eyes (O_O)
    FACE_HEARTS,      // Heart eyes (<3 <3)
    FACE_BLINK,       // Closed eye lines (-- --)
    FACE_WINK,        // Left eye open, right eye closed wink
    FACE_SLEEP,       // Sleeping eyes with 'Zzz'
    FACE_LOOK_LEFT,   // Pupils looking left
    FACE_LOOK_RIGHT,  // Pupils looking right
    FACE_LOOK_UP,     // Pupils looking up
    FACE_QUESTION     // Big question mark '?'
};

class CozmoDisplay {
public:
    static constexpr int WIDTH = 128;
    static constexpr int HEIGHT = 32;

    uint8_t pixels[HEIGHT][WIDTH / 8];

    CozmoDisplay();

    void clear();
    void fill();
    void setPixel(int x, int y, uint8_t color = 1);
    uint8_t getPixel(int x, int y) const;

    void drawLine(int x0, int y0, int x1, int y1, uint8_t color = 1);
    void drawRect(int x, int y, int w, int h, bool filled = false, uint8_t color = 1);
    void drawRoundRect(int x, int y, int w, int h, int radius, bool filled = false, uint8_t color = 1);
    void drawCircle(int cx, int cy, int r, bool filled = false, uint8_t color = 1);

    void drawChar(char c, int x, int y, uint8_t scale = 1, uint8_t color = 1);
    void drawText(const char* text, int x = -1, int y = -1, uint8_t scale = 2, uint8_t color = 1);

    void drawFace(CozmoFace face);

    // Encodes the 128x32 framebuffer into Cozmo's RLE format.
    // Writes to `out` up to `maxLen` bytes, returns number of bytes written.
    size_t encode(uint8_t* out, size_t maxLen) const;

    // Convenience std::vector encoder
    std::vector<uint8_t> encode() const;
};
