#include "CozmoDisplay.h"
#include "CozmoFont.h"
#include <cstring>
#include <cmath>
#include <cstdlib>

CozmoDisplay::CozmoDisplay() {
    clear();
}

void CozmoDisplay::clear() {
    std::memset(pixels, 0, sizeof(pixels));
}

void CozmoDisplay::fill() {
    std::memset(pixels, 0xFF, sizeof(pixels));
}

void CozmoDisplay::setPixel(int x, int y, uint8_t color) {
    if (x >= 0 && x < WIDTH && y >= 0 && y < HEIGHT) {
        if (color) {
            pixels[y][x >> 3] |= static_cast<uint8_t>(1u << (x & 7));
        } else {
            pixels[y][x >> 3] &= static_cast<uint8_t>(~(1u << (x & 7)));
        }
    }
}

uint8_t CozmoDisplay::getPixel(int x, int y) const {
    if (x >= 0 && x < WIDTH && y >= 0 && y < HEIGHT) {
        return static_cast<uint8_t>((pixels[y][x >> 3] >> (x & 7)) & 1u);
    }
    return 0;
}

void CozmoDisplay::drawLine(int x0, int y0, int x1, int y1, uint8_t color) {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (true) {
        setPixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
}

void CozmoDisplay::drawRect(int x, int y, int w, int h, bool filled, uint8_t color) {
    if (filled) {
        for (int row = y; row < y + h; row++) {
            for (int col = x; col < x + w; col++) {
                setPixel(col, row, color);
            }
        }
    } else {
        drawLine(x, y, x + w - 1, y, color);
        drawLine(x, y + h - 1, x + w - 1, y + h - 1, color);
        drawLine(x, y, x, y + h - 1, color);
        drawLine(x + w - 1, y, x + w - 1, y + h - 1, color);
    }
}

void CozmoDisplay::drawRoundRect(int x, int y, int w, int h, int radius, bool filled, uint8_t color) {
    if (radius <= 0) {
        drawRect(x, y, w, h, filled, color);
        return;
    }
    for (int row = y; row < y + h; row++) {
        for (int col = x; col < x + w; col++) {
            bool inCorner = false;
            // Top-left corner
            if (col < x + radius && row < y + radius) {
                int dx = col - (x + radius);
                int dy = row - (y + radius);
                if (dx * dx + dy * dy > radius * radius) inCorner = true;
            }
            // Top-right corner
            else if (col >= x + w - radius && row < y + radius) {
                int dx = col - (x + w - radius - 1);
                int dy = row - (y + radius);
                if (dx * dx + dy * dy > radius * radius) inCorner = true;
            }
            // Bottom-left corner
            else if (col < x + radius && row >= y + h - radius) {
                int dx = col - (x + radius);
                int dy = row - (y + h - radius - 1);
                if (dx * dx + dy * dy > radius * radius) inCorner = true;
            }
            // Bottom-right corner
            else if (col >= x + w - radius && row >= y + h - radius) {
                int dx = col - (x + w - radius - 1);
                int dy = row - (y + h - radius - 1);
                if (dx * dx + dy * dy > radius * radius) inCorner = true;
            }

            if (!inCorner) {
                if (filled) {
                    setPixel(col, row, color);
                } else {
                    // Check if on border
                    if (row == y || row == y + h - 1 || col == x || col == x + w - 1) {
                        setPixel(col, row, color);
                    }
                }
            }
        }
    }
}

void CozmoDisplay::drawCircle(int cx, int cy, int r, bool filled, uint8_t color) {
    if (filled) {
        for (int dy = -r; dy <= r; dy++) {
            for (int dx = -r; dx <= r; dx++) {
                if (dx * dx + dy * dy <= r * r) {
                    setPixel(cx + dx, cy + dy, color);
                }
            }
        }
    } else {
        int x = r;
        int y = 0;
        int err = 0;

        while (x >= y) {
            setPixel(cx + x, cy + y, color);
            setPixel(cx + y, cy + x, color);
            setPixel(cx - y, cy + x, color);
            setPixel(cx - x, cy + y, color);
            setPixel(cx - x, cy - y, color);
            setPixel(cx - y, cy - x, color);
            setPixel(cx + y, cy - x, color);
            setPixel(cx + x, cy - y, color);

            if (err <= 0) {
                y += 1;
                err += 2 * y + 1;
            }
            if (err > 0) {
                x -= 1;
                err -= 2 * x + 1;
            }
        }
    }
}

void CozmoDisplay::drawChar(char c, int x, int y, uint8_t scale, uint8_t color) {
    uint8_t uc = static_cast<uint8_t>(c);
    if (uc > 254) uc = 32; // fallback space

    const uint8_t* charCols = &font5x7[uc * 5];
    for (int col = 0; col < 5; col++) {
        uint8_t colByte = charCols[col];
        for (int row = 0; row < 8; row++) {
            if ((colByte >> row) & 1) {
                for (uint8_t sx = 0; sx < scale; sx++) {
                    for (uint8_t sy = 0; sy < scale; sy++) {
                        setPixel(x + col * scale + sx, y + row * scale + sy, color);
                    }
                }
            }
        }
    }
}

void CozmoDisplay::drawText(const char* text, int x, int y, uint8_t scale, uint8_t color) {
    if (!text || scale == 0) return;

    size_t len = strlen(text);
    if (len == 0) return;

    int charW = 5 * scale + scale; // 5 px char + 1 px inter-char space * scale
    int charH = 8 * scale;

    // Check for newline
    int lineCount = 1;
    size_t maxLineLen = 0;
    size_t curLineLen = 0;
    for (size_t i = 0; i < len; i++) {
        if (text[i] == '\n') {
            lineCount++;
            if (curLineLen > maxLineLen) maxLineLen = curLineLen;
            curLineLen = 0;
        } else {
            curLineLen++;
        }
    }
    if (curLineLen > maxLineLen) maxLineLen = curLineLen;

    int totalW = static_cast<int>(maxLineLen) * charW;
    int totalH = lineCount * charH;

    int startX = (x == -1) ? ((WIDTH - totalW) / 2) : x;
    if (startX < 0) startX = 0;
    int startY = (y == -1) ? ((HEIGHT - totalH) / 2) : y;
    if (startY < 0) startY = 0;

    int curX = startX;
    int curY = startY;

    for (size_t i = 0; i < len; i++) {
        if (text[i] == '\n') {
            curX = startX;
            curY += charH;
        } else {
            drawChar(text[i], curX, curY, scale, color);
            curX += charW;
        }
    }
}

void CozmoDisplay::drawFace(CozmoFace face) {
    clear();

    switch (face) {
        case FACE_NEUTRAL: {
            // Classic curious Cozmo eyes (width 26, height 20)
            drawRoundRect(30, 6, 26, 20, 5, true, 1);
            drawRoundRect(72, 6, 26, 20, 5, true, 1);
            break;
        }
        case FACE_HAPPY: {
            // Upward arched joyful eyes
            for (int eyeOffset : {30, 72}) {
                for (int x = 0; x < 26; x++) {
                    int h = static_cast<int>(12 - ((x - 13) * (x - 13)) / 16.0f);
                    if (h > 0) {
                        for (int dy = 0; dy < 6; dy++) {
                            int y = 18 - h + dy;
                            setPixel(eyeOffset + x, y, 1);
                        }
                    }
                }
            }
            break;
        }
        case FACE_ANGRY: {
            // Slanted inward fierce brow eyes
            for (int x = 30; x <= 55; x++) {
                int slope = static_cast<int>((x - 30) * 0.45f);
                for (int y = 8 + slope; y <= 25; y++) {
                    if (x <= 31 && y >= 24) continue;
                    setPixel(x, y, 1);
                }
            }
            for (int x = 72; x <= 97; x++) {
                int slope = static_cast<int>((97 - x) * 0.45f);
                for (int y = 8 + slope; y <= 25; y++) {
                    if (x >= 96 && y >= 24) continue;
                    setPixel(x, y, 1);
                }
            }
            break;
        }
        case FACE_SAD: {
            // Slanted outward drooping sad eyes
            for (int x = 30; x <= 55; x++) {
                int slope = static_cast<int>((55 - x) * 0.45f);
                for (int y = 8 + slope; y <= 25; y++) {
                    setPixel(x, y, 1);
                }
            }
            for (int x = 72; x <= 97; x++) {
                int slope = static_cast<int>((x - 72) * 0.45f);
                for (int y = 8 + slope; y <= 25; y++) {
                    setPixel(x, y, 1);
                }
            }
            break;
        }
        case FACE_SURPRISED: {
            // Wide open round eyes (O_O)
            drawCircle(43, 16, 11, true, 1);
            drawCircle(85, 16, 11, true, 1);
            // Black inner pupil
            drawCircle(43, 16, 4, true, 0);
            drawCircle(85, 16, 4, true, 0);
            break;
        }
        case FACE_HEARTS: {
            // Heart-shaped eyes (<3 <3)
            auto drawHeart = [this](int cx, int cy) {
                for (int dy = -10; dy <= 12; dy++) {
                    for (int dx = -12; dx <= 12; dx++) {
                        float nx = dx / 11.0f;
                        float ny = -dy / 10.0f + 0.2f;
                        float term = nx * nx + ny * ny - 1.0f;
                        if (term * term * term - (nx * nx) * (ny * ny * ny) <= 0.0f) {
                            setPixel(cx + dx, cy + dy, 1);
                        }
                    }
                }
            };
            drawHeart(43, 16);
            drawHeart(85, 16);
            break;
        }
        case FACE_BLINK: {
            // Closed straight eye slits (-- --)
            drawRect(30, 15, 26, 3, true, 1);
            drawRect(72, 15, 26, 3, true, 1);
            break;
        }
        case FACE_WINK: {
            // Left eye normal, right eye blinking
            drawRoundRect(30, 6, 26, 20, 5, true, 1);
            drawRect(72, 15, 26, 3, true, 1);
            break;
        }
        case FACE_SLEEP: {
            // Sleeping closed downward curve eyes with 'Zzz'
            for (int eyeOffset : {30, 72}) {
                for (int x = 0; x < 26; x++) {
                    int h = static_cast<int>(((x - 13) * (x - 13)) / 22.0f);
                    for (int dy = 0; dy < 3; dy++) {
                        setPixel(eyeOffset + x, 18 + h + dy, 1);
                    }
                }
            }
            drawText("Zzz", 102, 2, 1, 1);
            break;
        }
        case FACE_LOOK_LEFT: {
            // Eyes with pupil shifted left
            drawRoundRect(30, 6, 26, 20, 5, true, 1);
            drawRoundRect(72, 6, 26, 20, 5, true, 1);
            // Black cutouts to show pupil looking left
            drawRect(45, 9, 8, 14, true, 0);
            drawRect(87, 9, 8, 14, true, 0);
            break;
        }
        case FACE_LOOK_RIGHT: {
            // Eyes with pupil shifted right
            drawRoundRect(30, 6, 26, 20, 5, true, 1);
            drawRoundRect(72, 6, 26, 20, 5, true, 1);
            drawRect(33, 9, 8, 14, true, 0);
            drawRect(75, 9, 8, 14, true, 0);
            break;
        }
        case FACE_LOOK_UP: {
            // Shifted up
            drawRoundRect(30, 2, 26, 18, 5, true, 1);
            drawRoundRect(72, 2, 26, 18, 5, true, 1);
            break;
        }
        case FACE_QUESTION: {
            drawCircle(64, 16, 14, false, 1);
            drawText("?", 60, 9, 2, 1);
            break;
        }
    }
}

size_t CozmoDisplay::encode(uint8_t* out, size_t maxLen) const {
    if (!out || maxLen < 2) return 0;

    std::vector<uint8_t> buffer;
    std::vector<uint8_t> cur_col;
    std::vector<uint8_t> last_col;
    int skip_cols = 0;
    int repeat_cols = 0;
    int x = 0;
    int y = 0;

    auto flush_skip_cols = [&]() {
        if (skip_cols > 0) {
            repeat_cols = 0;
            last_col.clear();
            if (!buffer.empty()) {
                uint8_t cmd = buffer.back();
                if ((cmd & 0xc3) == 0x80 || (cmd & 0xc3) == 0xc0) {
                    buffer.pop_back();
                }
            }
        }
        while (skip_cols >= 64) {
            buffer.push_back(63);
            skip_cols -= 64;
        }
        if (skip_cols > 0) {
            buffer.push_back(skip_cols - 1);
            skip_cols = 0;
        }
    };

    auto flush_repeat_cols = [&]() {
        if (repeat_cols > 0) {
            if (!buffer.empty()) {
                uint8_t cmd = buffer.back();
                if ((cmd & 0xc3) == 0x80 || (cmd & 0xc3) == 0xc0) {
                    buffer.pop_back();
                }
            }
        }
        while (repeat_cols >= 64) {
            buffer.push_back(0x40 + 0x3f);
            repeat_cols -= 64;
        }
        if (repeat_cols > 0) {
            buffer.push_back(0x40 + repeat_cols - 1);
            repeat_cols = 0;
        }
    };

    while (x < WIDTH && y < HEIGHT) {
        uint8_t color = getPixel(x, y);
        y++;
        int cnt = 0;
        if (y < HEIGHT) {
            while (getPixel(x, y) == color) {
                cnt++;
                y++;
                if (y >= HEIGHT) {
                    x++;
                    y = 0;
                    break;
                }
            }
        } else {
            x++;
            y = 0;
        }

        int cmd = -1;
        if (color) {
            if (cnt <= 15) {
                cmd = 0x80 + (cnt << 2) + 0x01;
            } else {
                cmd = 0xc0 + ((cnt - 16) << 2) + 0x01;
            }
        } else {
            if (cnt <= 15) {
                cmd = 0x80 + (cnt << 2);
            } else if (cnt < 31) {
                cmd = 0xc0 + ((cnt - 16) << 2);
            } else {
                skip_cols++;
            }
        }

        if (cmd != -1) {
            if (y == 0) {
                flush_skip_cols();
                if ((cmd & 0xc3) == 0x81 || (cmd & 0xc3) == 0xc1) {
                    cmd += 1;
                }
            }
            cur_col.push_back(static_cast<uint8_t>(cmd));
        }

        if (y == 0) {
            if (skip_cols == 0) {
                if (cur_col == last_col && !cur_col.empty()) {
                    repeat_cols++;
                } else {
                    flush_repeat_cols();
                    buffer.insert(buffer.end(), cur_col.begin(), cur_col.end());
                    last_col = cur_col;
                }
            } else {
                flush_repeat_cols();
            }
            cur_col.clear();
        }
    }

    if (y == 0) {
        flush_skip_cols();
        flush_repeat_cols();
    }

    size_t toCopy = buffer.size();
    if (toCopy > maxLen) toCopy = maxLen;
    std::memcpy(out, buffer.data(), toCopy);
    return toCopy;
}

std::vector<uint8_t> CozmoDisplay::encode() const {
    uint8_t temp[1024];
    size_t len = encode(temp, sizeof(temp));
    return std::vector<uint8_t>(temp, temp + len);
}
