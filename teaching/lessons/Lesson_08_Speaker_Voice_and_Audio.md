# Lesson 08: Speaker, Voice, Sound Effects, Songs & Volume Control

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 07: OLED Face Display](Lesson_07_OLED_Face_and_Text.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo robot |

![Speaker Audio Waveforms and Volume Control Animation](../media/gifs/L08_speaker_audio_waves.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Control Cozmo's speaker volume (`0`–`65535`)** and trigger voice (`playHelloVoice`), beeps (`playBeep`), frequency chirps (`playChirp`), and musical tones (`playTone`).
2. 🟢 **Relate sound frequency (Hz) to musical pitch** (e.g., `C4 = 262 Hz`, `A4 = 440 Hz`, `C5 = 523 Hz`).
3. 🟣 *(Grade 11 Advanced)* **Compose a structured melody player using C++ `struct` arrays** synchronized with OLED expressions and backpack LEDs — and explain why `CozmoClient` applies an **MTU 1500** networking fix for 762-byte audio packets!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### The Physics of Robot Sound
Sound is a vibration traveling through air. Two numbers describe every musical note:
- **Frequency (Hertz, Hz):** How fast the speaker vibrates. Low frequency (`262 Hz`) = deep note; high frequency (`1046 Hz`) = bright high note!
- **Amplitude / Volume (`0` to `65535`):** How loud the speaker pushes air (`65535` = 100% MAX volume, `32768` = 50%, `0` = mute).

![OLED Face and Speaker Audio Illustration](../../docs/images/cozmo/func_oled_audio.jpg)

> 💡 **Grade 11 Networking Bonus:** Cozmo streams audio at **22,050 samples/sec** using 762-byte UDP packets (`OutputAudio`). Normally, Cozmo's DHCP advertises `MTU = 576`, which fragments 762-byte packets so Cozmo drops them. `CozmoESP32` automatically patches the ESP32 STA interface back to **`MTU = 1500`** so every note plays crystal clear!

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Sound Effects & Musical Scale (30 Minutes)

Upload this sketch to hear Cozmo speak `"Hello!"`, make robot chirps, test volume levels, and play a 5-note rising musical scale!

```cpp
// Lesson 08 (Grade 10 Basic) - Voice, Chirps, Beeps, Volume & Musical Scale
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitSafe(uint32_t ms) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        cozmo.update();
        delay(10);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Set volume to 100% MAX and say Hello!
    cozmo.setVolume(65535);
    cozmo.showText("HELLO!", -1, -1, 2);
    cozmo.playHelloVoice();
    waitSafe(1200);

    // 2. Happy upward chirp (600 Hz -> 1800 Hz)
    cozmo.showFace(FACE_HAPPY);
    cozmo.playChirp(600.0f, 1800.0f, 220);
    waitSafe(600);

    // 3. Sad downward chirp (1200 Hz -> 350 Hz)
    cozmo.showFace(FACE_SAD);
    cozmo.playChirp(1200.0f, 350.0f, 300);
    waitSafe(700);

    // 4. Play Do-Re-Mi-Fa-So musical scale!
    cozmo.showText("MUSIC!", -1, -1, 2);
    const float notes[] = {261.6f, 293.7f, 329.6f, 349.2f, 392.0f}; // C4 D4 E4 F4 G4
    for (int i = 0; i < 5; i++) {
        cozmo.playTone(notes[i], 220, 1.0f);
        waitSafe(80);
    }

    // 5. Lower volume to 35% and play a quiet beep
    cozmo.setVolume(23000);
    cozmo.playBeep(180);
    Serial.println("Audio demo complete!");
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
Create a **laser-blaster sound** using `playChirp(2200.0f, 250.0f, 180)` and a **police siren** by repeating an up-chirp (`500 -> 1400`) and down-chirp (`1400 -> 500`) 3 times!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Synchronized Song & Light-Show Engine (30 Minutes)

In C++, storing a song as an array of `Note` structs makes your code clean, reusable, and easy to synchronize with **OLED graphics** and **Backpack RGB colors**! This Grade 11 sketch plays *"Ode to Joy"* while syncing Cozmo's face and lights to every beat.

```cpp
// Lesson 08 (Grade 11 Advanced) - Data-Driven Song Engine ("Ode to Joy") + Light Sync
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

// Musical Note Frequencies (Hz)
#define NOTE_C4  261.63f
#define NOTE_D4  293.66f
#define NOTE_E4  329.63f
#define NOTE_F4  349.23f
#define NOTE_G4  392.00f
#define REST     0.0f

struct MusicNote {
    float freqHz;
    uint16_t durationMs;
    uint8_t r, g, b;   // Synced backpack LED color per note
};

const MusicNote ODE_TO_JOY[] = {
    {NOTE_E4, 240, 0, 220, 255}, {NOTE_E4, 240, 0, 220, 255},
    {NOTE_F4, 240, 0, 255, 120}, {NOTE_G4, 240, 255, 200, 0},
    {NOTE_G4, 240, 255, 200, 0}, {NOTE_F4, 240, 0, 255, 120},
    {NOTE_E4, 240, 0, 220, 255}, {NOTE_D4, 240, 180, 80, 255},
    {NOTE_C4, 240, 255, 60, 80}, {NOTE_C4, 240, 255, 60, 80},
    {NOTE_D4, 240, 180, 80, 255},{NOTE_E4, 240, 0, 220, 255},
    {NOTE_E4, 340, 0, 220, 255}, {NOTE_D4, 150, 180, 80, 255},
    {NOTE_D4, 420, 0, 255, 120}
};

void waitSafe(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { cozmo.update(); delay(5); }
}

void playSong(const MusicNote* song, int length) {
    for (int i = 0; i < length; i++) {
        cozmo.setBackpackColor(song[i].r, song[i].g, song[i].b);
        if (song[i].freqHz > 1.0f) {
            cozmo.playTone(song[i].freqHz, song[i].durationMs, 1.0f);
        } else {
            waitSafe(song[i].durationMs);
        }
        waitSafe(45);  // Short articulation gap between notes
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.setVolume(65535);
    cozmo.setHeadAngle(0.40f);
    cozmo.showFace(FACE_HAPPY);

    int noteCount = sizeof(ODE_TO_JOY) / sizeof(ODE_TO_JOY[0]);
    playSong(ODE_TO_JOY, noteCount);

    cozmo.showFace(FACE_HEARTS);
    cozmo.setBackpackWave(0, 255, 140);
}

void loop() {
    cozmo.update();
}
```

### Engineering Challenge (Grade 11)
1. Compose your own 12-note melody (e.g., *Happy Birthday* or *Star Wars* theme) as a second `MusicNote[]` array.
2. Add a `float tempoScale` parameter (e.g., `0.75f` = faster, `1.25f` = slower) to `playSong()` and make Cozmo bob his head gently on every 4th note!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Audio API Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.setVolume(0..65535)` | Sets hardware speaker volume (`65535` = 100% MAX) |
| `cozmo.playHelloVoice()` | Plays normalized `"Hello!"` robot voice |
| `cozmo.playBeep(ms)` | Standard confirmation beep |
| `cozmo.playChirp(startHz, endHz, ms)` | Smooth rising or falling frequency sweep |
| `cozmo.playTone(freqHz, ms, amp)` | Plays a musical note (`amp`: `0.0` to `1.0`) |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** What does `playChirp(500, 1500, 200)` sound like compared to `playChirp(1500, 500, 200)`?
- **🟣 Grade 11:** Why did `CozmoClient` need to raise the ESP32 STA interface MTU from `576` to `1500` for audio to work?

---

⬅ **[Previous: Lesson 07 — OLED Face Display](Lesson_07_OLED_Face_and_Text.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 09 — Backpack & IR LEDs](Lesson_09_Backpack_and_IR_LEDs.md)**
