#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <MTP_Teensy.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <Encoder.h>

// Audio chain: lineIn -> hpf (highpass output) -> lpf (lowpass output) -> queue/peak.
// hpf cuts low frequencies (its frequency() = the LOW cutoff bar), lpf cuts highs (the HIGH cutoff bar).
AudioInputI2S            lineIn;
AudioFilterStateVariable hpf;
AudioFilterStateVariable lpf;
AudioRecordQueue         queue;
AudioAnalyzePeak         peak;
AudioPlaySdWav           playWav;
AudioOutputI2S           i2sOut;
AudioConnection          patchCord1(lineIn,  0, hpf,    0);
AudioConnection          patchCord2(hpf,     2, lpf,    0);   // hpf out 2 = highpass
AudioConnection          patchCord3(lpf,     0, queue,  0);   // lpf out 0 = lowpass
AudioConnection          patchCord4(lpf,     0, peak,   0);
AudioConnection          patchCord5(playWav, 0, i2sOut, 0);
AudioConnection          patchCord6(playWav, 1, i2sOut, 1);
AudioControlSGTL5000     sgtl5000;

const int BUTTON_PIN = 2;        // record (hard-priority)
const int ENC_SW_PIN = 5;        // encoder push
const int BACK_PIN   = 9;        // back button

int lastButtonState = HIGH;
int lastEncSwState  = HIGH;
int lastBackState   = HIGH;
elapsedMillis lastButtonChange;
elapsedMillis lastEncSwChange;
elapsedMillis lastBackChange;
const uint32_t DEBOUNCE_MS = 30;

#define OLED_W    128
#define OLED_H    128
#define OLED_ADDR 0x3C
Adafruit_SH1107 display = Adafruit_SH1107(OLED_W, OLED_H, &Wire1);  // Wire1 = SDA1=17, SCL1=16

Encoder enc(3, 4);               // CLK, DT
long encoderLastPos = 0;

enum AppState { MENU, LIST_VIEW, DELETE_CONFIRM, RECORDING };
AppState state = MENU;
int menuCursor = 0;              // 0=Record 1=Captures 2=Export 3=Settings
bool stateChanged = true;

File frec;
bool recording = false;
uint32_t bytesWritten = 0;
elapsedMillis recordTime;
uint32_t lastRecordedSec = 0;     // frozen timer value after stop, so it stays on screen

// Recording screen — live waveform + bottom bar (back / record / timer).
#define BAR_H        22
#define WAVE_BARS    64
float waveHistory[WAVE_BARS] = {0};
float waveMaxPending = 0;
elapsedMillis lastWaveSample;
elapsedMillis lastRecScreenDraw;
// Cursor on the recording screen: 0=record button, 1=low-cut bar, 2=high-cut bar, 3=back button.
// (Bars are only navigable while NOT recording. While recording is active, the encoder squeezes
//  both bars together / apart and the cursor is ignored.)
int recScreenCursor = 0;
bool isAdjustingBar = false;       // true after SW on a bar — encoder moves the bar; SW again locks
const float MIN_FREQ = 20.0f;
const float MAX_FREQ = 20000.0f;
float lowCutoffHz  = 80.0f;        // hpf corner — everything below this is cut
float highCutoffHz = 8000.0f;      // lpf corner — everything above this is cut

// Captures (file browser + playback) screen.
#define MAX_FILES        64
#define LIST_BAR_H       22
#define LIST_HDR_H       12
#define LIST_ROW_H       12
#define LIST_TOP         LIST_HDR_H
#define LIST_BOT         (OLED_H - LIST_BAR_H - 1)
#define LIST_VISIBLE     ((LIST_BOT - LIST_TOP) / LIST_ROW_H)

char     fileNames[MAX_FILES][16];
uint32_t fileDurations[MAX_FILES];   // seconds, computed from WAV header in loadFileList()
int  fileCount    = 0;
int  listCursor   = 0;            // 0..fileCount  (fileCount = back button)
int  listScroll   = 0;
int  playingIndex = -1;           // index in fileNames[] currently loaded; -1 = none
elapsedMillis lastListDraw;

void setup() {
  Serial.begin(9600);
  while (!Serial && millis() < 3000) {}

  AudioMemory(120);
  sgtl5000.enable();
  sgtl5000.inputSelect(AUDIO_INPUT_LINEIN);
  sgtl5000.lineInLevel(2);         // ~2.22 Vpp full-scale; headroom for MAX9814's 2 Vpp peaks
  sgtl5000.volume(0.6);            // headphone amp gain for playback

  hpf.frequency(lowCutoffHz);
  hpf.resonance(0.707f);           // Butterworth-ish, no peaking
  lpf.frequency(highCutoffHz);
  lpf.resonance(0.707f);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(BACK_PIN,   INPUT_PULLUP);

  display.begin(OLED_ADDR, false);   // false = no hardware reset (no RST pin on this board)
  Wire1.setClock(1000000);           // 1 MHz I2C — keeps full-frame OLED transfer ~16 ms so the audio queue doesn't overflow during recording
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);
  display.display();

  if (!SD.begin(BUILTIN_SDCARD)) {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextSize(2);
    display.print("SD CARD\nFAIL");
    display.display();
    Serial.println("SD card init failed!");
    while (1);
  }

  MTP.begin();
  MTP.addFilesystem(SD, "SDCard");

  Serial.printf("SD ready: %llu bytes total\n", SD.totalSize());
  Serial.println("\nMenu UI active. Pin 2 = instant record.  Encoder turns + SW select.");
  Serial.println("Back button = pin 9.  Serial: l = list  d = delete all\n");
}

// ---------- rendering ----------

// Recording-screen waveform/bars region: y in [0..waveBot]. Top = high frequencies, bottom = low.
static const int WAVE_BOT = OLED_H - BAR_H - 1;

static int freqToBarY(float freq) {
  if (freq < MIN_FREQ) freq = MIN_FREQ;
  if (freq > MAX_FREQ) freq = MAX_FREQ;
  float t = logf(freq / MIN_FREQ) / logf(MAX_FREQ / MIN_FREQ);  // 0..1
  int y = (int)(WAVE_BOT * (1.0f - t) + 0.5f);
  if (y < 0) y = 0;
  if (y > WAVE_BOT) y = WAVE_BOT;
  return y;
}

static float barYToFreq(int y) {
  if (y < 0) y = 0;
  if (y > WAVE_BOT) y = WAVE_BOT;
  float t = (float)y / (float)WAVE_BOT;  // 0=top (high), 1=bottom (low)
  return MIN_FREQ * expf((1.0f - t) * logf(MAX_FREQ / MIN_FREQ));
}

static void formatFreq(char* buf, size_t bufSize, float freq) {
  uint32_t f = (uint32_t)(freq + 0.5f);
  if (f >= 1000) snprintf(buf, bufSize, "%lu.%lukHz",
                          (unsigned long)(f / 1000),
                          (unsigned long)((f % 1000) / 100));
  else           snprintf(buf, bufSize, "%luHz", (unsigned long)f);
}

// 24x24-ish icons drawn around (cx,cy)
static void drawIconRecord(int cx, int cy, uint16_t color) {
  display.fillCircle(cx, cy, 10, color);
}

static void drawIconList(int cx, int cy, uint16_t color) {
  for (int i = -1; i <= 1; i++) {
    int y = cy + i * 7;
    display.fillRect(cx - 11, y - 1, 3, 3, color);   // bullet
    display.drawFastHLine(cx - 6, y, 17, color);     // line
  }
}

static void drawIconExport(int cx, int cy, uint16_t color) {
  // up arrow
  display.drawFastVLine(cx, cy - 11, 14, color);
  display.drawLine(cx, cy - 11, cx - 5, cy - 6, color);
  display.drawLine(cx, cy - 11, cx + 5, cy - 6, color);
  // tray (open at top)
  display.drawFastVLine(cx - 10, cy + 3, 8, color);
  display.drawFastVLine(cx + 10, cy + 3, 8, color);
  display.drawFastHLine(cx - 10, cy + 10, 21, color);
}

static void drawIconSettings(int cx, int cy, uint16_t color) {
  uint16_t bg = (color == SH110X_WHITE) ? SH110X_BLACK : SH110X_WHITE;
  // 8 teeth around the gear (cardinal + diagonal)
  static const int8_t toothOff[8][2] = {
    {  0, -12}, {  8,  -8}, { 12,   0}, {  8,   8},
    {  0,  12}, { -8,   8}, {-12,   0}, { -8,  -8},
  };
  for (int i = 0; i < 8; i++) {
    display.fillRect(cx + toothOff[i][0] - 2,
                     cy + toothOff[i][1] - 2, 4, 4, color);
  }
  display.fillCircle(cx, cy, 9, color);   // body
  display.fillCircle(cx, cy, 3, bg);      // hole
}

void drawMenu() {
  display.clearDisplay();
  const char* labels[4] = {"Record", "Captures", "Export", "Settings"};

  for (int i = 0; i < 4; i++) {
    int col = i % 2;
    int row = i / 2;
    int x = col * 64;
    int y = row * 64;
    bool sel = (i == menuCursor);

    if (sel) {
      display.fillRect(x, y, 64, 64, SH110X_WHITE);
    }

    uint16_t fg = sel ? SH110X_BLACK : SH110X_WHITE;
    int cx = x + 32;
    int cy = y + 24;

    switch (i) {
      case 0: drawIconRecord(cx, cy, fg);   break;
      case 1: drawIconList(cx, cy, fg);     break;
      case 2: drawIconExport(cx, cy, fg);   break;
      case 3: drawIconSettings(cx, cy, fg); break;
    }

    display.setTextColor(fg);
    display.setTextSize(1);
    int len = strlen(labels[i]);
    int tx = x + (64 - len * 6) / 2;
    int ty = y + 48;
    display.setCursor(tx, ty);
    display.print(labels[i]);
  }

  // Single 1px cross divider between cells (no double borders).
  display.drawFastVLine(63, 0, OLED_H, SH110X_WHITE);
  display.drawFastHLine(0, 63, OLED_W, SH110X_WHITE);

  display.display();
}

static void stopPlaybackIfActive() {
  if (playWav.isPlaying() || playWav.isPaused()) {
    playWav.stop();
  }
  playingIndex = -1;
}

static bool isCaseExtWav(const char* name) {
  int len = strlen(name);
  if (len < 4) return false;
  const char* ext = name + len - 4;
  return (ext[0] == '.' &&
          (ext[1] == 'w' || ext[1] == 'W') &&
          (ext[2] == 'a' || ext[2] == 'A') &&
          (ext[3] == 'v' || ext[3] == 'V'));
}

void loadFileList() {
  fileCount = 0;
  File dir = SD.open("/");
  while (File e = dir.openNextFile()) {
    if (!e.isDirectory() && fileCount < MAX_FILES) {
      const char* name = e.name();
      if (isCaseExtWav(name)) {
        strncpy(fileNames[fileCount], name, 15);
        fileNames[fileCount][15] = 0;
        // Read WAV byteRate (offset 28) + dataSize (offset 40) to compute duration in seconds.
        uint32_t byteRate = 0, dataSize = 0;
        e.seek(28); e.read((uint8_t*)&byteRate, 4);
        e.seek(40); e.read((uint8_t*)&dataSize, 4);
        fileDurations[fileCount] = (byteRate > 0) ? (dataSize / byteRate) : 0;
        fileCount++;
      }
    }
    e.close();
  }
  dir.close();
}

static void updateListScroll() {
  if (listCursor < fileCount) {
    if (listCursor < listScroll) listScroll = listCursor;
    if (listCursor >= listScroll + LIST_VISIBLE) {
      listScroll = listCursor - LIST_VISIBLE + 1;
    }
  } else {
    // Cursor on back button → keep last page in view.
    listScroll = (fileCount > LIST_VISIBLE) ? (fileCount - LIST_VISIBLE) : 0;
  }
}

static void enterListView() {
  loadFileList();
  listCursor = 0;
  listScroll = 0;
  state = LIST_VIEW;
  stateChanged = true;
  lastListDraw = 1000;
}

static void drawIconPlay(int x, int y, uint16_t color) {
  display.fillTriangle(x, y, x, y + 7, x + 6, y + 4, color);
}

static void drawIconPause(int x, int y, uint16_t color) {
  display.fillRect(x,     y, 2, 8, color);
  display.fillRect(x + 4, y, 2, 8, color);
}

void drawListView() {
  display.clearDisplay();

  // ---- header: file count ----
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(0, 1);
  display.printf("%d file%s", fileCount, (fileCount == 1) ? "" : "s");
  display.drawFastHLine(0, LIST_HDR_H - 2, OLED_W, SH110X_WHITE);

  // ---- file rows ----
  if (fileCount == 0) {
    display.setCursor(0, LIST_TOP + 4);
    display.print("(no recordings)");
  } else {
    for (int row = 0; row < LIST_VISIBLE; row++) {
      int idx = listScroll + row;
      if (idx >= fileCount) break;
      int y = LIST_TOP + row * LIST_ROW_H;
      bool selected = (idx == listCursor);
      bool playing  = (idx == playingIndex);

      if (selected) {
        display.fillRect(0, y, OLED_W, LIST_ROW_H, SH110X_WHITE);
      }
      uint16_t fg = selected ? SH110X_BLACK : SH110X_WHITE;

      // Icon: play/pause when this is the cursor row OR currently playing.
      if (selected || playing) {
        int iconX = 2;
        int iconY = y + 2;
        bool showPause = playing && playWav.isPlaying() && !playWav.isPaused();
        if (showPause) drawIconPause(iconX, iconY, fg);
        else           drawIconPlay (iconX, iconY, fg);
      }

      display.setTextColor(fg);
      display.setCursor(12, y + 2);
      display.print(fileNames[idx]);

      // Right-aligned duration ("M:SS" or "MM:SS" or "H:MM:SS").
      char durStr[16];
      uint32_t dur = fileDurations[idx];
      if (dur >= 3600) {
        snprintf(durStr, sizeof(durStr), "%lu:%02lu:%02lu",
                 (unsigned long)(dur / 3600),
                 (unsigned long)((dur / 60) % 60),
                 (unsigned long)(dur % 60));
      } else {
        snprintf(durStr, sizeof(durStr), "%lu:%02lu",
                 (unsigned long)(dur / 60),
                 (unsigned long)(dur % 60));
      }
      int durWidth = strlen(durStr) * 6;
      display.setCursor(OLED_W - durWidth - 2, y + 2);
      display.print(durStr);
    }
  }

  // ---- bottom bar: back button + time ----
  const int barTop = LIST_BOT + 1;
  display.drawFastHLine(0, barTop, OLED_W, SH110X_WHITE);
  const int barCenterY = barTop + LIST_BAR_H / 2 + 1;

  bool backFocused = (listCursor == fileCount);
  if (backFocused) {
    display.fillRect(0, barTop + 1, 22, LIST_BAR_H, SH110X_WHITE);
    display.fillTriangle(3, barCenterY,
                         10, barCenterY - 5,
                         10, barCenterY + 5, SH110X_BLACK);
    display.drawFastHLine(10, barCenterY, 8, SH110X_BLACK);
  } else {
    display.fillTriangle(3, barCenterY,
                         10, barCenterY - 5,
                         10, barCenterY + 5, SH110X_WHITE);
    display.drawFastHLine(10, barCenterY, 8, SH110X_WHITE);
  }

  if (playingIndex >= 0) {
    uint32_t pos = playWav.positionMillis() / 1000;
    uint32_t len = playWav.lengthMillis()   / 1000;
    char buf[24];
    snprintf(buf, sizeof(buf), "%02u:%02u/%02u:%02u",
             (unsigned)(pos / 60), (unsigned)(pos % 60),
             (unsigned)(len / 60), (unsigned)(len % 60));
    display.setTextColor(SH110X_WHITE);
    int textWidth = strlen(buf) * 6;
    display.setCursor(OLED_W - textWidth - 2, barCenterY - 4);
    display.print(buf);
  }

  display.display();
}

void drawDeleteConfirm() {
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);

  display.setTextSize(2);
  display.setCursor(0, 4);
  display.print("Delete");
  display.setCursor(0, 26);
  display.print("ALL files?");

  display.drawFastHLine(0, 60, OLED_W, SH110X_WHITE);

  display.setCursor(0, 70);
  display.print("SW = YES");
  display.setCursor(0, 95);
  display.print("back= NO");

  display.display();
}

void drawRecordingScreen() {
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);

  // ---- waveform (top region) ----
  const int waveTop = 0;
  const int waveBot = OLED_H - BAR_H - 1;     // last waveform pixel row
  const int waveH   = waveBot - waveTop;
  const int waveCenter = waveTop + waveH / 2;
  const int halfH = (waveH / 2) - 2;          // small margin

  // Faint centerline so silence is visible
  display.drawFastHLine(0, waveCenter, OLED_W, SH110X_WHITE);

  // 64 bars × 2px wide = 128px exact fit
  for (int i = 0; i < WAVE_BARS; i++) {
    int amp = (int)(waveHistory[i] * halfH);
    if (amp < 0) amp = 0;
    if (amp > halfH) amp = halfH;
    int x = i * 2;
    int top = waveCenter - amp;
    int h   = amp * 2 + 1;
    display.drawFastVLine(x,     top, h, SH110X_WHITE);
    display.drawFastVLine(x + 1, top, h, SH110X_WHITE);
  }

  // ---- filter cutoff bars (high near top, low near bottom; never cross) ----
  const int highY = freqToBarY(highCutoffHz);
  const int lowY  = freqToBarY(lowCutoffHz);
  const bool highFocused = !recording && (recScreenCursor == 2);
  const bool lowFocused  = !recording && (recScreenCursor == 1);
  const bool highEmph    = highFocused || recording;
  const bool lowEmph     = lowFocused  || recording;

  display.drawFastHLine(0, highY, OLED_W, SH110X_WHITE);
  if (highEmph) {
    if (highY > 0) display.drawFastHLine(0, highY - 1, OLED_W, SH110X_WHITE);
    display.fillRect(0, highY - 2, 5, 5, SH110X_WHITE);  // anchor on left
  }
  display.drawFastHLine(0, lowY, OLED_W, SH110X_WHITE);
  if (lowEmph) {
    if (lowY < waveBot) display.drawFastHLine(0, lowY + 1, OLED_W, SH110X_WHITE);
    display.fillRect(0, lowY - 2, 5, 5, SH110X_WHITE);
  }

  // Frequency labels: shown when adjusting that bar, or whenever recording is active (both).
  auto drawFreqLabel = [&](int y, float freq, bool above) {
    char buf[14];
    formatFreq(buf, sizeof(buf), freq);
    int tw = strlen(buf) * 6;
    int tx = OLED_W - tw - 2;
    int ty = above ? (y - 9) : (y + 3);
    if (ty < 0) ty = y + 3;
    if (ty > waveBot - 8) ty = y - 9;
    display.fillRect(tx - 1, ty - 1, tw + 2, 9, SH110X_BLACK);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(tx, ty);
    display.print(buf);
  };
  if (recording || (isAdjustingBar && recScreenCursor == 2)) drawFreqLabel(highY, highCutoffHz, true);
  if (recording || (isAdjustingBar && recScreenCursor == 1)) drawFreqLabel(lowY,  lowCutoffHz,  false);

  // ---- bottom bar ----
  const int barTop = waveBot + 1;             // divider row
  display.drawFastHLine(0, barTop, OLED_W, SH110X_WHITE);
  const int barCenterY = barTop + BAR_H / 2 + 1;

  // Back button (left): focused = inverted (white pill, black arrow).
  const bool backFocused = !recording && (recScreenCursor == 3);
  if (backFocused) {
    display.fillRect(0, barTop + 1, 22, BAR_H, SH110X_WHITE);
    display.fillTriangle(3, barCenterY,
                         10, barCenterY - 5,
                         10, barCenterY + 5, SH110X_BLACK);
    display.drawFastHLine(10, barCenterY, 8, SH110X_BLACK);
  } else {
    display.fillTriangle(3, barCenterY,
                         10, barCenterY - 5,
                         10, barCenterY + 5, SH110X_WHITE);
    display.drawFastHLine(10, barCenterY, 8, SH110X_WHITE);
  }

  // Record / Stop button (center).
  // Focused  = filled white puck with black indicator inside.
  // Unfocused = outline ring with white indicator inside.
  // Indicator is a circle when idle, a square when recording.
  const int recX = OLED_W / 2;
  const int recY = barCenterY;
  const bool recFocused = !recording && (recScreenCursor == 0);
  if (recFocused) {
    display.fillCircle(recX, recY, 9, SH110X_WHITE);
    if (recording) {
      display.fillRect(recX - 5, recY - 5, 11, 11, SH110X_BLACK);
    } else {
      display.fillCircle(recX, recY, 6, SH110X_BLACK);
    }
  } else {
    display.drawCircle(recX, recY, 9, SH110X_WHITE);
    if (recording) {
      display.fillRect(recX - 4, recY - 4, 9, 9, SH110X_WHITE);
    } else {
      display.fillCircle(recX, recY, 5, SH110X_WHITE);
    }
  }

  // Timer (right): "MM:SS" — counts up while recording, then freezes at the recorded length.
  uint32_t totalSec = recording ? (uint32_t)(recordTime / 1000) : lastRecordedSec;
  char timeStr[12];
  snprintf(timeStr, sizeof(timeStr), "%02u:%02u",
           (unsigned)(totalSec / 60), (unsigned)(totalSec % 60));
  display.setTextSize(1);
  display.setCursor(OLED_W - 5 * 6 - 2, barCenterY - 4);
  display.print(timeStr);

  display.display();
}

static void enterRecordingScreen() {
  state = RECORDING;
  stateChanged = true;
  recScreenCursor = 0;        // record button is the default focus (cycle: 0=rec, 1=low, 2=high, 3=back)
  isAdjustingBar = false;     // never enter the screen mid-adjust
  memset(waveHistory, 0, sizeof(waveHistory));
  waveMaxPending = 0;
  lastWaveSample = 0;
  lastRecScreenDraw = 1000;   // force immediate first draw
  lastRecordedSec = 0;        // clear stale frozen timer from a previous session
}

// ---------- main loop ----------

void loop() {
  // MTP and the SD-streaming audio path (record + playback) compete for the SD card on Teensy.
  // Letting MTP.loop() service the host while playWav is streaming hard-faults the chip and resets it.
  if (!recording && !playWav.isPlaying() && !playWav.isPaused()) MTP.loop();

  // 1. Hard-priority record button (pin 2): instant start; toggles when active.
  int buttonState = digitalRead(BUTTON_PIN);
  if (buttonState != lastButtonState && lastButtonChange >= DEBOUNCE_MS) {
    lastButtonChange = 0;
    if (buttonState == LOW) {
      Serial.println("Record button pressed.");
      if (recording) {
        stopRecording();
      } else {
        if (state != RECORDING) enterRecordingScreen();
        startRecording();
      }
    }
    lastButtonState = buttonState;
  }

  // 2. Encoder rotation — only meaningful in MENU
  long pos = enc.read() / 4;     // 4 transitions per detent
  if (pos != encoderLastPos) {
    long delta = pos - encoderLastPos;
    encoderLastPos = pos;
    if (state == MENU) {
      // Clockwise traversal: Record -> Captures -> Settings -> Export -> ...
      static const int rotOrder[4] = {0, 1, 3, 2};
      int rotIdx = 0;
      for (int k = 0; k < 4; k++) {
        if (rotOrder[k] == menuCursor) { rotIdx = k; break; }
      }
      rotIdx += (delta > 0) ? 1 : -1;
      if (rotIdx < 0) rotIdx = 3;
      if (rotIdx > 3) rotIdx = 0;
      menuCursor = rotOrder[rotIdx];
      stateChanged = true;
    } else if (state == RECORDING) {
      const int dir = (delta > 0) ? 1 : -1;          // CW = +1
      if (recording) {
        // Active recording: encoder squeezes/expands the band-pass.
        // CW = bars converge (narrower band), CCW = bars diverge.
        int newLowY  = freqToBarY(lowCutoffHz)  - delta;   // CW (delta>0): low bar moves up (Y decreases)
        int newHighY = freqToBarY(highCutoffHz) + delta;   // CW: high bar moves down (Y increases)
        if (newLowY < 0) newLowY = 0;
        if (newLowY > WAVE_BOT) newLowY = WAVE_BOT;
        if (newHighY < 0) newHighY = 0;
        if (newHighY > WAVE_BOT) newHighY = WAVE_BOT;
        if (newLowY > newHighY + 2) {                      // stay 2px apart, no crossing
          lowCutoffHz  = barYToFreq(newLowY);
          highCutoffHz = barYToFreq(newHighY);
          hpf.frequency(lowCutoffHz);
          lpf.frequency(highCutoffHz);
        }
      } else if (isAdjustingBar) {
        // Move just the focused bar; clamp so the bars never cross.
        if (recScreenCursor == 1) {                    // low bar
          int newY = freqToBarY(lowCutoffHz) - delta;  // CW: bar up (Y decreases) → freq up
          int hY   = freqToBarY(highCutoffHz);
          if (newY < hY + 2) newY = hY + 2;
          if (newY > WAVE_BOT) newY = WAVE_BOT;
          lowCutoffHz = barYToFreq(newY);
          hpf.frequency(lowCutoffHz);
        } else if (recScreenCursor == 2) {             // high bar
          int newY = freqToBarY(highCutoffHz) - delta;
          int lY   = freqToBarY(lowCutoffHz);
          if (newY > lY - 2) newY = lY - 2;
          if (newY < 0) newY = 0;
          highCutoffHz = barYToFreq(newY);
          lpf.frequency(highCutoffHz);
        }
      } else {
        // Navigation: cycle 0=record, 1=low bar, 2=high bar, 3=back button.
        recScreenCursor = (recScreenCursor + dir + 4) % 4;
      }
      lastRecScreenDraw = 1000;     // force redraw
    } else if (state == LIST_VIEW) {
      int total = fileCount + 1;    // +1 for back-button slot at the end
      listCursor += (delta > 0) ? 1 : -1;
      if (listCursor < 0)        listCursor = total - 1;
      if (listCursor >= total)   listCursor = 0;
      updateListScroll();
      lastListDraw = 1000;
    }
  }

  // 3. Encoder SW (debounced)
  int swState = digitalRead(ENC_SW_PIN);
  if (swState != lastEncSwState && lastEncSwChange >= DEBOUNCE_MS) {
    lastEncSwChange = 0;
    if (swState == LOW) {
      if (state == MENU) {
        if (menuCursor == 0) {
          // Enter recording screen WITHOUT starting recording.
          enterRecordingScreen();
        } else if (menuCursor == 1) {
          enterListView();
        } else if (menuCursor == 3) {
          // Settings — easter egg: toggle rick.wav playback through the headphone jack.
          if (playWav.isPlaying() || playWav.isPaused()) {
            playWav.stop();
          } else if (!playWav.play("rick.wav")) {
            Serial.println("rick.wav not on SD card");
          }
        }
        // Export (2) intentionally unwired.
      } else if (state == LIST_VIEW) {
        if (listCursor == fileCount) {
          // Back button focused → stop playback and exit.
          stopPlaybackIfActive();
          state = MENU;
          stateChanged = true;
        } else if (fileCount > 0) {
          if (playingIndex == listCursor) {
            // Same file: pause/resume.
            playWav.togglePlayPause();
          } else {
            // Different file: stop current, start new.
            if (playWav.isPlaying() || playWav.isPaused()) playWav.stop();
            if (playWav.play(fileNames[listCursor])) {
              playingIndex = listCursor;
              delay(5);                         // AudioPlaySdWav.play() needs a tick
            } else {
              playingIndex = -1;
            }
          }
          lastListDraw = 1000;
        }
      } else if (state == RECORDING) {
        if (recording) {
          // Active recording: SW always stops, regardless of cursor.
          stopRecording();
          lastRecScreenDraw = 1000;
        } else if (isAdjustingBar) {
          // Lock the bar; back to navigation.
          isAdjustingBar = false;
          lastRecScreenDraw = 1000;
        } else {
          // Navigation mode: act on the focused control.
          switch (recScreenCursor) {
            case 0: startRecording();                          break;  // record button
            case 1:                                                    // low bar
            case 2: isAdjustingBar = true;                     break;  // high bar
            case 3: state = MENU; stateChanged = true;         break;  // back button
          }
          lastRecScreenDraw = 1000;
        }
      } else if (state == DELETE_CONFIRM) {
        deleteAll();
        state = MENU;
        stateChanged = true;
      }
    }
    lastEncSwState = swState;
  }

  // 4. Back button (debounced)
  int backState = digitalRead(BACK_PIN);
  if (backState != lastBackState && lastBackChange >= DEBOUNCE_MS) {
    lastBackChange = 0;
    if (backState == LOW) {
      if (state == LIST_VIEW) {
        stopPlaybackIfActive();
        state = MENU;
        stateChanged = true;
      } else if (state == DELETE_CONFIRM) {
        state = MENU;
        stateChanged = true;
      } else if (state == RECORDING) {
        if (recording) stopRecording();
        state = MENU;
        stateChanged = true;
      }
    }
    lastBackState = backState;
  }

  // 5. Sample audio peak for waveform (peak-hold across each push window).
  if (peak.available()) {
    float v = peak.read();
    if (v > waveMaxPending) waveMaxPending = v;
  }
  if (recording && lastWaveSample >= 30) {
    lastWaveSample = 0;
    for (int i = 0; i < WAVE_BARS - 1; i++) waveHistory[i] = waveHistory[i + 1];
    waveHistory[WAVE_BARS - 1] = waveMaxPending;
    waveMaxPending = 0;
  }

  // 6. Auto-clear playingIndex when a track finishes naturally.
  if (state == LIST_VIEW && playingIndex >= 0
      && !playWav.isPlaying() && !playWav.isPaused()) {
    playingIndex = -1;
    lastListDraw = 1000;
  }

  // 7. Render
  if (state == RECORDING) {
    if (lastRecScreenDraw >= 33) {              // ~30 Hz
      lastRecScreenDraw = 0;
      drawRecordingScreen();
    }
  } else if (state == LIST_VIEW) {
    if (stateChanged || lastListDraw >= 100) {  // ~10 Hz for time updates
      lastListDraw = 0;
      drawListView();
      stateChanged = false;
    }
  } else if (stateChanged) {
    switch (state) {
      case MENU:           drawMenu();          break;
      case DELETE_CONFIRM: drawDeleteConfirm(); break;
      default: break;
    }
    stateChanged = false;
  }

  // 6. Serial commands
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l') listFiles();
    else if (c == 'd') deleteAll();
  }

  // 7. Continue any active recording
  if (recording) continueRecording();
}

void writeWavHeader(File &f, uint32_t dataSize) {
  uint32_t sampleRate = 44100, byteRate = 44100 * 2, fileSize = dataSize + 36, fmtSize = 16;
  uint16_t channels = 1, bits = 16, fmt = 1, blockAlign = 2;
  f.seek(0);
  f.write("RIFF", 4);
  f.write((uint8_t*)&fileSize, 4);
  f.write("WAVEfmt ", 8);
  f.write((uint8_t*)&fmtSize, 4);
  f.write((uint8_t*)&fmt, 2);
  f.write((uint8_t*)&channels, 2);
  f.write((uint8_t*)&sampleRate, 4);
  f.write((uint8_t*)&byteRate, 4);
  f.write((uint8_t*)&blockAlign, 2);
  f.write((uint8_t*)&bits, 2);
  f.write("data", 4);
  f.write((uint8_t*)&dataSize, 4);
}

void startRecording() {
  char fname[16];
  int n = 0;
  do { sprintf(fname, "rec%03d.wav", n++); } while (SD.exists(fname) && n < 1000);
  frec = SD.open(fname, FILE_WRITE);
  if (!frec) { Serial.println("Open failed!"); return; }
  writeWavHeader(frec, 0);
  queue.begin();
  recording = true;
  isAdjustingBar = false;          // recording is exclusive — encoder switches to squeeze/expand mode
  bytesWritten = 0;
  recordTime = 0;
  waveMaxPending = 0;
  lastWaveSample = 0;
  Serial.printf("Recording to %s ...\n", fname);
}

void continueRecording() {
  while (queue.available() >= 2) {
    byte buffer[512];
    memcpy(buffer,       queue.readBuffer(), 256); queue.freeBuffer();
    memcpy(buffer + 256, queue.readBuffer(), 256); queue.freeBuffer();
    frec.write(buffer, 512);
    bytesWritten += 512;
  }
}

void stopRecording() {
  if (!recording) return;
  lastRecordedSec = (uint32_t)(recordTime / 1000);   // freeze final timer for the bottom bar
  queue.end();
  while (queue.available() > 0) {
    frec.write((byte*)queue.readBuffer(), 256);
    queue.freeBuffer();
    bytesWritten += 256;
  }
  writeWavHeader(frec, bytesWritten);
  frec.close();
  recording = false;
  Serial.printf("Done. %lu bytes (%.1fs)\n", (uint32_t)bytesWritten, bytesWritten / 88200.0);
  Serial.flush();
}

void listFiles() {
  File dir = SD.open("/");
  int count = 0;
  Serial.println("\nFiles:");
  while (File e = dir.openNextFile()) {
    Serial.printf("  %s - %u bytes\n", e.name(), e.size());
    e.close(); count++;
  }
  dir.close();
  Serial.printf("%d file(s). Free: %llu / %llu bytes\n\n",
                count,
                SD.totalSize() - SD.usedSize(),
                SD.totalSize());
}

void deleteAll() {
  File dir = SD.open("/");
  while (File e = dir.openNextFile()) {
    String n = e.name(); e.close();
    SD.remove(n.c_str());
  }
  dir.close();
  Serial.println("All deleted.\n");
}
