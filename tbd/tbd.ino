#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <MTP_Teensy.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Encoder.h>

// Audio chain — direct, no filter (filter UI removed for the small display).
AudioInputI2S         lineIn;
AudioRecordQueue      queue;
AudioAnalyzePeak      peak;
AudioPlaySdWav        playWav;
AudioOutputI2S        i2sOut;
AudioConnection       patchCord1(lineIn,  0, queue,  0);
AudioConnection       patchCord2(lineIn,  0, peak,   0);
AudioConnection       patchCord3(playWav, 0, i2sOut, 0);
AudioConnection       patchCord4(playWav, 1, i2sOut, 1);
AudioControlSGTL5000  sgtl5000;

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
#define OLED_H    32
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire1, -1);   // -1 = no reset pin

Encoder enc(3, 4);               // CLK, DT
long encoderLastPos = 0;

enum AppState { MENU, LIST_VIEW, DELETE_CONFIRM, RECORDING };
AppState state = MENU;
int menuCursor = 0;              // 0=Record 1=Captures 2=Settings (3 items in a row)
bool stateChanged = true;

File frec;
bool recording = false;
uint32_t bytesWritten = 0;
elapsedMillis recordTime;

// Recording screen — small waveform + back/record buttons. No filter, no timer.
#define WAVE_BARS    32
float waveHistory[WAVE_BARS] = {0};
float waveMaxPending = 0;
elapsedMillis lastWaveSample;
elapsedMillis lastRecScreenDraw;
int recScreenCursor = 0;          // 0=record button, 1=back button

// Captures (file browser + playback) screen — 3 rows + 8-px footer for 128x32.
#define MAX_FILES        64
#define LIST_ROW_H       8
#define LIST_BAR_H       8
#define LIST_TOP         0
#define LIST_BOT         (OLED_H - LIST_BAR_H)              // 24
#define LIST_VISIBLE     ((LIST_BOT - LIST_TOP) / LIST_ROW_H) // 3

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

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(BACK_PIN,   INPUT_PULLUP);

  Wire1.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 init failed");
    while (1);
  }
  Wire1.setClock(1000000);         // 1 MHz I2C — full-frame transfer ~3 ms on 128x32
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.display();

  if (!SD.begin(BUILTIN_SDCARD)) {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextSize(1);
    display.print("SD CARD FAIL");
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

// ---------- icons (small variants for 128x32) ----------

static void drawSmallIconRecord(int cx, int cy, uint16_t color) {
  display.fillCircle(cx, cy, 6, color);
}

static void drawSmallIconList(int cx, int cy, uint16_t color) {
  for (int i = -1; i <= 1; i++) {
    int y = cy + i * 4;
    display.fillRect(cx - 7, y - 1, 2, 2, color);     // bullet
    display.drawFastHLine(cx - 3, y, 11, color);      // line
  }
}

static void drawSmallIconSettings(int cx, int cy, uint16_t color) {
  uint16_t bg = (color == SSD1306_WHITE) ? SSD1306_BLACK : SSD1306_WHITE;
  static const int8_t toothOff[8][2] = {
    {  0, -7}, {  5, -5}, {  7,  0}, {  5,  5},
    {  0,  7}, { -5,  5}, { -7,  0}, { -5, -5},
  };
  for (int i = 0; i < 8; i++) {
    display.fillRect(cx + toothOff[i][0] - 1,
                     cy + toothOff[i][1] - 1, 3, 3, color);
  }
  display.fillCircle(cx, cy, 5, color);    // body
  display.fillCircle(cx, cy, 2, bg);       // hole
}

static void drawIconPlay(int x, int y, uint16_t color) {
  display.fillTriangle(x, y, x, y + 7, x + 6, y + 4, color);
}

static void drawIconPause(int x, int y, uint16_t color) {
  display.fillRect(x,     y, 2, 8, color);
  display.fillRect(x + 4, y, 2, 8, color);
}

// ---------- screens ----------

void drawMenu() {
  display.clearDisplay();
  const char* labels[3] = {"Rec", "List", "Set"};
  const int cellX[4]    = {0, 42, 85, 128};

  for (int i = 0; i < 3; i++) {
    int x = cellX[i];
    int w = cellX[i + 1] - cellX[i];
    bool sel = (i == menuCursor);

    if (sel) {
      display.fillRect(x, 0, w, OLED_H, SSD1306_WHITE);
    }

    uint16_t fg = sel ? SSD1306_BLACK : SSD1306_WHITE;
    int cx = x + w / 2;
    int cy = 9;       // icon vertical center

    switch (i) {
      case 0: drawSmallIconRecord  (cx, cy, fg); break;
      case 1: drawSmallIconList    (cx, cy, fg); break;
      case 2: drawSmallIconSettings(cx, cy, fg); break;
    }

    display.setTextColor(fg);
    display.setTextSize(1);
    int len = strlen(labels[i]);
    int tx = x + (w - len * 6) / 2;
    int ty = 22;
    display.setCursor(tx, ty);
    display.print(labels[i]);
  }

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
        // WAV byteRate at offset 28, dataSize at offset 40 → duration = dataSize / byteRate.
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

void drawListView() {
  display.clearDisplay();

  if (fileCount == 0) {
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 8);
    display.print("(no recordings)");
  } else {
    for (int row = 0; row < LIST_VISIBLE; row++) {
      int idx = listScroll + row;
      if (idx >= fileCount) break;
      int y = LIST_TOP + row * LIST_ROW_H;
      bool selected = (idx == listCursor);
      bool playing  = (idx == playingIndex);

      if (selected) {
        display.fillRect(0, y, OLED_W, LIST_ROW_H, SSD1306_WHITE);
      }
      uint16_t fg = selected ? SSD1306_BLACK : SSD1306_WHITE;

      if (selected || playing) {
        bool showPause = playing && playWav.isPlaying() && !playWav.isPaused();
        if (showPause) drawIconPause(2, y, fg);
        else           drawIconPlay (2, y, fg);
      }

      display.setTextColor(fg);
      display.setCursor(10, y);
      display.print(fileNames[idx]);

      char durStr[16];
      uint32_t dur = fileDurations[idx];
      snprintf(durStr, sizeof(durStr), "%lu:%02lu",
               (unsigned long)(dur / 60),
               (unsigned long)(dur % 60));
      int durWidth = strlen(durStr) * 6;
      display.setCursor(OLED_W - durWidth - 2, y);
      display.print(durStr);
    }
  }

  // ---- footer (y=24..31): back button + (if playing) position/length ----
  const int footerY     = LIST_BOT;
  const int barCenterY  = footerY + 4;
  const bool backFocused = (listCursor == fileCount);

  if (backFocused) {
    display.fillRect(0, footerY, 22, LIST_BAR_H, SSD1306_WHITE);
    display.fillTriangle(2, barCenterY,
                         7, barCenterY - 3,
                         7, barCenterY + 3, SSD1306_BLACK);
    display.drawFastHLine(7, barCenterY, 8, SSD1306_BLACK);
  } else {
    display.fillTriangle(2, barCenterY,
                         7, barCenterY - 3,
                         7, barCenterY + 3, SSD1306_WHITE);
    display.drawFastHLine(7, barCenterY, 8, SSD1306_WHITE);
  }

  if (playingIndex >= 0) {
    uint32_t pos = playWav.positionMillis() / 1000;
    uint32_t len = playWav.lengthMillis()   / 1000;
    char buf[24];
    snprintf(buf, sizeof(buf), "%lu:%02lu/%lu:%02lu",
             (unsigned long)(pos / 60), (unsigned long)(pos % 60),
             (unsigned long)(len / 60), (unsigned long)(len % 60));
    display.setTextColor(SSD1306_WHITE);
    int textWidth = strlen(buf) * 6;
    display.setCursor(OLED_W - textWidth - 2, footerY);
    display.print(buf);
  }

  display.display();
}

void drawDeleteConfirm() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Delete ALL files?");
  display.drawFastHLine(0, 16, OLED_W, SSD1306_WHITE);
  display.setCursor(0, 20);
  display.print("SW=YES   back=NO");
  display.display();
}

void drawRecordingScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // ---- waveform region: y=0..17, centerline at y=8, halfH=7 ----
  const int waveCenter = 8;
  const int halfH      = 7;

  display.drawFastHLine(0, waveCenter, OLED_W, SSD1306_WHITE);

  for (int i = 0; i < WAVE_BARS; i++) {
    int amp = (int)(waveHistory[i] * halfH);
    if (amp < 0) amp = 0;
    if (amp > halfH) amp = halfH;
    int x   = i * 4;
    int top = waveCenter - amp;
    int h   = amp * 2 + 1;
    // 3 px wide bar with a 1 px gap (slot = 4 px)
    display.drawFastVLine(x,     top, h, SSD1306_WHITE);
    display.drawFastVLine(x + 1, top, h, SSD1306_WHITE);
    display.drawFastVLine(x + 2, top, h, SSD1306_WHITE);
  }

  // ---- divider + bottom bar (y=19..31) ----
  display.drawFastHLine(0, 18, OLED_W, SSD1306_WHITE);

  const int barTop      = 19;
  const int barCenterY  = 25;

  // Back button (left): focused = inverted pill
  const bool backFocused = (recScreenCursor == 1);
  if (backFocused) {
    display.fillRect(0, barTop, 22, OLED_H - barTop, SSD1306_WHITE);
    display.fillTriangle(3, barCenterY,
                         9, barCenterY - 4,
                         9, barCenterY + 4, SSD1306_BLACK);
    display.drawFastHLine(9, barCenterY, 8, SSD1306_BLACK);
  } else {
    display.fillTriangle(3, barCenterY,
                         9, barCenterY - 4,
                         9, barCenterY + 4, SSD1306_WHITE);
    display.drawFastHLine(9, barCenterY, 8, SSD1306_WHITE);
  }

  // Record / Stop puck (centered). Square indicator while recording.
  const int recX = OLED_W / 2;
  const int recY = barCenterY;
  const bool recFocused = (recScreenCursor == 0);
  if (recFocused) {
    display.fillCircle(recX, recY, 5, SSD1306_WHITE);
    if (recording) {
      display.fillRect(recX - 2, recY - 2, 5, 5, SSD1306_BLACK);
    } else {
      display.fillCircle(recX, recY, 3, SSD1306_BLACK);
    }
  } else {
    display.drawCircle(recX, recY, 5, SSD1306_WHITE);
    if (recording) {
      display.fillRect(recX - 2, recY - 2, 5, 5, SSD1306_WHITE);
    } else {
      display.fillCircle(recX, recY, 2, SSD1306_WHITE);
    }
  }

  display.display();
}

static void enterRecordingScreen() {
  state = RECORDING;
  stateChanged = true;
  recScreenCursor = 0;        // record button is the default focus
  memset(waveHistory, 0, sizeof(waveHistory));
  waveMaxPending = 0;
  lastWaveSample = 0;
  lastRecScreenDraw = 1000;   // force immediate first draw
}

// ---------- main loop ----------

void loop() {
  // MTP and the SD-streaming audio path compete for the SD card on Teensy.
  // Letting MTP.loop() service the host while playWav is streaming hard-faults the chip.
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

  // 2. Encoder rotation
  long pos = enc.read() / 4;     // 4 transitions per detent
  if (pos != encoderLastPos) {
    long delta = pos - encoderLastPos;
    encoderLastPos = pos;
    if (state == MENU) {
      int dir = (delta > 0) ? 1 : -1;
      menuCursor = (menuCursor + dir + 3) % 3;
      stateChanged = true;
    } else if (state == RECORDING) {
      // Toggle focus between record button and back button.
      recScreenCursor = (recScreenCursor + 1) & 1;
      lastRecScreenDraw = 1000;
    } else if (state == LIST_VIEW) {
      int total = fileCount + 1;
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
          enterRecordingScreen();
        } else if (menuCursor == 1) {
          enterListView();
        } else if (menuCursor == 2) {
          // Settings — easter egg: toggle rick.wav playback.
          if (playWav.isPlaying() || playWav.isPaused()) {
            playWav.stop();
          } else if (!playWav.play("rick.wav")) {
            Serial.println("rick.wav not on SD card");
          }
        }
      } else if (state == LIST_VIEW) {
        if (listCursor == fileCount) {
          stopPlaybackIfActive();
          state = MENU;
          stateChanged = true;
        } else if (fileCount > 0) {
          if (playingIndex == listCursor) {
            playWav.togglePlayPause();
          } else {
            if (playWav.isPlaying() || playWav.isPaused()) playWav.stop();
            if (playWav.play(fileNames[listCursor])) {
              playingIndex = listCursor;
              delay(5);
            } else {
              playingIndex = -1;
            }
          }
          lastListDraw = 1000;
        }
      } else if (state == RECORDING) {
        if (recScreenCursor == 0) {
          if (recording) stopRecording();
          else           startRecording();
          lastRecScreenDraw = 1000;
        } else {
          if (recording) stopRecording();
          state = MENU;
          stateChanged = true;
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

  // 5. Sample audio peak for waveform.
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

  // 6. Auto-clear playingIndex when a track finishes.
  if (state == LIST_VIEW && playingIndex >= 0
      && !playWav.isPlaying() && !playWav.isPaused()) {
    playingIndex = -1;
    lastListDraw = 1000;
  }

  // 7. Render
  if (state == RECORDING) {
    if (lastRecScreenDraw >= 33) {
      lastRecScreenDraw = 0;
      drawRecordingScreen();
    }
  } else if (state == LIST_VIEW) {
    if (stateChanged || lastListDraw >= 100) {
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

  // 8. Serial commands
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l') listFiles();
    else if (c == 'd') deleteAll();
  }

  // 9. Continue any active recording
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
