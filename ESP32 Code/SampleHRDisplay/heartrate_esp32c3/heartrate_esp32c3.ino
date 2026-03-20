// =============================================================================
// Heartrate Monitor - ESP32-C3 + ADS1115 + SSD1306 OLED
// DEMO MODE: ADS1115 is read and verified over I2C, but its data is discarded.
//            The display shows a synthetic scrolling ECG waveform.
// =============================================================================
// Hardware:
//   MCU:     ESP32-C3 WROOM
//   ADC:     ADS1115 (16-bit, I2C addr 0x48 = ADDR tied to GND)
//   Display: SSD1306 OLED 128x64 (I2C addr 0x3C)
//   I2C:     SDA=GPIO4, SCL=GPIO5
//   DRDY:    ADS1115 ALERT/RDY -> GPIO6
// =============================================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_ADS1X15.h>

// ---- Pin Definitions --------------------------------------------------------
#define LED1          10
#define I2C_SDA        4
#define I2C_SCL        5
#define ADS_ALERT_PIN  6    // ADS1115 ALERT/RDY pin

// ---- Display ----------------------------------------------------------------
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define SCREEN_ADDRESS 0x3C

#define SCREEN_W SCREEN_WIDTH
#define SCREEN_H SCREEN_HEIGHT

// Waveform area: rows 0 to SCREEN_H-13, bottom 12px reserved for status bar
#define WAVE_TOP     0
#define WAVE_BOTTOM  (SCREEN_H - 12)
#define WAVE_H       (WAVE_BOTTOM - WAVE_TOP)   // 52 px
#define CENTRE_Y     (WAVE_TOP + WAVE_H / 2)    // 26 px

// ---- ADS1115 ----------------------------------------------------------------
#define ADS_ADDRESS  0x48   // ADDR tied to GND
#define ADS_CHANNEL  0      // AIN0, single-ended vs GND

// ---- Demo waveform ----------------------------------------------------------
// One cardiac cycle (100 points), signed, centred on 0, peak ~3000 units.
// Anatomy: baseline -> P-wave -> PR segment -> QRS spike -> ST -> T-wave -> diastole
#define DEMO_BPM     72
#define ECG_POINTS  100
#define ECG_PEAK_VAL 3000

static const int16_t ECG_CYCLE[ECG_POINTS] = {
//  Baseline (0-19)
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
//  P-wave (20-34)
    200, 350, 450, 500, 480, 420, 330, 220, 120,  50,
     20,   0,   0,   0,   0,
//  PR segment (35-39)
      0,   0,   0,   0,   0,
//  QRS complex (40-54)
   -300,-800,3000,2000, 600, 100,-200,-400,-300,-150,
    -50,   0,   0,   0,   0,
//  ST segment (55-59)
      0,   0,   0,   0,   0,
//  T-wave (60-79)
    100, 250, 420, 560, 660, 700, 690, 640, 560, 460,
    350, 250, 160,  90,  40,  10,   0,   0,   0,   0,
//  TP segment / diastole (80-99)
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
};

// ---- Scroll state -----------------------------------------------------------
// demoPhase is the ECG_CYCLE index that maps to the left edge of the screen.
// It advances by phaseStep each display frame to animate the scrolling trace.
float demoPhase = 0.0f;
float phaseStep = 0.0f;

#define DISPLAY_INTERVAL_MS 30   // ~33 fps

// ---- Zoom -------------------------------------------------------------------
const float ZOOM_LEVELS[] = {1.0f, 2.0f, 4.0f, 8.0f};
const char* ZOOM_LABELS[] = {"1x", "2x", "4x", "8x"};
uint8_t currentZoom = 0;

// ---- Display buffer (one y-pixel per screen column) -------------------------
static uint8_t displayBuffer[SCREEN_W];

// ---- ADS1115 DRDY interrupt flag --------------------------------------------
volatile bool adsDataReady = false;

void IRAM_ATTR onADSDataReady() {
    adsDataReady = true;
}

// ---- Objects ----------------------------------------------------------------
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_ADS1115 ads;

// ---- Forward declarations ---------------------------------------------------
void drawWaveform();
void drawZoomIndicator();

// =============================================================================
void setup() {
    Serial.begin(115200);

    pinMode(LED1, OUTPUT);
    digitalWrite(LED1, LOW);

    // --- I2C & Display -------------------------------------------------------
    Wire.begin(I2C_SDA, I2C_SCL);

    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println("SSD1306 init failed");
        while (true) { delay(500); }
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("HR Monitor");
    display.println("[DEMO MODE]");
    display.println("Init ADS1115...");
    display.display();

    // --- ADS1115 -------------------------------------------------------------
    if (!ads.begin(ADS_ADDRESS)) {
        display.clearDisplay();
        display.setCursor(0, 0);
        display.println("ADS1115 not found!");
        display.println("Check I2C wiring.");
        display.display();
        Serial.println("ADS1115 init failed");
        while (true) { delay(500); }
    }

    ads.setGain(GAIN_ONE);               // +/-4.096V, 0.125mV/LSB
    ads.setDataRate(RATE_ADS1115_860SPS);

    // Configure ALERT/RDY as conversion-ready strobe.
    // Write Lo_thresh=0x0000 and Hi_thresh=0x8000 directly to the registers
    // (Adafruit library has no helper for this).
    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(0x02); Wire.write(0x00); Wire.write(0x00); // Lo_thresh
    Wire.endTransmission();
    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(0x03); Wire.write(0x80); Wire.write(0x00); // Hi_thresh (MSB=1 enables DRDY)
    Wire.endTransmission();

    // ALERT/RDY is open-drain active-low
    pinMode(ADS_ALERT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ADS_ALERT_PIN), onADSDataReady, FALLING);

    // Start continuous conversions (data will be read and discarded in loop)
    ads.startADCReading(ADS_CHANNEL, /*continuous=*/true);

    // --- Compute scrolling speed ---------------------------------------------
    // One full ECG_CYCLE = one heartbeat = 60/BPM seconds.
    // phaseStep = ECG_POINTS advanced per frame to hit the right scroll speed.
    float cycleDurationMs = (60.0f / DEMO_BPM) * 1000.0f;
    float framesPerCycle  = cycleDurationMs / DISPLAY_INTERVAL_MS;
    phaseStep = (float)ECG_POINTS / framesPerCycle;

    Serial.printf("Demo ready: %d BPM, phaseStep=%.3f\n", DEMO_BPM, phaseStep);
    delay(800);
}

// =============================================================================
void loop() {
    // --- Service ADS1115 (read and discard) ----------------------------------
    if (adsDataReady) {
        adsDataReady = false;
        (void)ads.getLastConversionResults();   // Must read to re-arm the DRDY pin

        // Blink LED roughly once per second (860 conversions)
        static uint32_t blinkCount = 0;
        if (++blinkCount >= 860) {
            blinkCount = 0;
            digitalWrite(LED1, !digitalRead(LED1));
        }
    }

    // --- Zoom button (GPIO9 = BOOT button, active-low) -----------------------
    static bool     lastBtn    = HIGH;
    static uint32_t lastBtnMs = 0;
    bool btnNow = digitalRead(9);
    if (btnNow == LOW && lastBtn == HIGH && (millis() - lastBtnMs) > 200) {
        currentZoom = (currentZoom + 1) % 4;
        lastBtnMs   = millis();
    }
    lastBtn = btnNow;

    // --- Display refresh at DISPLAY_INTERVAL_MS ------------------------------
    static uint32_t lastDrawMs = 0;
    if (millis() - lastDrawMs >= DISPLAY_INTERVAL_MS) {
        lastDrawMs = millis();
        drawWaveform();

        demoPhase += phaseStep;
        if (demoPhase >= ECG_POINTS) demoPhase -= ECG_POINTS;
    }
}

// =============================================================================
// Render the demo ECG waveform at the current scroll phase.
void drawWaveform() {
    // Map each screen column to a (interpolated) position in ECG_CYCLE,
    // offset by demoPhase so the trace scrolls left each frame.
    for (int x = 0; x < SCREEN_W; x++) {
        float idx = demoPhase + (float)x * ECG_POINTS / SCREEN_W;
        if (idx >= ECG_POINTS) idx -= ECG_POINTS;

        // Linear interpolation for a smooth trace between table entries
        int   i0   = (int)idx % ECG_POINTS;
        int   i1   = (i0 + 1) % ECG_POINTS;
        float frac = idx - (int)idx;
        float val  = ECG_CYCLE[i0] * (1.0f - frac) + ECG_CYCLE[i1] * frac;

        // Normalise, apply zoom, convert to y-pixel (positive val = upward)
        float norm = val / (float)ECG_PEAK_VAL;
        int   dy   = (int)(norm * (WAVE_H / 2) * ZOOM_LEVELS[currentZoom]);
        int   y    = CENTRE_Y - dy;

        if (y < WAVE_TOP)     y = WAVE_TOP;
        if (y >= WAVE_BOTTOM) y = WAVE_BOTTOM - 1;

        displayBuffer[x] = (uint8_t)y;
    }

    // --- Render to display ---------------------------------------------------
    display.clearDisplay();

    // Dashed baseline
    for (int x = 0; x < SCREEN_W; x += 4) {
        display.drawPixel(x, CENTRE_Y, SSD1306_WHITE);
    }

    // Waveform trace; fill vertical gaps between adjacent columns
    for (int x = 0; x < SCREEN_W; x++) {
        int y = displayBuffer[x];
        display.drawPixel(x, y, SSD1306_WHITE);
        if (x > 0) {
            int prevY = displayBuffer[x - 1];
            if (abs(y - prevY) > 1) {
                int y1 = min(y, prevY) + 1;
                int y2 = max(y, prevY) - 1;
                for (int fy = y1; fy <= y2; fy++) {
                    display.drawPixel(x, fy, SSD1306_WHITE);
                }
            }
        }
    }

    // Status bar
    display.drawFastHLine(0, SCREEN_H - 13, SCREEN_W, SSD1306_WHITE);
    drawZoomIndicator();

    display.setCursor(SCREEN_W - 42, SCREEN_H - 10);
    display.printf("%3d BPM", DEMO_BPM);

    display.display();
}

// =============================================================================
void drawZoomIndicator() {
    display.fillRect(0, SCREEN_H - 11, 20, 11, SSD1306_BLACK);
    display.setCursor(2, SCREEN_H - 10);
    display.print(ZOOM_LABELS[currentZoom]);
}
