// =============================================================================
// Heartrate Monitor - ESP32-C3 + ADS1115 + SSD1306 OLED
// =============================================================================
// Hardware:
//   MCU:     ESP32-C3 WROOM
//   ADC:     ADS1115 (16-bit, I2C addr 0x48 = ADDR tied to GND)
//   Display: SSD1306 OLED 128x64 (I2C addr 0x3C)
//   I2C:     SDA=GPIO4, SCL=GPIO5
// =============================================================================

// Libraries
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_ADS1X15.h>  // Install: "Adafruit ADS1X15" in Library Manager

// ---- Pin Definitions --------------------------------------------------------
#define LED1           10
#define I2C_SDA         4
#define I2C_SCL         5
#define ADS_ALERT_PIN   6   // ADS1115 ALERT/RDY → GPIO6
#define ZOOM_BTN_PIN    7   // External zoom button on IO7 (active-LOW)

// ---- Display Config ---------------------------------------------------------
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT   64
#define SCREEN_ADDRESS 0x3C

// ---- ADS1115 Config ---------------------------------------------------------
// ADS1115 I2C address: ADDR pin tied to GND → 0x48 (binary: 1001 000)
#define ADS_ADDRESS 0x48
#define ADS_CHANNEL  0          // AIN0 — single-ended vs GND

// ADS1115 at 860SPS with ALERT/RDY interrupt: each conversion triggers the ISR,
// so we read exactly when data is ready. True rate is ~860 SPS; use 860 for
// accurate BPM math (vs the old polled ~500 SPS estimate).
#define SAMPLE_RATE      860    // Matches ADS1115 860SPS data rate
#define CAPTURE_TIME       2    // Seconds per capture window
#define TOTAL_SAMPLES   (SAMPLE_RATE * CAPTURE_TIME)   // 1000 samples

// ---- Display Scaling --------------------------------------------------------
#define SCREEN_W SCREEN_WIDTH
#define SCREEN_H SCREEN_HEIGHT

// Zoom levels: multiply the normalised amplitude by this factor when drawing
const float  ZOOM_LEVELS[] = {2.0f, 4.0f, 8.0f, 16.0f};
const char*  ZOOM_LABELS[] = {"2x", "4x", "8x", "16x"};
uint8_t currentZoom = 1;   // Start at 4x zoom

// ---- Global Objects ---------------------------------------------------------
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_ADS1115 ads;

// ---- Sample Buffer ----------------------------------------------------------
// 1000 x int16_t = 2 kB — fine for ESP32-C3's 400 kB SRAM
static int16_t  sampleBuffer[TOTAL_SAMPLES];
static uint8_t  displayBuffer[SCREEN_W];  // y-pixel per column

// ---- State ------------------------------------------------------------------
volatile uint32_t sampleIndex    = 0;
volatile bool     captureComplete = false;
volatile bool     capturing       = false;
volatile bool     adsDataReady    = false;   // Set by ALERT/RDY ISR
float             currentBPM      = 0.0f;

// ISR: fires on falling edge of ADS1115 ALERT/RDY pin when conversion is done
void IRAM_ATTR onADSDataReady() {
    adsDataReady = true;
}

// ---- Zero-reference ---------------------------------------------------------
// ADS1115 reads the mid-rail of the analogue front-end.
// Calibrate by averaging the first 100 idle samples in setup().
int16_t zeroADC = 16384;   // Default: midpoint of signed 16-bit range (~0V differential)

// =============================================================================
//  DEMO WAVEFORM (commented out — uncomment when probes are NOT connected)
// =============================================================================
/*
 * Synthetic ECG-like waveform stored in flash.
 * One cardiac cycle modelled as: flat baseline → P-wave bump → flat →
 * sharp QRS complex → T-wave bump → flat.
 * Array holds one full cycle (100 points). demo_playback() fills
 * sampleBuffer by tiling this cycle across TOTAL_SAMPLES.
 *
 * To enable:
 *   1. Uncomment this entire block.
 *   2. In loop(), replace the ADS read section with a call to demo_playback().
 *   3. Comment out the real ADS capture code in loop().
 */

/*
static const int16_t ECG_CYCLE[100] PROGMEM = {
//  Baseline (indices 0-19)
     0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
     0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
//  P-wave (indices 20-34): gentle positive bump
   200, 350, 450, 500, 480, 420, 330, 220, 120,  50,
    20,   0,   0,   0,   0,
//  PR segment (indices 35-39)
     0,   0,   0,   0,   0,
//  QRS complex (indices 40-54): sharp spike
  -300,-800,3000,2000, 600, 100,-200,-400,-300,-150,
   -50,   0,   0,   0,   0,
//  ST segment (indices 55-59)
     0,   0,   0,   0,   0,
//  T-wave (indices 60-79): broad positive hump
   100, 250, 420, 560, 660, 700, 690, 640, 560, 460,
   350, 250, 160,  90,  40,  10,   0,   0,   0,   0,
//  TP segment / diastole (indices 80-99): return to baseline
     0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
     0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
};

// BPM of the demo waveform (60 BPM → 1 cycle per second → 500 samples/cycle)
#define DEMO_BPM 72

void demo_playback() {
    // 72 BPM: 60/72 = 0.833 s/beat → 0.833 * SAMPLE_RATE = ~417 samples/cycle
    uint32_t samplesPerCycle = (uint32_t)((60.0f / DEMO_BPM) * SAMPLE_RATE);
    for (uint32_t i = 0; i < TOTAL_SAMPLES; i++) {
        uint32_t pos = i % samplesPerCycle;
        // Map position into the 100-point ECG_CYCLE table
        uint32_t tableIdx = (pos * 100) / samplesPerCycle;
        sampleBuffer[i] = (int16_t)pgm_read_word(&ECG_CYCLE[tableIdx]);
    }
    currentBPM = DEMO_BPM;   // Skip peak detection — we know the BPM
    captureComplete = true;
    capturing = false;
}
*/
// =============================================================================

// ---- Forward declarations ---------------------------------------------------
void startCapture();
void processAndDisplay();
void calculateBPM();
uint32_t findMainPeak();
void drawZoomIndicator();

// =============================================================================
void setup() {
    Serial.begin(115200);

    pinMode(LED1, OUTPUT);
    digitalWrite(LED1, LOW);

    // IO7 zoom button: active-LOW with internal pull-up
    pinMode(ZOOM_BTN_PIN, INPUT_PULLUP);

    // --- I2C & Display -------------------------------------------------------
    Wire.begin(I2C_SDA, I2C_SCL);

    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println("SSD1306 init failed — check wiring");
        while (true) { delay(500); }
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("HR Monitor");
    display.println("Init ADS1115...");
    display.display();

    // --- ADS1115 -------------------------------------------------------------
    // begin() accepts the I2C address directly (no setI2CAddress() in this lib)
    if (!ads.begin(ADS_ADDRESS)) {
        display.clearDisplay();
        display.setCursor(0, 0);
        display.println("ADS1115 not found!");
        display.println("Check I2C wiring.");
        display.display();
        Serial.println("ADS1115 init failed — check I2C address and wiring");
        while (true) { delay(500); }
    }

    // GAIN_ONE → ±4.096V full-scale; 0.125 mV/LSB
    // Use GAIN_TWO (±2.048V) if your front-end signal is smaller
    ads.setGain(GAIN_ONE);

    // Maximum data rate for lowest latency
    ads.setDataRate(RATE_ADS1115_860SPS);

    // --- Configure ALERT/RDY as conversion-ready output ----------------------
    // Setting Lo_thresh MSB=0 and Hi_thresh MSB=1 puts the ALERT pin into
    // "conversion ready" mode: it pulses low for ~8µs after every sample.
    // The Adafruit library has no setComparatorThresholds() helper, so we write
    // Lo_thresh and Hi_thresh registers directly over I2C.
    // Setting Lo_thresh MSB=0 (0x0000) and Hi_thresh MSB=1 (0x8000) activates
    // "conversion ready" mode: ALERT/RDY pulses low after every sample.
    //   ADS1115 register map: Config=0x01, Lo_thresh=0x02, Hi_thresh=0x03
    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(0x02);   // Lo_thresh register
    Wire.write(0x00);   // MSB = 0
    Wire.write(0x00);   // LSB
    Wire.endTransmission();

    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(0x03);   // Hi_thresh register
    Wire.write(0x80);   // MSB = 1  <- DRDY enable bit
    Wire.write(0x00);   // LSB
    Wire.endTransmission();

    // ALERT/RDY is open-drain and active-low → use internal pull-up
    pinMode(ADS_ALERT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ADS_ALERT_PIN), onADSDataReady, FALLING);

    // Start continuous conversions on AIN0
    ads.startADCReading(ADS_CHANNEL, /*continuous=*/true);

    // --- Zero calibration ----------------------------------------------------
    // Average 100 samples using the DRDY flag for proper timing
    Serial.println("Calibrating zero level...");
    long sum = 0;
    for (int i = 0; i < 100; i++) {
        while (!adsDataReady) { /* wait for next conversion */ }
        adsDataReady = false;
        sum += ads.getLastConversionResults();
    }
    zeroADC = (int16_t)(sum / 100);
    Serial.printf("Zero ADC calibrated: %d\n", zeroADC);

    // --- Display zero line ---------------------------------------------------
    display.clearDisplay();
    // Horizontal centre line (dim guide)
    for (int x = 0; x < SCREEN_W; x += 4) {
        display.drawPixel(x, SCREEN_H / 2, SSD1306_WHITE);
    }
    drawZoomIndicator();
    display.display();

    // Initialise display buffer to centre line
    for (int i = 0; i < SCREEN_W; i++) {
        displayBuffer[i] = SCREEN_H / 2;
    }

    // --- Start first capture -------------------------------------------------
    startCapture();
}

// =============================================================================
void loop() {
    // ---- Buttons: GPIO9 (BOOT) and IO7 both cycle zoom levels ---------------
    // Active-LOW with pull-ups; debounced with a simple timer.
    static bool     lastBtn9      = HIGH;
    static bool     lastBtn7      = HIGH;
    static uint32_t lastBtnTime   = 0;
    bool            btn9Now       = digitalRead(9);   // BOOT / user button
    bool            btn7Now       = digitalRead(ZOOM_BTN_PIN);  // IO7 zoom button

    // GPIO9 (BOOT button)
    if (btn9Now == LOW && lastBtn9 == HIGH && (millis() - lastBtnTime) > 200) {
        currentZoom = (currentZoom + 1) % 4;
        drawZoomIndicator();
        lastBtnTime = millis();
    }
    lastBtn9 = btn9Now;

    // IO7 zoom button
    if (btn7Now == LOW && lastBtn7 == HIGH && (millis() - lastBtnTime) > 200) {
        currentZoom = (currentZoom + 1) % 4;
        drawZoomIndicator();
        lastBtnTime = millis();
    }
    lastBtn7 = btn7Now;

    // ---- Capture samples via ADS1115 ----------------------------------------
    // ALERT/RDY ISR sets adsDataReady after each conversion (~860 SPS).
    // We read the result only when the pin has signalled — no busy-wait needed.
    if (capturing && adsDataReady) {
        adsDataReady = false;
        int16_t raw = ads.getLastConversionResults();
        sampleBuffer[sampleIndex++] = raw;

        if (sampleIndex >= TOTAL_SAMPLES) {
            captureComplete = true;
            capturing       = false;
        }

        // Blink LED every half-second worth of samples
        if (sampleIndex % (SAMPLE_RATE / 2) == 0) {
            digitalWrite(LED1, !digitalRead(LED1));
        }
    }

    // ---- Process & display when a full window is ready ----------------------
    if (captureComplete) {
        captureComplete = false;
        processAndDisplay();
        startCapture();
    }

    // ---- Uncomment the next two lines to use the demo waveform instead ------
    // demo_playback();
    // if (captureComplete) { captureComplete = false; processAndDisplay(); }
}

// =============================================================================
void startCapture() {
    sampleIndex    = 0;
    captureComplete = false;
    adsDataReady   = false;
    capturing      = true;
    // Continuous mode keeps running; just reset our counters.
    // If you need to re-sync, uncomment the line below:
    // ads.startADCReading(ADS_CHANNEL, /*continuous=*/true);
}

// =============================================================================
// Find the sample index of the highest peak (used to centre the display window)
uint32_t findMainPeak() {
    int16_t  maxVal = INT16_MIN;
    uint32_t maxIdx = TOTAL_SAMPLES / 2;

    for (uint32_t i = 0; i < TOTAL_SAMPLES; i++) {
        if (sampleBuffer[i] > maxVal) {
            maxVal = sampleBuffer[i];
            maxIdx = i;
        }
    }
    return maxIdx;
}

// =============================================================================
// Detect R-peaks and calculate heart rate in BPM
void calculateBPM() {
    // Threshold: zero + ~1/8 of the positive half-range
    // ADS1115 at GAIN_ONE → max positive = 32767; half-range ≈ 4096 LSB
    int16_t  threshold    = zeroADC + 400;
    uint32_t peakCount    = 0;
    uint32_t peakPositions[50];
    bool     inPeak       = false;
    int16_t  peakMax      = 0;
    uint32_t peakMaxIdx   = 0;

    // Min separation between R-peaks: 300 BPM max → 200 ms → SAMPLE_RATE * 0.2
    const uint32_t minPeakDist = (uint32_t)(SAMPLE_RATE * 0.2f);
    uint32_t lastPeak          = 0;

    for (uint32_t i = 0; i < TOTAL_SAMPLES && peakCount < 50; i++) {
        if (sampleBuffer[i] > threshold) {
            if (!inPeak) {
                inPeak      = true;
                peakMax     = sampleBuffer[i];
                peakMaxIdx  = i;
            } else if (sampleBuffer[i] > peakMax) {
                peakMax    = sampleBuffer[i];
                peakMaxIdx = i;
            }
        } else if (inPeak) {
            inPeak = false;
            if (peakMaxIdx - lastPeak > minPeakDist || lastPeak == 0) {
                peakPositions[peakCount++] = peakMaxIdx;
                lastPeak = peakMaxIdx;
            }
        }
    }

    if (peakCount >= 2) {
        uint32_t totalInterval = 0;
        for (uint32_t i = 1; i < peakCount; i++) {
            totalInterval += peakPositions[i] - peakPositions[i - 1];
        }
        float avgInterval = (float)totalInterval / (peakCount - 1);
        float intervalSec = avgInterval / (float)SAMPLE_RATE;
        currentBPM = 60.0f / intervalSec;

        if (currentBPM < 30.0f || currentBPM > 220.0f) {
            currentBPM = 0.0f;   // Out of physiological range — discard
        }
    }
}

// =============================================================================
void processAndDisplay() {
    // Locate the dominant peak and calculate heart rate
    uint32_t peakIdx = findMainPeak();
    calculateBPM();

    // --- Down-sample into displayBuffer (one y-pixel per screen column) ------
    int32_t samplesPerPixel = TOTAL_SAMPLES / SCREEN_W;  // = 1000/128 ≈ 7

    // Centre the display window on the detected peak
    int32_t startSample = (int32_t)peakIdx - (SCREEN_W / 2) * samplesPerPixel;
    if (startSample < 0) startSample = 0;
    if (startSample + SCREEN_W * samplesPerPixel > (int32_t)TOTAL_SAMPLES) {
        startSample = TOTAL_SAMPLES - SCREEN_W * samplesPerPixel;
    }

    // SSD1306 waveform area: rows 0 … SCREEN_H-12 (bottom 12px = status bar)
    const int waveTop    = 0;
    const int waveBottom = SCREEN_H - 12;
    const int waveH      = waveBottom - waveTop;   // 52 px
    const int centreY    = waveTop + waveH / 2;    // 26 px from top

    for (int x = 0; x < SCREEN_W; x++) {
        int32_t  sStart = startSample + x * samplesPerPixel;
        int32_t  sEnd   = sStart + samplesPerPixel;

        // Average the samples that fall in this pixel column
        long sum = 0;
        int  cnt = 0;
        for (int32_t s = sStart; s < sEnd && s < (int32_t)TOTAL_SAMPLES; s++) {
            sum += sampleBuffer[s];
            cnt++;
        }
        int16_t avg = (cnt > 0) ? (int16_t)(sum / cnt) : zeroADC;

        // Map ADC delta from zero to a ±1.0 normalised value, then scale
        // ADS1115 GAIN_ONE full positive range: 32767 LSB
        float normalised = (float)(avg - zeroADC) / 32767.0f;
        int   dy         = (int)(normalised * (waveH / 2) * ZOOM_LEVELS[currentZoom]);
        int   y          = centreY - dy;

        // Clamp inside waveform area
        if (y < waveTop)    y = waveTop;
        if (y >= waveBottom) y = waveBottom - 1;

        displayBuffer[x] = (uint8_t)y;
    }

    // --- Render to display ---------------------------------------------------
    display.clearDisplay();

    // Draw dashed centre-line (zero reference)
    for (int x = 0; x < SCREEN_W; x += 4) {
        display.drawPixel(x, centreY, SSD1306_WHITE);
    }

    // Draw waveform with vertical connecting lines between adjacent samples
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

    // Draw bottom status bar separator
    display.drawFastHLine(0, SCREEN_H - 13, SCREEN_W, SSD1306_WHITE);

    // Zoom indicator (bottom-left)
    drawZoomIndicator();

    // BPM readout (bottom-right)
    display.setCursor(SCREEN_W - 42, SCREEN_H - 10);
    if (currentBPM > 0.0f) {
        display.printf("%3.0f BPM", currentBPM);
    } else {
        display.print("-- BPM");
    }

    display.display();

    Serial.printf("BPM: %.1f | Peak idx: %lu | Zoom: %s\n",
                  currentBPM, peakIdx, ZOOM_LABELS[currentZoom]);
}

// =============================================================================
void drawZoomIndicator() {
    // Overwrite just the zoom label area (bottom-left corner)
    display.fillRect(0, SCREEN_H - 11, 20, 11, SSD1306_BLACK);
    display.setCursor(2, SCREEN_H - 10);
    display.print(ZOOM_LABELS[currentZoom]);
}
