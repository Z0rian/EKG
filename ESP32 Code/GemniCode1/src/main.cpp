#include <M5AtomS3.h>

// Display dimensions for AtomS3 (128x128)
#define SCREEN_W 128
#define SCREEN_H 128

// Sampling configuration
#define SAMPLE_RATE 10000       // 10kHz
#define CAPTURE_TIME 2          // 2 seconds
#define TOTAL_SAMPLES (SAMPLE_RATE * CAPTURE_TIME)  // 20000 samples
#define ADC_PIN 5               // G5

// ADC configuration
#define ADC_MAX 4095
#define ZERO_VOLTAGE 1.8f
#define REF_VOLTAGE 3.3f
#define ZERO_ADC ((int)(ZERO_VOLTAGE / REF_VOLTAGE * ADC_MAX))

// Display scaling - zoom levels (100%, 50%, 25% of ADC range)
const float ZOOM_LEVELS[] = {1.0f, 2.0f, 4.0f};
const char* ZOOM_LABELS[] = {"100%", "50%", "25%"};
uint8_t currentZoom = 0;  // Index into zoom arrays

// Buffers - using static to ensure memory allocation
static uint16_t sampleBuffer[TOTAL_SAMPLES];
static uint8_t displayBuffer[SCREEN_W];

// Timing
hw_timer_t *sampleTimer = NULL;
volatile uint32_t sampleIndex = 0;
volatile bool captureComplete = false;
volatile bool capturing = false;

// Heart rate
float currentBPM = 0;
uint32_t lastPeakIndex = 0;

// Timer ISR for precise 10kHz sampling
void IRAM_ATTR onSampleTimer() {
    if (capturing && sampleIndex < TOTAL_SAMPLES) {
        sampleBuffer[sampleIndex++] = analogRead(ADC_PIN);
        if (sampleIndex >= TOTAL_SAMPLES) {
            captureComplete = true;
            capturing = false;
        }
    }
}

void drawZoomIndicator() {
    M5.Lcd.fillRect(0, SCREEN_H - 12, 30, 12, BLACK);
    M5.Lcd.setCursor(2, SCREEN_H - 10);
    M5.Lcd.setTextColor(YELLOW);
    M5.Lcd.print(ZOOM_LABELS[currentZoom]);
}

void startCapture() {
    sampleIndex = 0;
    captureComplete = false;
    capturing = true;
}

void setup() {
    // M5Unified style config
    auto cfg = M5.config();
    M5.begin(cfg);
    
    // Configure display
    M5.Lcd.setRotation(0);
    M5.Lcd.fillScreen(BLACK);
    M5.Lcd.setTextColor(WHITE);
    M5.Lcd.setTextSize(1);
    
    // Configure ADC
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);  // Full 0-3.3V range
    pinMode(ADC_PIN, INPUT);
    
    // Initialize display buffer
    uint8_t centerY = SCREEN_H / 2;
    for (int i = 0; i < SCREEN_W; i++) {
        displayBuffer[i] = centerY;
    }
    
    // Setup hardware timer for 10kHz sampling
    // ESP32 Arduino Core API
    sampleTimer = timerBegin(0, 80, true); // timer 0, prescaler 80 -> 1MHz base
    timerAttachInterrupt(sampleTimer, &onSampleTimer, true);
    timerAlarmWrite(sampleTimer, 100, true); // 1MHz / 100 = 10kHz, auto-reload
    timerAlarmEnable(sampleTimer);
    
    // Draw initial zero line
    M5.Lcd.drawFastHLine(0, SCREEN_H / 2, SCREEN_W, M5.Lcd.color565(64, 64, 64));
    
    // Draw initial zoom indicator
    drawZoomIndicator();
    
    // Start first capture
    startCapture();
}

// Find the highest peak in the sample buffer
uint32_t findMainPeak() {
    uint16_t maxVal = 0;
    uint32_t maxIdx = TOTAL_SAMPLES / 2;
    
    // Search for the highest peak
    for (uint32_t i = 0; i < TOTAL_SAMPLES; i++) {
        if (sampleBuffer[i] > maxVal) {
            maxVal = sampleBuffer[i];
            maxIdx = i;
        }
    }
    return maxIdx;
}

// Detect peaks and calculate BPM
void calculateBPM() {
    uint16_t threshold = ZERO_ADC + 200;  // Threshold above zero
    uint32_t peakCount = 0;
    uint32_t peakPositions[50];
    bool inPeak = false;
    uint16_t peakMax = 0;
    uint32_t peakMaxIdx = 0;
    
    // Minimum samples between peaks (300 BPM max = 200ms = 2000 samples)
    const uint32_t minPeakDist = 2000;
    uint32_t lastPeak = 0;
    
    for (uint32_t i = 0; i < TOTAL_SAMPLES && peakCount < 50; i++) {
        if (sampleBuffer[i] > threshold) {
            if (!inPeak) {
                inPeak = true;
                peakMax = sampleBuffer[i];
                peakMaxIdx = i;
            } else if (sampleBuffer[i] > peakMax) {
                peakMax = sampleBuffer[i];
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
    
    // Calculate average interval between peaks
    if (peakCount >= 2) {
        uint32_t totalInterval = 0;
        for (uint32_t i = 1; i < peakCount; i++) {
            totalInterval += peakPositions[i] - peakPositions[i-1];
        }
        float avgInterval = (float)totalInterval / (peakCount - 1);
        float intervalSec = avgInterval / SAMPLE_RATE;
        currentBPM = 60.0f / intervalSec;
        
        // Sanity check (30-220 BPM range)
        if (currentBPM < 30 || currentBPM > 220) {
            currentBPM = 0;
        }
    }
}

void processAndDisplay() {
    // Find the main peak to center the display
    uint32_t peakIdx = findMainPeak();
    
    // Calculate BPM from peaks
    calculateBPM();
    
    // Calculate sample range to display, centered on peak
    int32_t samplesPerPixel = TOTAL_SAMPLES / SCREEN_W;
    int32_t startSample = peakIdx - (SCREEN_W / 2) * samplesPerPixel;
    
    // Clamp to valid range
    if (startSample < 0) startSample = 0;
    if (startSample + SCREEN_W * samplesPerPixel > TOTAL_SAMPLES) {
        startSample = TOTAL_SAMPLES - SCREEN_W * samplesPerPixel;
    }
    
    // Clear the waveform area (preserve bottom status bar)
    M5.Lcd.fillRect(0, 0, SCREEN_W, SCREEN_H - 12, BLACK);
    
    // Redraw zero line
    M5.Lcd.drawFastHLine(0, SCREEN_H / 2, SCREEN_W, M5.Lcd.color565(64, 64, 64));
    
    // Downsample and scale for display
    for (int x = 0; x < SCREEN_W; x++) {
        uint32_t sampleStart = startSample + x * samplesPerPixel;
        uint32_t sampleEnd = sampleStart + samplesPerPixel;
        
        // Find min/max in this pixel's sample range for better waveform
        int32_t sum = 0;
        for (uint32_t i = sampleStart; i < sampleEnd && i < TOTAL_SAMPLES; i++) {
            sum += sampleBuffer[i];
        }
        int32_t avg = sum / samplesPerPixel;
        
        // Convert to screen coordinates
        // Zero (1.8V) should be at center, apply zoom level
        float normalized = (float)(avg - ZERO_ADC) / (ADC_MAX / 2);
        int y = SCREEN_H / 2 - (int)(normalized * (SCREEN_H / 2) * ZOOM_LEVELS[currentZoom]);
        
        // Clamp to screen
        if (y < 0) y = 0;
        if (y >= SCREEN_H - 12) y = SCREEN_H - 13;  // Leave room for BPM
        
        displayBuffer[x] = y;
    }
    
    // Draw the waveform
    for (int x = 0; x < SCREEN_W; x++) {
        int newY = displayBuffer[x];
        
        // Draw waveform pixel (green for EKG look)
        M5.Lcd.drawPixel(x, newY, GREEN);
        
        // Draw connecting line for steep transitions
        if (x > 0) {
            int prevX_Y = displayBuffer[x-1];
            if (abs(newY - prevX_Y) > 1) {
                int y1 = min(newY, prevX_Y) + 1;
                int y2 = max(newY, prevX_Y) - 1;
                for (int y = y1; y <= y2; y++) {
                    M5.Lcd.drawPixel(x, y, GREEN);
                }
            }
        }
    }
    
    // Clear BPM area and display new value
    M5.Lcd.fillRect(SCREEN_W - 50, SCREEN_H - 12, 50, 12, BLACK);
    M5.Lcd.setCursor(SCREEN_W - 48, SCREEN_H - 10);
    M5.Lcd.setTextColor(RED);
    if (currentBPM > 0) {
        M5.Lcd.printf("%3.0f BPM", currentBPM);
    } else {
        M5.Lcd.print("-- BPM");
    }
}

void loop() {
    M5.update();
    
    // Check for button press to cycle zoom levels
    if (M5.BtnA.wasPressed()) {
        currentZoom = (currentZoom + 1) % 3;  // Cycle through 0, 1, 2
        drawZoomIndicator();
    }
    
    if (captureComplete) {
        captureComplete = false;
        processAndDisplay();
        startCapture();  // Start next capture immediately
    }
    
    // Small delay to prevent tight loop
    delay(1);
}
