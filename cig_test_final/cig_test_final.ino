#include <Wire.h>
#include <Adafruit_VL53L0X.h>

Adafruit_VL53L0X lox = Adafruit_VL53L0X();

/*
 * Cigarette Pack Counter using VL53L0X Time-of-Flight Sensor
 * 
 * Setup:
 * - Sensor placed at ~12.1" (307mm) position
 * - Sensor measures distance to cardstock attached to pusher
 * - Tray is ~12" (305mm) long
 * - Cigarette packs are ~0.8" (20mm) thick
 * - Empty tray baseline is ~294mm
 */

// Configuration parameters
const int baselineSamples = 15;          // Number of samples for baseline calibration
const int packThicknessMM = 20;          // Pack thickness ~0.8" = 20mm
const float alpha = 0.2;                 // EMA smoothing factor (lower = more smoothing)
const int historySize = 5;               // Size of median filter history buffer
const int stableReadingsRequired = 3;    // Number of consistent readings before count changes
const float sensorPosition = 12.1 * 25.4; // Sensor at 12.1" = ~307mm from front

// Threshold table - calibrated from actual test readings 
// These are the measured deltas from baseline that indicate each pack count
const int packThresholds[] = {3, 20, 45, 70, 96, 120, 150, 180, 210, 225, 260, 285};

// State variables
uint16_t emptyBaselineMM = 0;            // Calibrated empty tray distance
float smoothedMM = 0;                    // Current smoothed distance reading
int currentPackCount = 0;                // Current stable pack count
int rawPackCount = 0;                    // Raw calculation (for debugging)
int lastReportedCount = -1;              // Last reported pack count 
uint16_t readingHistory[historySize];    // Circular buffer for median filter
int historyIndex = 0;                    // Current position in circular buffer
int sameCountReadings = 0;               // Count of consistent readings (for hysteresis)

// Calibrate baseline from empty tray readings with outlier rejection
uint16_t calibrateEmptyBaseline() {
  uint16_t readings[baselineSamples];
  int validReadings = 0;
  
  Serial.println("Calibrating empty tray baseline...");
  
  // Collect samples
  for (int i = 0; i < baselineSamples; i++) {
    VL53L0X_RangingMeasurementData_t measure;
    lox.rangingTest(&measure, false);
    
    if (measure.RangeStatus != 4 && measure.RangeMilliMeter > 0) {
      readings[validReadings++] = measure.RangeMilliMeter;
      Serial.print("Sample ");
      Serial.print(i + 1);
      Serial.print(": ");
      Serial.print(measure.RangeMilliMeter);
      Serial.println(" mm");
    }
    delay(100);
  }
  
  if (validReadings < 5) {
    Serial.println("ERROR: Not enough valid readings for calibration.");
    return 294; // fallback baseline based on your measurements
  }
  
  // Sort readings to identify outliers
  for (int i = 0; i < validReadings - 1; i++) {
    for (int j = 0; j < validReadings - i - 1; j++) {
      if (readings[j] > readings[j + 1]) {
        uint16_t temp = readings[j];
        readings[j] = readings[j + 1];
        readings[j + 1] = temp;
      }
    }
  }
  
  // Calculate average excluding top and bottom 20% (if we have enough samples)
  long total = 0;
  int startIdx = validReadings * 0.2;
  int endIdx = validReadings * 0.8;
  
  // Make sure we use at least one reading
  if (startIdx >= endIdx) {
    startIdx = 0;
    endIdx = validReadings;
  }
  
  for (int i = startIdx; i < endIdx; i++) {
    total += readings[i];
  }
  
  uint16_t average = total / (endIdx - startIdx);
  Serial.print("Calibrated empty baseline: ");
  Serial.print(average);
  Serial.println(" mm");
  
  return average;
}

// Initialize history buffer with a value
void initHistory(uint16_t initialValue) {
  for (int i = 0; i < historySize; i++) {
    readingHistory[i] = initialValue;
  }
}

// Add reading to history buffer
void addToHistory(uint16_t reading) {
  readingHistory[historyIndex] = reading;
  historyIndex = (historyIndex + 1) % historySize;
}

// Get median value from history buffer for more stable readings
uint16_t getMedianReading() {
  // Copy values to temp array for sorting
  uint16_t temp[historySize];
  memcpy(temp, readingHistory, sizeof(readingHistory));
  
  // Simple bubble sort
  for (int i = 0; i < historySize - 1; i++) {
    for (int j = 0; j < historySize - i - 1; j++) {
      if (temp[j] > temp[j + 1]) {
        uint16_t swap = temp[j];
        temp[j] = temp[j + 1];
        temp[j + 1] = swap;
      }
    }
  }
  
  // Return middle value
  return temp[historySize / 2];
}

// Estimate packs with threshold table and hysteresis
int estimatePacks(uint16_t currentMM) {
  int delta = emptyBaselineMM - currentMM;
  int estimatedCount = 0;
  
  // Find the right pack count from the threshold table
  for (int i = 0; i < 12; i++) {
    if (delta >= packThresholds[i]) {
      estimatedCount = i + 1;
    } else {
      break;
    }
  }
  
  // Apply hysteresis to prevent flickering between states
  if (estimatedCount == currentPackCount) {
    // Same count, increase stability counter
    sameCountReadings = min(10, sameCountReadings + 1);
  } else if (estimatedCount > currentPackCount) {
    // Potentially increasing count
    if (sameCountReadings >= 0) {
      sameCountReadings++;
      if (sameCountReadings >= stableReadingsRequired) {
        // Enough stable readings to increase count
        currentPackCount = estimatedCount;
        sameCountReadings = 0;
      }
    } else {
      // Reset counter for potential increase
      sameCountReadings = 1;
    }
  } else {
    // Potentially decreasing count
    if (sameCountReadings <= 0) {
      sameCountReadings--;
      if (sameCountReadings <= -stableReadingsRequired) {
        // Enough stable readings to decrease count
        currentPackCount = estimatedCount;
        sameCountReadings = 0;
      }
    } else {
      // Reset counter for potential decrease
      sameCountReadings = -1;
    }
  }
  
  return currentPackCount;
}

void setup() {
  Serial.begin(115200);
  
  // Wait for serial to initialize
  while (!Serial) {
    ; // Wait for serial port to connect
  }
  
  Serial.println("\nCigarette Pack Counter");
  Serial.println("--------------------");

  // Initialize sensor
  if (!lox.begin()) {
    Serial.println("Error: VL53L0X not detected. Check wiring!");
    while (1);
  }
  
  Serial.println("VL53L0X sensor ready.");
  Serial.println("Make sure tray is EMPTY for calibration...");
  delay(2000); // Give time to ensure empty tray
  
  // Calibrate empty tray baseline
  emptyBaselineMM = calibrateEmptyBaseline();
  smoothedMM = emptyBaselineMM; // Initialize smoothed value
  
  // Initialize history buffer
  initHistory(emptyBaselineMM);
  
  Serial.println("System ready!");
  Serial.println("Add cigarette packs to the tray...");
}

void loop() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  if (measure.RangeStatus != 4 && measure.RangeMilliMeter > 0) {
    // Get raw reading
    float rawMM = measure.RangeMilliMeter;
    
    // Apply exponential moving average for smoothing
    smoothedMM = (alpha * rawMM) + ((1 - alpha) * smoothedMM);
    
    // Add to history buffer
    addToHistory(round(smoothedMM));
    
    // Get median from history for extra stability
    uint16_t filteredMM = getMedianReading();
    
    // Count packs
    int packs = estimatePacks(filteredMM);
    int delta = emptyBaselineMM - filteredMM;
    rawPackCount = delta / packThicknessMM; // Basic calculation for reference
    
    // Only output when count changes or periodically
    static unsigned long lastOutputTime = 0;
    unsigned long currentTime = millis();
    
    if (packs != lastReportedCount || currentTime - lastOutputTime >= 5000) {
      float distanceInches = filteredMM / 25.4;
      
      Serial.print("Distance: ");
      Serial.print(filteredMM);
      Serial.print(" mm (");
      Serial.print(distanceInches, 2);
      Serial.print(" in) | Delta: ");
      Serial.print(delta);
      Serial.print(" mm | PACKS: ");
      Serial.println(packs);
      
      lastReportedCount = packs;
      lastOutputTime = currentTime;
    }
  } else {
    // Invalid reading or out of range
    Serial.println("Warning: Invalid reading");
  }

  delay(250); // Sample 4 times per second
}
