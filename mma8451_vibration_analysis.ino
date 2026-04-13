#include <Wire.h>
#include <Adafruit_MMA8451.h>
#include <Adafruit_Sensor.h>
#include <arduinoFFT.h>
#include <math.h>

constexpr uint16_t SAMPLES = 64;           // must be power of 2
constexpr float SAMPLE_RATE_HZ = 200.0f;   // sampling rate
constexpr char FFT_AXIS = 'Z';             // X, Y, or Z
constexpr float MIN_PEAK_MAG = 0.02f;      // ignore tiny FFT peaks

Adafruit_MMA8451 mma = Adafruit_MMA8451();

float vReal[SAMPLES];
float vImag[SAMPLES];

ArduinoFFT<float> FFT(vReal, vImag, SAMPLES, SAMPLE_RATE_HZ);

bool sensorReady = false;
unsigned long lastRetryMs = 0;

constexpr unsigned long SAMPLE_PERIOD_US =
    (unsigned long)(1000000.0f / SAMPLE_RATE_HZ);

struct AxisResults {
  float meanG;
  float rmsDynG;
  float peakDynG;
  float dominantFreqHz;
  float fftPeakMag;
};

float getSelectedAxis(float xg, float yg, float zg) {
  if (FFT_AXIS == 'X' || FFT_AXIS == 'x') return xg;
  if (FFT_AXIS == 'Y' || FFT_AXIS == 'y') return yg;
  return zg;
}

bool startSensor() {
  if (!mma.begin(0x1D) && !mma.begin(0x1C)) {
    return false;
  }

  mma.setRange(MMA8451_RANGE_2_G);
  mma.setDataRate(MMA8451_DATARATE_200_HZ);
  delay(10);
  return true;
}

AxisResults analyzeSelectedAxis() {
  AxisResults result = {0, 0, 0, 0, 0};

  float sum = 0.0f;
  for (uint16_t i = 0; i < SAMPLES; i++) {
    sum += vReal[i];
  }

  result.meanG = sum / SAMPLES;

  float sumSq = 0.0f;
  float peakAbs = 0.0f;

  for (uint16_t i = 0; i < SAMPLES; i++) {
    vReal[i] -= result.meanG;

    float absVal = fabs(vReal[i]);
    if (absVal > peakAbs) {
      peakAbs = absVal;
    }

    sumSq += vReal[i] * vReal[i];
  }

  result.rmsDynG = sqrt(sumSq / SAMPLES);
  result.peakDynG = peakAbs;

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  uint16_t peakIndex = 1;
  float peakMag = vReal[1];

  for (uint16_t i = 2; i < (SAMPLES / 2); i++) {
    if (vReal[i] > peakMag) {
      peakMag = vReal[i];
      peakIndex = i;
    }
  }

  result.fftPeakMag = peakMag;

  if (peakMag < MIN_PEAK_MAG) {
    result.dominantFreqHz = 0.0f;
    return result;
  }

  float interpIndex = (float)peakIndex;

  if (peakIndex > 0 && peakIndex < (SAMPLES / 2 - 1)) {
    float alpha = vReal[peakIndex - 1];
    float beta = vReal[peakIndex];
    float gamma = vReal[peakIndex + 1];

    float denom = alpha - 2.0f * beta + gamma;
    if (fabs(denom) > 1e-9f) {
      interpIndex += 0.5f * (alpha - gamma) / denom;
    }
  }

  result.dominantFreqHz = interpIndex * (SAMPLE_RATE_HZ / SAMPLES);
  return result;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  sensorReady = startSensor();

  if (sensorReady) {
    Serial.println("time_ms,x_g,y_g,z_g,axis_mean_g,axis_rms_dyn_g,axis_peak_dyn_g,dominant_frequency_hz,fft_peak_magnitude");
  }
}

void loop() {
  if (!sensorReady) {
    if (millis() - lastRetryMs >= 2000) {
      lastRetryMs = millis();
      sensorReady = startSensor();

      if (sensorReady) {
        Serial.println("time_ms,x_g,y_g,z_g,axis_mean_g,axis_rms_dyn_g,axis_peak_dyn_g,dominant_frequency_hz,fft_peak_magnitude");
      }
    }

    delay(20);
    return;
  }

  unsigned long nextSampleUs = micros();

  float lastX = 0.0f;
  float lastY = 0.0f;
  float lastZ = 0.0f;

  for (uint16_t i = 0; i < SAMPLES; i++) {
    while ((long)(micros() - nextSampleUs) < 0) {
    }

    nextSampleUs += SAMPLE_PERIOD_US;

    mma.read();

    lastX = mma.x_g;
    lastY = mma.y_g;
    lastZ = mma.z_g;

    vReal[i] = getSelectedAxis(lastX, lastY, lastZ);
    vImag[i] = 0.0f;
  }

  AxisResults results = analyzeSelectedAxis();

  Serial.print(millis());
  Serial.print(',');
  Serial.print(lastX, 4);
  Serial.print(',');
  Serial.print(lastY, 4);
  Serial.print(',');
  Serial.print(lastZ, 4);
  Serial.print(',');
  Serial.print(results.meanG, 4);
  Serial.print(',');
  Serial.print(results.rmsDynG, 4);
  Serial.print(',');
  Serial.print(results.peakDynG, 4);
  Serial.print(',');
  Serial.print(results.dominantFreqHz, 3);
  Serial.print(',');
  Serial.println(results.fftPeakMag, 4);

  delay(60);
}