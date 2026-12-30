// Blue Noise Detector firmware v0.1.0 | Seeed XIAO nRF52840 Sense
#include <Wire.h>
#include <LSM6DS3.h>
#include <PDM.h>
#include <math.h>
#include <ArduinoBLE.h>
#include "AudioFFT.h"

// Nordic UART TX plus a USB serial switch (0 = off, 1 = on).
BLEService uartService("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
BLECharacteristic tx("6e400003-b5a3-f393-e0a9-e50e24dcca9e", BLENotify, 160);
BLEByteCharacteristic serialControl("f6c6e401-9285-42e4-b747-26a717d30e11", BLERead | BLEWrite);
BLEByteCharacteristic domain("f6c6e402-9285-42e4-b747-26a717d30e11", BLERead | BLEWrite);
volatile bool frequencyMode = false;
static int16_t audio[AudioFFT::N];
volatile int filled = 0;
static uint8_t spectrum[AudioFFT::bins];
int nextBin = AudioFFT::bins;
uint8_t frameId = 0;
// Pace notifications across BLE connection events instead of flooding Windows.
constexpr uint32_t notifySpacing = 60;
uint32_t lastNotification = 0;
bool announceDomain = false;
bool bleReady, serialOpen;
bool serialEnabled = true;

// XIAO nRF52840 Sense RGB LEDs are active-low.
void initStatusLed() {
  for (auto pin : {LEDR, LEDG, LEDB}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
}

void updateStatusLed(uint32_t now, bool connected) {
  static bool previousLink = false;
  static bool greeting = false;
  static uint32_t phaseStart = 0;
  static int lit = -1;
  constexpr uint32_t greenPeriod = 500;
  constexpr uint32_t greetingMs = 6 * greenPeriod;

  if (connected != previousLink) {
    previousLink = connected;
    greeting = connected;
    phaseStart = now;
  }
  if (greeting && now - phaseStart >= greetingMs) {
    greeting = false;
    phaseStart += greetingMs;
  }

  const uint32_t period = !connected ? 1000 : greeting ? greenPeriod : 2000;
  const uint32_t onTime = greeting ? greenPeriod / 2 : 100;
  const int color = !connected ? LEDR : greeting ? LEDG : LEDB;
  const uint32_t phase = (now - phaseStart) % period;
  // Keep the original connection timestamp until all six flashes finish.
  if (!greeting) phaseStart = now - phase;
  const int next = phase < onTime ? color : -1;
  if (next != lit) {
    if (lit >= 0) digitalWrite(lit, HIGH);
    if (next >= 0) digitalWrite(next, LOW);
    lit = next;
  }
}

class CsvLine : public Print {
 public:
  uint8_t data[160];
  size_t length = 0;
  size_t write(uint8_t c) override {
    if (length >= sizeof(data)) return 0;
    data[length++] = c;
    return 1;
  }
};

bool startBLE() {
  if (!BLE.begin()) return false;
  BLE.setLocalName("XIAO-PDM-IMU");
  BLE.setAdvertisedService(uartService);
  uartService.addCharacteristic(tx);
  uartService.addCharacteristic(serialControl);
  uartService.addCharacteristic(domain);
  BLE.addService(uartService);
  serialControl.writeValue((byte)serialEnabled);
  domain.writeValue((byte)0);
  return BLE.advertise();
}

LSM6DS3 imu(I2C_MODE, 0x6A);
constexpr uint32_t imuPeriodMs = 10;
constexpr uint32_t reportPeriodMs = 50;
uint32_t lastImu, lastReport;
float axes[6];
bool imuReady, micReady;

// Only the PDM interrupt writes these between reports.
volatile uint64_t sumSquares;
volatile float weightedSquares;
// Set to reference meter dB(A) minus simultaneous mic_A_dBFS.
const float calibrationDb = 115.2f;

// Approximate A weighting at 16 kHz, bilinear transform, unity at 1 kHz.
// Preserve the six section states across callbacks and reporting windows.
float state[6] = {};
float weightA(float x) {
  static const float poles[] = {
    0.99194338f, 0.99194338f, 0.95860000f, 0.74690964f,
    -0.41078191f, -0.41078191f
  };

  for (int i = 0; i < 6; ++i) {
    float y = x + state[i];
    state[i] = poles[i] * y + (i < 4 ? -x : x);
    x = y;
  }
  return x * 0.52909277f;
}
volatile uint32_t sampleCount, peak;

void onPDMdata() {
  static int16_t pcm[512];
  int available;
  while ((available = PDM.available()) > 0) {
    const int capacity = sizeof(pcm);
    int bytes = PDM.read(pcm, available < capacity ? available : capacity);
    if (bytes <= 0) break;
    if (frequencyMode) {
      int pos = filled;
      int n = bytes / 2;
      if (n > AudioFFT::N-pos) n = AudioFFT::N-pos;
      if (n) {
        memcpy(audio+pos,pcm,n*sizeof(int16_t));
        __DMB();
        filled = pos+n;
      }
      continue;
    }
    uint64_t energy = 0;
    float weightedEnergy = 0;
    uint32_t maximum = 0;
    int count = bytes / sizeof(pcm[0]);
    for (int i = 0; i < count; ++i) {
      int32_t value = pcm[i];
      uint32_t magnitude = value < 0 ? -value : value;
      if (magnitude > maximum) maximum = magnitude;
      energy += magnitude * magnitude;
      float weighted = weightA(value);
      weightedEnergy += weighted * weighted;
    }
    sumSquares += energy;
    weightedSquares += weightedEnergy;
    sampleCount += count;
    if (maximum > peak) peak = maximum;
  }
}

void readMotion() {
  axes[0] = imu.readFloatAccelX();
  axes[1] = imu.readFloatAccelY();
  axes[2] = imu.readFloatAccelZ();
  axes[3] = imu.readFloatGyroX();
  axes[4] = imu.readFloatGyroY();
  axes[5] = imu.readFloatGyroZ();
}

void report(uint32_t now) {
  // Take and reset one audio window atomically. Keep Serial outside the ISR.
  noInterrupts();
  uint64_t energy = sumSquares;
  float weightedEnergy = weightedSquares;
  uint32_t count = sampleCount;
  uint32_t maximum = peak;
  sumSquares = 0;
  weightedSquares = 0;
  sampleCount = 0;
  peak = 0;
  interrupts();

  CsvLine line;
  line.print(now);
  for (float axis : axes) {
    line.print(',');
    if (imuReady) line.print(axis, 3);
    else line.print("NA");
  }
  if (micReady && count) {
    line.print(',');
    const float rms = sqrtf(float(energy) / count);
    line.print(rms, 1);
    line.print(',');
    line.print(maximum);
    line.print(',');
    // Reference the full-scale amplitude of signed 16-bit PCM.
    if (rms > 0.0f) line.print(20.0f * log10f(rms / 32768.0f), 2);
    else line.print("-inf");
    line.print(',');
    if (weightedEnergy > 0.0f) {
      float level = 10.0f * log10f(weightedEnergy / count / (32768.0f * 32768.0f));
      line.print(level, 2);
      line.print(',');
      if (isnan(calibrationDb)) line.println("NA");
      else line.println(level + calibrationDb, 2);
    } else {
      line.println(isnan(calibrationDb) ? "-inf,NA" : "-inf,-inf");
    }
  } else {
    line.println(",NA,NA,NA,NA,NA");
  }
  if (serialEnabled && Serial) Serial.write(line.data, line.length);
  if (bleReady && tx.subscribed()) {
    // ArduinoBLE 2.1.1 returns the number of bytes fitting the negotiated MTU.
    for (size_t pos = 0; pos < line.length; ) {
      int sent = tx.writeValue(line.data + pos, (int)(line.length - pos));
      if (sent <= 0) break;
      pos += sent;
    }
  }
}

void selectDomain(bool fft) {
  if (frequencyMode != fft || !micReady) {
    PDM.end();
    frequencyMode = fft;
    filled = 0;
    nextBin = AudioFFT::bins;
    sampleCount = peak = 0;
    sumSquares = 0;
    weightedSquares = 0;
    memset(state,0,sizeof(state));
    // Seeeduino mbed 2.9.3 sets Ratio80 for 16 kHz but leaves it unchanged at 41667.
    if (fft) NRF_PDM->RATIO = PDM_RATIO_RATIO_Ratio64 << PDM_RATIO_RATIO_Pos;
    micReady = PDM.begin(1,fft ? 41667 : 16000);
    if (fft && !micReady) {
      frequencyMode = false;
      micReady = PDM.begin(1,16000);
    }
    serialOpen = false;
  }
  domain.writeValue((byte)frequencyMode);
  announceDomain = true;
}

void sendSpectrum() {
  using namespace AudioFFT;
  if (nextBin==bins && filled==N) {
    __DMB();
    transform(audio,spectrum);
    filled=0;
    ++frameId;
    nextBin=0;
    if (serialEnabled && Serial) {
      Serial.print("FFT,");
      Serial.print(millis());
      for (int k=0;k<bins;++k) {
        Serial.print(',');
        Serial.print(-0.5f*spectrum[k],1);
      }
      Serial.println();
    }
  }
  if (nextBin==bins) return;
  if (millis()-lastNotification < notifySpacing) return;
  // Each ATT notification is independently labelled, even at the 23-byte MTU.
  uint8_t packet[160]={0xfe,frameId,uint8_t(nextBin),uint8_t(nextBin>>8)};
  int n=bins-nextBin;
  if (n>156) n=156;
  memcpy(packet+4,spectrum+nextBin,n);
  int sent=tx.subscribed() ? tx.writeValue(packet,n+4) : 0;
  lastNotification = millis();
  if (sent>4 && sent<=n+4) nextBin+=sent-4;
  else nextBin=bins;

}

void setup() {
  initStatusLed();
  Serial.begin(115200);
  bleReady = startBLE();
  imuReady = imu.begin() == 0;

  PDM.onReceive(onPDMdata);
  micReady = PDM.begin(1, 16000);

  lastReport = millis();
  lastImu = lastReport - imuPeriodMs;
}

void loop() {
  if (bleReady) {
    // ArduinoBLE connected() also polls HCI for incoming events.
    const bool connected = BLE.connected();
    updateStatusLed(millis(), connected);
    if (domain.written()) selectDomain(connected && domain.value()==1);
    if (!connected && frequencyMode) selectDomain(false);
    if (serialControl.written()) {
      byte value = serialControl.value();
      if (value <= 1) serialEnabled = value != 0;
      else serialControl.writeValue((byte)serialEnabled);
    }
  }
  if (announceDomain) {
    if (millis()-lastNotification < notifySpacing) { delay(1); return; }
    if (tx.subscribed()) tx.writeValue(frequencyMode ? "#FFT" : "#TIME");
    lastNotification = millis();
    announceDomain = false;
    lastReport = lastNotification;
    return;
  }
  bool openNow = serialEnabled && bool(Serial);
  if (openNow && !serialOpen) {
    if (!imuReady) Serial.println("# IMU initialization failed");
    if (!micReady) Serial.println("# PDM initialization failed");
    if (!bleReady) Serial.println("# BLE initialization failed");
    if (frequencyMode) Serial.println("# FFT,ms,1574 dBFS values (last=16000 Hz); Fs=41666.667 N=4096");
    else Serial.println("ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mic_rms,mic_peak,mic_dBFS,mic_A_dBFS,mic_dBA");
  }
  serialOpen = openNow;
  if (frequencyMode) { sendSpectrum(); delay(1); return; }
  // Cooperative tasks run independently of the microphone interrupt.
  uint32_t now = millis();
  if (imuReady && now - lastImu >= imuPeriodMs) {
    lastImu = now;
    readMotion();
  }
  if (now - lastReport >= reportPeriodMs) {
    // Keep the 20 Hz schedule and skip missed periods after a stall.
    lastReport += ((now - lastReport) / reportPeriodMs) * reportPeriodMs;
    report(now);
  }
  delay(1);
}
