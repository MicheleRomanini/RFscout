/*
 * RF Scout 1.0.2 — ESP32-C3 Wi-Fi survey, selected-BSSID monitor and BLE mouse
 *
 * Requirements:
 *   - Arduino-ESP32 core 3.3.0 or newer (compiled here with 4.0.0)
 *   - EspBle 1.4.0 by TANAKA Masayuki (Arduino Library Manager)
 *   - Board: ESP32C3 Dev Module, 115200 baud
 *   - Tools > Partition Scheme > Minimal SPIFFS (1.9 MB APP with OTA/190 KB SPIFFS)
 *     (EspBle + HID exceeds the small default application partition.)
 *
 * BLE: Nordic UART Service. RX accepts newline-terminated commands; TX carries
 * newline-delimited JSON in MTU-safe fragments. USB serial uses the same format.
 * Commands: SURVEY, PAUSE, MONITOR AA:BB:CC:DD:EE:FF 6, STATUS,
 *           MOUSE ON, MOUSE OFF, MOUSE INTERVAL 30, PING, HELP
 * Mouse movement is enabled by default and the setting is stored in NVS.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <EspBle.h>

static constexpr const char *FW_VERSION = "1.0.2";
static constexpr const char *DEVICE_NAME = "RF Scout";
static constexpr const char *NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr const char *NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr const char *NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr size_t MAX_APS = 40;
static constexpr size_t BLE_RING_SIZE = 8192;
static constexpr size_t SERIAL_RING_SIZE = 4096;
static constexpr size_t MAX_COMMAND = 160;
static constexpr uint32_t SCAN_PERIOD_MS = 3000;
// Shorter dwell and a longer pause while a BLE peer is connected so the shared
// 2.4 GHz radio keeps serving connection events (pairing, notifications).
static constexpr uint32_t BLE_SCAN_PERIOD_MS = 4500;
static constexpr uint32_t SCAN_DWELL_MS = 150;
static constexpr uint32_t BLE_SCAN_DWELL_MS = 100;
static constexpr uint32_t SAMPLE_MS = 100;
static constexpr uint32_t BLE_TX_TIMEOUT_MS = 5000;
static constexpr uint32_t BLE_TX_RETRY_MS = 100;

EspBle ble;
Preferences preferences;
EspBleGattCharacteristic nusRxCharacteristic;
EspBleGattCharacteristic nusTxCharacteristic;

enum RadioMode : uint8_t { RADIO_SURVEY, RADIO_MONITOR, RADIO_PAUSED };
RadioMode radioMode = RADIO_SURVEY;
bool scanRunning = false;
uint32_t scanStartedAt = 0;
uint32_t lastScanFinished = 0;
uint32_t lastScanDuration = 0;
uint32_t scanSequence = 0;
int lastApCount = 0;

struct ApRecord {
  String bssid;
  String ssid;
  uint8_t channel = 0;
  int rssi = -127;
  uint8_t width = 20;
};
ApRecord scanAps[MAX_APS];
size_t storedApCount = 0;
size_t emitApIndex = 0;
bool emittingScan = false;

struct Subscriber {
  EspBleConnectionId id = 0;
  uint16_t mtu = 23;
};
Subscriber subscribers[4];
struct BlePeer {
  EspBleConnectionId id = 0;
  uint16_t mtu = 23;
};
BlePeer blePeers[4];
uint8_t bleOut[BLE_RING_SIZE];
size_t bleHead = 0;
size_t bleTail = 0;
size_t bleCount = 0;
uint8_t serialOut[SERIAL_RING_SIZE];
size_t serialHead = 0;
size_t serialTail = 0;
size_t serialCount = 0;
bool bleTxBusy = false;
uint32_t bleTxStartedAt = 0;
uint32_t bleRetryAt = 0;
uint32_t bleDroppedBytes = 0;
String serialCommand;
String bleCommand;

bool mouseEnabled = true;
uint16_t mouseIntervalSeconds = 30;
uint32_t lastMousePulse = 0;
uint32_t mouseReturnAt = 0;
uint32_t mousePulseCount = 0;
bool mouseReturnPending = false;

uint8_t targetMac[6] = {0};
String targetBssid;
uint8_t monitorChannel = 0;
portMUX_TYPE targetMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t targetFrames = 0;
uint32_t targetBeacons = 0;
uint32_t targetData = 0;
uint32_t targetRetries = 0;
uint32_t targetMissedBeacons = 0;
int targetLastRssi = -127;
uint32_t targetLastPacketMs = 0;
bool targetHaveSequence = false;
uint16_t targetPreviousSequence = 0;
uint32_t windowFrames = 0;
uint32_t windowBeacons = 0;
uint32_t windowData = 0;
uint32_t windowRetries = 0;
int32_t windowRssiSum = 0;
int windowMinRssi = 127;
int windowMaxRssi = -127;

struct TargetSample {
  uint32_t sequence = 0;
  int rssi = -127;
  float average = -127;
  int minimum = -127;
  int maximum = -127;
  uint32_t frames = 0;
  uint32_t beacons = 0;
  uint32_t data = 0;
  uint32_t retries = 0;
  uint32_t missed = 0;
  uint32_t lastPacketMs = 0;
};
TargetSample latestSample;
uint32_t lastSample = 0;
uint32_t lastStatus = 0;

String jsonEscape(const String &input) {
  String out;
  out.reserve(input.length() + 8);
  for (size_t i = 0; i < input.length(); ++i) {
    const uint8_t c = static_cast<uint8_t>(input[i]);
    if (c == '\"' || c == '\\') {
      out += '\\';
      out += static_cast<char>(c);
    } else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (c >= 0x20) out += static_cast<char>(c);
  }
  return out;
}

String macString(const uint8_t *mac) {
  char text[18];
  snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(text);
}

bool parseMac(const String &text, uint8_t *mac) {
  unsigned int v[6];
  if (sscanf(text.c_str(), "%x:%x:%x:%x:%x:%x",
             &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (uint8_t i = 0; i < 6; ++i) {
    if (v[i] > 255) return false;
    mac[i] = static_cast<uint8_t>(v[i]);
  }
  return true;
}

int findSubscriber(EspBleConnectionId id) {
  for (uint8_t i = 0; i < 4; ++i) if (subscribers[i].id == id) return i;
  return -1;
}

void removeSubscriber(EspBleConnectionId id) {
  const int slot = findSubscriber(id);
  if (slot < 0) return;
  subscribers[slot].id = 0;
  subscribers[slot].mtu = 23;
  bool any = false;
  for (const auto &subscriber : subscribers) if (subscriber.id != 0) any = true;
  if (!any) {
    bleHead = bleTail = bleCount = 0;
    bleTxBusy = false;
  }
}

void addSubscriber(EspBleConnectionId id) {
  if (findSubscriber(id) >= 0) return;
  for (auto &subscriber : subscribers) {
    if (subscriber.id == 0) {
      subscriber.id = id;
      subscriber.mtu = 23;
      EspBleConnection connection;
      if (ble.connection(id, connection)) subscriber.mtu = connection.mtu;
      return;
    }
  }
}

int findBlePeer(EspBleConnectionId id) {
  for (uint8_t i = 0; i < 4; ++i) if (blePeers[i].id == id) return i;
  return -1;
}

void trackBlePeer(EspBleConnectionId id, uint16_t mtu) {
  int slot = findBlePeer(id);
  if (slot < 0) {
    for (uint8_t i = 0; i < 4; ++i) if (blePeers[i].id == 0) { slot = i; break; }
  }
  if (slot < 0) return;
  blePeers[slot].id = id;
  blePeers[slot].mtu = mtu;
}

void untrackBlePeer(EspBleConnectionId id) {
  const int slot = findBlePeer(id);
  if (slot < 0) return;
  blePeers[slot].id = 0;
  blePeers[slot].mtu = 23;
}

bool blePeerConnected() {
  for (const auto &peer : blePeers) if (peer.id != 0) return true;
  for (const auto &subscriber : subscribers) if (subscriber.id != 0) return true;
  return false;
}

// Broadcast notifications are bounded by the smallest payload of every
// connected peripheral link, not only the NUS subscribers: a paired HID host
// on the same device would otherwise make the library reject the fragment.
size_t blePayloadLimit() {
  size_t limit = 244;
  bool any = false;
  for (const auto &peer : blePeers) {
    if (peer.id == 0) continue;
    const size_t payload = peer.mtu > 3 ? peer.mtu - 3 : 20;
    limit = any ? min(limit, payload) : payload;
    any = true;
  }
  if (!any) return 20;
  return constrain(limit, static_cast<size_t>(20), static_cast<size_t>(244));
}

void enqueueBle(const String &line) {
  bool any = false;
  for (const auto &subscriber : subscribers) if (subscriber.id != 0) any = true;
  if (!any) return;
  const size_t needed = line.length() + 1;
  if (needed > BLE_RING_SIZE - bleCount) {
    bleDroppedBytes += needed;
    return;
  }
  for (size_t i = 0; i < line.length(); ++i) {
    bleOut[bleHead] = static_cast<uint8_t>(line[i]);
    bleHead = (bleHead + 1) % BLE_RING_SIZE;
  }
  bleOut[bleHead] = '\n';
  bleHead = (bleHead + 1) % BLE_RING_SIZE;
  bleCount += needed;
}

void dropOldestSerialLine() {
  while (serialCount > 0) {
    const uint8_t c = serialOut[serialTail];
    serialTail = (serialTail + 1) % SERIAL_RING_SIZE;
    --serialCount;
    if (c == '\n') break;
  }
}

// Serial is a best-effort mirror, drained only as fast as the host accepts
// bytes. Writing directly to Serial can block the whole loop when a USB host
// has enumerated the port but is not reading it (USB Serial/JTAG has a 256
// byte TX buffer), which stalls BLE telemetry and scans with it.
void enqueueSerial(const String &line) {
  const size_t needed = line.length() + 1;
  if (needed > SERIAL_RING_SIZE) return;
  while (SERIAL_RING_SIZE - serialCount < needed) dropOldestSerialLine();
  for (size_t i = 0; i < line.length(); ++i) {
    serialOut[serialHead] = static_cast<uint8_t>(line[i]);
    serialHead = (serialHead + 1) % SERIAL_RING_SIZE;
  }
  serialOut[serialHead] = '\n';
  serialHead = (serialHead + 1) % SERIAL_RING_SIZE;
  serialCount += needed;
}

void pumpSerial() {
  while (serialCount > 0) {
    const int available = Serial.availableForWrite();
    if (available <= 0) return;
    size_t chunk = min(static_cast<size_t>(available), serialCount);
    const size_t contiguous = SERIAL_RING_SIZE - serialTail;
    if (chunk > contiguous) chunk = contiguous;
    const size_t written = Serial.write(&serialOut[serialTail], chunk);
    if (written == 0) return;
    serialTail = (serialTail + written) % SERIAL_RING_SIZE;
    serialCount -= written;
  }
}

void emitLine(const String &line, bool serial = true, bool bluetooth = true) {
  if (serial) enqueueSerial(line);
  if (bluetooth) enqueueBle(line);
}

void event(const String &message) {
  emitLine("{\"t\":\"ev\",\"m\":\"" + jsonEscape(message) + "\"}");
}

String helloJson() {
  return String("{\"t\":\"hi\",\"fw\":\"") + FW_VERSION +
         "\",\"proto\":1,\"device\":\"RF Scout\",\"serial\":115200,\"mouse\":true}";
}

String statusJson() {
  const char *mode = radioMode == RADIO_SURVEY ? "survey" :
                     radioMode == RADIO_MONITOR ? "monitor" : "paused";
  String out = "{\"t\":\"st\",\"m\":\"" + String(mode) + "\",\"c\":" + String(monitorChannel) +
               ",\"b\":\"" + targetBssid + "\",\"mo\":" + String(mouseEnabled ? 1 : 0) +
               ",\"mr\":" + String(ble.hidMouse().ready() ? 1 : 0) +
               ",\"mi\":" + String(mouseIntervalSeconds) +
               ",\"mp\":" + String(mousePulseCount) +
               ",\"aps\":" + String(lastApCount) +
               ",\"sw\":" + String(lastScanDuration) +
               ",\"up\":" + String(millis() / 1000) +
               ",\"bd\":" + String(bleDroppedBytes) +
               ",\"heap\":" + String(ESP.getFreeHeap()) + "}";
  return out;
}

void pumpBle() {
  const uint32_t now = millis();
  if (bleTxBusy) {
    // The library normally clears the busy flag through onSent. If that event
    // never arrives, stop waiting so the stream cannot stall permanently.
    if (now - bleTxStartedAt < BLE_TX_TIMEOUT_MS) return;
    bleTxBusy = false;
    bleDroppedBytes += 1;
  }
  if (bleCount == 0) return;
  if (static_cast<int32_t>(now - bleRetryAt) < 0) return;
  bool any = false;
  for (const auto &subscriber : subscribers) if (subscriber.id != 0) any = true;
  if (!any) {
    bleHead = bleTail = bleCount = 0;
    bleTxBusy = false;
    return;
  }
  uint8_t chunk[244];
  const size_t amount = min(blePayloadLimit(), bleCount);
  for (size_t i = 0; i < amount; ++i) {
    chunk[i] = bleOut[(bleTail + i) % BLE_RING_SIZE];
  }
  if (ble.gattServer().notify(nusTxCharacteristic, chunk, amount)) {
    bleTail = (bleTail + amount) % BLE_RING_SIZE;
    bleCount -= amount;
    bleTxBusy = true;
    bleTxStartedAt = now;
    bleRetryAt = 0;
  } else {
    // Keep the bytes where they are and retry: consuming them here would tear
    // a JSON line and lose telemetry whenever a send is transiently refused.
    bleRetryAt = now + BLE_TX_RETRY_MS;
  }
}

void resetTargetStats() {
  portENTER_CRITICAL(&targetMux);
  targetFrames = targetBeacons = targetData = targetRetries = 0;
  targetMissedBeacons = 0;
  targetLastRssi = -127;
  targetLastPacketMs = 0;
  targetHaveSequence = false;
  targetPreviousSequence = 0;
  windowFrames = windowBeacons = windowData = windowRetries = 0;
  windowRssiSum = 0;
  windowMinRssi = 127;
  windowMaxRssi = -127;
  latestSample = TargetSample();
  portEXIT_CRITICAL(&targetMux);
}

bool IRAM_ATTR frameBssid(const uint8_t *frame, size_t length, const uint8_t *&bssid,
                bool &isBeacon, bool &isData, bool &retry, uint16_t &sequence) {
  if (length < 24) return false;
  const uint16_t fc = frame[0] | (static_cast<uint16_t>(frame[1]) << 8);
  const uint8_t type = (fc >> 2) & 0x03;
  const uint8_t subtype = (fc >> 4) & 0x0f;
  isBeacon = type == 0 && subtype == 8;
  isData = type == 2;
  retry = (fc & 0x0800) != 0;
  sequence = (static_cast<uint16_t>(frame[23]) << 4) | (frame[22] >> 4);
  bssid = nullptr;
  if (type == 0) {
    bssid = frame + 16;
  } else if (type == 2) {
    const bool toDs = (fc & 0x0100) != 0;
    const bool fromDs = (fc & 0x0200) != 0;
    if (!toDs && !fromDs) bssid = frame + 16;
    else if (toDs && !fromDs) bssid = frame + 4;
    else if (!toDs && fromDs) bssid = frame + 10;
  }
  return bssid != nullptr;
}

void IRAM_ATTR onWifiPacket(void *buffer, wifi_promiscuous_pkt_type_t) {
  if (radioMode != RADIO_MONITOR || buffer == nullptr) return;
  const auto *packet = static_cast<wifi_promiscuous_pkt_t *>(buffer);
  const uint8_t *bssid = nullptr;
  bool beacon = false, data = false, retry = false;
  uint16_t sequence = 0;
  if (!frameBssid(packet->payload, packet->rx_ctrl.sig_len, bssid, beacon, data, retry, sequence)) return;
  if (memcmp(bssid, targetMac, 6) != 0) return;

  const int rssi = packet->rx_ctrl.rssi;
  portENTER_CRITICAL_ISR(&targetMux);
  ++targetFrames;
  ++windowFrames;
  if (beacon) {
    ++targetBeacons;
    ++windowBeacons;
    if (targetHaveSequence) {
      const uint16_t missing = (sequence - targetPreviousSequence - 1) & 0x0fff;
      if (missing > 0 && missing < 128) targetMissedBeacons += missing;
    }
    targetPreviousSequence = sequence;
    targetHaveSequence = true;
  }
  if (data) {
    ++targetData;
    ++windowData;
    if (retry) {
      ++targetRetries;
      ++windowRetries;
    }
  }
  targetLastRssi = rssi;
  targetLastPacketMs = millis();
  windowRssiSum += rssi;
  if (rssi < windowMinRssi) windowMinRssi = rssi;
  if (rssi > windowMaxRssi) windowMaxRssi = rssi;
  portEXIT_CRITICAL_ISR(&targetMux);
}

void stopScan() {
  if (scanRunning) esp_wifi_scan_stop();
  scanRunning = false;
  emittingScan = false;
  storedApCount = emitApIndex = 0;
  WiFi.scanDelete();
}

bool startScan() {
  if (radioMode != RADIO_SURVEY || scanRunning || emittingScan) return false;
  esp_wifi_set_promiscuous(false);
  WiFi.scanDelete();
  const bool bleBusy = blePeerConnected();
  WiFi.setScanActiveMinTime(bleBusy ? 40 : 60);
  const int16_t result = WiFi.scanNetworks(true, true, false, bleBusy ? BLE_SCAN_DWELL_MS : SCAN_DWELL_MS);
  if (result != WIFI_SCAN_RUNNING) {
    // Back off instead of retrying on every loop pass, which would flood the
    // event stream if the driver is still finishing an earlier scan.
    lastScanFinished = millis();
    event("Wi-Fi scan could not start");
    return false;
  }
  scanRunning = true;
  scanStartedAt = millis();
  return true;
}

void finishScan(int count) {
  scanRunning = false;
  lastScanDuration = millis() - scanStartedAt;
  lastScanFinished = millis();
  lastApCount = count;
  storedApCount = min(static_cast<size_t>(max(count, 0)), MAX_APS);
  for (size_t i = 0; i < storedApCount; ++i) {
    const auto *info = static_cast<wifi_ap_record_t *>(WiFi.getScanInfoByIndex(i));
    if (info == nullptr) continue;
    scanAps[i].bssid = macString(info->bssid);
    scanAps[i].ssid = reinterpret_cast<const char *>(info->ssid);
    scanAps[i].channel = info->primary;
    scanAps[i].rssi = info->rssi;
    scanAps[i].width = info->second == WIFI_SECOND_CHAN_NONE ? 20 : 40;
  }
  WiFi.scanDelete();
  emitApIndex = 0;
  emittingScan = true;
}

void emitScanResults() {
  if (!emittingScan) return;
  // A small batch avoids monopolising the Arduino loop or the serial TX buffer.
  for (uint8_t batch = 0; batch < 2 && emitApIndex < storedApCount; ++batch, ++emitApIndex) {
    const auto &ap = scanAps[emitApIndex];
    String line = "{\"t\":\"ap\",\"b\":\"" + ap.bssid + "\",\"s\":\"" + jsonEscape(ap.ssid) +
                  "\",\"c\":" + String(ap.channel) + ",\"r\":" + String(ap.rssi) +
                  ",\"w\":" + String(ap.width) + ",\"q\":" + String(scanSequence) + "}";
    emitLine(line);
  }
  if (emitApIndex >= storedApCount) {
    emittingScan = false;
    ++scanSequence;
    emitLine("{\"t\":\"sw\",\"q\":" + String(scanSequence) + ",\"n\":" + String(lastApCount) +
             ",\"ms\":" + String(lastScanDuration) + "}");
  }
}

void enterSurvey() {
  stopScan();
  esp_wifi_set_promiscuous(false);
  radioMode = RADIO_SURVEY;
  monitorChannel = 0;
  targetBssid = "";
  memset(targetMac, 0, sizeof(targetMac));
  resetTargetStats();
  event("Survey mode");
  startScan();
}

void enterMonitor(const uint8_t *mac, uint8_t channel) {
  stopScan();
  esp_wifi_set_promiscuous(false);
  memcpy(targetMac, mac, 6);
  targetBssid = macString(mac);
  monitorChannel = channel;
  radioMode = RADIO_MONITOR;
  resetTargetStats();
  if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    event("Could not select Wi-Fi channel");
    enterSurvey();
    return;
  }
  wifi_promiscuous_filter_t filter = {};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(&onWifiPacket);
  if (esp_wifi_set_promiscuous(true) != ESP_OK) {
    event("Could not start monitor receiver");
    enterSurvey();
    return;
  }
  event("Monitoring " + targetBssid + " on channel " + String(channel));
}

void pauseRadio() {
  stopScan();
  esp_wifi_set_promiscuous(false);
  radioMode = RADIO_PAUSED;
  monitorChannel = 0;
  targetBssid = "";
  event("Radio paused");
}

bool saveMouseSettings() {
  const bool saved = preferences.putBool("mouse", mouseEnabled) > 0 &&
                     preferences.putUShort("mouseMs", mouseIntervalSeconds) > 0;
  if (!saved) event("Could not save keep-alive setting to flash");
  return saved;
}

void updateMouse() {
  if (!mouseEnabled || !ble.hidMouse().ready()) {
    mouseReturnPending = false;
    return;
  }
  const uint32_t now = millis();
  if (mouseReturnPending) {
    if (static_cast<int32_t>(now - mouseReturnAt) < 0) return;
    mouseReturnPending = false;
    if (ble.hidMouse().move(-2, 0)) {
      ++mousePulseCount;
      lastMousePulse = now;
    }
    return;
  }
  if (now - lastMousePulse < static_cast<uint32_t>(mouseIntervalSeconds) * 1000UL) return;
  if (ble.hidMouse().move(2, 0)) {
    mouseReturnPending = true;
    mouseReturnAt = now + 100;
  } else {
    lastMousePulse = now;
  }
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  String upper = line;
  upper.toUpperCase();
  if (upper == "SURVEY") {
    enterSurvey();
  } else if (upper == "PAUSE") {
    pauseRadio();
  } else if (upper == "STATUS") {
    emitLine(statusJson());
  } else if (upper == "PING") {
    event("PONG");
  } else if (upper == "MOUSE ON") {
    mouseEnabled = true;
    lastMousePulse = millis();
    saveMouseSettings();
    event("Keep-alive enabled; pair RF Scout as a Bluetooth mouse on the PC");
  } else if (upper == "MOUSE OFF") {
    mouseEnabled = false;
    mouseReturnPending = false;
    saveMouseSettings();
    event("Keep-alive disabled");
  } else if (upper.startsWith("MOUSE INTERVAL ")) {
    const int seconds = line.substring(15).toInt();
    if (seconds < 5 || seconds > 300) {
      event("Mouse interval must be 5..300 seconds");
    } else {
      mouseIntervalSeconds = seconds;
      saveMouseSettings();
      event("Keep-alive interval set to " + String(seconds) + " s");
    }
  } else if (upper.startsWith("MONITOR ")) {
    const int firstSpace = line.indexOf(' ');
    const int secondSpace = line.indexOf(' ', firstSpace + 1);
    if (secondSpace < 0) {
      event("Usage: MONITOR AA:BB:CC:DD:EE:FF CHANNEL");
      return;
    }
    uint8_t mac[6];
    const String bssid = line.substring(firstSpace + 1, secondSpace);
    const int channel = line.substring(secondSpace + 1).toInt();
    if (!parseMac(bssid, mac) || channel < 1 || channel > 14) {
      event("Invalid BSSID or channel");
      return;
    }
    enterMonitor(mac, static_cast<uint8_t>(channel));
  } else if (upper == "HELP") {
    event("SURVEY | PAUSE | MONITOR bssid channel | MOUSE ON/OFF | MOUSE INTERVAL seconds | STATUS | PING");
  } else {
    event("Unknown command; send HELP");
  }
}

void receiveCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      handleCommand(serialCommand);
      serialCommand = "";
      continue;
    }
    if (serialCommand.length() >= MAX_COMMAND) {
      serialCommand = "";
      event("Serial command too long");
    } else if (c >= 0x20) serialCommand += c;
  }
}

String sampleJson(const TargetSample &sample) {
  char average[12], minimum[12], maximum[12];
  dtostrf(sample.average, 0, 1, average);
  snprintf(minimum, sizeof(minimum), "%d", sample.minimum);
  snprintf(maximum, sizeof(maximum), "%d", sample.maximum);
  String out = "{\"t\":\"s\",\"b\":\"" + targetBssid + "\",\"c\":" + String(monitorChannel) +
               ",\"r\":" + String(sample.rssi) + ",\"v\":" + String(average) +
               ",\"l\":" + String(sample.minimum) + ",\"h\":" + String(sample.maximum) +
               ",\"n\":" + String(sample.frames) + ",\"bc\":" + String(sample.beacons) +
               ",\"dt\":" + String(sample.data) + ",\"rt\":" + String(sample.retries) +
               ",\"ms\":" + String(sample.missed) + ",\"q\":" + String(sample.sequence) +
               ",\"age\":" + String(sample.lastPacketMs == 0 ? 0 : millis() - sample.lastPacketMs) + "}";
  return out;
}

void captureSampleWindow() {
  TargetSample next;
  portENTER_CRITICAL(&targetMux);
  next.sequence = latestSample.sequence + 1;
  next.rssi = windowFrames ? targetLastRssi : -127;
  next.average = windowFrames ? static_cast<float>(windowRssiSum) / windowFrames : -127;
  next.minimum = windowFrames ? windowMinRssi : -127;
  next.maximum = windowFrames ? windowMaxRssi : -127;
  next.frames = windowFrames;
  next.beacons = windowBeacons;
  next.data = windowData;
  next.retries = windowRetries;
  next.missed = targetMissedBeacons;
  next.lastPacketMs = targetLastPacketMs;
  windowFrames = windowBeacons = windowData = windowRetries = 0;
  windowRssiSum = 0;
  windowMinRssi = 127;
  windowMaxRssi = -127;
  latestSample = next;
  portEXIT_CRITICAL(&targetMux);
}

void updateTargetTelemetry() {
  if (radioMode != RADIO_MONITOR) return;
  const uint32_t now = millis();
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;
  captureSampleWindow();
  const String line = sampleJson(latestSample);
  enqueueSerial(line);
  enqueueBle(line);
}

void setupBle() {
  EspBleHidMouseConfig mouseConfig;
  mouseConfig.manufacturer = "RF Scout";
  mouseConfig.vendorId = 0x1209;
  mouseConfig.productId = 0x0001;
  mouseConfig.productVersion = 0x0100;
  if (!ble.hidMouse().configure(mouseConfig)) {
    Serial.println("{\"t\":\"err\",\"m\":\"HID mouse registration failed\"}");
  }

  EspBleGattCharacteristicConfig rxConfig;
  rxConfig.writable = true;
  rxConfig.writableWithoutResponse = true;
  EspBleGattCharacteristicConfig txConfig;
  txConfig.notifiable = true;
  auto &server = ble.gattServer();
  const auto service = server.addService(NUS_SERVICE);
  nusRxCharacteristic = server.addCharacteristic(service, NUS_RX, rxConfig);
  nusTxCharacteristic = server.addCharacteristic(service, NUS_TX, txConfig);
  if (!service.valid() || !nusRxCharacteristic.valid() || !nusTxCharacteristic.valid()) {
    Serial.println("{\"t\":\"err\",\"m\":\"GATT registration failed\"}");
    return;
  }

  server.onWritten([](const EspBleGattWrite &write) {
    if (write.characteristic != nusRxCharacteristic) return;
    for (size_t i = 0; i < write.value.length(); ++i) {
      const char c = write.value[i];
      if (c == '\r') continue;
      if (c == '\n') {
        handleCommand(bleCommand);
        bleCommand = "";
      } else if (bleCommand.length() >= MAX_COMMAND) {
        bleCommand = "";
        event("BLE command too long");
      } else if (c >= 0x20) bleCommand += c;
    }
  });
  server.onSubscriptionChanged([](const EspBleGattSubscription &subscription) {
    if (subscription.characteristic != nusTxCharacteristic) return;
    if (subscription.notifications) {
      addSubscriber(subscription.connectionId);
      enqueueBle(helloJson());
      enqueueBle(statusJson());
    } else removeSubscriber(subscription.connectionId);
  });
  server.onSent([](const EspBleGattSendResult &result) {
    if (result.characteristic != nusTxCharacteristic) return;
    bleTxBusy = false;
    if (!result.success) ++bleDroppedBytes;
  });

  ble.onConnected([](const EspBleConnection &connection) {
    trackBlePeer(connection.id, connection.mtu);
    // Let the fresh link pair and discover without sharing the radio with a
    // scan that is already in progress; the loop restarts it shortly after.
    if (scanRunning) {
      scanRunning = false;
      WiFi.scanDelete();
      lastScanFinished = millis();
    }
    event("BLE peer connected: " + connection.peerAddress);
    // A connection ends connectable advertising; restart it so a second host
    // (for example the PC mouse) can connect while telemetry stays up.
    ble.advertising().start();
  });
  ble.onDisconnected([](const EspBleConnection &connection) {
    untrackBlePeer(connection.id);
    removeSubscriber(connection.id);
    ble.advertising().start();
  });
  ble.onMtuChanged([](const EspBleMtuChanged &change) {
    const int peer = findBlePeer(change.connection.id);
    if (peer >= 0) blePeers[peer].mtu = change.connection.mtu;
    const int slot = findSubscriber(change.connection.id);
    if (slot >= 0) subscribers[slot].mtu = change.connection.mtu;
  });

  EspBleConfig config;
  config.deviceName = DEVICE_NAME;
  config.preferredMtu = 247;
  config.security.enabled = true;
  config.security.bonding = true;
  // Host-initiated pairing only: peripheral-initiated SMP Security Request
  // (opcode 0x0b) makes Linux drop the Chrome NUS connection.
  config.security.pairOnConnect = false;
  if (!ble.begin(config)) {
    Serial.println("{\"t\":\"err\",\"m\":\"BLE initialization failed\"}");
    return;
  }
  // HID configuration already placed 0x1812 in advertising. Put the 128-bit
  // telemetry UUID there too; the name uses the scan response to save bytes.
  ble.advertising().addServiceUuid(NUS_SERVICE);
  ble.advertising().setAppearance(0x03C2);  // HID Mouse, for Linux/Windows hosts
  ble.advertising().setName(DEVICE_NAME);
  if (!ble.advertising().start()) {
    Serial.println("{\"t\":\"err\",\"m\":\"BLE advertising failed: " + ble.lastErrorDetail() + "\"}");
  }
}

void setup() {
  // Courtesy phase: a terminal accidentally left at 9600 gets a readable hint.
  // Press Enter or Y at 9600 to skip the wait and lock to the working rate.
  Serial.begin(9600);
  delay(80);
  Serial.println();
  Serial.println("SWITCH TO 115200");
  Serial.flush();
  const uint32_t hintStarted = millis();
  while (millis() - hintStarted < 2500) {
    if (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      if (c == 'Y' || c == 'y' || c == '\n' || c == '\r') break;
    }
    delay(10);
  }
  Serial.end();
  delay(50);
  Serial.begin(115200);
  delay(80);
  Serial.println("SWITCH TO 115200 — RF Scout is online");
  Serial.println(helloJson());

  if (preferences.begin("rfscout", false)) {
    mouseEnabled = preferences.getBool("mouse", true);
    mouseIntervalSeconds = preferences.getUShort("mouseMs", 30);
    if (mouseIntervalSeconds < 5 || mouseIntervalSeconds > 300) mouseIntervalSeconds = 30;
  } else {
    mouseEnabled = true;
    mouseIntervalSeconds = 30;
    Serial.println("{\"t\":\"err\",\"m\":\"Preferences unavailable; keep-alive changes will not persist\"}");
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  // Keep modem sleep enabled: on the C3 Wi-Fi and BLE share one radio, and
  // disabling sleep starves BLE connections and pairing.
  WiFi.setSleep(true);
  esp_wifi_set_promiscuous(false);
  setupBle();
  event("RF Scout ready; keep-alive " + String(mouseEnabled ? "on" : "off"));
  startScan();
}

void loop() {
  ble.update();
  receiveCommands();
  updateMouse();

  if (radioMode == RADIO_SURVEY) {
    if (scanRunning) {
      const int result = WiFi.scanComplete();
      if (result >= 0) finishScan(result);
      else if (result == WIFI_SCAN_FAILED) {
        scanRunning = false;
        WiFi.scanDelete();
        lastScanFinished = millis();
        event("Wi-Fi scan failed; retrying");
      }
    } else {
      emitScanResults();
      const uint32_t scanGap = blePeerConnected() ? BLE_SCAN_PERIOD_MS : SCAN_PERIOD_MS;
      if (!emittingScan && millis() - lastScanFinished >= scanGap) startScan();
    }
  }

  updateTargetTelemetry();
  if (millis() - lastStatus >= 1000) {
    lastStatus = millis();
    emitLine(statusJson());
  }
  pumpSerial();
  pumpBle();
  delay(1);
}
