// BLE link on NimBLE-Arduino 2.5.x (shared by every robot).
//   Service 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
//   RX 6E400002-... client -> robot, write / write-without-response
//   TX 6E400003-... robot -> client, notify
// One FWP1 frame per write / notification. Preferred MTU 247 (the central
// initiates the exchange; iOS typically lands on 185..247).
#include "links.h"

#if defined(ARDUINO)

#if PX_BLE

#include <Arduino.h>
#include <NimBLEDevice.h>

#include "fwp1.h"

namespace {

const char* SVC_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
const char* RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
const char* TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

struct RxMsg {
  uint16_t len;
  uint8_t data[fwp1::MAX_FRAME];
};

QueueHandle_t g_rxq = nullptr;
NimBLEServer* g_server = nullptr;
NimBLECharacteristic* g_tx = nullptr;
volatile bool g_connected = false;
volatile bool g_subscribed = false;
volatile uint16_t g_mtu = 23;

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    g_connected = true;
    g_mtu = 23;
    // 15-30 ms interval, no latency, 4 s supervision timeout (iOS-compliant).
    s->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);
  }
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
    g_connected = false;
    g_subscribed = false;
    g_mtu = 23;
    // advertiseOnDisconnect is enabled: advertising restarts automatically.
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo&) override { g_mtu = mtu; }
};

class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() == 0 || v.size() > fwp1::MAX_FRAME || !g_rxq) return;
    RxMsg m;
    m.len = (uint16_t)v.size();
    memcpy(m.data, v.data(), v.size());
    xQueueSend(g_rxq, &m, 0);  // never block the BLE host task
  }
};

class TxCb : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo&, uint16_t subValue) override {
    g_subscribed = (subValue & 0x0001) != 0;  // notifications bit
  }
};

ServerCb g_server_cb;
RxCb g_rx_cb;
TxCb g_tx_cb;

}  // namespace

namespace link_ble {

bool begin(const char* name) {
  g_rxq = xQueueCreate(8, sizeof(RxMsg));
  if (!g_rxq) return false;
  if (!NimBLEDevice::init(name)) return false;
  NimBLEDevice::setMTU(links::BLE_MTU);
  g_server = NimBLEDevice::createServer();
  if (!g_server) return false;
  g_server->setCallbacks(&g_server_cb, false);
  g_server->advertiseOnDisconnect(true);
  NimBLEService* svc = g_server->createService(SVC_UUID);
  NimBLECharacteristic* rx = svc->createCharacteristic(
      RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR, fwp1::MAX_FRAME);
  rx->setCallbacks(&g_rx_cb);
  g_tx = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY, fwp1::MAX_FRAME);
  g_tx->setCallbacks(&g_tx_cb);
  g_server->start();  // NimBLE >= 2.4 adds services when the server starts

  // 128-bit UUID (18 B) + flags (3 B) + name would exceed 31 B: put the
  // service UUID in the advertisement and the name in the scan response.
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(0x06);  // LE General Discoverable | BR/EDR not supported
  ad.addServiceUUID(NimBLEUUID(SVC_UUID));
  sr.setName(name);
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  adv->enableScanResponse(true);
  return adv->start();
}

bool connected() { return g_connected && g_subscribed; }
uint16_t mtu() { return g_mtu; }

bool send(const uint8_t* frame, size_t n) {
  if (!connected() || !g_tx) return false;
  if (n + 3 > g_mtu) return false;  // would be truncated: never send partial frames
  return g_tx->notify(frame, n);
}

size_t poll(uint8_t* buf, size_t cap) {
  if (!g_rxq) return 0;
  RxMsg m;
  if (xQueueReceive(g_rxq, &m, 0) != pdTRUE) return 0;
  if (m.len > cap) return 0;
  memcpy(buf, m.data, m.len);
  return m.len;
}

}  // namespace link_ble

#else  // no BLE on this target (ESP32-S2) or -DPX_NO_BLE

namespace link_ble {
bool begin(const char*) { return false; }
bool connected() { return false; }
uint16_t mtu() { return 23; }
bool send(const uint8_t*, size_t) { return false; }
size_t poll(uint8_t*, size_t) { return 0; }
}  // namespace link_ble

#endif

#endif  // ARDUINO
