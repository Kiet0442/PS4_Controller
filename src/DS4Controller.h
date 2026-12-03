#pragma once

// Thư viện đọc tay cầm DualShock 4 (PS4) bằng Bluetooth Classic HID Host (ESP-IDF thuần,
// không cần Arduino, không dùng Bluepad32).
//
// Yêu cầu: ESP32 gốc + sdkconfig đã bật Bluetooth Classic và HID Host
// (xem phần ghi chú cuối file DS4Controller.cpp).

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_hidh_api.h"

class DS4Controller {
public:
    // Khởi tạo Bluetooth (gọi 1 lần trong app_main())
    bool begin();

    // Gọi liên tục trong vòng lặp chính. Trả về true nếu có dữ liệu mới.
    // Hàm này cũng tự động quét / kết nối lại tay cầm khi bị mất kết nối.
    bool update();

    // Bật/tắt in trạng thái khi nút thay đổi (mặc định: bật)
    void setDebug(bool enable) { _debug = enable; }

    // Xóa toàn bộ thiết bị đã ghép đôi (dùng khi muốn ghép lại từ đầu)
    void forgetBondedDevices();

    bool isConnected() const { return _connected; }

    // ---- Nút bấm (đọc từ dữ liệu mới nhất sau update()) ----
    bool cross()    const { return _s.b0 & 0x20; }
    bool circle()   const { return _s.b0 & 0x40; }
    bool square()   const { return _s.b0 & 0x10; }
    bool triangle() const { return _s.b0 & 0x80; }
    bool l1()       const { return _s.b1 & 0x01; }
    bool r1()       const { return _s.b1 & 0x02; }
    bool l2()       const { return _s.b1 & 0x04; }
    bool r2()       const { return _s.b1 & 0x08; }
    bool share()    const { return _s.b1 & 0x10; }
    bool options()  const { return _s.b1 & 0x20; }
    bool l3()       const { return _s.b1 & 0x40; }
    bool r3()       const { return _s.b1 & 0x80; }
    bool ps()       const { return _s.b2 & 0x01; }
    bool touchpad() const { return _s.b2 & 0x02; }

    // ---- D-pad ----
    bool dpadUp()    const { uint8_t h = _s.b0 & 0x0F; return h == 7 || h == 0 || h == 1; }
    bool dpadRight() const { uint8_t h = _s.b0 & 0x0F; return h >= 1 && h <= 3; }
    bool dpadDown()  const { uint8_t h = _s.b0 & 0x0F; return h >= 3 && h <= 5; }
    bool dpadLeft()  const { uint8_t h = _s.b0 & 0x0F; return h >= 5 && h <= 7; }

    // ---- Cần analog: -128..127 (0 = giữa). Y dương = kéo xuống ----
    int axisX()  const { return (int)_s.lx - 128; }
    int axisY()  const { return (int)_s.ly - 128; }
    int axisRX() const { return (int)_s.rx - 128; }
    int axisRY() const { return (int)_s.ry - 128; }

    // ---- Trigger analog: 0..255 ----
    int l2Analog() const { return _s.l2; }
    int r2Analog() const { return _s.r2; }

private:
    struct State {
        uint8_t lx = 128, ly = 128, rx = 128, ry = 128;
        uint8_t l2 = 0, r2 = 0;
        uint8_t b0 = 0x08, b1 = 0, b2 = 0;   // b0 = 0x08: D-pad nhả
    };

    State _raw;                 // ghi từ task Bluetooth
    State _s;                   // bản sao dùng trong loop()
    State _prev;                // để in thay đổi
    volatile bool _newData = false;
    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

    volatile bool _connected = false;
    volatile bool _busy = false;            // đang thử kết nối / quét
    volatile bool _pendingConnect = false;  // đã tìm thấy tay cầm, chờ dừng quét
    volatile bool _evtConnected = false;
    volatile bool _evtDisconnected = false;
    volatile uint8_t _closeReason = 0;
    volatile uint8_t _closeStatus = 0;
    esp_bd_addr_t _peer = {0};
    uint32_t _lastAttempt = 0;
    uint32_t _attempt = 0;
    bool _debug = true;
    bool _started = false;

    void startAttempt();
    void sendOutputReport(uint8_t r, uint8_t g, uint8_t b);
    void parseReport(const uint8_t* d, uint16_t len);
    void printChanges();

    void onGap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* p);
    void onHid(esp_hidh_cb_event_t event, esp_hidh_cb_param_t* p);

    static void gapCb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* p);
    static void hidCb(esp_hidh_cb_event_t event, esp_hidh_cb_param_t* p);
    static DS4Controller* _inst;
};

// Đối tượng dùng sẵn: DS4.begin(); DS4.update();
extern DS4Controller DS4;
