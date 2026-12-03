#include "DS4Controller.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"

DS4Controller DS4;
DS4Controller* DS4Controller::_inst = nullptr;

// ------------------------------------------------------------------
// Callback tĩnh -> chuyển vào đối tượng
// ------------------------------------------------------------------
void DS4Controller::gapCb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* p) {
    if (_inst) _inst->onGap(event, p);
}

void DS4Controller::hidCb(esp_hidh_cb_event_t event, esp_hidh_cb_param_t* p) {
    if (_inst) _inst->onHid(event, p);
}

// ------------------------------------------------------------------
// Khởi tạo Bluetooth Classic + HID Host
// ------------------------------------------------------------------
bool DS4Controller::begin() {
    _inst = this;

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        r = nvs_flash_init();
    }
    if (r != ESP_OK) { printf("NVS init loi: %d\n", r); return false; }

    // Giải phóng bộ nhớ BLE (chỉ dùng Classic). Lỗi ở đây có thể bỏ qua.
    esp_bt_controller_mem_release(ESP_BT_MODE_BLE);

    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if ((r = esp_bt_controller_init(&cfg)) != ESP_OK) { printf("controller init loi: %d\n", r); return false; }
    if ((r = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) != ESP_OK) { printf("controller enable loi: %d\n", r); return false; }
    if ((r = esp_bluedroid_init()) != ESP_OK) { printf("bluedroid init loi: %d\n", r); return false; }
    if ((r = esp_bluedroid_enable()) != ESP_OK) { printf("bluedroid enable loi: %d\n", r); return false; }

    esp_bt_gap_register_callback(&DS4Controller::gapCb);
    if ((r = esp_bt_hid_host_register_callback(&DS4Controller::hidCb)) != ESP_OK) { printf("hid register loi: %d\n", r); return false; }
    if ((r = esp_bt_hid_host_init()) != ESP_OK) { printf("hid host init loi: %d\n", r); return false; }

    // Ghép đôi kiểu "Just Works" (không cần nhập mã)
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));
    // Phòng trường hợp thiết bị dùng PIN cũ
    esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
    esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin);

    esp_bt_gap_set_device_name("ESP32-DS4");
    // Cho phép tay cầm tự kết nối lại khi bấm nút PS
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);

    _started = true;
    _lastAttempt = (uint32_t)(esp_timer_get_time() / 1000) - 4000;   // thử kết nối ngay ở lần update() đầu
    puts("DS4: Bluetooth san sang. Giu SHARE + PS de ghep doi.");
    return true;
}

// ------------------------------------------------------------------
// Thử kết nối: ưu tiên thiết bị đã ghép đôi, xen kẽ với quét mới
// ------------------------------------------------------------------
void DS4Controller::startAttempt() {
    _busy = true;
    _pendingConnect = false;

    int bonded = esp_bt_gap_get_bond_device_num();
    if (bonded > 0 && (_attempt++ % 2 == 0)) {
        int n = bonded;
        esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(sizeof(esp_bd_addr_t) * n);
        if (list) {
            bool ok = (esp_bt_gap_get_bond_device_list(&n, list) == ESP_OK && n > 0);
            if (ok) {
                memcpy(_peer, list[0], sizeof(esp_bd_addr_t));
            }
            free(list);
            if (ok) {
                if (_debug) puts("DS4: thu ket noi lai thiet bi da ghep doi...");
                if (esp_bt_hid_host_connect(_peer) == ESP_OK) return;
            }
        }
    }
    // Quét thiết bị mới (khoảng 10 x 1.28s)
    if (_debug) puts("DS4: dang quet tay cam...");
    if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0) != ESP_OK) {
        _busy = false;
    }
}

// ------------------------------------------------------------------
// Sự kiện GAP (quét, ghép đôi)
// ------------------------------------------------------------------
void DS4Controller::onGap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* p) {
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
        if (_pendingConnect || _connected) break;
        uint32_t cod = 0;
        for (int i = 0; i < p->disc_res.num_prop; i++) {
            esp_bt_gap_dev_prop_t* prop = &p->disc_res.prop[i];
            if (prop->type == ESP_BT_GAP_DEV_PROP_COD && prop->len == sizeof(uint32_t)) {
                cod = *(uint32_t*)prop->val;
            }
        }
        // Major class = Peripheral (0x05), minor = Joystick (0x04) hoặc Gamepad (0x08)
        bool peripheral = (cod & 0x1F00) == 0x0500;
        uint8_t minor = cod & 0x3C;
        if (peripheral && (minor == 0x04 || minor == 0x08)) {
            memcpy(_peer, p->disc_res.bda, sizeof(esp_bd_addr_t));
            _pendingConnect = true;
            esp_bt_gap_cancel_discovery();   // kết nối sau khi quét dừng
        }
        break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            if (_pendingConnect) {
                _pendingConnect = false;
                if (esp_bt_hid_host_connect(_peer) != ESP_OK) _busy = false;
            } else {
                _busy = false;
            }
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        esp_bt_gap_pin_reply(p->pin_req.bda, true, 4, pin);
        break;
    }
    default:
        break;
    }
}

// ------------------------------------------------------------------
// Sự kiện HID (kết nối, dữ liệu)
// ------------------------------------------------------------------
void DS4Controller::onHid(esp_hidh_cb_event_t event, esp_hidh_cb_param_t* p) {
    switch (event) {
    case ESP_HIDH_OPEN_EVT:
        if (p->open.status == ESP_HIDH_OK && p->open.conn_status == ESP_HIDH_CONN_STATE_CONNECTED) {
            memcpy(_peer, p->open.bd_addr, sizeof(esp_bd_addr_t));
            _connected = true;
            _busy = false;
            _evtConnected = true;
        } else if (!_connected) {
            _busy = false;
        }
        break;
    case ESP_HIDH_CLOSE_EVT:
        if (_connected) {
            _closeReason = p->close.reason;
            _closeStatus = (uint8_t)p->close.status;
            _evtDisconnected = true;
        }
        _connected = false;
        _busy = false;
        portENTER_CRITICAL(&_mux);
        _raw = State();
        _newData = true;      // để loop() thấy trạng thái "nhả hết nút"
        portEXIT_CRITICAL(&_mux);
        break;
    case ESP_HIDH_DATA_IND_EVT:
        parseReport(p->data_ind.data, p->data_ind.len);
        break;
    default:
        break;
    }
}

// ------------------------------------------------------------------
// Giải mã báo cáo của DS4
//  - Báo cáo 0x01 (cơ bản): byte 1..9 = LX LY RX RY B0 B1 B2 L2 R2
//  - Báo cáo 0x11 (đầy đủ): dữ liệu bắt đầu từ byte 3
// ------------------------------------------------------------------
void DS4Controller::parseReport(const uint8_t* d, uint16_t len) {
    if (!d) return;
    const uint8_t* s = nullptr;

    if (len >= 10 && d[0] == 0x01)       s = d + 1;
    else if (len >= 12 && d[0] == 0x11)  s = d + 3;
    else return;

    State n;
    n.lx = s[0]; n.ly = s[1]; n.rx = s[2]; n.ry = s[3];
    n.b0 = s[4]; n.b1 = s[5]; n.b2 = s[6];
    n.l2 = s[7]; n.r2 = s[8];

    portENTER_CRITICAL(&_mux);
    _raw = n;
    _newData = true;
    portEXIT_CRITICAL(&_mux);
}

// ------------------------------------------------------------------
// Gửi Output Report 0x11 (bật đèn LED lightbar + giữ kết nối ổn định)
// ------------------------------------------------------------------
void DS4Controller::sendOutputReport(uint8_t r, uint8_t g, uint8_t b) {
    uint8_t out[78] = {0};
    out[0] = 0x11;
    out[1] = 0xC0 | 4;   // HID + CRC, báo cáo mỗi ~4 ms
    out[2] = 0x20;
    out[3] = 0xF3;   // bật rumble + lightbar + flash
    out[8] = r;
    out[9] = g;
    out[10] = b;

    // CRC32 chuẩn HID Bluetooth: tính trên byte header 0xA2 (DATA|OUTPUT) + 74 byte payload
    const uint8_t hdr = 0xA2;
    uint32_t crc = esp_rom_crc32_le(0, &hdr, 1);
    crc = esp_rom_crc32_le(crc, out, 74);
    out[74] = (uint8_t)(crc & 0xFF);
    out[75] = (uint8_t)((crc >> 8) & 0xFF);
    out[76] = (uint8_t)((crc >> 16) & 0xFF);
    out[77] = (uint8_t)((crc >> 24) & 0xFF);

    esp_bt_hid_host_send_data(_peer, out, sizeof(out));
}

// ------------------------------------------------------------------
// loop(): quản lý kết nối + lấy dữ liệu mới
// ------------------------------------------------------------------
bool DS4Controller::update() {
    if (!_started) return false;

    if (_evtConnected) {
        _evtConnected = false;
        puts("DS4: da ket noi");
        sendOutputReport(0, 0, 64);   // bật đèn xanh dương để giữ kết nối DS4
    }
    if (_evtDisconnected) {
        _evtDisconnected = false;
        printf("DS4: mat ket noi (status=%u, reason=0x%02X)\n", _closeStatus, _closeReason);
    }

    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (!_connected && !_busy && now - _lastAttempt >= 4000) {
        _lastAttempt = now;
        startAttempt();
    }

    bool fresh = false;
    portENTER_CRITICAL(&_mux);
    if (_newData) { _s = _raw; _newData = false; fresh = true; }
    portEXIT_CRITICAL(&_mux);

    if (fresh && _debug) printChanges();
    return fresh;
}

void DS4Controller::forgetBondedDevices() {
    int n = esp_bt_gap_get_bond_device_num();
    if (n <= 0) return;
    esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(sizeof(esp_bd_addr_t) * n);
    if (!list) return;
    if (esp_bt_gap_get_bond_device_list(&n, list) == ESP_OK) {
        for (int i = 0; i < n; i++) esp_bt_gap_remove_bond_device(list[i]);
    }
    free(list);
}

// ------------------------------------------------------------------
// In khi nút / cần thay đổi
// ------------------------------------------------------------------
static inline bool hatUp(uint8_t b0)    { uint8_t h = b0 & 0x0F; return h == 7 || h == 0 || h == 1; }
static inline bool hatRight(uint8_t b0) { uint8_t h = b0 & 0x0F; return h >= 1 && h <= 3; }
static inline bool hatDown(uint8_t b0)  { uint8_t h = b0 & 0x0F; return h >= 3 && h <= 5; }
static inline bool hatLeft(uint8_t b0)  { uint8_t h = b0 & 0x0F; return h >= 5 && h <= 7; }

static inline void printBtnChange(const char* name, bool now, bool prev) {
    if (now != prev) printf("%s = %d\n", name, (int)now);
}

void DS4Controller::printChanges() {
    struct BitMap {
        const char* name;
        uint8_t byteIdx;
        uint8_t mask;
    };
    static const BitMap kButtons[] = {
        {"CROSS (X)",    0, 0x20},
        {"CIRCLE (O)",   0, 0x40},
        {"SQUARE",       0, 0x10},
        {"TRIANGLE",     0, 0x80},
        {"L1",           1, 0x01},
        {"R1",           1, 0x02},
        {"L2 (digital)", 1, 0x04},
        {"R2 (digital)", 1, 0x08},
        {"L3",           1, 0x40},
        {"R3",           1, 0x80},
        {"SHARE",        1, 0x10},
        {"OPTIONS",      1, 0x20},
        {"PS",           2, 0x01},
        {"TOUCHPAD",     2, 0x02},
    };
    const uint8_t curB[3]  = {_s.b0, _s.b1, _s.b2};
    const uint8_t prevB[3] = {_prev.b0, _prev.b1, _prev.b2};
    for (const auto& b : kButtons) {
        printBtnChange(b.name, (curB[b.byteIdx] & b.mask) != 0, (prevB[b.byteIdx] & b.mask) != 0);
    }

    printBtnChange("DPAD UP",    hatUp(_s.b0),    hatUp(_prev.b0));
    printBtnChange("DPAD DOWN",  hatDown(_s.b0),  hatDown(_prev.b0));
    printBtnChange("DPAD LEFT",  hatLeft(_s.b0),  hatLeft(_prev.b0));
    printBtnChange("DPAD RIGHT", hatRight(_s.b0), hatRight(_prev.b0));

    _prev.b0 = _s.b0;
    _prev.b1 = _s.b1;
    _prev.b2 = _s.b2;

    if (abs((int)_s.l2 - (int)_prev.l2) > 2) { _prev.l2 = _s.l2; printf("L2 analog = %d\n", _s.l2); }
    if (abs((int)_s.r2 - (int)_prev.r2) > 2) { _prev.r2 = _s.r2; printf("R2 analog = %d\n", _s.r2); }

    if (abs((int)_s.lx - (int)_prev.lx) > 5 || abs((int)_s.ly - (int)_prev.ly) > 5) {
        _prev.lx = _s.lx; _prev.ly = _s.ly;
        printf("LEFT STICK  X=%d Y=%d\n", axisX(), axisY());
    }
    if (abs((int)_s.rx - (int)_prev.rx) > 5 || abs((int)_s.ry - (int)_prev.ry) > 5) {
        _prev.rx = _s.rx; _prev.ry = _s.ry;
        printf("RIGHT STICK X=%d Y=%d\n", axisRX(), axisRY());
    }
}

/*
 * GHI CHÚ CẤU HÌNH (sdkconfig / menuconfig của ESP-IDF):
 *   CONFIG_BT_ENABLED=y
 *   CONFIG_BT_BLUEDROID_ENABLED=y
 *   CONFIG_BT_CLASSIC_ENABLED=y
 *   CONFIG_BT_HID_ENABLED=y
 *   CONFIG_BT_HID_HOST_ENABLED=y
 *   CONFIG_BT_SSP_ENABLED=y
 *   CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY=y   (hoặc BTDM dual mode)
 * Chỉ chạy trên ESP32 gốc (có Bluetooth Classic).
 */
