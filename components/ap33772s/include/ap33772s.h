/*
 * AP33772S USB-C PD sink controller driver for ESP-IDF (I2C master API, IDF 5.x).
 *
 * Ported from the CentyLab / Diodes Arduino library (PicoPD). Changes:
 *  - Wire / Serial / RP2040 timer replaced by driver/i2c_master, ESP_LOG and esp_timer
 *  - all bus access is serialised with a mutex (the AVS refresh runs in a timer task)
 *  - request / PDO fields are packed with explicit shifts instead of bit-field unions
 *  - bugs fixed: UVP setter never wrote, uninitialised request data, current code
 *    overflow at 4.75 A+, uninitialised minimum voltage, getNumPDO() undefined
 *  - added: status / mask access, request result, requestVoltage(), readPower(),
 *    raw register access, error codes on every setter
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define AP33772S_I2C_ADDR     0x52
#define AP33772S_MAX_PDO      13        /* PDO 1..7 = SPR, 8..13 = EPR */

/* Register map */
#define AP33772S_REG_STATUS   0x01      /* read-to-clear */
#define AP33772S_REG_MASK     0x02
#define AP33772S_REG_OPMODE   0x03
#define AP33772S_REG_CONFIG   0x04
#define AP33772S_REG_PDCONFIG 0x05
#define AP33772S_REG_SYSTEM   0x06
#define AP33772S_REG_TR25     0x0C
#define AP33772S_REG_TR50     0x0D
#define AP33772S_REG_TR75     0x0E
#define AP33772S_REG_TR100    0x0F
#define AP33772S_REG_VOLTAGE  0x11
#define AP33772S_REG_CURRENT  0x12
#define AP33772S_REG_TEMP     0x13
#define AP33772S_REG_VREQ     0x14
#define AP33772S_REG_IREQ     0x15
#define AP33772S_REG_VSELMIN  0x16
#define AP33772S_REG_UVPTHR   0x17
#define AP33772S_REG_OVPTHR   0x18
#define AP33772S_REG_OCPTHR   0x19
#define AP33772S_REG_OTPTHR   0x1A
#define AP33772S_REG_DRTHR    0x1B
#define AP33772S_REG_SRCPDO   0x20
#define AP33772S_REG_PD_REQMSG 0x31
#define AP33772S_REG_PD_CMDMSG 0x32
#define AP33772S_REG_PD_MSGRLT 0x33

/* STATUS / MASK bits */
enum : uint8_t {
    AP33772S_STATUS_STARTED = 1 << 0,
    AP33772S_STATUS_READY   = 1 << 1,
    AP33772S_STATUS_NEWPDO  = 1 << 2,
    AP33772S_STATUS_UVP     = 1 << 3,
    AP33772S_STATUS_OVP     = 1 << 4,
    AP33772S_STATUS_OCP     = 1 << 5,
    AP33772S_STATUS_OTP     = 1 << 6,
};

enum class Ap33772sPdoType : uint8_t { NONE = 0, FIXED, PPS, AVS };

/* Decoded source PDO */
struct Ap33772sPdo {
    Ap33772sPdoType type = Ap33772sPdoType::NONE;
    bool is_epr = false;            /* PDO index >= 8 */
    uint16_t raw = 0;
    uint16_t voltage_max_mv = 0;    /* fixed voltage for FIXED PDOs */
    uint16_t voltage_min_mv = 0;    /* PPS/AVS lower bound (conservative estimate, 0xFFFF = reserved) */
    uint8_t voltage_min_code = 0;
    uint8_t current_max_code = 0;   /* 4-bit code from the PDO */
    uint16_t current_max_ma = 0;    /* lower bound of the range that code stands for */
};

class AP33772S {
public:
    /* bus: an already created i2c_master bus. The device is added by begin(). */
    explicit AP33772S(i2c_master_bus_handle_t bus, uint8_t addr = AP33772S_I2C_ADDR,
                      uint32_t scl_hz = 100000);
    ~AP33772S();
    AP33772S(const AP33772S &) = delete;
    AP33772S &operator=(const AP33772S &) = delete;

    /* Adds the I2C device, reads the source PDO list and (by default) forces the
     * output switch off. The chip itself may already have enabled its output at the
     * default voltage before this runs. */
    esp_err_t begin(bool force_output_off = true);
    esp_err_t refreshPDOs();                       /* re-read the source profile list */

    /* ---- source profiles (index starts at 1) ---- */
    Ap33772sPdo getPDO(int index) const;
    int getNumPDO() const;
    int getPPSIndex() const { return _pps_index; } /* last PPS PDO, -1 if none */
    int getAVSIndex() const { return _avs_index; } /* last AVS PDO, -1 if none */
    bool hasPPS() const { return _pps_index > 0; }
    bool hasAVS() const { return _avs_index > 0; }
    void displayProfiles() const;
    void displayPDOInfo(int index) const;

    /* ---- requests (current in mA, voltage in mV) ---- */
    esp_err_t setFixPDO(int index, int max_current_ma);
    esp_err_t setPPSPDO(int index, int target_mv, int max_current_ma);
    esp_err_t setAVSPDO(int index, int target_mv, int max_current_ma);
    /* Picks a fixed, PPS or AVS profile that can deliver target_mv. */
    esp_err_t requestVoltage(int target_mv, int max_current_ma);
    esp_err_t setOutput(bool on);                  /* output switch: forced on / forced off */

    /* ---- measurements; negative return value = I2C error ---- */
    int readTemp();                                /* degC */
    int readVoltage();                             /* mV */
    int readCurrent();                             /* mA */
    int readPower();                               /* mW */
    int readVREQ();                                /* mV, requested voltage */
    int readIREQ();                                /* mA, requested current */

    /* ---- protection thresholds ---- */
    int readVSELMIN();                             /* mV */
    esp_err_t setVSELMIN(int mv);
    int readUVPTHR();                              /* 80, 75 or 70 (% of VREQ) */
    esp_err_t setUVPTHR(int percent);              /* only 80, 75, 70 */
    int readOVPTHR();                              /* mV above VREQ */
    esp_err_t setOVPTHR(int mv);
    int readOCPTHR();                              /* mA */
    esp_err_t setOCPTHR(int ma);
    int readOTPTHR();                              /* degC */
    esp_err_t setOTPTHR(int degc);
    int readDRTHR();                               /* degC, derating threshold */
    esp_err_t setDRTHR(int degc);
    esp_err_t setNTC(int tr25, int tr50, int tr75, int tr100);   /* ohm */

    /* ---- events ---- */
    int readStatus();                              /* AP33772S_STATUS_* bits, CLEARED by reading */
    int readMask();
    esp_err_t setMask(uint8_t flags);              /* enable events (bit set = enabled, check datasheet) */
    esp_err_t clearMask(uint8_t flags);
    int readRequestResult();                       /* raw PD_MSGRLT register, see datasheet */

    /* ---- raw access ---- */
    esp_err_t readReg(uint8_t reg, uint8_t *buf, size_t len);
    esp_err_t writeReg(uint8_t reg, const uint8_t *data, size_t len);

    /* ---- helpers ---- */
    static int currentMap(int ma);                 /* mA -> 4-bit code, -1 if invalid */
    static int currentCodeToMa(int code);          /* 4-bit code -> lower bound in mA */

    void cancelAVSTimer();

private:
    int readReg8(uint8_t reg);
    esp_err_t writeReg8(uint8_t reg, uint8_t value);
    esp_err_t sendRdo(uint16_t rdo);
    void mapPPSAVSInfo();
    static void avsTimerCb(void *arg);

    i2c_master_bus_handle_t _bus;
    uint8_t _addr;
    uint32_t _scl_hz;
    i2c_master_dev_handle_t _dev = nullptr;
    SemaphoreHandle_t _mutex = nullptr;
    esp_timer_handle_t _avs_timer = nullptr;

    uint16_t _pdo_raw[AP33772S_MAX_PDO] = {};
    int _pps_index = -1;
    int _avs_index = -1;
    volatile uint16_t _avs_rdo = 0;
    volatile bool _avs_active = false;
};
