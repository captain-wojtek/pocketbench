#include "ap33772s.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/task.h"

static const char *TAG = "ap33772s";

#define I2C_TIMEOUT_MS     100
#define AVS_REFRESH_US     500000     /* AVS request is repeated every 0.5 s, as in the original library */
#define SYSTEM_OUT_OFF     0x11
#define SYSTEM_OUT_ON      0x12

static const char *const CURRENT_RANGE_STR[16] = {
    "0.00A ~ 1.24A", "1.25A ~ 1.49A", "1.50A ~ 1.74A", "1.75A ~ 1.99A",
    "2.00A ~ 2.24A", "2.25A ~ 2.49A", "2.50A ~ 2.74A", "2.75A ~ 2.99A",
    "3.00A ~ 3.24A", "3.25A ~ 3.49A", "3.50A ~ 3.74A", "3.75A ~ 3.99A",
    "4.00A ~ 4.24A", "4.25A ~ 4.49A", "4.50A ~ 4.99A", "5.00A or more",
};

static int minVoltageFromCode(bool epr, int code)
{
    if (code == 1) return epr ? 15000 : 3300;
    if (code == 2 || code == 3) return epr ? 20000 : 5000;   /* conservative: the source decides */
    return 0xFFFF;                                           /* reserved */
}

static const char *minVoltageStr(bool epr, int code)
{
    switch (code) {
    case 1:  return epr ? "min 15.0V" : "min 3.3V";
    case 2:  return epr ? "min >15.0V..20.0V" : "min >3.3V..5.0V";
    case 3:  return "min other";
    default: return "min reserved";
    }
}

static uint16_t packRdo(int index, int voltage_sel, int current_sel)
{
    return (uint16_t)((voltage_sel & 0xFF) | ((current_sel & 0x0F) << 8) | ((index & 0x0F) << 12));
}

/* ------------------------------------------------------------------ */
AP33772S::AP33772S(i2c_master_bus_handle_t bus, uint8_t addr, uint32_t scl_hz)
    : _bus(bus), _addr(addr), _scl_hz(scl_hz)
{
}

AP33772S::~AP33772S()
{
    cancelAVSTimer();
    if (_avs_timer) esp_timer_delete(_avs_timer);
    if (_dev) i2c_master_bus_rm_device(_dev);
    if (_mutex) vSemaphoreDelete(_mutex);
}

esp_err_t AP33772S::begin(bool force_output_off)
{
    ESP_RETURN_ON_FALSE(_bus, ESP_ERR_INVALID_STATE, TAG, "no I2C bus");

    if (!_dev) {
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = _addr;
        cfg.scl_speed_hz = _scl_hz;
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(_bus, &cfg, &_dev), TAG, "add I2C device failed");
    }
    if (!_mutex) {
        _mutex = xSemaphoreCreateMutex();
        ESP_RETURN_ON_FALSE(_mutex, ESP_ERR_NO_MEM, TAG, "mutex alloc failed");
    }
    if (!_avs_timer) {
        esp_timer_create_args_t t = {};
        t.callback = &AP33772S::avsTimerCb;
        t.arg = this;
        t.dispatch_method = ESP_TIMER_TASK;      /* runs in a task, so I2C is allowed */
        t.name = "ap33772s_avs";
        ESP_RETURN_ON_ERROR(esp_timer_create(&t, &_avs_timer), TAG, "timer create failed");
    }

    vTaskDelay(pdMS_TO_TICKS(100));              /* let the chip finish its power-up negotiation */
    ESP_RETURN_ON_ERROR(refreshPDOs(), TAG, "cannot read source PDOs (wiring / address?)");

    if (force_output_off) {
        ESP_RETURN_ON_ERROR(setOutput(false), TAG, "cannot force output off");
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Low level I2C                                                       */
/* ------------------------------------------------------------------ */
esp_err_t AP33772S::readReg(uint8_t reg, uint8_t *buf, size_t len)
{
    ESP_RETURN_ON_FALSE(_dev && _mutex && buf && len > 0, ESP_ERR_INVALID_STATE, TAG, "not ready");
    xSemaphoreTake(_mutex, portMAX_DELAY);
    /* separate write + read (stop in between), like the Arduino version */
    esp_err_t err = i2c_master_transmit(_dev, &reg, 1, I2C_TIMEOUT_MS);
    if (err == ESP_OK) err = i2c_master_receive(_dev, buf, len, I2C_TIMEOUT_MS);
    xSemaphoreGive(_mutex);
    return err;
}

esp_err_t AP33772S::writeReg(uint8_t reg, const uint8_t *data, size_t len)
{
    ESP_RETURN_ON_FALSE(_dev && _mutex && data && len > 0, ESP_ERR_INVALID_STATE, TAG, "not ready");
    ESP_RETURN_ON_FALSE(len <= 8, ESP_ERR_INVALID_SIZE, TAG, "write too long");
    uint8_t tmp[9];
    tmp[0] = reg;
    memcpy(&tmp[1], data, len);
    xSemaphoreTake(_mutex, portMAX_DELAY);
    esp_err_t err = i2c_master_transmit(_dev, tmp, len + 1, I2C_TIMEOUT_MS);
    xSemaphoreGive(_mutex);
    return err;
}

int AP33772S::readReg8(uint8_t reg)
{
    uint8_t b = 0;
    return readReg(reg, &b, 1) == ESP_OK ? (int)b : -1;
}

esp_err_t AP33772S::writeReg8(uint8_t reg, uint8_t value)
{
    return writeReg(reg, &value, 1);
}

/* ------------------------------------------------------------------ */
/* Source profiles                                                     */
/* ------------------------------------------------------------------ */
int AP33772S::currentMap(int ma)
{
    if (ma < 0 || ma > 5000) return -1;
    if (ma < 1250) return 0;
    if (ma >= 5000) return 15;
    int code = (ma - 1250) / 250 + 1;
    return code > 14 ? 14 : code;                /* code 14 covers 4.50 - 4.99 A */
}

int AP33772S::currentCodeToMa(int code)
{
    if (code <= 0) return 0;
    if (code >= 15) return 5000;
    return 1250 + 250 * (code - 1);
}

esp_err_t AP33772S::refreshPDOs()
{
    uint8_t buf[AP33772S_MAX_PDO * 2] = {};
    ESP_RETURN_ON_ERROR(readReg(AP33772S_REG_SRCPDO, buf, sizeof(buf)), TAG, "SRCPDO read failed");
    for (int i = 0; i < AP33772S_MAX_PDO; i++) {
        _pdo_raw[i] = (uint16_t)(buf[2 * i] | (buf[2 * i + 1] << 8));
    }
    mapPPSAVSInfo();
    return ESP_OK;
}

Ap33772sPdo AP33772S::getPDO(int index) const
{
    Ap33772sPdo p;
    if (index < 1 || index > AP33772S_MAX_PDO) return p;

    const uint16_t raw = _pdo_raw[index - 1];
    if (raw == 0) return p;

    const bool epr = index >= 8;
    const int vmax = raw & 0xFF;
    const int aux = (raw >> 8) & 0x03;           /* peak current (fixed) or VOLTAGE_MIN (PPS/AVS) */
    const int cur = (raw >> 10) & 0x0F;
    const bool adjustable = (raw >> 14) & 0x01;  /* TYPE bit */

    p.raw = raw;
    p.is_epr = epr;
    p.voltage_max_mv = (uint16_t)(vmax * (epr ? 200 : 100));
    p.current_max_code = (uint8_t)cur;
    p.current_max_ma = (uint16_t)currentCodeToMa(cur);
    if (!adjustable) {
        p.type = Ap33772sPdoType::FIXED;
    } else {
        p.type = epr ? Ap33772sPdoType::AVS : Ap33772sPdoType::PPS;
        p.voltage_min_code = (uint8_t)aux;
        p.voltage_min_mv = (uint16_t)minVoltageFromCode(epr, aux);
    }
    return p;
}

int AP33772S::getNumPDO() const
{
    int n = 0;
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {
        if (getPDO(i).type != Ap33772sPdoType::NONE) n++;
    }
    return n;
}

void AP33772S::mapPPSAVSInfo()
{
    _pps_index = -1;
    _avs_index = -1;
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {
        Ap33772sPdo p = getPDO(i);
        if (p.type == Ap33772sPdoType::PPS) {
            ESP_LOGI(TAG, "Found PPS profile at index %d", i);
            _pps_index = i;
        } else if (p.type == Ap33772sPdoType::AVS) {
            ESP_LOGI(TAG, "Found AVS profile at index %d", i);
            _avs_index = i;
        }
    }
}

void AP33772S::displayPDOInfo(int index) const
{
    Ap33772sPdo p = getPDO(index);
    if (p.type == Ap33772sPdoType::NONE) return;

    const char *range = p.is_epr ? "EPR" : "SPR";
    if (p.type == Ap33772sPdoType::FIXED) {
        ESP_LOGI(TAG, "PDO%d (%s) Fixed: %d mV, current %s", index, range,
                 (int)p.voltage_max_mv, CURRENT_RANGE_STR[p.current_max_code]);
    } else {
        ESP_LOGI(TAG, "PDO%d (%s) %s: %s, max %d mV, current %s", index, range,
                 p.type == Ap33772sPdoType::AVS ? "AVS" : "PPS",
                 minVoltageStr(p.is_epr, p.voltage_min_code), (int)p.voltage_max_mv,
                 CURRENT_RANGE_STR[p.current_max_code]);
    }
}

void AP33772S::displayProfiles() const
{
    ESP_LOGI(TAG, "Source profiles:");
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) displayPDOInfo(i);
}

/* ------------------------------------------------------------------ */
/* Requests                                                            */
/* ------------------------------------------------------------------ */
esp_err_t AP33772S::sendRdo(uint16_t rdo)
{
    const uint8_t b[2] = {(uint8_t)(rdo & 0xFF), (uint8_t)(rdo >> 8)};
    return writeReg(AP33772S_REG_PD_REQMSG, b, 2);
}

void AP33772S::cancelAVSTimer()
{
    _avs_active = false;
    if (_avs_timer && esp_timer_is_active(_avs_timer)) esp_timer_stop(_avs_timer);
}

void AP33772S::avsTimerCb(void *arg)
{
    AP33772S *self = static_cast<AP33772S *>(arg);
    if (!self->_avs_active) return;
    const uint16_t rdo = self->_avs_rdo;
    const uint8_t b[2] = {(uint8_t)(rdo & 0xFF), (uint8_t)(rdo >> 8)};
    self->writeReg(AP33772S_REG_PD_REQMSG, b, 2);
}

esp_err_t AP33772S::setFixPDO(int index, int max_current_ma)
{
    cancelAVSTimer();
    ESP_RETURN_ON_FALSE(max_current_ma > 0, ESP_ERR_INVALID_ARG, TAG, "current must be > 0");

    Ap33772sPdo p = getPDO(index);
    ESP_RETURN_ON_FALSE(p.type == Ap33772sPdoType::FIXED, ESP_ERR_INVALID_ARG, TAG, "PDO %d is not fixed", index);

    const int sel = currentMap(max_current_ma);
    ESP_RETURN_ON_FALSE(sel >= 0 && sel <= p.current_max_code, ESP_ERR_INVALID_ARG, TAG,
                        "current not in range for PDO %d", index);

    return sendRdo(packRdo(index, 0, sel));      /* fixed PDO: no voltage field needed */
}

esp_err_t AP33772S::setPPSPDO(int index, int target_mv, int max_current_ma)
{
    cancelAVSTimer();

    Ap33772sPdo p = getPDO(index);
    ESP_RETURN_ON_FALSE(p.type == Ap33772sPdoType::PPS, ESP_ERR_INVALID_ARG, TAG, "PDO %d is not PPS", index);

    const int sel = currentMap(max_current_ma);
    ESP_RETURN_ON_FALSE(sel >= 0 && sel <= p.current_max_code, ESP_ERR_INVALID_ARG, TAG,
                        "PPS current not in range");
    ESP_RETURN_ON_FALSE(target_mv >= p.voltage_min_mv && target_mv <= p.voltage_max_mv, ESP_ERR_INVALID_ARG, TAG,
                        "PPS voltage not in range (%d..%d mV)", (int)p.voltage_min_mv, (int)p.voltage_max_mv);

    return sendRdo(packRdo(index, target_mv / 100, sel));    /* PPS: 100 mV per step */
}

esp_err_t AP33772S::setAVSPDO(int index, int target_mv, int max_current_ma)
{
    cancelAVSTimer();

    Ap33772sPdo p = getPDO(index);
    ESP_RETURN_ON_FALSE(p.type == Ap33772sPdoType::AVS, ESP_ERR_INVALID_ARG, TAG, "PDO %d is not AVS", index);

    const int sel = currentMap(max_current_ma);
    ESP_RETURN_ON_FALSE(sel >= 0 && sel <= p.current_max_code, ESP_ERR_INVALID_ARG, TAG,
                        "AVS current not in range");
    ESP_RETURN_ON_FALSE(target_mv >= p.voltage_min_mv && target_mv <= p.voltage_max_mv, ESP_ERR_INVALID_ARG, TAG,
                        "AVS voltage not in range (%d..%d mV)", (int)p.voltage_min_mv, (int)p.voltage_max_mv);

    const uint16_t rdo = packRdo(index, target_mv / 200, sel);   /* AVS: 200 mV per step */
    ESP_RETURN_ON_ERROR(sendRdo(rdo), TAG, "AVS request failed");

    /* AVS must be re-requested periodically, otherwise the source drops it. */
    _avs_rdo = rdo;
    _avs_active = true;
    if (!esp_timer_is_active(_avs_timer)) {
        ESP_RETURN_ON_ERROR(esp_timer_start_periodic(_avs_timer, AVS_REFRESH_US), TAG, "AVS timer start failed");
    }
    return ESP_OK;
}

esp_err_t AP33772S::requestVoltage(int target_mv, int max_current_ma)
{
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {            /* exact fixed match first */
        Ap33772sPdo p = getPDO(i);
        if (p.type == Ap33772sPdoType::FIXED && p.voltage_max_mv == target_mv) {
            return setFixPDO(i, max_current_ma);
        }
    }
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {
        Ap33772sPdo p = getPDO(i);
        if (p.type == Ap33772sPdoType::PPS && target_mv >= p.voltage_min_mv && target_mv <= p.voltage_max_mv) {
            return setPPSPDO(i, target_mv, max_current_ma);
        }
    }
    for (int i = 1; i <= AP33772S_MAX_PDO; i++) {
        Ap33772sPdo p = getPDO(i);
        if (p.type == Ap33772sPdoType::AVS && target_mv >= p.voltage_min_mv && target_mv <= p.voltage_max_mv) {
            return setAVSPDO(i, target_mv, max_current_ma);
        }
    }
    ESP_LOGW(TAG, "no source profile can deliver %d mV", target_mv);
    return ESP_ERR_NOT_FOUND;
}

esp_err_t AP33772S::setOutput(bool on)
{
    return writeReg8(AP33772S_REG_SYSTEM, on ? SYSTEM_OUT_ON : SYSTEM_OUT_OFF);
}

/* ------------------------------------------------------------------ */
/* Measurements                                                        */
/* ------------------------------------------------------------------ */
int AP33772S::readTemp()
{
    return readReg8(AP33772S_REG_TEMP);                      /* 1 degC / LSB */
}

int AP33772S::readVoltage()
{
    uint8_t b[2] = {};
    if (readReg(AP33772S_REG_VOLTAGE, b, 2) != ESP_OK) return -1;
    return ((b[1] << 8) | b[0]) * 80;                        /* 80 mV / LSB */
}

int AP33772S::readCurrent()
{
    int v = readReg8(AP33772S_REG_CURRENT);
    return v < 0 ? -1 : v * 24;                              /* 24 mA / LSB */
}

int AP33772S::readPower()
{
    int mv = readVoltage();
    int ma = readCurrent();
    if (mv < 0 || ma < 0) return -1;
    return (int)((int64_t)mv * ma / 1000);                   /* mW */
}

int AP33772S::readVREQ()
{
    int v = readReg8(AP33772S_REG_VREQ);
    return v < 0 ? -1 : v * 50;                              /* 50 mV / LSB */
}

int AP33772S::readIREQ()
{
    int v = readReg8(AP33772S_REG_IREQ);
    return v < 0 ? -1 : v * 10;                              /* 10 mA / LSB */
}

/* ------------------------------------------------------------------ */
/* Protection thresholds                                               */
/* ------------------------------------------------------------------ */
int AP33772S::readVSELMIN()
{
    int v = readReg8(AP33772S_REG_VSELMIN);
    return v < 0 ? -1 : v * 200;
}

esp_err_t AP33772S::setVSELMIN(int mv)
{
    ESP_RETURN_ON_FALSE(mv >= 0 && mv / 200 <= 255, ESP_ERR_INVALID_ARG, TAG, "VSELMIN out of range");
    return writeReg8(AP33772S_REG_VSELMIN, (uint8_t)(mv / 200));
}

int AP33772S::readUVPTHR()
{
    switch (readReg8(AP33772S_REG_UVPTHR)) {
    case 1: return 80;
    case 2: return 75;
    case 3: return 70;
    default: return -1;
    }
}

esp_err_t AP33772S::setUVPTHR(int percent)
{
    uint8_t code;
    switch (percent) {
    case 80: code = 1; break;
    case 75: code = 2; break;
    case 70: code = 3; break;
    default: return ESP_ERR_INVALID_ARG;
    }
    return writeReg8(AP33772S_REG_UVPTHR, code);             /* the Arduino version never wrote this */
}

int AP33772S::readOVPTHR()
{
    int v = readReg8(AP33772S_REG_OVPTHR);
    return v < 0 ? -1 : v * 80;
}

esp_err_t AP33772S::setOVPTHR(int mv)
{
    ESP_RETURN_ON_FALSE(mv >= 0 && mv / 80 <= 255, ESP_ERR_INVALID_ARG, TAG, "OVPTHR out of range");
    return writeReg8(AP33772S_REG_OVPTHR, (uint8_t)(mv / 80));
}

int AP33772S::readOCPTHR()
{
    int v = readReg8(AP33772S_REG_OCPTHR);
    return v < 0 ? -1 : v * 50;
}

esp_err_t AP33772S::setOCPTHR(int ma)
{
    ESP_RETURN_ON_FALSE(ma >= 0 && ma / 50 <= 255, ESP_ERR_INVALID_ARG, TAG, "OCPTHR out of range");
    return writeReg8(AP33772S_REG_OCPTHR, (uint8_t)(ma / 50));
}

int AP33772S::readOTPTHR()
{
    return readReg8(AP33772S_REG_OTPTHR);
}

esp_err_t AP33772S::setOTPTHR(int degc)
{
    ESP_RETURN_ON_FALSE(degc >= 0 && degc <= 255, ESP_ERR_INVALID_ARG, TAG, "OTPTHR out of range");
    return writeReg8(AP33772S_REG_OTPTHR, (uint8_t)degc);
}

int AP33772S::readDRTHR()
{
    return readReg8(AP33772S_REG_DRTHR);
}

esp_err_t AP33772S::setDRTHR(int degc)
{
    ESP_RETURN_ON_FALSE(degc >= 0 && degc <= 255, ESP_ERR_INVALID_ARG, TAG, "DRTHR out of range");
    return writeReg8(AP33772S_REG_DRTHR, (uint8_t)degc);
}

esp_err_t AP33772S::setNTC(int tr25, int tr50, int tr75, int tr100)
{
    const struct { uint8_t reg; int ohm; } regs[4] = {
        {AP33772S_REG_TR25, tr25}, {AP33772S_REG_TR50, tr50},
        {AP33772S_REG_TR75, tr75}, {AP33772S_REG_TR100, tr100},
    };
    for (int i = 0; i < 4; i++) {
        ESP_RETURN_ON_FALSE(regs[i].ohm >= 0 && regs[i].ohm <= 0xFFFF, ESP_ERR_INVALID_ARG, TAG, "NTC value out of range");
        const uint8_t b[2] = {(uint8_t)(regs[i].ohm & 0xFF), (uint8_t)((regs[i].ohm >> 8) & 0xFF)};
        ESP_RETURN_ON_ERROR(writeReg(regs[i].reg, b, 2), TAG, "NTC write failed");
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Events                                                              */
/* ------------------------------------------------------------------ */
int AP33772S::readStatus()
{
    return readReg8(AP33772S_REG_STATUS);                    /* clears on read */
}

int AP33772S::readMask()
{
    return readReg8(AP33772S_REG_MASK);
}

esp_err_t AP33772S::setMask(uint8_t flags)
{
    int m = readMask();
    ESP_RETURN_ON_FALSE(m >= 0, ESP_FAIL, TAG, "mask read failed");
    return writeReg8(AP33772S_REG_MASK, (uint8_t)(m | flags));
}

esp_err_t AP33772S::clearMask(uint8_t flags)
{
    int m = readMask();
    ESP_RETURN_ON_FALSE(m >= 0, ESP_FAIL, TAG, "mask read failed");
    return writeReg8(AP33772S_REG_MASK, (uint8_t)(m & ~flags));
}

int AP33772S::readRequestResult()
{
    return readReg8(AP33772S_REG_PD_MSGRLT);
}
