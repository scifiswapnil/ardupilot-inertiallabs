#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_LIGHTWARE_GRF_I2C_ENABLED

#include "AP_RangeFinder_LightWare_GRF_I2C.h"
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;

// Defaults copied from the serial driver where possible
#define GRF_UPDATE_RATE_HZ 10

// --- AP_Param group ---

const AP_Param::GroupInfo AP_RangeFinder_LightWareGRF_I2C::var_info[] = {
    // @Param: GRF_RET
    // @DisplayName: LightWare GRF Distance Return Type
    // @Description: Selects which single return to use.
    // @Values: 0:FirstRaw,1:FirstFiltered,2:LastRaw,3:LastFiltered
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO("GRF_RET", 12, AP_RangeFinder_LightWareGRF_I2C,
                 return_selection, (uint8_t)GRF_ReturnSelection::FIRST_RAW),

    // @Param: GRF_ST
    // @DisplayName: LightWare GRF Minimum Return Strength
    // @Description: Minimum acceptable return signal strength in dB. Returns
    //               weaker than this will be ignored. Set to 0 to disable.
    // @Range: 0 255
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GRF_ST", 13, AP_RangeFinder_LightWareGRF_I2C,
                 minimum_return_strength, 0),

    // @Param: GRF_RATE
    // @DisplayName: LightWare GRF Update Rate
    // @Description: Sensor update rate in Hz; will be written to the GRF500.
    // @Range: 1 50
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("GRF_RATE", 14, AP_RangeFinder_LightWareGRF_I2C,
                 update_rate, GRF_UPDATE_RATE_HZ),

    AP_GROUPEND
};

// --- Factory / detect ---

AP_RangeFinder_Backend *
AP_RangeFinder_LightWareGRF_I2C::detect(RangeFinder::RangeFinder_State &rng_state,
                                        AP_RangeFinder_Params &rp,
                                        AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev)
{
    if (!dev) {
        return nullptr;
    }

    // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "pre init. GRF500 backend ");

    auto *sensor = NEW_NOTHROW AP_RangeFinder_LightWareGRF_I2C(rng_state, rp, std::move(dev));
    if (!sensor) {
        return nullptr;
    }

    {
        WITH_SEMAPHORE(sensor->_dev->get_semaphore());
        if (!sensor->init()) {
            delete sensor;
            return nullptr;
        }
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "init. GRF500 backend ");
    return sensor;
}



// --- Constructor ---

AP_RangeFinder_LightWareGRF_I2C::AP_RangeFinder_LightWareGRF_I2C(
        RangeFinder::RangeFinder_State &rng_state,
        AP_RangeFinder_Params &rp,
        AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev)
    : AP_RangeFinder_Backend(rng_state, rp)
    , _dev(std::move(dev))
    , last_config_message_ms(0)
    , config_step(ConfigStep::UPDATE_RATE)
{
    AP_Param::setup_object_defaults(this, var_info);
    rng_state.var_info = var_info;

    if (_dev) {
        _dev->set_retries(10);  // <<< mirror Lua script
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "GRF500 I2C: bus=%u addr=0x%02X",
                      unsigned(_dev->get_bus_id()),
                      unsigned(rp.address));
    }
}


// --- Helper: select which bits to set in REG_DISTANCE_OUT (27) ---

void AP_RangeFinder_LightWareGRF_I2C::select_output_bits(uint8_t &data_bit, uint8_t &strength_bit) const
{
    data_bit = 1;
    strength_bit = 2;

    switch (GRF_ReturnSelection(return_selection.get())) {
    case GRF_ReturnSelection::FIRST_RAW:
        data_bit = 0;
        strength_bit = 2;
        break;
    case GRF_ReturnSelection::FIRST_FILTERED:
        data_bit = 1;
        strength_bit = 2;
        break;
    case GRF_ReturnSelection::LAST_RAW:
        data_bit = 3;
        strength_bit = 5;
        break;
    case GRF_ReturnSelection::LAST_FILTERED:
        data_bit = 4;
        strength_bit = 5;
        break;
    }
}


// --- Init: probe + start configuration sequence ---

bool AP_RangeFinder_LightWareGRF_I2C::init()
{
    if (!_dev) {
        return false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: backend initialised");

    // Check reg0 presence
    uint8_t reg0 = 0;
    if (!_dev->read_registers(0, &reg0, 1)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: reg0 read failed");
        return false;
    }
    // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: reg0=0x%02X", reg0);

    // Enable register mode (reg120 = 0xAA,0xAA)
    uint8_t mode_buf[3];
    mode_buf[0] = GRF5_REG_MODE;    // 120
    mode_buf[1] = 0xAA;
    mode_buf[2] = 0xAA;
    if (!_dev->transfer(mode_buf, sizeof(mode_buf), nullptr, 0)) {
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
        //               "GRF500 I2C: failed to write 0xAA,0xAA to reg120");
        return false;
    }
    // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: wrote 0xAA,0xAA to reg120");

    // Optional: read back reg120 (not strictly needed once we know this works)
    uint8_t mode_reply[2] = {};
    if (_dev->read_registers(GRF5_REG_MODE, mode_reply, 2)) {
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
        //               "GRF500 I2C: reg120 reply 0x%02X 0x%02X",
        //               mode_reply[0], mode_reply[1]);
    }

    // Don’t touch reg44 here – we leave that for read_distance()
    return true;
}



bool AP_RangeFinder_LightWareGRF_I2C::read_distance(float &distance_m)
{
    if (!_dev) {
        return false;
    }

    const uint8_t reg = GRF5_REG_DISTANCE_CM;   // 44
    uint8_t buf[8] = {};

    {
        // make the I2C transaction identical to the Arduino/Lua pattern:
        // write 44, repeated-start, read 8
        WITH_SEMAPHORE(_dev->get_semaphore());

        if (!_dev->transfer(&reg, 1, buf, sizeof(buf))) {
            // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
            //               "GRF500 I2C: transfer(44->8) failed");
            return false;
        }
    }

    // Decode exactly like your working Arduino/Lua code:
    int16_t first_cm       = int16_t(uint16_t(buf[0] | (uint16_t(buf[1]) << 8)));
    int16_t first_strength = int16_t(uint16_t(buf[2] | (uint16_t(buf[3]) << 8)));
    int16_t last_cm        = int16_t(uint16_t(buf[4] | (uint16_t(buf[5]) << 8)));
    int16_t last_strength  = int16_t(uint16_t(buf[6] | (uint16_t(buf[7]) << 8)));

    // DEBUG: dump raw bytes and decoded values
    // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
    //               "GRF500 I2C raw: [%02X %02X %02X %02X %02X %02X %02X %02X] first=%dcm(S=%d) last=%dcm(S=%d)",
    //               buf[0], buf[1], buf[2], buf[3],
    //               buf[4], buf[5], buf[6], buf[7],
    //               first_cm, first_strength, last_cm, last_strength);

    // Choose which return to use based on your param
    const auto sel = GRF_ReturnSelection(return_selection.get());
    int16_t used_cm       = last_cm;
    int16_t used_strength = last_strength;

    if (sel == GRF_ReturnSelection::FIRST_RAW ||
        sel == GRF_ReturnSelection::FIRST_FILTERED) {
        used_cm       = first_cm;
        used_strength = first_strength;
    }

    // Strength filter
    const uint8_t min_strength = minimum_return_strength.get();
    if (min_strength > 0 && used_strength < int16_t(min_strength)) {
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
        //               "GRF500 I2C: strength too low (%d < %u)",
        //               used_strength, min_strength);
        return false;
    }

        if (used_cm <= 0) {
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
        //               "GRF500 I2C: used_cm<=0 (%d)", used_cm);
        return false;
    }

    // 1) Raw conversion: cm -> m
    float distance_m_raw = float(used_cm) * 0.01f;

    // 2) Apply ArduPilot params (SCALING and OFFSET)
    //    SCALING default is 3.0f for analog; for GRF500 set it to 1.0f in params.
    const float scale  = (float)params.scaling;
    const float offset = (float)params.offset;

    distance_m = distance_m_raw * (scale == 0.0f ? 1.0f : scale) + offset;

    // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
    //               "GRF500 I2C: raw=%.2fm scaled=%.2fm",
    //               (double)distance_m_raw, (double)distance_m);

    return true;
}




// --- Periodic update hook ---
void AP_RangeFinder_LightWareGRF_I2C::update()
{
    float distance_m;

    if (!read_distance(distance_m)) {
        // this cycle failed: explicitly mark NoData
        set_status(RangeFinder::Status::NoData);
        return;
    }

    state.distance_m      = distance_m;
    state.last_reading_ms = AP_HAL::millis();

    update_status();
}

#endif