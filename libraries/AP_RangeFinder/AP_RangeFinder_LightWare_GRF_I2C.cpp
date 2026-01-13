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

// --- Init: probe + start configuration sequence ---
bool AP_RangeFinder_LightWareGRF_I2C::init()
{
    if (!_dev) {
        return false;
    }

    // 1) Init sequence: Write 0xAA, 0xAA to Register 0
    // Official API: lw_grf500_initiate_comms -> writes {0xAA, 0xAA} to reg 0.
    uint8_t init_seq[3];
    init_seq[0] = 0;        // Reg 0
    init_seq[1] = 0xAA;
    init_seq[2] = 0xAA;
    
    if (!_dev->transfer(init_seq, sizeof(init_seq), nullptr, 0)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: init failed (reg0 write)");
        return false;
    }
    
    // 2) Configure DISTANCE_CONFIG (Reg 27)
    // We want: FIRST_RAW (1) | FIRST_STRENGTH (4) | LAST_RAW (8) | LAST_STRENGTH (32)
    // Total = 45 (0x2D)
    
    uint8_t config_seq[5];
    config_seq[0] = GRF5_REG_DISTANCE_CONFIG; // 27
    uint32_t config = 0x2D; 
    // Little Endian
    config_seq[1] = config & 0xFF;
    config_seq[2] = (config >> 8) & 0xFF;
    config_seq[3] = (config >> 16) & 0xFF;
    config_seq[4] = (config >> 24) & 0xFF;

    if (!_dev->transfer(config_seq, sizeof(config_seq), nullptr, 0)) {
         GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: config failed (reg27 write)");
         return false;
    }
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 I2C: init & config success");
    return true;
}



bool AP_RangeFinder_LightWareGRF_I2C::read_distance(float &distance_m)
{
    if (!_dev) {
        return false;
    }

    const uint8_t reg = GRF5_REG_DISTANCE_CM;   // 44
    // We expect 16 bytes: 4x int32_t (FirstRaw, FirstStr, LastRaw, LastStr)
    uint8_t buf[16] = {};

    {
        // make the I2C transaction identical to the Arduino/Lua pattern:
        // write 44, repeated-start, read 16
        WITH_SEMAPHORE(_dev->get_semaphore());

        if (!_dev->transfer(&reg, 1, buf, sizeof(buf))) {
            return false;
        }
    }

    // Decode 32-bit values (Little Endian)
    // Based on Config 0x2D:
    // 1. First Raw (bits 0-3 of buf -> bytes 0-3)
    // 2. First Strength (bits 8-11 -> bytes 4-7?? NO. The order is based on flag bit position)
    //    Flag bit 0: FIRST_RAW
    //    Flag bit 2: FIRST_STR
    //    Flag bit 3: LAST_RAW
    //    Flag bit 5: LAST_STR
    // Order in buffer: [FIRST_RAW] [FIRST_STR] [LAST_RAW] [LAST_STR]
    
    int32_t first_cm_raw = int32_t(uint32_t(buf[0]) | (uint32_t(buf[1]) << 8) | (uint32_t(buf[2]) << 16) | (uint32_t(buf[3]) << 24));
    int32_t first_st     = int32_t(uint32_t(buf[4]) | (uint32_t(buf[5]) << 8) | (uint32_t(buf[6]) << 16) | (uint32_t(buf[7]) << 24));
    int32_t last_cm_raw  = int32_t(uint32_t(buf[8]) | (uint32_t(buf[9]) << 8) | (uint32_t(buf[10]) << 16) | (uint32_t(buf[11]) << 24));
    int32_t last_st      = int32_t(uint32_t(buf[12]) | (uint32_t(buf[13]) << 8) | (uint32_t(buf[14]) << 16) | (uint32_t(buf[15]) << 24));

    // DEBUG: dump raw values
    // GCS_SEND_TEXT(MAV_SEVERITY_INFO,
    //               "GRF500 Raw: F=%d(S=%d) L=%d(S=%d)",
    //               (int)first_cm_raw, (int)first_st, (int)last_cm_raw, (int)last_st);

    // Choose which return to use based on your param
    const auto sel = GRF_ReturnSelection(return_selection.get());
    int32_t used_val = 0;
    int32_t used_st  = 0;
    
    // We only requested RAW values in init (0x2D = FirstRaw | FirstStr | LastRaw | LastStr)
    // So map Filtered options to Raw for now, or just handle First/Last.
    
    if (sel == GRF_ReturnSelection::LAST_RAW || sel == GRF_ReturnSelection::LAST_FILTERED) {
        used_val = last_cm_raw;
        used_st  = last_st;
    } else {
        // Default to First
        used_val = first_cm_raw;
        used_st  = first_st;
    }
    
    // Strength filter
    const uint8_t min_strength = minimum_return_strength.get();
    if (min_strength > 0 && used_st < int32_t(min_strength)) {
        // GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500 Low Signal");
        return false;
    }

    if (used_val <= 0) {
        return false;
    }

    // Conversion:
    // Raw value is in DECIMETERS (10cm).
    // Verified by official C API doing (raw * 10) to get CM.
    // 111 raw -> 1110 cm -> 11.1 m.
    
    float distance_m_raw = float(used_val) * 0.10f; // dm -> m

    // Apply ArduPilot params (SCALING and OFFSET)
    const float scale  = (float)params.scaling;
    const float offset = (float)params.offset;

    distance_m = distance_m_raw * (scale == 0.0f ? 1.0f : scale) + offset;
    
    // Debug output to verify correct selection and status
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GRF500: Sel=%d Raw=%d Dist=%.2fm", (int)sel, (int)used_val, (double)distance_m);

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