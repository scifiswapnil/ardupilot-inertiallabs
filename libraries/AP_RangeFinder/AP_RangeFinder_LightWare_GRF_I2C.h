#pragma once

#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_LIGHTWARE_GRF_I2C_ENABLED

#include "AP_RangeFinder.h"
#include "AP_RangeFinder_Backend.h"

#include <AP_HAL/I2CDevice.h>
#include <AP_Param/AP_Param.h>

class AP_RangeFinder_LightWareGRF_I2C : public AP_RangeFinder_Backend {
public:
    // Factory/detection function called by AP_RangeFinder on I2C buses
static AP_RangeFinder_Backend *detect(RangeFinder::RangeFinder_State &rng_state,
                                      AP_RangeFinder_Params &rp,
                                      AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev);



    // AP_Param group
    static const struct AP_Param::GroupInfo var_info[];

    // Periodic update hook from AP_RangeFinder
    void update() override;

protected:
    MAV_DISTANCE_SENSOR _get_mav_distance_sensor_type() const override {
        return MAV_DISTANCE_SENSOR_LASER;
    }

private:
    // --- Construction / init ---
    AP_RangeFinder_LightWareGRF_I2C(RangeFinder::RangeFinder_State &state,
                                    AP_RangeFinder_Params &params,
                                    AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev);

    bool init();                // probe + start config
    void configure_rangefinder(); // run configuration state machine
    bool read_distance(float &distance_m);
    bool write_reg(uint8_t reg, const uint8_t *data, uint8_t len);
    bool read_reg(uint8_t reg, uint8_t *data, uint8_t len);
    void init_i2c_scan();


    // Simple I2C register R/W helper for GRF500
    bool grf5_xfer(uint8_t reg, bool write,
                   const uint8_t *wdata, uint16_t wlen,
                   uint8_t *rbuf, uint16_t rbuf_len, uint16_t &rlen);

    // Enable & verify register mode
    bool grf5_probe();

    // --- GRF500 protocol specifics ---

    // GRF500 I2C default address is usually 0x66, but the AP_HAL::I2CDevice
    // we get is already bound to an address, so we don't force it here.

    // Registers used (from manual + Arduino sample)
    static constexpr uint8_t GRF5_REG_MODE          = 120; // enable/verify register mode
    static constexpr uint8_t GRF5_REG_DISTANCE_CONFIG  = 27;  // 32-bit bitmask controlling reg 44 layout
    static constexpr uint8_t GRF5_REG_DISTANCE_CM   = 44;  // 8-byte distance/strength block
    static constexpr uint8_t GRF5_REG_UPDATE_RATE   = 74;  // Hz in 0.1 steps (rate * 10)

    // Distance output bit definitions for REG_DISTANCE_OUT (27)
    // 0:first raw, 1:first filtered, 2:first strength,
    // 3:last raw, 4:last filtered, 5:last strength,
    // 6:temperature (0.01°C), 7:alarm status
    static constexpr uint32_t GRF5_OUT_FIRST_RAW      = (1u << 0);
    static constexpr uint32_t GRF5_OUT_FIRST_FILTERED = (1u << 1);
    static constexpr uint32_t GRF5_OUT_FIRST_STRENGTH = (1u << 2);
    static constexpr uint32_t GRF5_OUT_LAST_RAW       = (1u << 3);
    static constexpr uint32_t GRF5_OUT_LAST_FILTERED  = (1u << 4);
    static constexpr uint32_t GRF5_OUT_LAST_STRENGTH  = (1u << 5);

    // Max distance sanity limit (cm)
    static constexpr uint32_t GRF_MAX_DISTANCE_CM = 50000; // 500 m

    // Distance return modes (copied from serial driver)
    enum class GRF_ReturnSelection : uint8_t {
        FIRST_RAW       = 0,
        FIRST_FILTERED  = 1,
        LAST_RAW        = 2,
        LAST_FILTERED   = 3
    };

    // Configuration steps (I2C variant; handshake is done in probe)
    enum class ConfigStep : uint8_t {
        UPDATE_RATE,
        DISTANCE_OUTPUT,
        DONE
    };

    // --- State / parameters ---

    AP_HAL::OwnPtr<AP_HAL::I2CDevice> _dev;

    uint32_t last_config_message_ms; // last time we sent a config write
    ConfigStep config_step;          // current configuration step

    // Parameters (compatible with serial driver)
    AP_Int8 return_selection;        // which return we use (first/last, filtered/raw)
    AP_Int8 minimum_return_strength; // minimum acceptable strength
    AP_Int8 update_rate;             // sensor update rate in Hz

    // Helpers to map return_selection to distance/strength choice
    void select_output_bits(uint8_t &data_bit, uint8_t &strength_bit) const;
};

#endif // AP_RANGEFINDER_LIGHTWARE_GRF_I2C_ENABLED
