#pragma once

#include <stdint.h>
#include <optional>

namespace wallter::ble_ota {

struct ButtonEvents {
	bool extend;
	bool retract;
	bool stop;
	bool home;
	bool jog_out;
	bool jog_in;
};

// Initializes BLE (NimBLE) and starts advertising an OTA GATT service.
// Requires Bluetooth + NimBLE enabled in sdkconfig.
void init();

// Publishes the current (measured) angle (degrees) for the app UI.
// Safe to call from the main loop.
void set_current_angle_deg(float angle_deg);

// Publishes the current target angle (degrees) for the app UI.
// Safe to call from the main loop.
void set_target_angle_deg(float target_deg);

// Returns (and clears) any button-like commands received over BLE.
// Intended to be called from the main loop thread.
ButtonEvents poll_button_events();

// Device settings. A legacy (shorter) write leaves the trailing optional fields unset.
struct Settings {
    uint8_t min_angle_deg;
    uint8_t max_angle_deg;
    int8_t  angle_offset_tenths;
    uint8_t max_extend_speed;
    uint8_t max_retract_speed;
    uint8_t min_speed;
    std::optional<bool> run_boot_self_test;
    std::optional<bool> home_retracted;  // false = home is fully extended
    std::optional<bool> ignore_motor_feedback;  // DANGER: drive without encoder sync
    std::optional<bool> home_on_startup;  // false = start stationary, home only on demand
};

// Callbacks for reading/writing calibration settings over BLE.
typedef Settings (*SettingsReadCb)();
typedef bool (*SettingsWriteCb)(const Settings &s);

// Register callbacks so the BLE settings characteristic can read/write cal meta.
void set_settings_callbacks(SettingsReadCb read_cb, SettingsWriteCb write_cb);

// Set the firmware version string to expose over BLE.
void set_version_string(const char *version);

// Set the BLE device name (call before init()).
void set_device_name(const char *name);

// Callback for persisting device name changes received over BLE.
typedef bool (*DeviceNameWriteCb)(const char *name);

// Register callback so the BLE device-name characteristic can persist changes.
void set_device_name_callbacks(DeviceNameWriteCb write_cb);

} // namespace wallter::ble_ota
