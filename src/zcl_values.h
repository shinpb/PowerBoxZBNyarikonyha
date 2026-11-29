#pragma once
// The ZCL data model shared by the measurement code, the endpoint builders and the reporting setup.
#include <stdint.h>

// ZCL "invalid / not measurable" attribute values (ZCL spec: Temperature 0x8000, Relative Humidity 0xFFFF,
// Electrical Measurement DC int16 values 0x8000). Written to the attributes when a sensor is
// unavailable (4.7); the Z2M converter maps them to null.
static constexpr int16_t  ZCL_INVALID_TEMP = (int16_t)0x8000;
static constexpr uint16_t ZCL_INVALID_HUM  = 0xFFFF;
static constexpr int16_t  ZCL_INVALID_DC   = (int16_t)0x8000;

// Divisors of the DC Electrical Measurement attributes (the same values are written to the endpoints' divisor
// attributes and used for the reporting thresholds). The measurement code produces: voltage in mV, current in mA,
// power in cW (10 mW units, because of int16). Changing a divisor therefore also needs the scaling in ina_cycle().
static constexpr uint16_t ZCL_DC_DIV_V = 1000;
static constexpr uint16_t ZCL_DC_DIV_I = 1000;
static constexpr uint16_t ZCL_DC_DIV_P = 100;

// PZEM-004T AC meters (Config.Zigbee.Pzem endpoints): Electrical Measurement (AC) + Metering clusters.
// Invalid / unavailable values (ZCL: the "invalid" value of the attribute's data type): uint16 0xFFFF
// (RMSVoltage, RMSCurrent, ACFrequency), int16 0x8000 (ActivePower), int8 0x80 (PowerFactor),
// uint48 0xFFFFFFFFFFFF (CurrentSummationDelivered). The Z2M converter maps them to null.
static constexpr uint16_t ZCL_INVALID_AC_U16  = 0xFFFF;
static constexpr int16_t  ZCL_INVALID_AC_P    = (int16_t)0x8000;
static constexpr int8_t   ZCL_INVALID_AC_PF   = (int8_t)0x80;
static constexpr uint64_t ZCL_INVALID_ENERGY  = 0xFFFFFFFFFFFFULL;

// Raw units of the AC attributes (the same values are written to the endpoints' multiplier/divisor attributes,
// used for the reporting thresholds and by the converter): voltage 0.1 V, current 10 mA (uint16 range 655 A, the PZEM
// measures at most 100 A), power 1 W (int16 range 32.7 kW, the PZEM measures at most 23 kW), frequency 0.1 Hz,
// power factor in percent (int8), energy in Wh with the Metering divisor 1000 (= kWh).
static constexpr uint16_t ZCL_AC_DIV_V = 10;
static constexpr uint16_t ZCL_AC_DIV_I = 100;
static constexpr uint16_t ZCL_AC_DIV_P = 1;
static constexpr uint16_t ZCL_AC_DIV_F = 10;
static constexpr uint16_t ZCL_AC_MUL   = 1;          // all AC multipliers
static constexpr uint32_t ZCL_METER_MUL   = 1;       // Metering Multiplier (uint24)
static constexpr uint32_t ZCL_METER_DIV_E = 1000;    // Metering Divisor (uint24): raw Wh / 1000 = kWh
static constexpr uint8_t  ZCL_METER_FORMAT = 0x3B;   // SummationFormatting: 7 digits left, 3 digits right of the decimal point

// Diagnostics on the board endpoint (EP 0x01), see PLAN.md 4.8:
//  - standard Binary Input cluster (0x000F): PresentValue = 1 when any sensor/bus fault is active,
//    StatusFlags FAULT bit follows it
//  - manufacturer-specific cluster ZB_DIAG_CLUSTER_ID, attribute ZB_DIAG_ATTR_FAULT_MASK (bitmap32):
//    health_zb_mask() (sensor bits 0..15, bus bits 16..23; bit map in health.h)
static constexpr uint16_t ZB_DIAG_CLUSTER_ID      = 0xFC11;
static constexpr uint16_t ZB_DIAG_ATTR_FAULT_MASK = 0x0000;
//  - ZB_DIAG_ATTR_UPTIME (uint32, read-only, reportable): seconds since boot. 0xFFFFFFFF is the ZCL "invalid" value of
//    uint32, so the counter saturates at ZB_UPTIME_MAX (0xFFFFFFFE, ~136 years) instead of wrapping to 0.
static constexpr uint16_t ZB_DIAG_ATTR_UPTIME     = 0x0001;
static constexpr uint32_t ZB_UPTIME_MAX           = 0xFFFFFFFEu;
// Microseconds since boot (esp_timer_get_time(), int64: no overflow in practice) -> saturating uint32 seconds.
static inline uint32_t zb_uptime_from_us(int64_t us) {
    if (us <= 0) return 0;
    const int64_t s = us / 1000000LL;
    return (s >= (int64_t)ZB_UPTIME_MAX) ? ZB_UPTIME_MAX : (uint32_t)s;
}
//  - ZB_DIAG_ATTR_RESET_REASON (enum8, read-only, reportable): esp_reset_reason_t of the last boot (0 unknown, 1 power-on,
//    2 external pin, 3 esp_restart(), 4 panic, 5 interrupt WDT, 6 task WDT, 7 other WDT, 8 deep sleep, 9 brownout, 10 SDIO,
//    11 USB, 12 JTAG, 13 eFuse, 14 power glitch, 15 CPU lockup). 0xFF = not published yet (initial value); it is written once
//    after the start, which is reported (the converter maps the numbers to names).
static constexpr uint16_t ZB_DIAG_ATTR_RESET_REASON = 0x0002;
static constexpr uint8_t  ZB_RESET_REASON_UNSET     = 0xFF;
// Control cluster on each PZEM endpoint (manufacturer-specific, separate from the diagnostics cluster above):
// attribute ZB_CTRL_ATTR_ENERGY_RESET (uint8, read/write): writing 1 resets the module's energy counter
// (see Config.Sensor.Pzem.EnergyReset), 0 is ignored; the firmware sets the attribute back to 0 after the request was
// handled. Not reportable, not a standard ZCL feature.
static constexpr uint16_t ZB_CTRL_CLUSTER_ID        = 0xFC12;
static constexpr uint16_t ZB_CTRL_ATTR_ENERGY_RESET = 0x0000;
