#include "parts_db.hpp"

#include <algorithm>
#include <cctype>

namespace vtrace {

namespace {

PinDef pin(const char* name, PinType type, double abs_max_v, double abs_min_v,
           double vih_v, double voh_v, double max_current_ma,
           bool needs_decoupling, const char* datasheet_ref) {
    PinDef p;
    p.name = name;
    p.type = type;
    p.abs_max_v = abs_max_v;
    p.abs_min_v = abs_min_v;
    p.vih_v = vih_v;
    p.voh_v = voh_v;
    p.max_current_ma = max_current_ma;
    p.needs_decoupling = needs_decoupling;
    p.datasheet_ref = datasheet_ref;
    return p;
}

PartDef part(const char* name, const char* category, double max_power_w,
             std::vector<PinDef> pins) {
    PartDef p;
    p.name = name;
    p.category = category;
    p.max_power_w = max_power_w;
    p.pins = std::move(pins);
    return p;
}

}  /* namespace */

PartsDb::PartsDb() {
    add(part("AMS1117-3.3", "ic", 1.0, {
        pin("VIN", PinType::Power, 15.0, 0.0, 0.0, 0.0, 1000.0, true,
            "AMS1117-3.3 datasheet: input absolute max 15 V, 1 A"),
        pin("VOUT", PinType::Power, 15.0, 0.0, 0.0, 0.0, 1000.0, true,
            "AMS1117-3.3 datasheet: output 1 A, output capacitor required"),
        pin("GND", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "AMS1117-3.3 datasheet: ground"),
    }));

    add(part("MCU_CORTEX_M4", "ic", 0.5, {
        pin("VDD", PinType::Power, 4.0, 0.0, 0.0, 0.0, 0.0, true,
            "MCU_CORTEX_M4 datasheet: VDD absolute max 4.0 V"),
        pin("VSS", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "MCU_CORTEX_M4 datasheet: ground"),
        pin("ADC0", PinType::Analog, 3.3, 0.0, 0.0, 0.0, 0.0, false,
            "MCU_CORTEX_M4 datasheet: ADC input limited to the 3.3 V analog supply"),
        pin("PWM0", PinType::Output, 4.0, 0.0, 0.0, 3.0, 0.0, false,
            "MCU_CORTEX_M4 datasheet: GPIO output VOH min 3.0 V at 3.3 V supply"),
        pin("SDA", PinType::OpenDrain, 4.0, 0.0, 2.0, 0.0, 0.0, false,
            "MCU_CORTEX_M4 datasheet: I2C pin is open-drain, pull-up required"),
        pin("RESET", PinType::Input, 4.0, 0.0, 2.0, 0.0, 0.0, false,
            "MCU_CORTEX_M4 datasheet: RESET input VIH min 2.0 V"),
    }));

    add(part("ESP32-C6-MINI", "ic", 1.0, {
        pin("VDD3V3", PinType::Power, 3.6, 0.0, 0.0, 0.0, 0.0, true,
            "ESP32-C6-MINI datasheet: supply absolute max 3.6 V"),
        pin("GND", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "ESP32-C6-MINI datasheet: ground"),
        pin("EN", PinType::Input, 3.6, 0.0, 0.0, 0.0, 0.0, false,
            "ESP32-C6-MINI datasheet: chip enable input"),
        pin("GPIO2", PinType::Bidirectional, 3.6, 0.0, 0.0, 3.0, 0.0, false,
            "ESP32-C6-MINI datasheet: GPIO VOH min 3.0 V"),
    }));

    add(part("TJA1051T", "ic", 0.5, {
        pin("VCC", PinType::Power, 7.0, 0.0, 0.0, 0.0, 0.0, true,
            "TJA1051T datasheet: V1 absolute max 7 V"),
        pin("GND", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "TJA1051T datasheet: ground"),
        pin("TXD", PinType::Input, 7.0, 0.0, 2.0, 0.0, 0.0, false,
            "TJA1051T datasheet: TXD VIH min 2.0 V"),
        pin("RXD", PinType::Output, 0.0, 0.0, 0.0, 4.5, 0.0, false,
            "TJA1051T datasheet: RXD output high 4.5 V min at 5 V supply"),
        pin("CANH", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "TJA1051T datasheet: CANH bus pin"),
        pin("CANL", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "TJA1051T datasheet: CANL bus pin"),
        pin("S", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "TJA1051T datasheet: slope control input"),
    }));

    add(part("NE555", "ic", 0.5, {
        pin("VCC", PinType::Power, 16.0, 0.0, 0.0, 0.0, 0.0, true,
            "NE555 datasheet: supply absolute max 16 V"),
        pin("GND", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: ground"),
        pin("RESET", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: reset input, tie high when unused"),
        pin("THR", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: threshold input"),
        pin("TRI", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: trigger input"),
        pin("DIS", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: discharge input"),
        pin("OUT", PinType::Output, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "NE555 datasheet: totem-pole output"),
    }));

    add(part("NMOS_2N7002", "mosfet", 0.5, {
        pin("G", PinType::Input, 20.0, -20.0, 0.0, 0.0, 0.0, false,
            "2N7002 datasheet: VGS absolute max +/-20 V"),
        pin("D", PinType::Passive, 60.0, 0.0, 0.0, 0.0, 0.0, false,
            "2N7002 datasheet: VDS absolute max 60 V"),
        pin("S", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "2N7002 datasheet: source"),
    }));

    add(part("OPAMP_LM358", "ic", 0.5, {
        pin("V+", PinType::Power, 32.0, 0.0, 0.0, 0.0, 0.0, true,
            "LM358 datasheet: supply absolute max 32 V"),
        pin("V-", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "LM358 datasheet: negative supply or ground"),
        pin("OUT", PinType::Output, 0.0, 0.0, 0.0, 1.7, 0.0, false,
            "LM358 datasheet: output high swings to about V+ - 1.5 V"),
        pin("IN+", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "LM358 datasheet: non-inverting input"),
        pin("IN-", PinType::Input, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "LM358 datasheet: inverting input"),
    }));

    add(part("LED_RED", "led", 0.1, {
        pin("A", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 20.0, false,
            "LED_RED datasheet: max forward current 20 mA"),
        pin("K", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 20.0, false,
            "LED_RED datasheet: cathode, max forward current 20 mA"),
    }));

    add(part("DIODE_1N4148", "diode", 0.3, {
        pin("A", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 200.0, false,
            "1N4148 datasheet: continuous forward current 200 mA"),
        pin("K", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 200.0, false,
            "1N4148 datasheet: cathode, continuous forward current 200 mA"),
    }));

    add(part("USB_C_16P", "connector", 0.0, {
        pin("VBUS", PinType::Power, 0.0, 0.0, 0.0, 0.0, 3000.0, false,
            "USB-C 16-pin receptacle: VBUS 5 V, 3 A"),
        pin("GND", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: ground"),
        pin("CC1", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: configuration channel 1, 5.1 k pulldown"),
        pin("CC2", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: configuration channel 2, 5.1 k pulldown"),
        pin("DP", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: USB 2.0 data plus"),
        pin("DM", PinType::Bidirectional, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: USB 2.0 data minus"),
        pin("SHIELD", PinType::Ground, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "USB-C 16-pin receptacle: shield, tie to ground"),
    }));

    add(part("RES_0603", "resistor", 0.1, {
        pin("1", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "0603 thick-film resistor: 0.1 W typical"),
        pin("2", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "0603 thick-film resistor: 0.1 W typical"),
    }));

    add(part("CAP_0603", "capacitor", 0.0, {
        pin("1", PinType::Passive, 25.0, 0.0, 0.0, 0.0, 0.0, false,
            "0603 MLCC: 25 V typical rating"),
        pin("2", PinType::Passive, 25.0, 0.0, 0.0, 0.0, 0.0, false,
            "0603 MLCC: 25 V typical rating"),
    }));

    add(part("TEST_POINT", "testpoint", 0.0, {
        pin("W", PinType::Passive, 0.0, 0.0, 0.0, 0.0, 0.0, false,
            "SMD test point pad"),
    }));
}

void PartsDb::add(const PartDef& part_def) {
    parts_.push_back(part_def);
}

const PartDef* PartsDb::find(const std::string& name) const {
    for (const PartDef& p : parts_) {
        if (p.name == name) {
            return &p;
        }
    }
    std::string lower_name = name;
    std::transform(lower_name.begin(), lower_name.end(), lower_name.begin(),
                   [](char c) { return static_cast<char>(std::tolower(c)); });
    for (const PartDef& p : parts_) {
        std::string lower = p.name;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](char c) { return static_cast<char>(std::tolower(c)); });
        if (lower == lower_name) {
            return &p;
        }
    }
    return nullptr;
}

const PinDef* PartsDb::find_pin(const std::string& part_name,
                                const std::string& pin_name) const {
    const PartDef* p = find(part_name);
    if (p == nullptr) {
        return nullptr;
    }
    for (const PinDef& pin_def : p->pins) {
        if (pin_def.name == pin_name) {
            return &pin_def;
        }
    }
    return nullptr;
}

std::vector<std::string> PartsDb::names() const {
    std::vector<std::string> out;
    for (const PartDef& p : parts_) {
        out.push_back(p.name);
    }
    std::sort(out.begin(), out.end());
    return out;
}

}  /* namespace vtrace */