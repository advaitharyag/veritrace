#ifndef VTRACE_CORE_PARTS_DB_HPP
#define VTRACE_CORE_PARTS_DB_HPP

#include <string>
#include <vector>

namespace vtrace {

enum class PinType {
    Power,
    Ground,
    Input,
    Output,
    Bidirectional,
    OpenDrain,
    Analog,
    Passive,
};

struct PinDef {
    std::string name;
    PinType type;
    double abs_max_v;          /* volts; 0 means not checked */
    double abs_min_v;          /* volts; 0 means not checked */
    double vih_v;              /* logic high input threshold; 0 means unspecified */
    double voh_v;              /* logic high output drive; 0 means unspecified */
    double max_current_ma;     /* mA; 0 means not checked */
    bool needs_decoupling;
    std::string datasheet_ref;
};

struct PartDef {
    std::string name;
    std::string category;      /* ic, led, diode, mosfet, connector, resistor, ... */
    double max_power_w;        /* W; 0 means not checked */
    std::vector<PinDef> pins;
};

/* Built-in verified component library. Ratings come from the published
   datasheets of each part; datasheet_ref carries the citation ERC reports. */
class PartsDb {
public:
    PartsDb();

    const PartDef* find(const std::string& name) const;
    const PinDef* find_pin(const std::string& part_name, const std::string& pin_name) const;
    std::vector<std::string> names() const;

private:
    void add(const PartDef& part);
    std::vector<PartDef> parts_;
};

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_PARTS_DB_HPP */