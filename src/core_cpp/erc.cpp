#include "erc.hpp"

#include <cstdio>

namespace vtrace {

namespace {

std::string fmt_v(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4g", v);
    return std::string(buf);
}

std::string fmt_ma(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", v);
    return std::string(buf);
}

std::string fmt_w(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", v);
    return std::string(buf);
}

const PinDef* lookup_pin(const PartsDb& db, const NetlistComp& c,
                         const std::string& pin_name) {
    if (c.part_name.empty()) {
        return nullptr;
    }
    const PartDef* part = db.find(c.part_name);
    if (part == nullptr) {
        return nullptr;
    }
    for (const PinDef& p : part->pins) {
        if (p.name == pin_name) {
            return &p;
        }
    }
    return nullptr;
}

ErcDiagnostic make_diag(ErcSeverity severity, const char* rule,
                        const std::string& message, int line,
                        const std::string& ref, const std::string& pin,
                        const std::string& datasheet_ref) {
    ErcDiagnostic d;
    d.severity = severity;
    d.rule = rule;
    d.message = message;
    d.line = line;
    d.ref = ref;
    d.pin = pin;
    d.datasheet_ref = datasheet_ref;
    return d;
}

}  /* namespace */

void vt_run_erc(const Netlist& nl, const PartsDb& db, const ErcContext& ctx,
                std::vector<ErcDiagnostic>& out) {
    out.clear();

    std::map<std::string, double> voltage = nl.rails;
    for (const auto& kv : ctx.net_voltage) {
        voltage[kv.first] = kv.second;
    }

    for (const NetlistShort& s : nl.shorts) {
        out.push_back(make_diag(ErcSeverity::Error, "shorted_rail",
                                "net " + s.net_a + " shorted to " + s.net_b,
                                s.line, "", "", ""));
    }

    if (!nl.has_gnd && !nl.comps.empty()) {
        out.push_back(make_diag(ErcSeverity::Error, "missing_gnd",
                                "no GND net in circuit", nl.circuit_line,
                                "", "", ""));
    }

    /* Voltage limits and logic-level checks per net. */
    for (const std::string& net : nl.nets) {
        std::vector<const NetlistPin*> pins = vt_netlist_pins_on(nl, net);
        double v = 0.0;
        bool has_v = false;
        auto vit = voltage.find(net);
        if (vit != voltage.end()) {
            v = vit->second;
            has_v = true;
        }

        std::vector<std::pair<const NetlistPin*, double> > drivers;
        std::vector<std::pair<const NetlistPin*, double> > receivers;

        for (const NetlistPin* p : pins) {
            const NetlistComp* c = vt_netlist_find_comp(nl, p->ref);
            if (c == nullptr) {
                continue;
            }
            const PinDef* pd = lookup_pin(db, *c, p->pin);
            if (pd == nullptr) {
                continue;
            }
            if (has_v) {
                if (pd->abs_max_v > 0.0 && v > pd->abs_max_v) {
                    std::string msg = "net " + net + " at " + fmt_v(v) +
                                      " V exceeds " + p->ref + "." + p->pin +
                                      " abs max " + fmt_v(pd->abs_max_v) + " V";
                    out.push_back(make_diag(ErcSeverity::Error, "overvoltage",
                                            msg, p->line, p->ref, p->pin,
                                            pd->datasheet_ref));
                }
                if (pd->abs_min_v != 0.0 && v < pd->abs_min_v) {
                    std::string msg = "net " + net + " at " + fmt_v(v) +
                                      " V below " + p->ref + "." + p->pin +
                                      " abs min " + fmt_v(pd->abs_min_v) + " V";
                    out.push_back(make_diag(ErcSeverity::Error, "undervoltage",
                                            msg, p->line, p->ref, p->pin,
                                            pd->datasheet_ref));
                }
            }
            if (pd->type == PinType::Output && pd->voh_v > 0.0) {
                drivers.push_back(std::make_pair(p, pd->voh_v));
            }
            if (pd->type == PinType::Input && pd->vih_v > 0.0) {
                receivers.push_back(std::make_pair(p, pd->vih_v));
            }
        }

        for (const auto& drv : drivers) {
            for (const auto& rcv : receivers) {
                if (drv.first->ref == rcv.first->ref) {
                    continue;
                }
                if (drv.second < rcv.second) {
                    std::string msg = drv.first->ref + "." + drv.first->pin +
                                      " drives " + fmt_v(drv.second) + " V into " +
                                      rcv.first->ref + "." + rcv.first->pin +
                                      " requiring VIH " + fmt_v(rcv.second) + " V";
                    out.push_back(make_diag(ErcSeverity::Error, "logic_mismatch",
                                            msg, rcv.first->line, rcv.first->ref,
                                            rcv.first->pin, ""));
                }
            }
        }
    }

    /* Power and current overloads from simulation results. */
    for (const NetlistComp& c : nl.comps) {
        if (c.part_name.empty()) {
            continue;
        }
        const PartDef* part = db.find(c.part_name);
        if (part == nullptr) {
            continue;
        }
        if (part->max_power_w > 0.0) {
            auto it = ctx.component_power_w.find(c.ref);
            if (it != ctx.component_power_w.end() && it->second > part->max_power_w) {
                std::string msg = c.ref + " dissipates " + fmt_w(it->second) +
                                  " W, max " + fmt_w(part->max_power_w) + " W";
                out.push_back(make_diag(ErcSeverity::Error, "power_overload",
                                        msg, c.decl_line, c.ref, "",
                                        c.part_name + " datasheet: max power " +
                                        fmt_w(part->max_power_w) + " W"));
            }
        }
        for (const NetlistPin& p : nl.pins) {
            if (p.ref != c.ref) {
                continue;
            }
            const PinDef* pd = lookup_pin(db, c, p.pin);
            if (pd == nullptr || pd->max_current_ma <= 0.0) {
                continue;
            }
            auto it = ctx.pin_current_ma.find(p.ref + "." + p.pin);
            if (it != ctx.pin_current_ma.end() && it->second > pd->max_current_ma) {
                std::string msg = p.ref + "." + p.pin + " carries " + fmt_ma(it->second) +
                                  " mA, max " + fmt_ma(pd->max_current_ma) + " mA";
                out.push_back(make_diag(ErcSeverity::Error, "current_overload",
                                        msg, p.line, p.ref, p.pin,
                                        pd->datasheet_ref));
            }
        }
    }

    /* Decoupling: every pin that needs it must have a capacitor to GND on
       its net. */
    if (nl.has_gnd) {
        for (const NetlistComp& c : nl.comps) {
            if (c.part_name.empty()) {
                continue;
            }
            const PartDef* part = db.find(c.part_name);
            if (part == nullptr) {
                continue;
            }
            for (const PinDef& pd : part->pins) {
                if (!pd.needs_decoupling) {
                    continue;
                }
                const NetlistPin* att = nullptr;
                for (const NetlistPin& p : nl.pins) {
                    if (p.ref == c.ref && p.pin == pd.name) {
                        att = &p;
                    }
                }
                if (att == nullptr) {
                    continue;
                }
                bool decoupled = false;
                for (const NetlistComp& cc : nl.comps) {
                    if (cc.category != "capacitor") {
                        continue;
                    }
                    if ((cc.net_a == att->net && cc.net_b == nl.gnd_net) ||
                        (cc.net_b == att->net && cc.net_a == nl.gnd_net)) {
                        decoupled = true;
                        break;
                    }
                }
                if (!decoupled) {
                    std::string msg = c.ref + "." + pd.name + " on net " + att->net +
                                      " has no decoupling capacitor to " + nl.gnd_net;
                    out.push_back(make_diag(ErcSeverity::Warning, "missing_decoupling",
                                            msg, c.decl_line, c.ref, pd.name,
                                            pd.datasheet_ref));
                }
            }
        }
    }

    /* Pull-ups: open-drain pins need a resistor from their net to a rail. */
    for (const NetlistPin& p : nl.pins) {
        const NetlistComp* c = vt_netlist_find_comp(nl, p.ref);
        if (c == nullptr) {
            continue;
        }
        const PinDef* pd = lookup_pin(db, *c, p.pin);
        if (pd == nullptr || pd->type != PinType::OpenDrain) {
            continue;
        }
        bool has_pullup = false;
        for (const NetlistComp& cc : nl.comps) {
            if (cc.category != "resistor") {
                continue;
            }
            if (cc.net_a == p.net && nl.rails.count(cc.net_b)) {
                has_pullup = true;
                break;
            }
            if (cc.net_b == p.net && nl.rails.count(cc.net_a)) {
                has_pullup = true;
                break;
            }
        }
        if (!has_pullup) {
            std::string msg = c->ref + "." + pd->name + " on net " + p.net +
                              " is open-drain without a pull-up resistor";
            out.push_back(make_diag(ErcSeverity::Warning, "missing_pullup",
                                    msg, p.line, p.ref, p.pin, pd->datasheet_ref));
        }
    }

    /* Floating inputs on instantiated parts. */
    for (const NetlistComp& c : nl.comps) {
        if (c.part_name.empty()) {
            continue;
        }
        const PartDef* part = db.find(c.part_name);
        if (part == nullptr) {
            continue;
        }
        for (const PinDef& pd : part->pins) {
            if (pd.type != PinType::Input) {
                continue;
            }
            bool connected = false;
            for (const NetlistPin& p : nl.pins) {
                if (p.ref == c.ref && p.pin == pd.name) {
                    connected = true;
                }
            }
            if (!connected) {
                std::string msg = c.ref + "." + pd.name + " is unconnected";
                out.push_back(make_diag(ErcSeverity::Warning, "floating_input",
                                        msg, c.decl_line, c.ref, pd.name,
                                        pd.datasheet_ref));
            }
        }
    }
}

}  /* namespace vtrace */