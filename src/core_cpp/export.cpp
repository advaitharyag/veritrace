#include "export.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace vtrace {

namespace {

/* ---------------- shared helpers ---------------- */

uint64_t fnv1a(const std::string& s) {
    uint64_t h = 1469598103934665603ULL;
    for (unsigned char c : s) {
        h ^= (uint64_t)c;
        h *= 1099511628211ULL;
    }
    return h;
}

/* Deterministic RFC 4122 shaped identifier derived from a seed string. */
std::string uuid_for(const std::string& seed) {
    uint64_t a = fnv1a(seed);
    uint64_t b = fnv1a(seed + "\x1fvtrace");
    char hex[33];
    std::snprintf(hex, sizeof(hex), "%016llx%016llx",
                  (unsigned long long)a, (unsigned long long)b);
    std::string s(hex);
    return s.substr(0, 8) + "-" + s.substr(8, 4) + "-" + s.substr(12, 4) +
           "-" + s.substr(16, 4) + "-" + s.substr(20, 12);
}

std::string knum(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    std::string s(buf);
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') {
            s.pop_back();
        }
        if (!s.empty() && s.back() == '.') {
            s.pop_back();
        }
    }
    if (s == "-0") {
        s = "0";
    }
    return s;
}

std::string csv_num(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", v);
    return buf;
}

std::string quote(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') {
            out += '\\';
        }
        out += c;
    }
    out += '"';
    return out;
}

std::string csv_field(const std::string& s) {
    if (s.find(',') == std::string::npos && s.find('"') == std::string::npos) {
        return s;
    }
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') {
            out += '"';
        }
        out += c;
    }
    out += '"';
    return out;
}

/* MATLAB readtable friendly column name fragment. */
std::string col_name(const std::string& net) {
    std::string out;
    for (char c : net) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '_') {
            out += c;
        } else {
            out += '_';
        }
    }
    if (out.empty()) {
        out = "net";
    }
    return out;
}

bool write_file(const std::string& path, const std::string& content,
                std::string& err) {
    std::filesystem::path p(path);
    std::error_code ec;
    if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path(), ec);
        if (ec) {
            err = "cannot create directory " + p.parent_path().string();
            return false;
        }
    }
    std::ofstream f(path, std::ios::binary);
    if (!f) {
        err = "cannot open " + path + " for writing";
        return false;
    }
    f.write(content.data(), (std::streamsize)content.size());
    if (!f) {
        err = "write failed for " + path;
        return false;
    }
    return true;
}

bool read_file(const std::string& path, std::string& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        err = "cannot read " + path;
        return false;
    }
    std::ostringstream os;
    os << f.rdbuf();
    out = os.str();
    return true;
}

struct NetTable {
    std::vector<std::string> names;   /* index 0 is the unconnected net */
    std::map<std::string, int> ids;

    NetTable() { names.push_back(""); }

    int intern(const std::string& n) {
        if (n.empty()) {
            return 0;
        }
        auto it = ids.find(n);
        if (it != ids.end()) {
            return it->second;
        }
        int id = (int)names.size();
        names.push_back(n);
        ids[n] = id;
        return id;
    }
};

NetTable build_net_table(const ParseResult& parsed, const Netlist& nl,
                         const PcbBoard& board) {
    (void)parsed;
    NetTable t;
    for (const std::string& n : nl.nets) {
        t.intern(n);
    }
    for (const auto& kv : nl.rails) {
        t.intern(kv.first);
    }
    for (const PcbPlane& pl : board.planes) {
        t.intern(pl.net);
    }
    for (const PcbFootprint& fp : board.footprints) {
        for (const PcbPad& pad : fp.pads) {
            t.intern(pad.net);
        }
    }
    for (const PcbTrack& tr : board.tracks) {
        t.intern(tr.net);
    }
    for (const PcbVia& v : board.vias) {
        t.intern(v.net);
    }
    return t;
}

std::string kicad_footprint_name(const PcbFootprint& fp) {
    const std::string& pkg = fp.package;
    if (fp.category == "resistor" &&
        (pkg == "0402" || pkg == "0603" || pkg == "0805" || pkg == "1206")) {
        return "Resistor_SMD:R_" + pkg;
    }
    if (fp.category == "capacitor" &&
        (pkg == "0402" || pkg == "0603" || pkg == "0805" || pkg == "1206")) {
        return "Capacitor_SMD:C_" + pkg;
    }
    if (fp.category == "inductor" &&
        (pkg == "0402" || pkg == "0603" || pkg == "0805" || pkg == "1206")) {
        return "Inductor_SMD:L_" + pkg;
    }
    if (fp.category == "led" &&
        (pkg == "0402" || pkg == "0603" || pkg == "0805" || pkg == "1206")) {
        return "LED_SMD:LED_" + pkg;
    }
    if (pkg == "SOD-123") {
        return "Diode_SMD:D_SOD-123";
    }
    if (pkg == "SOT-23") {
        return "Package_TO_SOT_SMD:SOT-23";
    }
    if (pkg == "SOT-223") {
        return "Package_TO_SOT_SMD:SOT-223";
    }
    if (pkg == "SOIC-8") {
        return "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm";
    }
    if (pkg == "LQFP-64") {
        return "Package_QFP:LQFP-64_10x10mm_P0.5mm";
    }
    if (pkg == "ESP32-MODULE") {
        return "RF_Module:ESP32-C6-MINI-1";
    }
    if (pkg == "USB-C") {
        return "Connector_USB:USB_C_Receptacle_USB2.0_16P";
    }
    if (pkg == "TP") {
        return "TestPoint:TestPoint_Pad_D1.0mm";
    }
    return "Package_SMD:" + pkg;
}

/* ---------------- KiCad PCB ---------------- */

std::string gen_kicad_pcb(const PcbBoard& board, const ParseResult& parsed,
                          const Netlist& nl, const std::string& project) {
    NetTable nets = build_net_table(parsed, nl, board);
    std::ostringstream os;
    os << "(kicad_pcb (version 20241229) (generator \"vtrace\") "
          "(generator_version \"1.0\")\n";
    os << "\t(general\n\t\t(thickness " << knum(board.stackup.thickness_m * 1000.0)
       << ")\n\t\t(legacy_teardrops no)\n\t)\n";
    os << "\t(paper \"A4\")\n";
    os << "\t(title_block\n\t\t(title " << quote(project) << ")\n"
       << "\t\t(comment 1 \"Generated by VeriTrace\")\n\t)\n";
    os << "\t(layers\n";
    os << "\t\t(0 \"F.Cu\" signal)\n";
    if (board.stackup.copper_layers >= 4) {
        os << "\t\t(1 \"In1.Cu\" signal)\n";
        os << "\t\t(2 \"In2.Cu\" signal)\n";
    }
    os << "\t\t(31 \"B.Cu\" signal)\n";
    os << "\t\t(36 \"B.SilkS\" user \"B.Silkscreen\")\n";
    os << "\t\t(37 \"F.SilkS\" user \"F.Silkscreen\")\n";
    os << "\t\t(44 \"Edge.Cuts\" user)\n";
    os << "\t)\n";
    os << "\t(setup\n\t\t(pad_to_mask_clearance 0.05)\n\t)\n";
    os << "\t(net 0 \"\")\n";
    for (size_t i = 1; i < nets.names.size(); i++) {
        os << "\t(net " << i << " " << quote(nets.names[i]) << ")\n";
    }

    for (const PcbFootprint& fp : board.footprints) {
        double x = fp.x_m * 1000.0;
        double y = fp.y_m * 1000.0;
        os << "\t(footprint " << quote(kicad_footprint_name(fp)) << "\n";
        os << "\t\t(layer \"F.Cu\")\n";
        os << "\t\t(uuid " << quote(uuid_for("fp:" + fp.ref)) << ")\n";
        os << "\t\t(at " << knum(x) << " " << knum(y) << " "
           << knum(fp.rot_deg) << ")\n";
        os << "\t\t(property \"Reference\" " << quote(fp.ref) << "\n";
        os << "\t\t\t(at " << knum(x) << " "
           << knum(y - fp.body_h_m * 500.0 - 1.2) << " 0)\n";
        os << "\t\t\t(layer \"F.SilkS\")\n";
        os << "\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n";
        os << "\t\t)\n";
        os << "\t\t(property \"Value\" " << quote(fp.value_text) << "\n";
        os << "\t\t\t(at " << knum(x) << " "
           << knum(y + fp.body_h_m * 500.0 + 1.2) << " 0)\n";
        os << "\t\t\t(layer \"F.Fab\")\n";
        os << "\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n";
        os << "\t\t)\n";
        os << "\t\t(property \"Footprint\" "
           << quote(kicad_footprint_name(fp)) << "\n";
        os << "\t\t\t(at " << knum(x) << " " << knum(y) << " 0)\n";
        os << "\t\t\t(layer \"F.Fab\")\n";
        os << "\t\t\t(effects (font (size 1 1) (thickness 0.15)) (hide yes))\n";
        os << "\t\t)\n";
        os << "\t\t(attr smd)\n";
        for (size_t p = 0; p < fp.pads.size(); p++) {
            const PcbPad& pad = fp.pads[p];
            int nid = nets.intern(pad.net);
            os << "\t\t(pad " << quote(pad.pin) << " smd "
               << (pad.round ? "circle" : "rect") << "\n";
            os << "\t\t\t(at " << knum(pad.dx_m * 1000.0) << " "
               << knum(pad.dy_m * 1000.0) << " 0)\n";
            os << "\t\t\t(size " << knum(pad.w_m * 1000.0) << " "
               << knum(pad.h_m * 1000.0) << ")\n";
            os << "\t\t\t(layers \"F.Cu\" \"F.Paste\" \"F.Mask\")\n";
            os << "\t\t\t(net " << nid << " " << quote(nets.names[nid])
               << ")\n";
            os << "\t\t\t(uuid "
               << quote(uuid_for("pad:" + fp.ref + ":" + pad.pin + ":" +
                                 std::to_string(p)))
               << ")\n";
            os << "\t\t)\n";
        }
        os << "\t)\n";
    }

    int seg_no = 0;
    for (const PcbTrack& tr : board.tracks) {
        int nid = nets.intern(tr.net);
        for (size_t i = 0; i + 1 < tr.points.size(); i++) {
            os << "\t(segment (start " << knum(tr.points[i].x * 1000.0) << " "
               << knum(tr.points[i].y * 1000.0) << ") (end "
               << knum(tr.points[i + 1].x * 1000.0) << " "
               << knum(tr.points[i + 1].y * 1000.0) << ") (width "
               << knum(tr.width_m * 1000.0) << ") (layer "
               << quote(pcb_layer_name(tr.layer)) << ") (net " << nid
               << ") (uuid " << quote(uuid_for("seg:" + std::to_string(seg_no)))
               << "))\n";
            seg_no++;
        }
    }
    int via_no = 0;
    for (const PcbVia& v : board.vias) {
        int nid = nets.intern(v.net);
        os << "\t(via (at " << knum(v.x_m * 1000.0) << " "
           << knum(v.y_m * 1000.0) << ") (size " << knum(v.d_m * 1000.0)
           << ") (drill " << knum(v.drill_m * 1000.0)
           << ") (layers \"F.Cu\" \"B.Cu\") (net " << nid << ") (uuid "
           << quote(uuid_for("via:" + std::to_string(via_no))) << "))\n";
        via_no++;
    }

    os << "\t(gr_rect (start 0 0) (end " << knum(board.w_m * 1000.0) << " "
       << knum(board.h_m * 1000.0)
       << ") (stroke (width 0.1) (type default)) (fill no) (layer "
          "\"Edge.Cuts\") (uuid "
       << quote(uuid_for("edge")) << "))\n";

    int zone_no = 0;
    for (const PcbPlane& pl : board.planes) {
        int nid = nets.intern(pl.net);
        os << "\t(zone (net " << nid << ") (net_name " << quote(pl.net)
           << ") (layer " << quote(pcb_layer_name(pl.layer)) << ") (uuid "
           << quote(uuid_for("plane:" + std::to_string(zone_no))) << ")\n";
        os << "\t\t(hatch edge 0.5)\n";
        os << "\t\t(connect_pads (clearance 0))\n";
        os << "\t\t(min_thickness 0.25)\n";
        os << "\t\t(filled_areas_thickness no)\n";
        os << "\t\t(fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5))\n";
        os << "\t\t(polygon (pts (xy 0 0) (xy " << knum(board.w_m * 1000.0)
           << " 0) (xy " << knum(board.w_m * 1000.0) << " "
           << knum(board.h_m * 1000.0) << ") (xy 0 "
           << knum(board.h_m * 1000.0) << ")))\n";
        os << "\t)\n";
        zone_no++;
    }
    for (const PcbKeepout& k : board.keepouts) {
        double x0 = k.rect.x * 1000.0;
        double y0 = k.rect.y * 1000.0;
        double x1 = (k.rect.x + k.rect.w) * 1000.0;
        double y1 = (k.rect.y + k.rect.h) * 1000.0;
        os << "\t(zone (net 0) (net_name \"\") (layer "
           << quote(pcb_layer_name(k.layer)) << ") (uuid "
           << quote(uuid_for("keepout:" + k.name)) << ")\n";
        os << "\t\t(name " << quote(k.name) << ")\n";
        os << "\t\t(hatch edge 0.5)\n";
        os << "\t\t(keepout (tracks not_allowed) (vias not_allowed) (pads "
              "allowed) (copperpour not_allowed) (footprints allowed))\n";
        os << "\t\t(polygon (pts (xy " << knum(x0) << " " << knum(y0)
           << ") (xy " << knum(x1) << " " << knum(y0) << ") (xy " << knum(x1)
           << " " << knum(y1) << ") (xy " << knum(x0) << " " << knum(y1)
           << ")))\n";
        os << "\t)\n";
    }
    os << ")\n";
    return os.str();
}

/* ---------------- KiCad schematic ---------------- */

struct SymPin {
    std::string name;
    std::string number;
    std::string type;   /* KiCad electrical type */
    bool left;
    double px;   /* library coordinates, y up */
    double py;
};

struct SymDef {
    std::string key;        /* library symbol name after vtrace: */
    std::string ref_prefix; /* R, C, L, U */
    std::vector<SymPin> pins;
    double half_w;
    double half_h;
};

std::string ref_prefix_for(const PcbFootprint& fp) {
    if (fp.category == "resistor") {
        return "R";
    }
    if (fp.category == "capacitor") {
        return "C";
    }
    if (fp.category == "inductor") {
        return "L";
    }
    if (fp.category == "led") {
        return "D";
    }
    if (fp.category == "diode") {
        return "D";
    }
    if (fp.category == "mosfet") {
        return "Q";
    }
    if (fp.category == "testpoint") {
        return "TP";
    }
    return "U";
}

const char* kicad_pin_type(const PartsDb& db, const PcbFootprint& fp,
                           const std::string& pin) {
    if (fp.category == "resistor" || fp.category == "capacitor" ||
        fp.category == "inductor") {
        return "passive";
    }
    const PartDef* part = db.find(fp.part_name);
    if (part != nullptr) {
        for (const PinDef& pd : part->pins) {
            if (pd.name != pin) {
                continue;
            }
            switch (pd.type) {
                case PinType::Power:
                case PinType::Ground: return "power_in";
                case PinType::Input: return "input";
                case PinType::Output: return "output";
                case PinType::Bidirectional: return "bidirectional";
                case PinType::OpenDrain: return "open_collector";
                case PinType::Analog:
                case PinType::Passive: return "passive";
            }
        }
    }
    return "passive";
}

SymDef make_symbol(const PcbFootprint& fp, const PartsDb& db) {
    SymDef s;
    s.key = fp.part_name;
    s.ref_prefix = ref_prefix_for(fp);
    std::vector<std::string> names;
    for (const PcbPad& pad : fp.pads) {
        names.push_back(pad.pin);
    }
    if (names.empty()) {
        names.push_back("1");
    }
    size_t n = names.size();
    size_t left = (n + 1) / 2;
    size_t right = n - left;
    size_t rows = std::max(left, right);
    s.half_w = 5.08;
    s.half_h = std::max(2.54, (double)rows * 1.27 + 1.27);
    for (size_t i = 0; i < left; i++) {
        SymPin sp;
        sp.name = names[i];
        sp.number = names[i];
        sp.type = kicad_pin_type(db, fp, names[i]);
        sp.left = true;
        sp.px = -(s.half_w + 2.54);
        sp.py = ((double)(left - 1) * 0.5 - (double)i) * 2.54;
        s.pins.push_back(sp);
    }
    for (size_t j = 0; j < right; j++) {
        SymPin sp;
        sp.name = names[left + j];
        sp.number = names[left + j];
        sp.type = kicad_pin_type(db, fp, names[left + j]);
        sp.left = false;
        sp.px = s.half_w + 2.54;
        sp.py = ((double)(right - 1) * 0.5 - (double)j) * 2.54;
        s.pins.push_back(sp);
    }
    return s;
}

std::string gen_kicad_sch(const PcbBoard& board, const PartsDb& db,
                          const std::string& project) {
    std::string root_uuid = uuid_for("sch:" + project);

    size_t count = board.footprints.size();
    int cols = 3;
    int rows = (int)((count + 2) / 3);
    std::string paper = "A3";
    if (rows > 4) {
        cols = 4;
        rows = (int)((count + 3) / 4);
        paper = rows <= 7 ? "A2" : "A1";
    }
    (void)rows;

    std::ostringstream os;
    os << "(kicad_sch (version 20250114) (generator \"vtrace\") "
          "(generator_version \"1.0\")\n";
    os << "\t(uuid " << quote(root_uuid) << ")\n";
    os << "\t(paper " << quote(paper) << ")\n";
    os << "\t(title_block\n\t\t(title " << quote(project) << ")\n"
       << "\t\t(comment 1 \"Generated by VeriTrace\")\n\t)\n";

    std::vector<SymDef> symbols;
    std::map<std::string, size_t> symbol_index;
    std::vector<const PcbFootprint*> comps;
    for (const PcbFootprint& fp : board.footprints) {
        comps.push_back(&fp);
        SymDef sd = make_symbol(fp, db);
        if (!symbol_index.count(sd.key)) {
            symbol_index[sd.key] = symbols.size();
            symbols.push_back(sd);
        }
    }

    os << "\t(lib_symbols\n";
    for (const SymDef& sd : symbols) {
        os << "\t\t(symbol " << quote("vtrace:" + sd.key) << "\n";
        os << "\t\t\t(pin_names (offset 0.254))\n";
        os << "\t\t\t(exclude_from_sim no)\n";
        os << "\t\t\t(in_bom yes)\n";
        os << "\t\t\t(on_board yes)\n";
        os << "\t\t\t(property \"Reference\" " << quote(sd.ref_prefix)
           << " (at 0 0 0) (effects (font (size 1.27 1.27))))\n";
        os << "\t\t\t(property \"Value\" " << quote(sd.key)
           << " (at 0 0 0) (effects (font (size 1.27 1.27))))\n";
        os << "\t\t\t(property \"Footprint\" \"\" (at 0 0 0) (effects (font "
              "(size 1.27 1.27)) (hide yes)))\n";
        os << "\t\t\t(property \"Datasheet\" \"\" (at 0 0 0) (effects (font "
              "(size 1.27 1.27)) (hide yes)))\n";
        os << "\t\t\t(symbol " << quote(sd.key + "_0_1") << "\n";
        os << "\t\t\t\t(rectangle (start " << knum(-sd.half_w) << " "
           << knum(sd.half_h) << ") (end " << knum(sd.half_w) << " "
           << knum(-sd.half_h) << ")\n";
        os << "\t\t\t\t\t(stroke (width 0.254) (type default))\n";
        os << "\t\t\t\t\t(fill (type background))\n\t\t\t\t)\n\t\t\t)\n";
        os << "\t\t\t(symbol " << quote(sd.key + "_1_1") << "\n";
        for (const SymPin& sp : sd.pins) {
            os << "\t\t\t\t(pin " << sp.type << " line (at " << knum(sp.px)
               << " " << knum(sp.py) << " " << (sp.left ? "0" : "180")
               << ") (length 2.54)\n";
            os << "\t\t\t\t\t(name " << quote(sp.name)
               << " (effects (font (size 1.27 1.27))))\n";
            os << "\t\t\t\t\t(number " << quote(sp.number)
               << " (effects (font (size 1.27 1.27))))\n";
            os << "\t\t\t\t)\n";
        }
        os << "\t\t\t)\n";
        os << "\t\t)\n";
    }
    os << "\t)\n";

    int wire_no = 0;
    for (size_t k = 0; k < count; k++) {
        const PcbFootprint& fp = *comps[k];
        SymDef sd = make_symbol(fp, db);
        int col = (int)(k % (size_t)cols);
        int row = (int)(k / (size_t)cols);
        double sx = (cols == 3 ? 75.0 : 90.0) + (double)col * (cols == 3 ? 130.0 : 135.0);
        double sy = 50.0 + (double)row * 55.0;
        os << "\t(symbol\n";
        os << "\t\t(lib_id " << quote("vtrace:" + sd.key) << ")\n";
        os << "\t\t(at " << knum(sx) << " " << knum(sy) << " 0)\n";
        os << "\t\t(unit 1)\n";
        os << "\t\t(exclude_from_sim no)\n";
        os << "\t\t(in_bom yes)\n";
        os << "\t\t(on_board yes)\n";
        os << "\t\t(dnp no)\n";
        os << "\t\t(uuid " << quote(uuid_for("schsym:" + fp.ref)) << ")\n";
        os << "\t\t(property \"Reference\" " << quote(fp.ref) << "\n";
        os << "\t\t\t(at " << knum(sx) << " " << knum(sy - sd.half_h - 3.0)
           << " 0)\n";
        os << "\t\t\t(effects (font (size 1.27 1.27)))\n\t\t)\n";
        os << "\t\t(property \"Value\" " << quote(fp.value_text) << "\n";
        os << "\t\t\t(at " << knum(sx) << " " << knum(sy + sd.half_h + 3.0)
           << " 0)\n";
        os << "\t\t\t(effects (font (size 1.27 1.27)))\n\t\t)\n";
        os << "\t\t(property \"Footprint\" "
           << quote(kicad_footprint_name(fp)) << "\n";
        os << "\t\t\t(at " << knum(sx) << " " << knum(sy) << " 0)\n";
        os << "\t\t\t(effects (font (size 1.27 1.27)) (hide yes))\n\t\t)\n";
        for (const SymPin& sp : sd.pins) {
            os << "\t\t(pin " << quote(sp.number) << " (uuid "
               << quote(uuid_for("pin:" + fp.ref + ":" + sp.number + ":" +
                                 std::to_string(k)))
               << "))\n";
        }
        os << "\t\t(instances\n";
        os << "\t\t\t(project " << quote(project) << "\n";
        os << "\t\t\t\t(path " << quote("/" + root_uuid) << "\n";
        os << "\t\t\t\t\t(reference " << quote(fp.ref) << ") (unit 1)\n";
        os << "\t\t\t\t)\n\t\t\t)\n\t\t)\n";
        os << "\t)\n";

        for (const SymPin& sp : sd.pins) {
            std::string net;
            for (const PcbPad& pad : fp.pads) {
                if (pad.pin == sp.name) {
                    net = pad.net;
                    break;
                }
            }
            if (net.empty()) {
                continue;
            }
            double px = sx + sp.px;
            double py = sy - sp.py;
            double ox = sp.left ? -2.54 : 2.54;
            os << "\t(wire (pts (xy " << knum(px) << " " << knum(py) << ") (xy "
               << knum(px + ox) << " " << knum(py)
               << ")) (stroke (width 0) (type default)) (uuid "
               << quote(uuid_for("wire:" + fp.ref + ":" + sp.number + ":" +
                                 std::to_string(wire_no)))
               << "))\n";
            os << "\t(label " << quote(net) << " (at " << knum(px + ox) << " "
               << knum(py) << " 0)\n";
            os << "\t\t(effects (font (size 1.27 1.27)) (justify "
               << (sp.left ? "right bottom" : "left bottom") << "))\n";
            os << "\t\t(uuid " << quote(uuid_for("label:" + fp.ref + ":" +
                                               sp.number))
               << ")\n\t)\n";
            wire_no++;
        }
    }
    os << "\t(sheet_instances\n\t\t(path \"/\" (page \"1\"))\n\t)\n";
    os << ")\n";
    return os.str();
}

/* ---------------- RS-274X Gerber ---------------- */

struct ApertureTable {
    std::map<std::string, int> codes;
    std::string defs;
    int next_code;

    ApertureTable() : next_code(10) {}

    int get_circle(double d_mm) {
        char key[64];
        std::snprintf(key, sizeof(key), "C%.6f", d_mm);
        auto it = codes.find(key);
        if (it != codes.end()) {
            return it->second;
        }
        int code = next_code++;
        char def[96];
        std::snprintf(def, sizeof(def), "%%ADD%dC,%.6f*%%\n", code, d_mm);
        defs += def;
        codes[key] = code;
        return code;
    }

    int get_rect(double w_mm, double h_mm) {
        char key[96];
        std::snprintf(key, sizeof(key), "R%.6fX%.6f", w_mm, h_mm);
        auto it = codes.find(key);
        if (it != codes.end()) {
            return it->second;
        }
        int code = next_code++;
        char def[128];
        std::snprintf(def, sizeof(def), "%%ADD%dR,%.6fX%.6f*%%\n", code,
                      w_mm, h_mm);
        defs += def;
        codes[key] = code;
        return code;
    }
};

std::string gcoord(double mm) {
    long long n = (long long)std::llround(mm * 1e6);
    long long mag = n < 0 ? -n : n;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%s%09lld", n < 0 ? "-" : "0", mag);
    return buf;
}

void gerber_region(std::string& body, const PcbRect& r, bool dark) {
    body += dark ? "%LPD*%\n" : "%LPC*%\n";
    double x0 = r.x * 1000.0;
    double y0 = r.y * 1000.0;
    double x1 = (r.x + r.w) * 1000.0;
    double y1 = (r.y + r.h) * 1000.0;
    body += "G36*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y0) + "D02*\n";
    body += "X" + gcoord(x1) + "Y" + gcoord(y0) + "D01*\n";
    body += "X" + gcoord(x1) + "Y" + gcoord(y1) + "D01*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y1) + "D01*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y0) + "D01*\n";
    body += "G37*\n";
}

std::string gen_gerber_copper(const PcbBoard& board, PcbLayer layer) {
    ApertureTable ap;
    std::string body;
    for (const PcbPlane& pl : board.planes) {
        if (pl.layer != layer) {
            continue;
        }
        gerber_region(body, PcbRect(0.0, 0.0, board.w_m, board.h_m), true);
        for (const PcbKeepout& k : board.keepouts) {
            if (k.layer == layer) {
                gerber_region(body, k.rect, false);
            }
        }
        body += "%LPD*%\n";
    }
    for (const PcbTrack& tr : board.tracks) {
        if (tr.layer != layer || tr.points.size() < 2) {
            continue;
        }
        int code = ap.get_circle(tr.width_m * 1000.0);
        body += "D" + std::to_string(code) + "*\n";
        body += "X" + gcoord(tr.points[0].x * 1000.0) + "Y" +
                gcoord(tr.points[0].y * 1000.0) + "D02*\n";
        for (size_t i = 1; i < tr.points.size(); i++) {
            body += "X" + gcoord(tr.points[i].x * 1000.0) + "Y" +
                    gcoord(tr.points[i].y * 1000.0) + "D01*\n";
        }
    }
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        for (const PcbPad& pad : fp.pads) {
            if (pad.layer != layer) {
                continue;
            }
            double w_mm = pad.w_m * 1000.0;
            double h_mm = pad.h_m * 1000.0;
            int code =
                pad.round ? ap.get_circle(w_mm) : ap.get_rect(w_mm, h_mm);
            PcbPoint c = vt_pcb_pad_world(fp, pad);
            body += "D" + std::to_string(code) + "*\n";
            body += "X" + gcoord(c.x * 1000.0) + "Y" +
                    gcoord(c.y * 1000.0) + "D03*\n";
        }
    }
    if (layer == PcbLayer::F_Cu || layer == PcbLayer::B_Cu) {
        for (const PcbVia& v : board.vias) {
            int code = ap.get_circle(v.d_m * 1000.0);
            body += "D" + std::to_string(code) + "*\n";
            body += "X" + gcoord(v.x_m * 1000.0) + "Y" +
                    gcoord(v.y_m * 1000.0) + "D03*\n";
        }
    }
    std::string out;
    out += "G04 VeriTrace RS-274X copper " + std::string(pcb_layer_name(layer)) +
           " layer*\n";
    out += "%FSLAX46Y46*%\n";
    out += "%MOMM*%\n";
    out += "%TF.GenerationSoftware,VeriTrace,vtrace,1.0*%\n";
    if (layer == PcbLayer::F_Cu) {
        out += "%TF.FileFunction,Copper,L1,Top*%\n";
    } else if (layer == PcbLayer::B_Cu) {
        out += "%TF.FileFunction,Copper,L" +
               std::to_string(board.stackup.copper_layers) + ",Bot*%\n";
    } else {
        out += "%TF.FileFunction,Copper,L2,Inr*%\n";
    }
    out += "%LPD*%\n";
    out += ap.defs;
    out += body;
    out += "M02*\n";
    return out;
}

std::string gen_gerber_edge(const PcbBoard& board) {
    ApertureTable ap;
    int code = ap.get_circle(0.1);
    double x0 = 0.0;
    double y0 = 0.0;
    double x1 = board.w_m * 1000.0;
    double y1 = board.h_m * 1000.0;
    std::string body;
    body += "D" + std::to_string(code) + "*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y0) + "D02*\n";
    body += "X" + gcoord(x1) + "Y" + gcoord(y0) + "D01*\n";
    body += "X" + gcoord(x1) + "Y" + gcoord(y1) + "D01*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y1) + "D01*\n";
    body += "X" + gcoord(x0) + "Y" + gcoord(y0) + "D01*\n";
    std::string out;
    out += "G04 VeriTrace RS-274X board outline*\n";
    out += "%FSLAX46Y46*%\n";
    out += "%MOMM*%\n";
    out += "%TF.GenerationSoftware,VeriTrace,vtrace,1.0*%\n";
    out += "%TF.FileFunction,Profile,NP*%\n";
    out += "%LPD*%\n";
    out += ap.defs;
    out += body;
    out += "M02*\n";
    return out;
}

/* Stroke font on a 4 x 5 cell grid, glyph height five cells. Each glyph is
   a list of "x1 y1 x2 y2" stroked segments. */
const char* glyph_segments(char c) {
    switch (c) {
        case '0': return "0 0 0 5 0 5 4 5 4 5 4 0 4 0 0 0";
        case '1': return "2 0 2 5 1 4 2 5";
        case '2': return "0 5 4 5 4 5 4 3 4 3 0 3 0 3 0 0 0 0 4 0";
        case '3': return "0 5 4 5 4 5 4 0 4 0 0 0 0 3 4 3";
        case '4': return "0 5 0 3 0 3 4 3 4 5 4 0";
        case '5': return "4 5 0 5 0 5 0 3 0 3 4 3 4 3 4 0 4 0 0 0";
        case '6': return "0 5 4 5 0 5 0 0 0 0 4 0 4 0 4 3 4 3 0 3";
        case '7': return "0 5 4 5 4 5 1 0";
        case '8': return "0 0 0 5 0 5 4 5 4 5 4 0 4 0 0 0 0 3 4 3";
        case '9': return "0 5 4 5 4 5 4 0 4 0 0 0 0 3 4 3 0 5 0 3";
        case 'A': return "0 0 0 5 0 5 4 5 4 5 4 0 0 3 4 3";
        case 'B': return "0 0 0 5 0 5 4 5 4 5 4 3 4 3 0 3 4 3 4 0 4 0 0 0";
        case 'C': return "4 5 0 5 0 5 0 0 0 0 4 0";
        case 'D': return "0 0 0 5 0 5 3 5 3 5 4 4 4 4 4 1 4 1 3 0 3 0 0 0";
        case 'E': return "4 5 0 5 0 5 0 0 0 0 4 0 0 3 3 3";
        case 'F': return "4 5 0 5 0 5 0 0 0 3 3 3";
        case 'G': return "4 5 0 5 0 5 0 0 0 0 4 0 4 0 4 3 4 3 2 3";
        case 'H': return "0 0 0 5 4 0 4 5 0 3 4 3";
        case 'I': return "2 0 2 5 1 0 3 0 1 5 3 5";
        case 'J': return "4 5 4 0 4 0 0 0 0 0 0 2";
        case 'K': return "0 0 0 5 4 5 0 3 0 3 4 0";
        case 'L': return "0 5 0 0 0 0 4 0";
        case 'M': return "0 0 0 5 4 0 4 5 0 5 2 3 2 3 4 5";
        case 'N': return "0 0 0 5 4 0 4 5 0 5 4 0";
        case 'O': return "0 0 0 5 0 5 4 5 4 5 4 0 4 0 0 0";
        case 'P': return "0 0 0 5 0 5 4 5 4 5 4 3 4 3 0 3";
        case 'Q': return "0 0 0 5 0 5 4 5 4 5 4 0 4 0 0 0 2 2 4 0";
        case 'R': return "0 0 0 5 0 5 4 5 4 5 4 3 4 3 0 3 2 3 4 0";
        case 'S': return "4 5 0 5 0 5 0 3 0 3 4 3 4 3 4 0 4 0 0 0";
        case 'T': return "0 5 4 5 2 5 2 0";
        case 'U': return "0 5 0 0 0 0 4 0 4 0 4 5";
        case 'V': return "0 5 2 0 2 0 4 5";
        case 'W': return "0 5 1 0 1 0 2 3 2 3 3 0 3 0 4 5";
        case 'X': return "0 0 4 5 0 5 4 0";
        case 'Y': return "0 5 2 3 2 3 4 5 2 3 2 0";
        case 'Z': return "0 5 4 5 4 5 0 0 0 0 4 0";
        case '-': return "0 3 4 3";
        case '_': return "0 0 4 0";
        case '.': return "2 0 2 1";
        default: return nullptr;
    }
}

void emit_text(std::string& body, const std::string& text, double cx_mm,
               double baseline_mm, double scale_mm, int code) {
    double advance = 6.0 * scale_mm;
    double total = advance * (double)text.size() - 2.0 * scale_mm;
    double x0 = cx_mm - 0.5 * total;
    body += "D" + std::to_string(code) + "*\n";
    for (size_t i = 0; i < text.size(); i++) {
        const char* g = glyph_segments(text[i]);
        if (g == nullptr) {
            continue;
        }
        std::istringstream is(g);
        double x1;
        double y1;
        double x2;
        double y2;
        while (is >> x1 >> y1 >> x2 >> y2) {
            double sx = x0 + (double)i * advance + x1 * scale_mm;
            double sy = baseline_mm - y1 * scale_mm;
            double ex = x0 + (double)i * advance + x2 * scale_mm;
            double ey = baseline_mm - y2 * scale_mm;
            body += "X" + gcoord(sx) + "Y" + gcoord(sy) + "D02*\n";
            body += "X" + gcoord(ex) + "Y" + gcoord(ey) + "D01*\n";
        }
    }
}

std::string gen_gerber_silk(const PcbBoard& board) {
    ApertureTable ap;
    std::string body;
    int stroke = ap.get_circle(0.12);
    int dot = ap.get_circle(0.30);
    int text_ap = ap.get_circle(0.15);
    body += "D" + std::to_string(stroke) + "*\n";
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place || fp.body_w_m <= 0.0 || fp.body_h_m <= 0.0) {
            continue;
        }
        static const double kSx[4] = {-0.5, 0.5, 0.5, -0.5};
        static const double kSy[4] = {-0.5, -0.5, 0.5, 0.5};
        PcbPoint c[4];
        for (int i = 0; i < 4; i++) {
            PcbPoint r = vt_pcb_rotate(
                PcbPoint(kSx[i] * fp.body_w_m, kSy[i] * fp.body_h_m),
                fp.rot_deg);
            c[i] = PcbPoint((fp.x_m + r.x) * 1000.0, (fp.y_m + r.y) * 1000.0);
        }
        body += "X" + gcoord(c[0].x) + "Y" + gcoord(c[0].y) + "D02*\n";
        for (int i = 1; i < 4; i++) {
            body += "X" + gcoord(c[i].x) + "Y" + gcoord(c[i].y) + "D01*\n";
        }
        body += "X" + gcoord(c[0].x) + "Y" + gcoord(c[0].y) + "D01*\n";
    }
    body += "D" + std::to_string(dot) + "*\n";
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place || fp.pads.empty()) {
            continue;
        }
        PcbPoint p1 = vt_pcb_pad_world(fp, fp.pads[0]);
        body += "X" + gcoord(p1.x * 1000.0) + "Y" + gcoord(p1.y * 1000.0) +
                "D03*\n";
    }
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        double cx = fp.x_m * 1000.0;
        double baseline = fp.y_m * 1000.0 - fp.body_h_m * 500.0 - 0.35;
        emit_text(body, fp.ref, cx, baseline, 0.25, text_ap);
    }
    std::string out;
    out += "G04 VeriTrace RS-274X front silkscreen*\n";
    out += "%FSLAX46Y46*%\n";
    out += "%MOMM*%\n";
    out += "%TF.GenerationSoftware,VeriTrace,vtrace,1.0*%\n";
    out += "%TF.FileFunction,Legend,Top*%\n";
    out += "%LPD*%\n";
    out += ap.defs;
    out += body;
    out += "M02*\n";
    return out;
}

/* ---------------- Excellon drill ---------------- */

std::string gen_excellon(const PcbBoard& board, const std::string& project) {
    std::map<long long, int> tools;
    std::vector<double> diameters;
    for (const PcbVia& v : board.vias) {
        long long key = std::llround(v.drill_m * 1e6);
        if (!tools.count(key)) {
            tools[key] = (int)diameters.size() + 1;
            diameters.push_back(v.drill_m * 1000.0);
        }
    }
    std::ostringstream os;
    os << "M48\n";
    os << ";DRILL file " << project << " generated by VeriTrace\n";
    os << ";FORMAT={-:-/ absolute / metric / decimal}\n";
    os << "FMAT,2\n";
    os << "METRIC,TZ\n";
    for (size_t i = 0; i < diameters.size(); i++) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), "T%dC%.3f\n", (int)i + 1,
                      diameters[i]);
        os << buf;
    }
    os << "%\n";
    os << "G90\n";
    os << "G05\n";
    for (size_t i = 0; i < diameters.size(); i++) {
        os << "T" << (i + 1) << "\n";
        for (const PcbVia& v : board.vias) {
            if (tools[std::llround(v.drill_m * 1e6)] != (int)i + 1) {
                continue;
            }
            char buf[64];
            std::snprintf(buf, sizeof(buf), "X%.3fY%.3f\n", v.x_m * 1000.0,
                          v.y_m * 1000.0);
            os << buf;
        }
    }
    os << "T0\n";
    os << "M30\n";
    return os.str();
}

/* ---------------- BOM and CPL ---------------- */

std::string gen_bom(const PcbBoard& board) {
    struct Row {
        std::string value;
        std::string package;
        std::string part;
        std::string category;
        int qty;
        std::vector<std::string> refs;
    };
    std::vector<Row> rows;
    std::map<std::string, size_t> index;
    for (const PcbFootprint& fp : board.footprints) {
        std::string key = fp.value_text + "\x1f" + fp.package + "\x1f" +
                          fp.part_name + "\x1f" + fp.category;
        auto it = index.find(key);
        if (it == index.end()) {
            Row r;
            r.value = fp.value_text;
            r.package = fp.package;
            r.part = fp.part_name;
            r.category = fp.category;
            r.qty = 1;
            r.refs.push_back(fp.ref);
            index[key] = rows.size();
            rows.push_back(r);
        } else {
            rows[it->second].qty++;
            rows[it->second].refs.push_back(fp.ref);
        }
    }
    std::ostringstream os;
    os << "Value,Package,Part,Category,Quantity,References\n";
    for (const Row& r : rows) {
        std::string refs;
        for (size_t i = 0; i < r.refs.size(); i++) {
            if (i > 0) {
                refs += ' ';
            }
            refs += r.refs[i];
        }
        os << csv_field(r.value) << "," << csv_field(r.package) << ","
           << csv_field(r.part) << "," << csv_field(r.category) << "," << r.qty
           << "," << csv_field(refs) << "\n";
    }
    return os.str();
}

std::string gen_cpl(const PcbBoard& board) {
    std::ostringstream os;
    os << "Designator,Mid X,Mid Y,Layer,Rotation\n";
    for (const PcbFootprint& fp : board.footprints) {
        if (!fp.has_place) {
            continue;
        }
        char buf[160];
        std::snprintf(buf, sizeof(buf), "%s,%.3f,%.3f,top,%.1f\n", fp.ref.c_str(),
                      fp.x_m * 1000.0, fp.y_m * 1000.0, fp.rot_deg);
        os << buf;
    }
    return os.str();
}

}  /* namespace */

/* ---------------- public API ---------------- */

bool vt_export_all(const PcbBoard& board, const ParseResult& parsed,
                   const Netlist& nl, const PartsDb& db,
                   const ExportOptions& opts, ExportResult& out,
                   std::string& err) {
    out = ExportResult();
    err.clear();
    std::filesystem::path base =
        std::filesystem::path(opts.out_dir) / opts.project;
    auto emit = [&](const std::string& rel, const std::string& content) {
        std::string path = (base / rel).generic_string();
        if (!write_file(path, content, err)) {
            return false;
        }
        out.files.push_back(path);
        return true;
    };

    if (!emit("pcb/" + opts.project + ".kicad_pcb",
              gen_kicad_pcb(board, parsed, nl, opts.project))) {
        return false;
    }
    if (!emit("pcb/" + opts.project + ".kicad_sch",
              gen_kicad_sch(board, db, opts.project))) {
        return false;
    }
    if (!emit("pcb/gerbers/F.Cu.gtl",
              gen_gerber_copper(board, PcbLayer::F_Cu))) {
        return false;
    }
    if (!emit("pcb/gerbers/B.Cu.gbl",
              gen_gerber_copper(board, PcbLayer::B_Cu))) {
        return false;
    }
    if (!emit("pcb/gerbers/Edge.Cuts.gm1", gen_gerber_edge(board))) {
        return false;
    }
    if (!emit("pcb/gerbers/F.SilkS.gto", gen_gerber_silk(board))) {
        return false;
    }
    if (!emit("pcb/gerbers/" + opts.project + ".drl",
              gen_excellon(board, opts.project))) {
        return false;
    }
    if (!emit("pcb/bom.csv", gen_bom(board))) {
        return false;
    }
    if (!emit("pcb/cpl.csv", gen_cpl(board))) {
        return false;
    }
    if (!opts.matlab_dir.empty()) {
        static const char* kScripts[2] = {"analyze_veritrace.m",
                                          "verify_analytical.m"};
        for (const char* name : kScripts) {
            std::string src =
                (std::filesystem::path(opts.matlab_dir) / name).generic_string();
            std::string content;
            if (!read_file(src, content, err)) {
                return false;
            }
            if (!emit(std::string("matlab/") + name, content)) {
                return false;
            }
        }
    }
    return true;
}

bool vt_export_sim_ac_csv(const std::string& path,
                          const std::vector<double>& freq_hz,
                          const std::vector<std::string>& nets,
                          const std::vector<double>& mag_db,
                          const std::vector<double>& phase_deg,
                          std::string& err) {
    err.clear();
    size_t rows = freq_hz.size();
    if (mag_db.size() != rows * nets.size() ||
        phase_deg.size() != rows * nets.size()) {
        err = "AC export: array sizes do not match frequencies x nets";
        return false;
    }
    if (rows == 0 || nets.empty()) {
        err = "AC export: no frequency points or nets";
        return false;
    }
    std::string content = "freq_hz";
    for (const std::string& n : nets) {
        content += "," + col_name(n) + "_mag_db," + col_name(n) + "_phase_deg";
    }
    content += "\n";
    for (size_t i = 0; i < rows; i++) {
        content += csv_num(freq_hz[i]);
        for (size_t k = 0; k < nets.size(); k++) {
            content += "," + csv_num(mag_db[i * nets.size() + k]);
            content += "," + csv_num(phase_deg[i * nets.size() + k]);
        }
        content += "\n";
    }
    return write_file(path, content, err);
}

bool vt_export_sim_tran_csv(const std::string& path,
                            const std::vector<double>& time_s,
                            const std::vector<std::string>& nets,
                            const std::vector<double>& volts,
                            std::string& err) {
    err.clear();
    size_t rows = time_s.size();
    if (volts.size() != rows * nets.size()) {
        err = "transient export: array sizes do not match samples x nets";
        return false;
    }
    if (rows == 0 || nets.empty()) {
        err = "transient export: no time samples or nets";
        return false;
    }
    std::string content = "time_s";
    for (const std::string& n : nets) {
        content += "," + col_name(n) + "_v";
    }
    content += "\n";
    for (size_t i = 0; i < rows; i++) {
        content += csv_num(time_s[i]);
        for (size_t k = 0; k < nets.size(); k++) {
            content += "," + csv_num(volts[i * nets.size() + k]);
        }
        content += "\n";
    }
    return write_file(path, content, err);
}

bool vt_export_thermal_csv(const std::string& path, const ThermalField& field,
                           std::string& err) {
    err.clear();
    if (field.nx <= 0 || field.ny <= 0 || field.cell_m <= 0.0 ||
        field.temp_c.size() != (size_t)(field.nx * field.ny)) {
        err = "thermal export: inconsistent grid dimensions";
        return false;
    }
    std::string content = "x_m,y_m,temp_c\n";
    for (int iy = 0; iy < field.ny; iy++) {
        for (int ix = 0; ix < field.nx; ix++) {
            double x = (double)ix * field.cell_m;
            double y = (double)iy * field.cell_m;
            double t = field.temp_c[(size_t)iy * (size_t)field.nx + (size_t)ix];
            content += csv_num(x) + "," + csv_num(y) + "," + csv_num(t) + "\n";
        }
    }
    return write_file(path, content, err);
}

}  /* namespace vtrace */
