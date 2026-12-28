#include "parser.hpp"

#include <cstdlib>

namespace vtrace {

namespace {

class Parser {
public:
    Parser(ParseResult& result) : result_(result) {
        for (std::size_t i = 0; i < result_.tokens.size(); i++) {
            TokKind k = result_.tokens[i].kind;
            if (k != TokKind::Whitespace && k != TokKind::Comment) {
                sig_.push_back(i);
            }
        }
    }

    bool run();

private:
    const Token& cur() const {
        return pos_ < sig_.size() ? result_.tokens[sig_[pos_]] : result_.tokens.back();
    }

    const Token& peek(std::size_t ahead) const {
        std::size_t i = pos_ + ahead;
        return i < sig_.size() ? result_.tokens[sig_[i]] : result_.tokens.back();
    }

    bool at_end() const {
        return pos_ >= sig_.size() || cur().kind == TokKind::EndOfFile;
    }

    bool is_kw(const char* text) const {
        return cur().kind == TokKind::Ident && cur().text == text;
    }

    bool is_punct(const char* text) const {
        return cur().kind == TokKind::Punct && cur().text == text;
    }

    void advance() {
        if (pos_ < sig_.size()) {
            pos_++;
        }
    }

    void diag(const std::string& message, const Token& t) {
        Diagnostic d;
        d.line = t.line;
        d.col = t.col;
        d.message = message;
        result_.diagnostics.push_back(d);
    }

    bool expect(TokKind kind, const char* text, const char* what) {
        if (is_kind_text(kind, text)) {
            advance();
            return true;
        }
        std::string msg = "expected ";
        msg += what;
        msg += " before '";
        msg += cur().text;
        msg += "'";
        diag(msg, cur());
        return false;
    }

    bool is_kind_text(TokKind kind, const char* text) const {
        if (cur().kind != kind) {
            return false;
        }
        if (text == nullptr) {
            return true;
        }
        return cur().text == text;
    }

    bool expect_ident(std::string& out, const char* what) {
        if (cur().kind == TokKind::Ident) {
            out = cur().text;
            advance();
            return true;
        }
        std::string msg = "expected ";
        msg += what;
        msg += " before '";
        msg += cur().text;
        msg += "'";
        diag(msg, cur());
        return false;
    }

    /* Captures the decoded string payload before consuming the token. */
    bool expect_str(std::string& out, const char* what) {
        if (cur().kind == TokKind::Str) {
            out = cur().cooked;
            advance();
            return true;
        }
        std::string msg = "expected ";
        msg += what;
        msg += " before '";
        msg += cur().text;
        msg += "'";
        diag(msg, cur());
        return false;
    }

    /* Parses a numeric literal and applies its SI suffix scale. */
    bool scaled_num(double& out, std::string* suffix_out) {
        if (cur().kind != TokKind::Num) {
            std::string msg = "expected number before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
        const Token& t = cur();
        double scale = 1.0;
        if (!t.suffix.empty() && !vt_si_scale(t.suffix, scale)) {
            std::string msg = "invalid SI suffix '";
            msg += t.suffix;
            msg += "'";
            diag(msg, t);
        }
        out = t.value * scale;
        if (suffix_out != nullptr) {
            *suffix_out = t.suffix;
        }
        advance();
        return true;
    }

    bool parse_attr_value(AttrValue& v);
    bool parse_attrs(std::vector<Attr>& attrs);
    bool parse_optional_attrs(std::vector<Attr>& attrs);

    bool parse_power(PowerDecl& d);
    bool parse_component(ComponentDecl& d);
    bool parse_connection(Connection& c);
    bool parse_verilog(VerilogBlock& v);
    bool parse_constraints();
    bool parse_simulate(SimSpec& s);
    bool parse_test(TestSpec& t);
    bool parse_board(BoardSpec& b);
    bool parse_module(ModuleDef& m);
    bool parse_circuit();
    bool parse_circuit_body();

    ParseResult& result_;
    std::vector<std::size_t> sig_;
    std::size_t pos_ = 0;
};

bool Parser::parse_attr_value(AttrValue& v) {
    if (cur().kind == TokKind::Num) {
        v.kind = AttrValue::Kind::Num;
        double scale = 1.0;
        if (!cur().suffix.empty() && !vt_si_scale(cur().suffix, scale)) {
            std::string msg = "invalid SI suffix '";
            msg += cur().suffix;
            msg += "'";
            diag(msg, cur());
        }
        v.num = cur().value * scale;
        v.suffix = cur().suffix;
        advance();
        return true;
    }
    if (cur().kind == TokKind::Str) {
        v.kind = AttrValue::Kind::Str;
        v.str = cur().cooked;
        advance();
        return true;
    }
    if (cur().kind == TokKind::Ident &&
        (cur().text == "true" || cur().text == "false")) {
        v.kind = AttrValue::Kind::Bool;
        v.flag = cur().text == "true";
        advance();
        return true;
    }
    std::string msg = "expected attribute value before '";
    msg += cur().text;
    msg += "'";
    diag(msg, cur());
    return false;
}

bool Parser::parse_attrs(std::vector<Attr>& attrs) {
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated attribute list", cur());
            return false;
        }
        Attr a;
        if (!expect_ident(a.name, "attribute name")) {
            return false;
        }
        if (!expect(TokKind::Punct, ":", "':'")) {
            return false;
        }
        if (!parse_attr_value(a.value)) {
            return false;
        }
        attrs.push_back(a);
        if (is_punct(",")) {
            advance();
            continue;
        }
        break;
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_optional_attrs(std::vector<Attr>& attrs) {
    if (is_punct("{")) {
        return parse_attrs(attrs);
    }
    return true;
}

bool Parser::parse_power(PowerDecl& d) {
    d.line = cur().line;
    d.col = cur().col;
    advance();  /* power */
    if (!expect_ident(d.name, "power rail name")) {
        return false;
    }
    if (!expect(TokKind::Punct, "=", "'='")) {
        return false;
    }
    return scaled_num(d.voltage, nullptr);
}

bool Parser::parse_component(ComponentDecl& d) {
    d.line = cur().line;
    d.col = cur().col;
    if (!expect_ident(d.ref, "component reference")) {
        return false;
    }
    if (!expect(TokKind::Punct, "=", "'='")) {
        return false;
    }
    if (is_kw("part") && peek(1).kind == TokKind::Punct && peek(1).text == "(") {
        d.kind = CompKind::Part;
        advance();
        advance();
        if (!expect_str(d.part_name, "part name")) {
            return false;
        }
        if (!expect(TokKind::Punct, ")", "')'")) {
            return false;
        }
    } else if (is_kw("module") && peek(1).kind == TokKind::Punct &&
               peek(1).text == "(") {
        d.kind = CompKind::ModuleInst;
        advance();
        advance();
        if (!expect_str(d.part_name, "module name")) {
            return false;
        }
        if (!expect(TokKind::Punct, ")", "')'")) {
            return false;
        }
    } else if (cur().kind == TokKind::Num) {
        d.kind = CompKind::Passive;
        std::string suffix;
        if (!scaled_num(d.value, &suffix)) {
            return false;
        }
        d.value_suffix = suffix;
    } else if (cur().kind == TokKind::Ident) {
        d.value_is_param = true;
        d.param_name = cur().text;
        advance();
    } else {
        std::string msg = "expected component value before '";
        msg += cur().text;
        msg += "'";
        diag(msg, cur());
        return false;
    }
    return parse_optional_attrs(d.attrs);
}

bool Parser::parse_connection(Connection& c) {
    c.line = cur().line;
    c.col = cur().col;
    for (;;) {
        if (cur().kind == TokKind::Ident) {
            ConnChainElem e;
            e.kind = ConnChainElem::Kind::Ref;
            e.name = cur().text;
            e.line = cur().line;
            e.col = cur().col;
            advance();
            c.elems.push_back(e);
        } else if (is_punct("(")) {
            ConnChainElem e;
            e.kind = ConnChainElem::Kind::Group;
            e.line = cur().line;
            e.col = cur().col;
            advance();
            while (!is_punct(")")) {
                if (at_end()) {
                    diag("unterminated parallel group", cur());
                    return false;
                }
                std::string member;
                if (!expect_ident(member, "group member")) {
                    return false;
                }
                e.members.push_back(member);
                if (is_punct(",")) {
                    advance();
                    continue;
                }
                break;
            }
            if (!expect(TokKind::Punct, ")", "')'")) {
                return false;
            }
            c.elems.push_back(e);
        } else {
            std::string msg = "expected connection node before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
        if (is_punct("--")) {
            advance();
            continue;
        }
        break;
    }
    if (c.elems.size() < 2) {
        diag("connection needs at least two nodes", cur());
        return false;
    }
    return true;
}

bool Parser::parse_verilog(VerilogBlock& v) {
    v.line = cur().line;
    v.col = cur().col;
    advance();  /* verilog */
    if (!expect_ident(v.name, "verilog block name")) {
        return false;
    }
    if (!expect_str(v.file, "verilog file path")) {
        return false;
    }
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated verilog block", cur());
            return false;
        }
        if (is_kw("param")) {
            advance();
            VerilogParam p;
            if (!expect_ident(p.name, "parameter name")) {
                return false;
            }
            if (!expect(TokKind::Punct, "=", "'='")) {
                return false;
            }
            if (!scaled_num(p.value, &p.suffix)) {
                return false;
            }
            v.params.push_back(p);
        } else if (is_kw("clock")) {
            advance();
            if (!scaled_num(v.clock_hz, nullptr)) {
                return false;
            }
            v.has_clock = true;
        } else if (is_kw("out")) {
            advance();
            VerilogOut o;
            if (!expect_ident(o.signal, "output signal name")) {
                return false;
            }
            if (!expect(TokKind::Punct, "->", "'->'")) {
                return false;
            }
            if (!expect_ident(o.target, "output target pin")) {
                return false;
            }
            std::vector<Attr> attrs;
            if (!parse_optional_attrs(attrs)) {
                return false;
            }
            for (const Attr& a : attrs) {
                if (a.value.kind != AttrValue::Kind::Num) {
                    continue;
                }
                if (a.name == "vhigh") {
                    o.vhigh = a.value.num;
                    o.has_vhigh = true;
                } else if (a.name == "vlow") {
                    o.vlow = a.value.num;
                    o.has_vlow = true;
                } else if (a.name == "rout") {
                    o.rout = a.value.num;
                    o.has_rout = true;
                }
            }
            v.outs.push_back(o);
        } else {
            std::string msg = "expected param, clock or out before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_constraints() {
    advance();  /* constraints */
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated constraints block", cur());
            return false;
        }
        if (is_kw("net")) {
            advance();
            NetConstraint nc;
            nc.line = cur().line;
            nc.col = cur().col;
            if (!expect_ident(nc.net, "net name")) {
                return false;
            }
            if (!parse_attrs(nc.attrs)) {
                return false;
            }
            result_.circuit.net_constraints.push_back(nc);
        } else if (is_kw("require")) {
            advance();
            if (!expect(TokKind::Ident, "decoupling", "'decoupling'")) {
                return false;
            }
            if (!expect(TokKind::Ident, "on", "'on'")) {
                return false;
            }
            RequireSpec r;
            r.line = cur().line;
            r.col = cur().col;
            if (!expect_ident(r.target, "require target")) {
                return false;
            }
            if (!expect(TokKind::Ident, "within", "'within'")) {
                return false;
            }
            if (!scaled_num(r.distance, nullptr)) {
                return false;
            }
            result_.circuit.require_specs.push_back(r);
        } else {
            std::string msg = "expected net or require before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_simulate(SimSpec& s) {
    s.line = cur().line;
    s.col = cur().col;
    advance();  /* simulate */
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated simulate block", cur());
            return false;
        }
        if (is_kw("op")) {
            s.op = true;
            advance();
        } else if (is_kw("ac")) {
            advance();
            if (!scaled_num(s.ac_f0, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Ident, "to", "'to'")) {
                return false;
            }
            if (!scaled_num(s.ac_f1, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Ident, "points", "'points'")) {
                return false;
            }
            if (cur().kind != TokKind::Num) {
                diag("expected point count", cur());
                return false;
            }
            s.ac_points = static_cast<int>(cur().value);
            advance();
            s.has_ac = true;
        } else if (is_kw("tran")) {
            advance();
            if (!scaled_num(s.tran_t0, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Ident, "to", "'to'")) {
                return false;
            }
            if (!scaled_num(s.tran_t1, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Ident, "step", "'step'")) {
                return false;
            }
            if (!scaled_num(s.tran_step, nullptr)) {
                return false;
            }
            s.has_tran = true;
        } else {
            std::string msg = "expected op, ac or tran before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_test(TestSpec& t) {
    t.line = cur().line;
    t.col = cur().col;
    advance();  /* test */
    if (!expect_str(t.name, "test name")) {
        return false;
    }
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated test block", cur());
            return false;
        }
        if (is_kw("voltage")) {
            advance();
            TestCheck check;
            check.line = cur().line;
            check.col = cur().col;
            if (!expect_ident(check.net, "test net name")) {
                return false;
            }
            if (!expect(TokKind::Punct, "=", "'='")) {
                return false;
            }
            if (!scaled_num(check.value, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Punct, "+-", "'+-'")) {
                return false;
            }
            double tol;
            std::string suffix;
            if (!scaled_num(tol, &suffix)) {
                return false;
            }
            if (suffix == "%") {
                check.tol = tol;
                check.tol_is_pct = true;
            } else {
                check.tol = tol;
                check.tol_is_pct = false;
            }
            t.checks.push_back(check);
        } else {
            std::string msg = "expected voltage check before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_board(BoardSpec& b) {
    b.line = cur().line;
    b.col = cur().col;
    advance();  /* board */
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated board block", cur());
            return false;
        }
        if (is_kw("size")) {
            advance();
            double w, h;
            if (!scaled_num(w, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Punct, ",", "','")) {
                return false;
            }
            if (!scaled_num(h, nullptr)) {
                return false;
            }
            b.size_w_m = w;
            b.size_h_m = h;
            b.has_size = true;
        } else if (is_kw("stackup")) {
            advance();
            if (!expect_str(b.stackup.name, "stackup name")) {
                return false;
            }
            std::vector<Attr> attrs;
            if (!parse_attrs(attrs)) {
                return false;
            }
            for (const Attr& a : attrs) {
                if (a.value.kind != AttrValue::Kind::Num) {
                    continue;
                }
                if (a.name == "er") {
                    b.stackup.er = a.value.num;
                } else if (a.name == "copper") {
                    b.stackup.copper_m = a.value.num;
                } else if (a.name == "dielectric") {
                    b.stackup.dielectric_m = a.value.num;
                }
            }
            b.has_stackup = true;
        } else if (is_kw("plane")) {
            advance();
            BoardPlane p;
            if (!expect_ident(p.net, "plane net")) {
                return false;
            }
            if (!expect(TokKind::Ident, "on", "'on'")) {
                return false;
            }
            if (!expect_ident(p.layer, "plane layer")) {
                return false;
            }
            b.planes.push_back(p);
        } else if (is_kw("keepout")) {
            advance();
            BoardKeepout k;
            if (!expect_ident(k.name, "keepout name")) {
                return false;
            }
            if (!expect(TokKind::Ident, "on", "'on'")) {
                return false;
            }
            if (!expect_ident(k.layer, "keepout layer")) {
                return false;
            }
            if (!expect(TokKind::Ident, "rect", "'rect'")) {
                return false;
            }
            if (!expect(TokKind::Punct, "(", "'('")) {
                return false;
            }
            double x, y, w, h;
            if (!scaled_num(x, nullptr) || !expect(TokKind::Punct, ",", "','") ||
                !scaled_num(y, nullptr) || !expect(TokKind::Punct, ",", "','") ||
                !scaled_num(w, nullptr) || !expect(TokKind::Punct, ",", "','") ||
                !scaled_num(h, nullptr)) {
                return false;
            }
            if (!expect(TokKind::Punct, ")", "')'")) {
                return false;
            }
            k.x_m = x;
            k.y_m = y;
            k.w_m = w;
            k.h_m = h;
            b.keepouts.push_back(k);
        } else if (is_kw("place")) {
            advance();
            BoardPlace pl;
            pl.line = cur().line;
            pl.col = cur().col;
            if (!expect_ident(pl.ref, "placed reference")) {
                return false;
            }
            if (!expect(TokKind::Ident, "at", "'at'")) {
                return false;
            }
            if (!scaled_num(pl.x_mm, nullptr) ||
                !expect(TokKind::Punct, ",", "','") ||
                !scaled_num(pl.y_mm, nullptr) ||
                !expect(TokKind::Ident, "rot", "'rot'") ||
                !scaled_num(pl.rot_deg, nullptr)) {
                return false;
            }
            b.places.push_back(pl);
        } else if (is_kw("testpoints")) {
            advance();
            if (!expect_ident(b.testpoints_mode, "testpoint mode")) {
                return false;
            }
            if (is_kw("from")) {
                advance();
                if (!expect_ident(b.testpoints_from, "testpoint source")) {
                    return false;
                }
            }
            b.has_testpoints = true;
        } else if (is_kw("route")) {
            advance();
            if (!expect_ident(b.route.scope, "route scope")) {
                return false;
            }
            if (!expect(TokKind::Ident, "width", "'width'")) {
                return false;
            }
            if (!scaled_num(b.route.width_m, nullptr) ||
                !expect(TokKind::Ident, "clearance", "'clearance'") ||
                !scaled_num(b.route.clearance_m, nullptr)) {
                return false;
            }
            b.has_route = true;
        } else {
            std::string msg = "expected board statement before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_module(ModuleDef& m) {
    m.line = cur().line;
    m.col = cur().col;
    advance();  /* module */
    if (!expect_ident(m.name, "module name")) {
        return false;
    }
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated module block", cur());
            return false;
        }
        if (is_kw("param")) {
            advance();
            ModuleParam p;
            p.line = cur().line;
            p.col = cur().col;
            if (!expect_ident(p.name, "parameter name")) {
                return false;
            }
            if (!expect(TokKind::Punct, "=", "'='")) {
                return false;
            }
            if (!scaled_num(p.value, &p.suffix)) {
                return false;
            }
            m.params.push_back(p);
        } else if (cur().kind == TokKind::Ident &&
                   (peek(1).kind == TokKind::Punct && peek(1).text == "=")) {
            ComponentDecl d;
            if (!parse_component(d)) {
                return false;
            }
            m.components.push_back(d);
        } else if (cur().kind == TokKind::Ident &&
                   (peek(1).kind == TokKind::Punct && peek(1).text == "--")) {
            Connection c;
            if (!parse_connection(c)) {
                return false;
            }
            m.connections.push_back(c);
        } else {
            std::string msg = "expected param, component or connection before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::parse_circuit_body() {
    while (!is_punct("}")) {
        if (at_end()) {
            diag("unterminated circuit block", cur());
            return false;
        }
        if (cur().kind != TokKind::Ident) {
            std::string msg = "expected statement before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
        std::string kw = cur().text;
        if (kw == "power") {
            PowerDecl d;
            if (!parse_power(d)) {
                return false;
            }
            result_.circuit.powers.push_back(d);
        } else if (kw == "verilog") {
            VerilogBlock v;
            if (!parse_verilog(v)) {
                return false;
            }
            result_.circuit.verilogs.push_back(v);
        } else if (kw == "constraints") {
            if (!parse_constraints()) {
                return false;
            }
        } else if (kw == "simulate") {
            if (!parse_simulate(result_.circuit.sim)) {
                return false;
            }
        } else if (kw == "test") {
            TestSpec t;
            if (!parse_test(t)) {
                return false;
            }
            result_.circuit.tests.push_back(t);
        } else if (kw == "board") {
            if (!parse_board(result_.circuit.board)) {
                return false;
            }
        } else if (kw == "module") {
            ModuleDef m;
            if (!parse_module(m)) {
                return false;
            }
            result_.modules.push_back(m);
        } else if (peek(1).kind == TokKind::Punct && peek(1).text == "=") {
            ComponentDecl d;
            if (!parse_component(d)) {
                return false;
            }
            result_.circuit.components.push_back(d);
        } else if (peek(1).kind == TokKind::Punct && peek(1).text == "--") {
            Connection c;
            if (!parse_connection(c)) {
                return false;
            }
            result_.circuit.connections.push_back(c);
        } else {
            std::string msg = "expected statement before '";
            msg += kw;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    return true;
}

bool Parser::parse_circuit() {
    result_.circuit.line = cur().line;
    result_.circuit.col = cur().col;
    advance();  /* circuit */
    if (!expect_str(result_.circuit.name, "circuit name")) {
        return false;
    }
    if (!expect(TokKind::Punct, "{", "'{'")) {
        return false;
    }
    if (!parse_circuit_body()) {
        return false;
    }
    return expect(TokKind::Punct, "}", "'}'");
}

bool Parser::run() {
    bool saw_statement = false;
    while (!at_end()) {
        saw_statement = true;
        if (is_kw("circuit")) {
            if (!parse_circuit()) {
                return false;
            }
        } else if (is_kw("module")) {
            ModuleDef m;
            if (!parse_module(m)) {
                return false;
            }
            result_.modules.push_back(m);
        } else {
            std::string msg = "expected circuit or module definition before '";
            msg += cur().text;
            msg += "'";
            diag(msg, cur());
            return false;
        }
    }
    if (!saw_statement) {
        Diagnostic d;
        d.line = 1;
        d.col = 1;
        d.message = "empty source, expected a circuit block";
        result_.diagnostics.push_back(d);
        return false;
    }
    return true;
}

}  /* namespace */

bool vt_parse(const std::string& source, ParseResult& out) {
    out = ParseResult();
    std::vector<Diagnostic> lex_diags;
    out.tokens = vt_lex(source, lex_diags);
    for (const Diagnostic& d : lex_diags) {
        out.diagnostics.push_back(d);
    }
    Parser parser(out);
    bool parsed = parser.run();
    out.ok = parsed && out.diagnostics.empty();
    return out.ok;
}

}  /* namespace vtrace */