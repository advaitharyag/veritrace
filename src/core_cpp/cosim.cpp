#include "cosim.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <utility>

namespace vtrace {
namespace {

/* Verilog subset lexer. Comments are skipped (the evaluator does not need
   lossless spans). Operators are matched longest-first. */

enum VlogTokKind { VTOK_IDENT, VTOK_NUM, VTOK_STRING, VTOK_PUNCT, VTOK_END };

struct VlogTok {
    VlogTokKind kind;
    std::string text;
    double num;

    VlogTok() : kind(VTOK_END), num(0.0) {}
};

const char* const kVlogOps[] = {
    "===", "!==", "<=", ">=", "==", "!=", "&&", "||", "<<", ">>",
    "#", "@", "(", ")", "[", "]", ";", ",", ":", "=", "!", "~",
    "+", "-", "*", "/", "&", "|", "^", "<", ">", "."
};

bool vlog_lex(const std::string& src, std::vector<VlogTok>& toks,
              std::string& err) {
    size_t i = 0;
    while (i < src.size()) {
        char c = src[i];
        if (isspace((unsigned char)c)) {
            i++;
            continue;
        }
        if (c == '/' && i + 1 < src.size() && src[i + 1] == '/') {
            while (i < src.size() && src[i] != '\n') {
                i++;
            }
            continue;
        }
        if (c == '/' && i + 1 < src.size() && src[i + 1] == '*') {
            size_t j = i + 2;
            while (j + 1 < src.size() && !(src[j] == '*' && src[j + 1] == '/')) {
                j++;
            }
            if (j + 1 >= src.size()) {
                err = "unterminated block comment in Verilog source";
                return false;
            }
            i = j + 2;
            continue;
        }
        if (isdigit((unsigned char)c)) {
            size_t j = i;
            while (j < src.size() &&
                   (isdigit((unsigned char)src[j]) || src[j] == '_')) {
                j++;
            }
            VlogTok t;
            t.kind = VTOK_NUM;
            t.text = src.substr(i, j - i);
            t.num = strtod(t.text.c_str(), NULL);
            toks.push_back(t);
            i = j;
            continue;
        }
        if (isalpha((unsigned char)c) || c == '_') {
            size_t j = i;
            while (j < src.size() &&
                   (isalnum((unsigned char)src[j]) || src[j] == '_' ||
                    src[j] == '$')) {
                j++;
            }
            VlogTok t;
            t.kind = VTOK_IDENT;
            t.text = src.substr(i, j - i);
            toks.push_back(t);
            i = j;
            continue;
        }
        if (c == '"') {
            size_t j = i + 1;
            while (j < src.size() && src[j] != '"') {
                j++;
            }
            if (j >= src.size()) {
                err = "unterminated string in Verilog source";
                return false;
            }
            VlogTok t;
            t.kind = VTOK_STRING;
            t.text = src.substr(i + 1, j - i - 1);
            toks.push_back(t);
            i = j + 1;
            continue;
        }
        bool matched = false;
        for (size_t k = 0; k < sizeof(kVlogOps) / sizeof(kVlogOps[0]); k++) {
            const char* op = kVlogOps[k];
            size_t len = strlen(op);
            if (src.compare(i, len, op) == 0) {
                VlogTok t;
                t.kind = VTOK_PUNCT;
                t.text = op;
                toks.push_back(t);
                i += len;
                matched = true;
                break;
            }
        }
        if (!matched) {
            err = std::string("invalid character in Verilog source at offset ") +
                  std::to_string(i);
            return false;
        }
    }
    VlogTok t;
    t.kind = VTOK_END;
    toks.push_back(t);
    return true;
}

struct VExpr {
    enum Op {
        NUM, IDENT, NOT, NEG, LNOT,
        ADD, SUB, MUL, DIV,
        AND, OR, XOR, SHL, SHR,
        LT, GT, LE, GE, EQ, NE,
        LAND, LOR
    };
    Op op;
    double num;
    std::string name;
    std::vector<VExpr> kids;

    VExpr() : op(NUM), num(0.0) {}
};

struct VStmt {
    enum Kind { NONE, BLOCK, IF, ASSIGN };
    Kind kind;
    std::vector<VStmt> stmts;  /* BLOCK */
    VExpr cond;                /* IF */
    std::unique_ptr<VStmt> then_br;  /* IF */
    std::unique_ptr<VStmt> else_br;  /* IF; null when no else */
    std::string target;        /* ASSIGN */
    VExpr rhs;                 /* ASSIGN */
    bool nonblocking;          /* ASSIGN: '<=' true, '=' false */

    VStmt() : kind(NONE), nonblocking(false) {}
};

struct VlogDecl {
    std::string name;
    bool is_reg;
    bool has_range;
    VExpr msb;
    VExpr lsb;

    VlogDecl() : is_reg(false), has_range(false) {}
};

struct VlogModule {
    std::string name;
    std::vector<std::string> param_order;
    std::map<std::string, double> param_defaults;
    struct Port {
        std::string name;
        bool is_input;
        bool is_output;
        bool is_reg;

        Port() : is_input(false), is_output(false), is_reg(false) {}
    };
    std::vector<Port> ports;
    std::vector<VlogDecl> decls;
    struct Assign {
        std::string lhs;
        VExpr rhs;
    };
    std::vector<Assign> assigns;
    std::vector<VStmt> clockeds;
    std::string clock_port;
};

/* Recursive-descent parser for the supported subset: module headers with
   #(parameter ...) and port lists, wire/reg declarations with ranges,
   continuous assign, and always @(posedge clk) blocks with begin/end,
   if/else and blocking or nonblocking assignments. */

struct VlogParser {
    const std::vector<VlogTok>& toks;
    size_t pos;
    std::string err;

    explicit VlogParser(const std::vector<VlogTok>& t) : toks(t), pos(0) {}

    const VlogTok& cur() const {
        return toks[pos < toks.size() ? pos : toks.size() - 1];
    }
};

bool vp_fail(VlogParser& p, const std::string& msg) {
    p.err = msg + " near '" + p.cur().text + "'";
    return false;
}

bool vp_eat(VlogParser& p, const char* text) {
    if (p.cur().kind == VTOK_PUNCT && p.cur().text == text) {
        p.pos++;
        return true;
    }
    return false;
}

bool vp_eat_kw(VlogParser& p, const char* kw) {
    if (p.cur().kind == VTOK_IDENT && p.cur().text == kw) {
        p.pos++;
        return true;
    }
    return false;
}

bool vp_parse_expr(VlogParser& p, VExpr& out);

bool vp_parse_primary(VlogParser& p, VExpr& out) {
    if (p.cur().kind == VTOK_NUM) {
        out.op = VExpr::NUM;
        out.num = p.cur().num;
        p.pos++;
        return true;
    }
    if (p.cur().kind == VTOK_IDENT) {
        out.op = VExpr::IDENT;
        out.name = p.cur().text;
        p.pos++;
        return true;
    }
    if (vp_eat(p, "(")) {
        if (!vp_parse_expr(p, out)) {
            return false;
        }
        if (!vp_eat(p, ")")) {
            return vp_fail(p, "expected ')' in expression");
        }
        return true;
    }
    return vp_fail(p, "expected expression");
}

bool vp_parse_unary(VlogParser& p, VExpr& out) {
    if (vp_eat(p, "!")) {
        if (!vp_parse_unary(p, out)) {
            return false;
        }
        VExpr node;
        node.op = VExpr::LNOT;
        node.kids.push_back(out);
        out = node;
        return true;
    }
    if (vp_eat(p, "~")) {
        if (!vp_parse_unary(p, out)) {
            return false;
        }
        VExpr node;
        node.op = VExpr::NOT;
        node.kids.push_back(out);
        out = node;
        return true;
    }
    if (vp_eat(p, "-")) {
        if (!vp_parse_unary(p, out)) {
            return false;
        }
        VExpr node;
        node.op = VExpr::NEG;
        node.kids.push_back(out);
        out = node;
        return true;
    }
    if (vp_eat(p, "+")) {
        return vp_parse_unary(p, out);
    }
    return vp_parse_primary(p, out);
}

typedef bool (*VpParseFn)(VlogParser&, VExpr&);

bool vp_parse_chain(VlogParser& p, VExpr& out, VpParseFn next,
                    const std::vector<const char*>& ops,
                    const std::vector<VExpr::Op>& codes) {
    if (!next(p, out)) {
        return false;
    }
    for (;;) {
        bool found = false;
        for (size_t k = 0; k < ops.size(); k++) {
            if (p.cur().kind == VTOK_PUNCT && p.cur().text == ops[k]) {
                p.pos++;
                VExpr rhs;
                if (!next(p, rhs)) {
                    return false;
                }
                VExpr node;
                node.op = codes[k];
                node.kids.push_back(out);
                node.kids.push_back(rhs);
                out = node;
                found = true;
                break;
            }
        }
        if (!found) {
            break;
        }
    }
    return true;
}

bool vp_parse_muldiv(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"*", "/"};
    static const std::vector<VExpr::Op> codes = {VExpr::MUL, VExpr::DIV};
    return vp_parse_chain(p, out, vp_parse_unary, ops, codes);
}

bool vp_parse_addsub(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"+", "-"};
    static const std::vector<VExpr::Op> codes = {VExpr::ADD, VExpr::SUB};
    return vp_parse_chain(p, out, vp_parse_muldiv, ops, codes);
}

bool vp_parse_shift(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"<<", ">>"};
    static const std::vector<VExpr::Op> codes = {VExpr::SHL, VExpr::SHR};
    return vp_parse_chain(p, out, vp_parse_addsub, ops, codes);
}

bool vp_parse_relational(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"<", "<=", ">", ">="};
    static const std::vector<VExpr::Op> codes =
        {VExpr::LT, VExpr::LE, VExpr::GT, VExpr::GE};
    return vp_parse_chain(p, out, vp_parse_shift, ops, codes);
}

bool vp_parse_equality(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"==", "!="};
    static const std::vector<VExpr::Op> codes = {VExpr::EQ, VExpr::NE};
    return vp_parse_chain(p, out, vp_parse_relational, ops, codes);
}

bool vp_parse_bitand(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"&"};
    static const std::vector<VExpr::Op> codes = {VExpr::AND};
    return vp_parse_chain(p, out, vp_parse_equality, ops, codes);
}

bool vp_parse_bitxor(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"^"};
    static const std::vector<VExpr::Op> codes = {VExpr::XOR};
    return vp_parse_chain(p, out, vp_parse_bitand, ops, codes);
}

bool vp_parse_bitor(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"|"};
    static const std::vector<VExpr::Op> codes = {VExpr::OR};
    return vp_parse_chain(p, out, vp_parse_bitxor, ops, codes);
}

bool vp_parse_land(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"&&"};
    static const std::vector<VExpr::Op> codes = {VExpr::LAND};
    return vp_parse_chain(p, out, vp_parse_bitor, ops, codes);
}

bool vp_parse_expr(VlogParser& p, VExpr& out) {
    static const std::vector<const char*> ops = {"||"};
    static const std::vector<VExpr::Op> codes = {VExpr::LOR};
    return vp_parse_chain(p, out, vp_parse_land, ops, codes);
}

bool vp_parse_stmt(VlogParser& p, VStmt& out) {
    if (vp_eat_kw(p, "begin")) {
        out.kind = VStmt::BLOCK;
        while (!vp_eat_kw(p, "end")) {
            VStmt s;
            if (!vp_parse_stmt(p, s)) {
                return false;
            }
            out.stmts.push_back(std::move(s));
        }
        return true;
    }
    if (vp_eat_kw(p, "if")) {
        out.kind = VStmt::IF;
        if (!vp_eat(p, "(")) {
            return vp_fail(p, "expected '(' after if");
        }
        if (!vp_parse_expr(p, out.cond)) {
            return false;
        }
        if (!vp_eat(p, ")")) {
            return vp_fail(p, "expected ')' after if condition");
        }
        out.then_br.reset(new VStmt);
        if (!vp_parse_stmt(p, *out.then_br)) {
            return false;
        }
        if (vp_eat_kw(p, "else")) {
            out.else_br.reset(new VStmt);
            if (!vp_parse_stmt(p, *out.else_br)) {
                return false;
            }
        }
        return true;
    }
    if (p.cur().kind == VTOK_IDENT) {
        out.kind = VStmt::ASSIGN;
        out.target = p.cur().text;
        p.pos++;
        if (vp_eat(p, "<=")) {
            out.nonblocking = true;
        } else if (vp_eat(p, "=")) {
            out.nonblocking = false;
        } else {
            return vp_fail(p, "expected '=' or '<=' in assignment");
        }
        if (!vp_parse_expr(p, out.rhs)) {
            return false;
        }
        if (!vp_eat(p, ";")) {
            return vp_fail(p, "expected ';' after assignment");
        }
        return true;
    }
    return vp_fail(p, "expected statement");
}

bool vp_parse_range(VlogParser& p, VlogDecl& d) {
    if (!vp_eat(p, "[")) {
        return true;
    }
    d.has_range = true;
    if (!vp_parse_expr(p, d.msb)) {
        return false;
    }
    if (!vp_eat(p, ":")) {
        return vp_fail(p, "expected ':' in range");
    }
    if (!vp_parse_expr(p, d.lsb)) {
        return false;
    }
    if (!vp_eat(p, "]")) {
        return vp_fail(p, "expected ']' in range");
    }
    return true;
}

bool vp_parse_port_list(VlogParser& p, VlogModule& mod) {
    if (!vp_eat(p, "(")) {
        return vp_fail(p, "expected '(' for port list");
    }
    for (;;) {
        if (p.cur().kind != VTOK_IDENT) {
            break;
        }
        VlogModule::Port port;
        VlogDecl decl;
        if (vp_eat_kw(p, "input")) {
            port.is_input = true;
        } else if (vp_eat_kw(p, "output")) {
            port.is_output = true;
        } else if (vp_eat_kw(p, "inout")) {
            /* inout is treated as a wire */
        }
        vp_eat_kw(p, "wire");
        if (vp_eat_kw(p, "reg")) {
            port.is_reg = true;
            decl.is_reg = true;
        }
        if (!vp_parse_range(p, decl)) {
            return false;
        }
        if (p.cur().kind != VTOK_IDENT) {
            return vp_fail(p, "expected port name");
        }
        port.name = p.cur().text;
        decl.name = port.name;
        p.pos++;
        mod.ports.push_back(port);
        mod.decls.push_back(decl);
        if (!vp_eat(p, ",")) {
            break;
        }
    }
    if (!vp_eat(p, ")")) {
        return vp_fail(p, "expected ')' after port list");
    }
    return true;
}

bool vp_parse_module(VlogParser& p, VlogModule& mod) {
    if (!vp_eat_kw(p, "module")) {
        return vp_fail(p, "expected 'module'");
    }
    if (p.cur().kind != VTOK_IDENT) {
        return vp_fail(p, "expected module name");
    }
    mod.name = p.cur().text;
    p.pos++;
    if (vp_eat(p, "#")) {
        if (!vp_eat(p, "(")) {
            return vp_fail(p, "expected '(' after '#'");
        }
        while (vp_eat_kw(p, "parameter")) {
            if (p.cur().kind != VTOK_IDENT) {
                return vp_fail(p, "expected parameter name");
            }
            std::string pname = p.cur().text;
            p.pos++;
            if (!vp_eat(p, "=")) {
                return vp_fail(p, "expected '=' in parameter");
            }
            if (p.cur().kind != VTOK_NUM) {
                return vp_fail(p, "expected numeric parameter value");
            }
            mod.param_defaults[pname] = p.cur().num;
            mod.param_order.push_back(pname);
            p.pos++;
            if (!vp_eat(p, ",")) {
                break;
            }
        }
        if (!vp_eat(p, ")")) {
            return vp_fail(p, "expected ')' after parameters");
        }
    }
    if (!vp_parse_port_list(p, mod)) {
        return false;
    }
    if (!vp_eat(p, ";")) {
        return vp_fail(p, "expected ';' after port list");
    }
    for (;;) {
        if (vp_eat_kw(p, "endmodule")) {
            return true;
        }
        if (p.cur().kind == VTOK_END) {
            return vp_fail(p, "expected 'endmodule'");
        }
        if (vp_eat_kw(p, "assign")) {
            VlogModule::Assign a;
            if (p.cur().kind != VTOK_IDENT) {
                return vp_fail(p, "expected assign target");
            }
            a.lhs = p.cur().text;
            p.pos++;
            if (!vp_eat(p, "=")) {
                return vp_fail(p, "expected '=' in assign");
            }
            if (!vp_parse_expr(p, a.rhs)) {
                return false;
            }
            if (!vp_eat(p, ";")) {
                return vp_fail(p, "expected ';' after assign");
            }
            mod.assigns.push_back(a);
            continue;
        }
        if (vp_eat_kw(p, "always")) {
            if (!vp_eat(p, "@")) {
                return vp_fail(p, "expected '@' in always");
            }
            if (!vp_eat(p, "(")) {
                return vp_fail(p, "expected '(' after '@'");
            }
            if (!vp_eat_kw(p, "posedge")) {
                return vp_fail(p, "only always @(posedge ...) is supported");
            }
            if (p.cur().kind != VTOK_IDENT) {
                return vp_fail(p, "expected clock port name");
            }
            mod.clock_port = p.cur().text;
            p.pos++;
            if (!vp_eat(p, ")")) {
                return vp_fail(p, "expected ')' after clock port");
            }
            VStmt block;
            if (!vp_parse_stmt(p, block)) {
                return false;
            }
            mod.clockeds.push_back(std::move(block));
            continue;
        }
        vp_eat_kw(p, "input");
        vp_eat_kw(p, "output");
        vp_eat_kw(p, "inout");
        VlogDecl decl;
        vp_eat_kw(p, "wire");
        if (vp_eat_kw(p, "reg")) {
            decl.is_reg = true;
        }
        if (!vp_parse_range(p, decl)) {
            return false;
        }
        if (p.cur().kind != VTOK_IDENT) {
            return vp_fail(p, "expected declaration name");
        }
        decl.name = p.cur().text;
        p.pos++;
        if (!vp_eat(p, ";")) {
            return vp_fail(p, "expected ';' after declaration");
        }
        mod.decls.push_back(decl);
    }
}

/* Deterministic cycle-based simulator. Registers hold 64-bit unsigned
   values masked to their declared width; comparisons are unsigned. */

struct VlogSim {
    const VlogModule* mod;
    std::map<std::string, uint64_t> params;
    std::map<std::string, uint64_t> regs;
    std::map<std::string, uint64_t> wires;
    std::map<std::string, int> widths;

    uint64_t mask_of(const std::string& name) const {
        std::map<std::string, int>::const_iterator it = widths.find(name);
        int w = (it != widths.end()) ? it->second : 64;
        if (w >= 64 || w <= 0) {
            return ~0ULL;
        }
        return (1ULL << w) - 1ULL;
    }

    uint64_t eval(const VExpr& e) const {
        switch (e.op) {
            case VExpr::NUM:
                return (uint64_t)e.num;
            case VExpr::IDENT: {
                std::map<std::string, uint64_t>::const_iterator r =
                    regs.find(e.name);
                if (r != regs.end()) {
                    return r->second;
                }
                std::map<std::string, uint64_t>::const_iterator w =
                    wires.find(e.name);
                if (w != wires.end()) {
                    return w->second;
                }
                std::map<std::string, uint64_t>::const_iterator pm =
                    params.find(e.name);
                if (pm != params.end()) {
                    return pm->second;
                }
                return 0;
            }
            case VExpr::NOT:
                return ~eval(e.kids[0]);
            case VExpr::NEG:
                return ~eval(e.kids[0]) + 1;
            case VExpr::LNOT:
                return eval(e.kids[0]) == 0 ? 1 : 0;
            case VExpr::ADD:
                return eval(e.kids[0]) + eval(e.kids[1]);
            case VExpr::SUB:
                return eval(e.kids[0]) - eval(e.kids[1]);
            case VExpr::MUL:
                return eval(e.kids[0]) * eval(e.kids[1]);
            case VExpr::DIV: {
                uint64_t d = eval(e.kids[1]);
                return d != 0 ? eval(e.kids[0]) / d : 0;
            }
            case VExpr::AND:
                return eval(e.kids[0]) & eval(e.kids[1]);
            case VExpr::OR:
                return eval(e.kids[0]) | eval(e.kids[1]);
            case VExpr::XOR:
                return eval(e.kids[0]) ^ eval(e.kids[1]);
            case VExpr::SHL:
                return eval(e.kids[0]) << (eval(e.kids[1]) & 63);
            case VExpr::SHR:
                return eval(e.kids[0]) >> (eval(e.kids[1]) & 63);
            case VExpr::LT:
                return eval(e.kids[0]) < eval(e.kids[1]) ? 1 : 0;
            case VExpr::GT:
                return eval(e.kids[0]) > eval(e.kids[1]) ? 1 : 0;
            case VExpr::LE:
                return eval(e.kids[0]) <= eval(e.kids[1]) ? 1 : 0;
            case VExpr::GE:
                return eval(e.kids[0]) >= eval(e.kids[1]) ? 1 : 0;
            case VExpr::EQ:
                return eval(e.kids[0]) == eval(e.kids[1]) ? 1 : 0;
            case VExpr::NE:
                return eval(e.kids[0]) != eval(e.kids[1]) ? 1 : 0;
            case VExpr::LAND:
                return (eval(e.kids[0]) != 0 && eval(e.kids[1]) != 0) ? 1 : 0;
            case VExpr::LOR:
                return (eval(e.kids[0]) != 0 || eval(e.kids[1]) != 0) ? 1 : 0;
        }
        return 0;
    }

    void exec_stmt(const VStmt& s,
                   std::vector<std::pair<std::string, uint64_t> >& queue) {
        switch (s.kind) {
            case VStmt::NONE:
                break;
            case VStmt::BLOCK:
                for (size_t i = 0; i < s.stmts.size(); i++) {
                    exec_stmt(s.stmts[i], queue);
                }
                break;
            case VStmt::IF:
                if (eval(s.cond) != 0) {
                    if (s.then_br) {
                        exec_stmt(*s.then_br, queue);
                    }
                } else if (s.else_br) {
                    exec_stmt(*s.else_br, queue);
                }
                break;
            case VStmt::ASSIGN: {
                uint64_t v = eval(s.rhs) & mask_of(s.target);
                if (s.nonblocking) {
                    queue.push_back(std::make_pair(s.target, v));
                } else {
                    regs[s.target] = v;
                }
                break;
            }
        }
    }

    void set_inputs(const CosimOptions& opts, double t) {
        for (size_t i = 0; i < mod->ports.size(); i++) {
            const VlogModule::Port& port = mod->ports[i];
            if (!port.is_input) {
                continue;
            }
            uint64_t v = 0;
            std::map<std::string, int>::const_iterator d =
                opts.input_defaults.find(port.name);
            if (d != opts.input_defaults.end()) {
                v = (uint64_t)d->second;
            }
            for (size_t k = 0; k < opts.stimulus.size(); k++) {
                const CosimStimulus& st = opts.stimulus[k];
                if (st.input == port.name && t >= st.t_start && t < st.t_end) {
                    v = (uint64_t)st.level;
                }
            }
            /* Input ports behave as wires driven from outside the module. */
            wires[port.name] = v & mask_of(port.name);
        }
    }

    void posedge(const CosimOptions& opts, double t) {
        set_inputs(opts, t);
        std::vector<std::pair<std::string, uint64_t> > queue;
        for (size_t i = 0; i < mod->clockeds.size(); i++) {
            exec_stmt(mod->clockeds[i], queue);
        }
        for (size_t i = 0; i < queue.size(); i++) {
            regs[queue[i].first] = queue[i].second;
        }
        for (int iter = 0; iter < 32; iter++) {
            bool changed = false;
            for (size_t i = 0; i < mod->assigns.size(); i++) {
                const VlogModule::Assign& a = mod->assigns[i];
                uint64_t v = eval(a.rhs) & mask_of(a.lhs);
                if (wires[a.lhs] != v) {
                    wires[a.lhs] = v;
                    changed = true;
                }
            }
            if (!changed) {
                break;
            }
        }
    }

    int output_value(const std::string& name) const {
        std::map<std::string, uint64_t>::const_iterator r = regs.find(name);
        if (r != regs.end()) {
            return r->second != 0 ? 1 : 0;
        }
        std::map<std::string, uint64_t>::const_iterator w = wires.find(name);
        if (w != wires.end()) {
            return w->second != 0 ? 1 : 0;
        }
        return 0;
    }
};

bool sim_build(const VlogModule& mod,
               const std::map<std::string, double>& overrides,
               VlogSim& sim, std::string& err) {
    sim.mod = &mod;
    for (size_t i = 0; i < mod.param_order.size(); i++) {
        const std::string& pname = mod.param_order[i];
        std::map<std::string, double>::const_iterator o = overrides.find(pname);
        std::map<std::string, double>::const_iterator d =
            mod.param_defaults.find(pname);
        double v = (o != overrides.end())
                       ? o->second
                       : ((d != mod.param_defaults.end()) ? d->second : 0.0);
        sim.params[pname] = (uint64_t)v;
    }
    for (size_t i = 0; i < mod.decls.size(); i++) {
        const VlogDecl& d = mod.decls[i];
        int w = 1;
        if (d.has_range) {
            int64_t msb = (int64_t)sim.eval(d.msb);
            int64_t lsb = (int64_t)sim.eval(d.lsb);
            long long span = msb >= lsb ? msb - lsb : lsb - msb;
            w = (int)span + 1;
            if (w < 1) {
                w = 1;
            }
            if (w > 64) {
                w = 64;
            }
        }
        sim.widths[d.name] = w;
        if (d.is_reg) {
            sim.regs[d.name] = 0;
        } else {
            sim.wires[d.name] = 0;
        }
    }
    if (mod.clock_port.empty()) {
        err = "module " + mod.name + " has no always @(posedge ...) block";
        return false;
    }
    return true;
}

bool read_text_file(const std::string& path, std::string& out,
                    std::string& err) {
    std::ifstream in(path.c_str(), std::ios::binary);
    if (!in) {
        err = "cannot open file: " + path;
        return false;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return true;
}

std::string format_param(double v) {
    std::ostringstream os;
    double r = std::llround(v);
    if (v == r && std::fabs(v) < 1e15) {
        os << (long long)r;
    } else {
        os << v;
    }
    return os.str();
}

std::string shell_quote(const std::string& s) {
    return "\"" + s + "\"";
}

bool is_reset_port(const std::string& name) {
    return name == "rst_n" || name == "rst" || name == "reset_n" ||
           name == "reset";
}

int g_temp_counter = 0;

double vcd_timescale_to_seconds(const std::string& unit) {
    if (unit == "s") {
        return 1.0;
    }
    if (unit == "ms") {
        return 1e-3;
    }
    if (unit == "us") {
        return 1e-6;
    }
    if (unit == "ns") {
        return 1e-9;
    }
    if (unit == "ps") {
        return 1e-12;
    }
    if (unit == "fs") {
        return 1e-15;
    }
    return 1e-12; /* default to ps, matching generated testbenches */
}

bool parse_vcd_timescale(const std::string& s, double& scale) {
    size_t k = 0;
    while (k < s.size() && (isdigit((unsigned char)s[k]) || s[k] == '.')) {
        k++;
    }
    if (k == 0) {
        return false;
    }
    double num = strtod(s.substr(0, k).c_str(), NULL);
    std::string unit = s.substr(k);
    size_t j = 0;
    while (j < unit.size() && isspace((unsigned char)unit[j])) {
        j++;
    }
    unit = unit.substr(j);
    scale = num * vcd_timescale_to_seconds(unit);
    return true;
}

}  /* namespace */

bool vt_cosim_find_tool(const std::string& base, std::string& path,
                        std::string& err) {
    const char* env = getenv("PATH");
    if (!env) {
        err = "PATH environment variable is not set";
        return false;
    }
#ifdef _WIN32
    const char sep = ';';
    const char* const exts[] = {"", ".exe"};
#else
    const char sep = ':';
    const char* const exts[] = {""};
#endif
    std::vector<std::string> dirs;
    std::string cur;
    for (const char* e = env;; e++) {
        if (*e == sep || *e == '\0') {
            if (!cur.empty()) {
                dirs.push_back(cur);
            }
            cur.clear();
            if (*e == '\0') {
                break;
            }
        } else {
            cur += *e;
        }
    }
    for (size_t i = 0; i < dirs.size(); i++) {
        for (size_t k = 0; k < sizeof(exts) / sizeof(exts[0]); k++) {
            std::filesystem::path p =
                std::filesystem::path(dirs[i]) / (base + exts[k]);
            std::error_code ec;
            if (std::filesystem::exists(p, ec) &&
                std::filesystem::is_regular_file(p, ec)) {
                path = p.string();
                return true;
            }
        }
    }
    err = base + " was not found on PATH";
    return false;
}

bool vt_cosim_parse_module(const std::string& verilog_path,
                           VlogModuleInfo& out, std::string& err) {
    std::string src;
    if (!read_text_file(verilog_path, src, err)) {
        return false;
    }
    std::vector<VlogTok> toks;
    if (!vlog_lex(src, toks, err)) {
        return false;
    }
    VlogParser p(toks);
    VlogModule mod;
    if (!vp_parse_module(p, mod)) {
        err = p.err.empty() ? "Verilog parse failed" : p.err;
        return false;
    }
    out.name = mod.name;
    out.param_names = mod.param_order;
    out.param_defaults.clear();
    for (size_t i = 0; i < mod.param_order.size(); i++) {
        out.param_defaults.push_back(mod.param_defaults[mod.param_order[i]]);
    }
    VlogSim sim;
    std::string ignored;
    if (!sim_build(mod, std::map<std::string, double>(), sim, ignored)) {
        err = ignored;
        return false;
    }
    out.ports.clear();
    for (size_t i = 0; i < mod.ports.size(); i++) {
        const VlogModule::Port& port = mod.ports[i];
        VlogModuleInfo::Port ip;
        ip.name = port.name;
        ip.is_input = port.is_input;
        ip.is_output = port.is_output;
        ip.is_reg = port.is_reg;
        std::map<std::string, int>::const_iterator w =
            sim.widths.find(port.name);
        ip.width = (w != sim.widths.end()) ? w->second : 1;
        out.ports.push_back(ip);
    }
    return true;
}

bool vt_cosim_run_builtin(const std::string& verilog_path,
                          const std::map<std::string, double>& params,
                          double clock_hz, double t_stop,
                          const CosimOptions& opts,
                          CosimResult& out, std::string& err) {
    if (clock_hz <= 0.0) {
        err = "clock frequency must be positive";
        return false;
    }
    std::string src;
    if (!read_text_file(verilog_path, src, err)) {
        return false;
    }
    std::vector<VlogTok> toks;
    if (!vlog_lex(src, toks, err)) {
        return false;
    }
    VlogParser p(toks);
    VlogModule mod;
    if (!vp_parse_module(p, mod)) {
        err = p.err.empty() ? "Verilog parse failed" : p.err;
        return false;
    }
    VlogSim sim;
    if (!sim_build(mod, params, sim, err)) {
        return false;
    }
    double T = 1.0 / clock_hz;
    int n = (int)(t_stop / T) + 1;
    if (n < 1) {
        n = 1;
    }
    out.times.assign(n, 0.0);
    out.signals.clear();
    for (size_t i = 0; i < mod.ports.size(); i++) {
        if (mod.ports[i].is_output) {
            out.signals.push_back(CosimSignal(mod.ports[i].name));
        }
    }
    out.from_iverilog = false;
    for (int k = 0; k < n; k++) {
        double t = k * T;
        out.times[k] = t;
        if (k > 0) {
            sim.posedge(opts, t);
        }
        for (size_t s = 0; s < out.signals.size(); s++) {
            out.signals[s].levels.push_back(sim.output_value(out.signals[s].name));
        }
    }
    return true;
}

/* Generates a self-checking testbench, runs iverilog + vvp on it, and
   resamples the dumped VCD onto the builtin evaluator's clock grid.
   Ports named rst_n, rst, reset_n or reset are driven by a power-up
   reset sequence (asserted at t = 0, released before the first clock
   edge) so the design starts from defined state in both paths. */
bool vt_cosim_run_iverilog(const std::string& verilog_path,
                           const VlogModuleInfo& info,
                           const std::map<std::string, double>& params,
                           double clock_hz, double t_stop,
                           const CosimOptions& opts,
                           CosimResult& out, std::string& err) {
    std::string iverilog, vvp;
    if (!vt_cosim_find_tool("iverilog", iverilog, err)) {
        return false;
    }
    if (!vt_cosim_find_tool("vvp", vvp, err)) {
        return false;
    }
    if (clock_hz <= 0.0) {
        err = "clock frequency must be positive";
        return false;
    }
    bool has_clk = false;
    for (size_t i = 0; i < info.ports.size(); i++) {
        if (info.ports[i].name == "clk") {
            has_clk = true;
        }
    }
    if (!has_clk) {
        err = "design " + info.name + " has no clk port for the cosim testbench";
        return false;
    }
    double T = 1.0 / clock_hz;
    long long half_ps = (long long)std::llround(T * 0.5 * 1e12);
    if (half_ps < 1) {
        half_ps = 1;
    }
    long long end_ps = (long long)std::llround((t_stop + T) * 1e12);

    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() /
                   ("vtrace_cosim_" + std::to_string((long)std::clock()) +
                    "_" + std::to_string(g_temp_counter++));
    std::error_code ec;
    fs::create_directories(dir, ec);
    if (ec) {
        err = "cannot create temporary directory: " + ec.message();
        return false;
    }
    fs::path tb = dir / "cosim_tb.v";
    fs::path bin = dir / "cosim_tb.bin";
    fs::path vcd = dir / "cosim_tb.vcd";

    {
        std::ofstream os(tb.string().c_str());
        if (!os) {
            err = "cannot write generated testbench: " + tb.string();
            fs::remove_all(dir);
            return false;
        }
        std::string vcd_path = vcd.string();
        std::replace(vcd_path.begin(), vcd_path.end(), '\\', '/');
        os << "`timescale 1ps / 1ps\n";
        os << "module cosim_tb;\n";
        os << "    reg clk;\n";
        std::vector<std::string> reset_ports;
        for (size_t i = 0; i < info.ports.size(); i++) {
            const VlogModuleInfo::Port& port = info.ports[i];
            if (port.name == "clk") {
                continue;
            }
            if (port.is_output) {
                os << "    wire " << port.name << ";\n";
            } else {
                os << "    reg " << port.name << ";\n";
                if (is_reset_port(port.name)) {
                    reset_ports.push_back(port.name);
                }
            }
        }
        os << "    " << info.name << " #(";
        for (size_t i = 0; i < info.param_names.size(); i++) {
            std::map<std::string, double>::const_iterator it =
                params.find(info.param_names[i]);
            double v = (it != params.end()) ? it->second
                                            : info.param_defaults[i];
            if (i > 0) {
                os << ", ";
            }
            os << "." << info.param_names[i] << "(" << format_param(v) << ")";
        }
        os << ") dut (\n";
        std::vector<std::string> conns;
        conns.push_back(".clk(clk)");
        for (size_t i = 0; i < info.ports.size(); i++) {
            const VlogModuleInfo::Port& port = info.ports[i];
            if (port.name == "clk") {
                continue;
            }
            conns.push_back("." + port.name + "(" + port.name + ")");
        }
        for (size_t i = 0; i < conns.size(); i++) {
            os << "        " << conns[i];
            if (i + 1 < conns.size()) {
                os << ",";
            }
            os << "\n";
        }
        os << "    );\n";
        os << "    initial clk = 1'b1;\n";
        os << "    always #" << half_ps << " clk = ~clk;\n";
        os << "    initial begin\n";
        os << "        $dumpfile(\"" << vcd_path << "\");\n";
        os << "        $dumpvars(0, cosim_tb);\n";
        for (std::map<std::string, int>::const_iterator it =
                 opts.input_defaults.begin();
             it != opts.input_defaults.end(); ++it) {
            if (is_reset_port(it->first)) {
                continue;
            }
            os << "        " << it->first << " = " << it->second << ";\n";
        }
        for (size_t i = 0; i < reset_ports.size(); i++) {
            os << "        " << reset_ports[i] << " = 1'b0;\n";
        }
        /* Each stimulus drives its input to level during [t_start, t_end)
           and back to the input default at t_end; events are emitted as
           cumulative delays in time order. */
        struct StimEvent {
            double t;
            std::string input;
            int level;
        };
        std::vector<StimEvent> evs;
        for (size_t i = 0; i < opts.stimulus.size(); i++) {
            const CosimStimulus& st = opts.stimulus[i];
            if (is_reset_port(st.input)) {
                continue;
            }
            int def = 0;
            std::map<std::string, int>::const_iterator it =
                opts.input_defaults.find(st.input);
            if (it != opts.input_defaults.end()) {
                def = it->second;
            }
            StimEvent start;
            start.t = st.t_start;
            start.input = st.input;
            start.level = st.level;
            evs.push_back(start);
            if (st.t_end > st.t_start) {
                StimEvent stop;
                stop.t = st.t_end;
                stop.input = st.input;
                stop.level = def;
                evs.push_back(stop);
            }
        }
        std::stable_sort(evs.begin(), evs.end(),
                         [](const StimEvent& a, const StimEvent& b) {
                             return a.t < b.t;
                         });
        double cur_t = 0.0;
        for (size_t i = 0; i < evs.size(); i++) {
            long long dt_ps =
                (long long)std::llround((evs[i].t - cur_t) * 1e12);
            if (dt_ps < 0) {
                dt_ps = 0;
            }
            os << "        #" << dt_ps << " " << evs[i].input << " = "
               << evs[i].level << ";\n";
            cur_t = evs[i].t;
        }
        os << "    end\n";
        for (size_t i = 0; i < reset_ports.size(); i++) {
            os << "    initial begin\n";
            os << "        #" << half_ps << " " << reset_ports[i] << " = 1'b1;\n";
            os << "    end\n";
        }
        os << "    initial begin\n";
        os << "        #" << end_ps << " $finish;\n";
        os << "    end\n";
        os << "endmodule\n";
    }

    std::string cmd = shell_quote(iverilog) + " -o " + shell_quote(bin.string()) +
                      " " + shell_quote(tb.string()) + " " +
                      shell_quote(verilog_path);
#ifdef _WIN32
    /* cmd /c mangles commands that start with a quote unless the whole
       command line is wrapped in an extra quote pair. */
    cmd = "\"" + cmd + "\"";
#endif
    int rc = std::system(cmd.c_str());
    if (rc != 0) {
        err = "iverilog compilation failed for " + verilog_path;
        fs::remove_all(dir);
        return false;
    }
    cmd = shell_quote(vvp) + " " + shell_quote(bin.string());
#ifdef _WIN32
    cmd = "\"" + cmd + "\"";
#endif
    rc = std::system(cmd.c_str());
    if (rc != 0) {
        err = "vvp simulation failed";
        fs::remove_all(dir);
        return false;
    }

    std::vector<std::string> names;
    for (size_t i = 0; i < info.ports.size(); i++) {
        if (info.ports[i].is_output) {
            names.push_back(info.ports[i].name);
        }
    }
    bool ok = vt_cosim_read_vcd(vcd.string(), clock_hz, t_stop, names, out, err);
    fs::remove_all(dir);
    if (!ok) {
        return false;
    }
    out.from_iverilog = true;
    return true;
}

bool vt_cosim_run(const std::string& verilog_path,
                  const VlogModuleInfo& info,
                  const std::map<std::string, double>& params,
                  double clock_hz, double t_stop,
                  const CosimOptions& opts,
                  CosimResult& out, std::string& err) {
    std::string iverilog, vvp;
    if (vt_cosim_find_tool("iverilog", iverilog, err) &&
        vt_cosim_find_tool("vvp", vvp, err)) {
        return vt_cosim_run_iverilog(verilog_path, info, params, clock_hz,
                                     t_stop, opts, out, err);
    }
    bool ok = vt_cosim_run_builtin(verilog_path, params, clock_hz, t_stop,
                                   opts, out, err);
    if (ok) {
        err.clear();
    }
    return ok;
}

bool vt_cosim_write_vcd(const CosimResult& res, const std::string& path,
                        std::string& err) {
    std::ofstream os(path.c_str());
    if (!os) {
        err = "cannot write VCD: " + path;
        return false;
    }
    os << "$version\n\tVeriTrace cosim\n$end\n";
    os << "$timescale\n\t1ns\n$end\n";
    os << "$scope module cosim_tb\n$end\n";
    std::vector<std::string> ids;
    for (size_t i = 0; i < res.signals.size(); i++) {
        if (i >= 90) {
            err = "too many signals for VCD identifier range";
            return false;
        }
        std::string id(1, (char)('!' + (int)i));
        ids.push_back(id);
        os << "$var wire 1 " << id << " " << res.signals[i].name << " $end\n";
    }
    os << "$upscope\n$end\n";
    os << "$enddefinitions\n$end\n";
    os << "#0\n";
    for (size_t i = 0; i < res.signals.size(); i++) {
        int v = res.signals[i].levels.empty() ? 0 : res.signals[i].levels[0];
        os << v << ids[i] << "\n";
    }
    long long last_ns = 0;
    for (size_t k = 1; k < res.times.size(); k++) {
        long long ns = (long long)std::llround(res.times[k] * 1e9);
        if (ns <= last_ns) {
            continue;
        }
        last_ns = ns;
        std::ostringstream changes;
        bool any = false;
        for (size_t i = 0; i < res.signals.size(); i++) {
            int prev = res.signals[i].levels[k - 1];
            int cur = res.signals[i].levels[k];
            if (cur != prev) {
                changes << cur << ids[i] << "\n";
                any = true;
            }
        }
        if (any) {
            os << "#" << ns << "\n" << changes.str();
        }
    }
    return true;
}

bool vt_cosim_read_vcd(const std::string& path, double clock_hz,
                       double t_stop,
                       const std::vector<std::string>& signal_names,
                       CosimResult& out, std::string& err) {
    std::ifstream in(path.c_str());
    if (!in) {
        err = "cannot open VCD: " + path;
        return false;
    }
    std::set<std::string> wanted(signal_names.begin(), signal_names.end());
    std::map<std::string, std::string> id_to_name;
    std::map<std::string, std::vector<std::pair<double, int> > > events;
    double scale = 1e-12;
    double cur_time = 0.0;
    bool in_defs = false;
    bool pending_ts = false;
    std::string line;
    while (std::getline(in, line)) {
        size_t b = line.find_first_not_of(" \t\r\n");
        if (b == std::string::npos) {
            continue;
        }
        size_t e = line.find_last_not_of(" \t\r\n");
        line = line.substr(b, e - b + 1);
        if (line.empty()) {
            continue;
        }
        std::istringstream ls(line);
        std::string tok;
        ls >> tok;
        if (tok == "$timescale") {
            std::string rest;
            std::getline(ls, rest);
            size_t rb = rest.find_first_not_of(" \t\r");
            if (rb != std::string::npos) {
                size_t re = rest.find_last_not_of(" \t\r");
                std::string r = rest.substr(rb, re - rb + 1);
                if (r != "$end") {
                    std::istringstream rs(r);
                    std::string a, unit;
                    rs >> a >> unit;
                    if (!parse_vcd_timescale(a, scale) && !unit.empty()) {
                        parse_vcd_timescale(a + unit, scale);
                    }
                }
            } else {
                pending_ts = true;
            }
            continue;
        }
        if (pending_ts) {
            pending_ts = false;
            if (tok != "$end") {
                parse_vcd_timescale(tok, scale);
            }
            continue;
        }
        if (tok == "$var") {
            std::string type, width_s, id, name;
            ls >> type >> width_s >> id >> name;
            if (wanted.count(name)) {
                id_to_name[id] = name;
            }
            continue;
        }
        if (tok == "$enddefinitions") {
            in_defs = true;
            continue;
        }
        if (!in_defs) {
            continue;
        }
        if (tok[0] == '#') {
            cur_time = strtod(tok.c_str() + 1, NULL) * scale;
            continue;
        }
        if (tok[0] == 'b' || tok[0] == 'B') {
            std::string bits, id;
            ls >> bits >> id;
            std::map<std::string, std::string>::const_iterator it =
                id_to_name.find(id);
            if (it == id_to_name.end()) {
                continue;
            }
            uint64_t v = 0;
            size_t nbits = bits.size() < 64 ? bits.size() : 64;
            for (size_t k = 0; k < nbits; k++) {
                v = (v << 1) | (bits[k] == '1' ? 1 : 0);
            }
            events[it->second].push_back(
                std::make_pair(cur_time, v != 0 ? 1 : 0));
        } else if (tok[0] == 'r' || tok[0] == 'R') {
            std::string real_s, id;
            ls >> real_s >> id;
            std::map<std::string, std::string>::const_iterator it =
                id_to_name.find(id);
            if (it == id_to_name.end()) {
                continue;
            }
            double rv = strtod(real_s.c_str() + 1, NULL);
            events[it->second].push_back(
                std::make_pair(cur_time, rv != 0.0 ? 1 : 0));
        } else if ((tok[0] == '0' || tok[0] == '1') && tok.size() >= 2) {
            std::string id = tok.substr(1);
            std::map<std::string, std::string>::const_iterator it =
                id_to_name.find(id);
            if (it == id_to_name.end()) {
                continue;
            }
            events[it->second].push_back(
                std::make_pair(cur_time, tok[0] == '1' ? 1 : 0));
        }
        /* x and z states are treated as low */
    }
    in.close();

    if (clock_hz <= 0.0) {
        err = "clock frequency must be positive";
        return false;
    }
    double T = 1.0 / clock_hz;
    int n = (int)(t_stop / T) + 1;
    if (n < 1) {
        n = 1;
    }
    double eps = T * 1e-6;
    out.times.assign(n, 0.0);
    out.signals.clear();
    for (size_t s = 0; s < signal_names.size(); s++) {
        const std::string& name = signal_names[s];
        std::map<std::string, std::vector<std::pair<double, int> > >::const_iterator
            it = events.find(name);
        if (it == events.end()) {
            err = "signal " + name + " was not found in VCD " + path;
            return false;
        }
        std::vector<std::pair<double, int> > evs = it->second;
        std::stable_sort(evs.begin(), evs.end(),
                         [](const std::pair<double, int>& a,
                            const std::pair<double, int>& b) {
                             return a.first < b.first;
                         });
        out.signals.push_back(CosimSignal(name));
        CosimSignal& sig = out.signals.back();
        for (int k = 0; k < n; k++) {
            double t = k * T;
            out.times[k] = t;
            int level = 0;
            for (size_t i = 0; i < evs.size(); i++) {
                if (evs[i].first <= t + eps) {
                    level = evs[i].second;
                } else {
                    break;
                }
            }
            sig.levels.push_back(level);
        }
    }
    return true;
}

int vt_cosim_sample_level(const CosimResult& res, int signal_index, double t) {
    if (signal_index < 0 || signal_index >= (int)res.signals.size()) {
        return 0;
    }
    const CosimSignal& sig = res.signals[signal_index];
    if (sig.levels.empty() || res.times.empty()) {
        return 0;
    }
    int lo = 0;
    int hi = (int)res.times.size() - 1;
    int ans = 0;
    while (lo <= hi) {
        int mid = lo + (hi - lo) / 2;
        if (res.times[mid] <= t) {
            ans = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    if (ans >= (int)sig.levels.size()) {
        ans = (int)sig.levels.size() - 1;
    }
    return sig.levels[ans];
}

bool vt_cosim_build_analog(const Netlist& nl,
                           const std::vector<VerilogBlock>& blocks,
                           const CosimResult& res,
                           CosimAnalog& out, std::string& err) {
    if (!nl.has_gnd) {
        err = "analog build requires a ground net";
        return false;
    }
    out.s = vt_mna_new();
    if (!out.s) {
        err = "vt_mna_new allocation failed";
        return false;
    }
    auto add_node = [&](const std::string& name) -> int {
        if (name == nl.gnd_net) {
            return 0;
        }
        std::map<std::string, int>::const_iterator it = out.net_node.find(name);
        if (it != out.net_node.end()) {
            return it->second;
        }
        int idx = vt_mna_add_node(out.s, name.c_str());
        if (idx < 0) {
            return -1;
        }
        out.net_node[name] = idx;
        return idx;
    };
    /* Nodes are created on demand by the stamps below; nets that touch no
       element (spare header pins, bus nets) stay out of the MNA system. */
    for (size_t i = 0; i < nl.comps.size(); i++) {
        const NetlistComp& comp = nl.comps[i];
        if (!comp.is_passive) {
            continue;
        }
        int kind = 0;
        if (comp.category == "resistor") {
            kind = VT_MNA_R;
        } else if (comp.category == "capacitor") {
            kind = VT_MNA_C;
        } else if (comp.category == "inductor") {
            kind = VT_MNA_L;
        } else {
            continue;
        }
        int na = add_node(comp.net_a);
        int nb = add_node(comp.net_b);
        if (na < 0 || nb < 0) {
            err = "missing node for component " + comp.ref;
            return false;
        }
        vt_mna_elem e;
        memset(&e, 0, sizeof(e));
        e.kind = kind;
        e.val = comp.value;
        e.n_p = na;
        e.n_m = nb;
        int idx = vt_mna_add_elem(out.s, &e);
        if (idx < 0) {
            err = "element add failed for " + comp.ref;
            return false;
        }
        out.comp_elem[comp.ref] = idx;
    }
    auto pin_net = [&](const std::string& ref, const std::string& pin,
                       std::string& net) -> bool {
        for (size_t pi = 0; pi < nl.pins.size(); pi++) {
            if (nl.pins[pi].ref == ref && nl.pins[pi].pin == pin) {
                net = nl.pins[pi].net;
                return true;
            }
        }
        return false;
    };
    auto attr_num = [&](const NetlistComp& c, const char* name,
                        double& val) -> bool {
        std::map<std::string, double>::const_iterator it =
            c.num_attrs.find(name);
        if (it == c.num_attrs.end()) {
            return false;
        }
        val = it->second;
        return true;
    };
    /* A rail driven by an LDO output pin is held by the LDO model itself;
       an ideal source in parallel would leave the branch currents
       undetermined. */
    std::set<std::string> ldo_out_nets;
    for (size_t i = 0; i < nl.comps.size(); i++) {
        const NetlistComp& comp = nl.comps[i];
        if (comp.is_passive ||
            comp.part_name.compare(0, 8, "AMS1117-") != 0) {
            continue;
        }
        std::string nout;
        if (pin_net(comp.ref, "VOUT", nout)) {
            ldo_out_nets.insert(nout);
        }
    }
    for (std::map<std::string, double>::const_iterator it = nl.rails.begin();
         it != nl.rails.end(); ++it) {
        int n = add_node(it->first);
        if (n < 0) {
            err = "missing node for rail " + it->first;
            return false;
        }
        if (ldo_out_nets.count(it->first)) {
            continue;
        }
        vt_mna_elem e;
        memset(&e, 0, sizeof(e));
        e.kind = VT_MNA_VSRC;
        e.val = it->second;
        e.n_p = n;
        e.n_m = 0;
        int idx = vt_mna_add_elem(out.s, &e);
        if (idx < 0) {
            err = "rail source add failed for " + it->first;
            return false;
        }
        out.rail_elem[it->first] = idx;
    }
    for (size_t i = 0; i < nl.comps.size(); i++) {
        const NetlistComp& comp = nl.comps[i];
        if (comp.is_passive) {
            continue;
        }
        vt_mna_elem e;
        memset(&e, 0, sizeof(e));
        if (comp.category == "led") {
            std::string na, nk;
            if (!pin_net(comp.ref, "A", na) || !pin_net(comp.ref, "K", nk)) {
                err = "LED " + comp.ref + " needs A and K connected";
                return false;
            }
            int np = add_node(na);
            int nm = add_node(nk);
            if (np < 0 || nm < 0) {
                err = "missing node for component " + comp.ref;
                return false;
            }
            /* Vf is quoted at the rated test current; fold the series
               resistance into the junction voltage and solve Is from the
               Shockley law. */
            double vf = 2.0;
            double inom = 0.02;
            attr_num(comp, "vf", vf);
            attr_num(comp, "max_i", inom);
            if (inom <= 0.0) {
                inom = 0.02;
            }
            double n_exp = 1.8;
            double rs = 5.0;
            double vd = vf - inom * rs;
            if (vd < 0.5) {
                vd = 0.5;
            }
            e.kind = VT_MNA_LED;
            e.n_p = np;
            e.n_m = nm;
            e.n_exp = n_exp;
            e.rs = rs;
            e.isat = inom / (std::exp(vd / (n_exp * VT_MNA_VT)) - 1.0);
        } else if (comp.category == "diode") {
            std::string na, nk;
            if (!pin_net(comp.ref, "A", na) || !pin_net(comp.ref, "K", nk)) {
                err = "diode " + comp.ref + " needs A and K connected";
                return false;
            }
            int np = add_node(na);
            int nm = add_node(nk);
            if (np < 0 || nm < 0) {
                err = "missing node for component " + comp.ref;
                return false;
            }
            /* 1N4148 SPICE parameters: Is 2.52 nA, N 1.752, Rs 0.568 ohm */
            e.kind = VT_MNA_DIODE;
            e.n_p = np;
            e.n_m = nm;
            e.isat = 2.52e-9;
            e.n_exp = 1.752;
            e.rs = 0.568;
        } else if (comp.category == "mosfet") {
            std::string ng, nd, ns;
            if (!pin_net(comp.ref, "G", ng) || !pin_net(comp.ref, "D", nd) ||
                !pin_net(comp.ref, "S", ns)) {
                err = "MOSFET " + comp.ref + " needs G, D and S connected";
                return false;
            }
            int ngn = add_node(ng);
            int ndn = add_node(nd);
            int nsn = add_node(ns);
            if (ngn < 0 || ndn < 0 || nsn < 0) {
                err = "missing node for component " + comp.ref;
                return false;
            }
            /* 2N7002: Vgs(th) 2.1 V, kn sized for 5 ohm Rds(on) at
               Vgs = 5 V, channel-length modulation 0.01 /V */
            e.kind = VT_MNA_NMOS;
            e.n_p = ndn;
            e.n_m = nsn;
            e.n_g = ngn;
            e.vth = 2.1;
            e.kn = 0.07;
            e.lambda = 0.01;
        } else if (comp.part_name.compare(0, 8, "AMS1117-") == 0) {
            std::string nin, nout, ngnd;
            if (!pin_net(comp.ref, "VIN", nin) ||
                !pin_net(comp.ref, "VOUT", nout) ||
                !pin_net(comp.ref, "GND", ngnd)) {
                err = "LDO " + comp.ref + " needs VIN, VOUT and GND connected";
                return false;
            }
            int np = add_node(nout);
            int nm = add_node(ngnd);
            int ngn = add_node(nin);
            if (np < 0 || nm < 0 || ngn < 0) {
                err = "missing node for component " + comp.ref;
                return false;
            }
            /* closed-loop output resistance and 5 mA quiescent current
               from the AMS1117 datasheet */
            e.kind = VT_MNA_LDO;
            e.n_p = np;
            e.n_m = nm;
            e.n_g = ngn;
            e.vset = std::atof(comp.part_name.c_str() + 8);
            if (!(e.vset > 0.0)) {
                err = "cannot read LDO setpoint from " + comp.part_name;
                return false;
            }
            e.ron = 0.05;
            e.iq = 0.005;
        } else {
            continue;
        }
        int idx = vt_mna_add_elem(out.s, &e);
        if (idx < 0) {
            err = "element add failed for " + comp.ref;
            return false;
        }
        out.comp_elem[comp.ref] = idx;
    }
    /* Thevenin sources. Defaults when the .vtc block omits attributes:
       vhigh 5 V, vlow 0 V, rout 1 ohm. */
    for (size_t b = 0; b < blocks.size(); b++) {
        const VerilogBlock& block = blocks[b];
        for (size_t o = 0; o < block.outs.size(); o++) {
            const VerilogOut& out_spec = block.outs[o];
            std::string net = out_spec.target;
            if (out_spec.target.find('.') != std::string::npos) {
                bool found = false;
                for (size_t pi = 0; pi < nl.pins.size(); pi++) {
                    if (nl.pins[pi].ref + "." + nl.pins[pi].pin ==
                        out_spec.target) {
                        net = nl.pins[pi].net;
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    err = "verilog out target not in netlist: " + out_spec.target;
                    return false;
                }
            }
            int target_node = add_node(net);
            if (target_node < 0) {
                err = "missing node for verilog target net " + net;
                return false;
            }
            int sig_idx = -1;
            for (size_t si = 0; si < res.signals.size(); si++) {
                if (res.signals[si].name == out_spec.signal) {
                    sig_idx = (int)si;
                    break;
                }
            }
            if (sig_idx < 0) {
                err = "no cosim waveform for output " + out_spec.signal;
                return false;
            }
            std::string internal = "cosim_src_" + block.name + "_" +
                                   out_spec.signal;
            int ni = vt_mna_add_node(out.s, internal.c_str());
            if (ni < 0) {
                err = "internal node allocation failed for " + internal;
                return false;
            }
            double vhigh = out_spec.has_vhigh ? out_spec.vhigh : 5.0;
            double vlow = out_spec.has_vlow ? out_spec.vlow : 0.0;
            double rout = out_spec.has_rout ? out_spec.rout : 1.0;
            int init_level = vt_cosim_sample_level(res, sig_idx, 0.0);
            vt_mna_elem e1;
            memset(&e1, 0, sizeof(e1));
            e1.kind = VT_MNA_VSRC;
            e1.val = init_level != 0 ? vhigh : vlow;
            e1.n_p = target_node;
            e1.n_m = ni;
            int vsrc = vt_mna_add_elem(out.s, &e1);
            if (vsrc < 0) {
                err = "Thevenin source add failed for " + out_spec.signal;
                return false;
            }
            vt_mna_elem e2;
            memset(&e2, 0, sizeof(e2));
            e2.kind = VT_MNA_R;
            e2.val = rout;
            e2.n_p = ni;
            e2.n_m = 0;
            if (vt_mna_add_elem(out.s, &e2) < 0) {
                err = "Thevenin rout add failed for " + out_spec.signal;
                return false;
            }
            TheveninSource th;
            th.vsrc_idx = vsrc;
            th.signal_index = sig_idx;
            th.vhigh = vhigh;
            th.vlow = vlow;
            out.thev.push_back(th);
        }
    }
    return true;
}

void vt_cosim_step_hook(void *user_data, int step, double t) {
    (void)step;
    CosimDriver* d = static_cast<CosimDriver*>(user_data);
    if (!d || !d->ana || !d->ana->s || !d->res) {
        return;
    }
    for (size_t i = 0; i < d->ana->thev.size(); i++) {
        const TheveninSource& th = d->ana->thev[i];
        int level = vt_cosim_sample_level(*d->res, th.signal_index, t);
        double v = level != 0 ? th.vhigh : th.vlow;
        vt_mna_set_elem_val(d->ana->s, th.vsrc_idx, v);
    }
}

}  /* namespace vtrace */