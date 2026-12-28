#ifndef VTRACE_CORE_PARSER_HPP
#define VTRACE_CORE_PARSER_HPP

#include "lexer.hpp"

#include <string>
#include <vector>

namespace vtrace {

struct AttrValue {
    enum class Kind { Num, Str, Bool };
    Kind kind;
    double num;           /* scaled by the SI suffix */
    std::string suffix;   /* raw suffix, empty when none */
    std::string str;
    bool flag;

    AttrValue() : kind(Kind::Num), num(0.0), flag(false) {}
};

struct Attr {
    std::string name;
    AttrValue value;
};

struct PowerDecl {
    std::string name;
    double voltage;       /* volts */
    int line;
    int col;

    PowerDecl() : voltage(0.0), line(0), col(0) {}
};

enum class CompKind { Passive, Part, ModuleInst };

struct ComponentDecl {
    std::string ref;
    CompKind kind;
    std::string part_name;      /* Part and ModuleInst */
    bool value_is_param;        /* module body: value is a param reference */
    std::string param_name;
    double value;               /* scaled passive value */
    std::string value_suffix;
    std::vector<Attr> attrs;
    int line;
    int col;

    ComponentDecl()
        : kind(CompKind::Passive), value_is_param(false), value(0.0), line(0), col(0) {}
};

struct ConnChainElem {
    enum class Kind { Ref, Group };
    Kind kind;
    std::string name;                  /* Ref: net, reference or dotted pin */
    std::vector<std::string> members;  /* Group: parallel components */
    int line;
    int col;

    ConnChainElem() : kind(Kind::Ref), line(0), col(0) {}
};

struct Connection {
    std::vector<ConnChainElem> elems;
    int line;
    int col;

    Connection() : line(0), col(0) {}
};

struct VerilogParam {
    std::string name;
    double value;
    std::string suffix;
};

struct VerilogOut {
    std::string signal;
    std::string target;          /* dotted pin reference */
    double vhigh;
    double vlow;
    double rout;
    bool has_vhigh;
    bool has_vlow;
    bool has_rout;

    VerilogOut()
        : vhigh(0.0), vlow(0.0), rout(0.0),
          has_vhigh(false), has_vlow(false), has_rout(false) {}
};

struct VerilogBlock {
    std::string name;
    std::string file;
    std::vector<VerilogParam> params;
    double clock_hz;
    bool has_clock;
    std::vector<VerilogOut> outs;
    int line;
    int col;

    VerilogBlock() : clock_hz(0.0), has_clock(false), line(0), col(0) {}
};

struct NetConstraint {
    std::string net;
    std::vector<Attr> attrs;
    int line;
    int col;

    NetConstraint() : line(0), col(0) {}
};

struct RequireSpec {
    std::string target;          /* dotted pin reference */
    double distance;             /* metres */
    int line;
    int col;

    RequireSpec() : distance(0.0), line(0), col(0) {}
};

struct SimSpec {
    bool op;
    bool has_ac;
    double ac_f0;
    double ac_f1;
    int ac_points;
    bool has_tran;
    double tran_t0;
    double tran_t1;
    double tran_step;
    int line;
    int col;

    SimSpec()
        : op(false), has_ac(false), ac_f0(0.0), ac_f1(0.0), ac_points(0),
          has_tran(false), tran_t0(0.0), tran_t1(0.0), tran_step(0.0),
          line(0), col(0) {}
};

struct TestCheck {
    std::string net;
    double value;
    double tol;              /* fraction when tol_is_pct, else absolute */
    bool tol_is_pct;
    int line;
    int col;

    TestCheck() : value(0.0), tol(0.0), tol_is_pct(false), line(0), col(0) {}
};

struct TestSpec {
    std::string name;
    std::vector<TestCheck> checks;
    int line;
    int col;

    TestSpec() : line(0), col(0) {}
};

struct BoardPlace {
    std::string ref;
    double x_mm;
    double y_mm;
    double rot_deg;
    int line;
    int col;

    BoardPlace() : x_mm(0.0), y_mm(0.0), rot_deg(0.0), line(0), col(0) {}
};

struct BoardStackup {
    std::string name;
    double er;
    double copper_m;      /* metres */
    double dielectric_m;  /* metres */
};

struct BoardPlane {
    std::string net;
    std::string layer;
};

struct BoardKeepout {
    std::string name;
    std::string layer;
    double x_m;
    double y_m;
    double w_m;
    double h_m;
};

struct BoardRoute {
    std::string scope;
    double width_m;
    double clearance_m;
};

struct BoardSpec {
    bool has_size;
    double size_w_m;
    double size_h_m;
    bool has_stackup;
    BoardStackup stackup;
    std::vector<BoardPlane> planes;
    std::vector<BoardKeepout> keepouts;
    std::vector<BoardPlace> places;
    bool has_testpoints;
    std::string testpoints_mode;
    std::string testpoints_from;
    bool has_route;
    BoardRoute route;
    int line;
    int col;

    BoardSpec()
        : has_size(false), size_w_m(0.0), size_h_m(0.0), has_stackup(false),
          has_testpoints(false), has_route(false), line(0), col(0) {}
};

struct ModuleParam {
    std::string name;
    double value;
    std::string suffix;
    int line;
    int col;

    ModuleParam() : value(0.0), line(0), col(0) {}
};

struct ModuleDef {
    std::string name;
    std::vector<ModuleParam> params;
    std::vector<ComponentDecl> components;
    std::vector<Connection> connections;
    int line;
    int col;

    ModuleDef() : line(0), col(0) {}
};

struct Circuit {
    std::string name;
    std::vector<PowerDecl> powers;
    std::vector<ComponentDecl> components;
    std::vector<Connection> connections;
    std::vector<VerilogBlock> verilogs;
    std::vector<NetConstraint> net_constraints;
    std::vector<RequireSpec> require_specs;
    SimSpec sim;
    std::vector<TestSpec> tests;
    BoardSpec board;
    int line;
    int col;

    Circuit() : line(0), col(0) {}
};

struct ParseResult {
    Circuit circuit;
    std::vector<ModuleDef> modules;
    std::vector<Diagnostic> diagnostics;
    std::vector<Token> tokens;
    bool ok;

    ParseResult() : ok(false) {}
};

/* Parses a complete .vtc source. Lexer diagnostics are merged into
   out.diagnostics; out.tokens keeps the full lossless token list. */
bool vt_parse(const std::string& source, ParseResult& out);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_PARSER_HPP */