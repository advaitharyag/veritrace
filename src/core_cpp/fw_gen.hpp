#ifndef VTRACE_CORE_FW_GEN_HPP
#define VTRACE_CORE_FW_GEN_HPP

#include "netlist.hpp"
#include "parser.hpp"

#include <string>
#include <vector>

namespace vtrace {

struct FwGenOptions {
    std::string project;   /* circuit name */
    std::string out_dir;   /* firmware directory, created when missing */
};

struct FwGenResult {
    std::string pins_h_path;
    std::string post_h_path;
    std::string post_c_path;
    std::vector<std::string> diags;
};

/* Generates portable C99 firmware headers and a bare-metal power-on self
   test from the parsed .vtc tests and the resolved netlist:

     board_pins.h  rail voltages in millivolts and Q16 fixed-point ADC
                   scaling macros for every test net fed by a resistor
                   divider (top resistor to a rail, bottom to ground)
     board_post.h  POST_OK, one failure bit per test, and the
                   board_post_run declaration taking one measured
                   millivolt value per checked net
     board_post.c  integer fixed-point window checks against the exact
                   test expectations and tolerances

   All arithmetic in the generated POST is int32_t fixed point in
   millivolts. Returns false with err set on directory or file failures.
   Nets that are not driven by a divider get no scaling macros. */
bool vt_fw_generate(const ParseResult& parsed, const Netlist& nl,
                    const FwGenOptions& opt, FwGenResult& out,
                    std::string& err);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_FW_GEN_HPP */