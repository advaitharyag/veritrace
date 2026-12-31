#ifndef VTRACE_CORE_BENCH_GEN_HPP
#define VTRACE_CORE_BENCH_GEN_HPP

#include "netlist.hpp"
#include "parser.hpp"

#include <string>
#include <vector>

namespace vtrace {

struct BenchGenResult {
    std::string plan_path;
    std::vector<std::string> diags;
};

/* Generates bench_plan.json in out_dir.

   Test points: one labeled SMD test point TP1, TP2, ... per unique net
   named in a test { ... } voltage check, in order of first appearance.
   Expected and tolerance are taken from the first check on that net and
   converted to integer millivolts. Coordinates (mm) are the board
   placement of the first connected component that has one; nets without
   a placed component fall back to the board center, or 0,0 when the
   board has no declared size.

   Bring-up order: power rails in declaration order, then the test nets
   not already listed. Returns false with err set on file failures. */
bool vt_bench_generate(const ParseResult& parsed, const Netlist& nl,
                       const std::string& out_dir,
                       BenchGenResult& out, std::string& err);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_BENCH_GEN_HPP */