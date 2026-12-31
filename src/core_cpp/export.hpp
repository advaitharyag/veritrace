#ifndef VTRACE_CORE_EXPORT_HPP
#define VTRACE_CORE_EXPORT_HPP

#include "netlist.hpp"
#include "parser.hpp"
#include "pcb_model.hpp"
#include "parts_db.hpp"

#include <string>
#include <vector>

namespace vtrace {

struct ExportOptions {
    std::string project;    /* design name; output subfolder */
    std::string out_dir;    /* output root, e.g. "out" */
    std::string matlab_dir; /* folder holding the .m scripts; "" skips copies */

    ExportOptions() : project("project"), out_dir("out") {}
};

struct ExportResult {
    std::vector<std::string> files;   /* every file written */
};

struct ThermalField {
    int nx;
    int ny;
    double cell_m;
    std::vector<double> temp_c;   /* row-major by iy, x fastest */

    ThermalField() : nx(0), ny(0), cell_m(0.0) {}
};

/* Writes under out_dir/project/:
     pcb/<project>.kicad_pcb   KiCad 10 S-expression board
     pcb/<project>.kicad_sch   KiCad 10 S-expression schematic
     pcb/gerbers/F.Cu.gtl      RS-274X copper top
     pcb/gerbers/B.Cu.gbl      RS-274X copper bottom
     pcb/gerbers/Edge.Cuts.gm1 RS-274X board outline
     pcb/gerbers/F.SilkS.gto   RS-274X silkscreen
     pcb/gerbers/<project>.drl Excellon drill file
     pcb/bom.csv               grouped bill of materials
     pcb/cpl.csv               pick-and-place centroids
     matlab/analyze_veritrace.m, matlab/verify_analytical.m  (copied from
        matlab_dir when it is set)
   Returns false with err set on the first failure. */
bool vt_export_all(const PcbBoard& board, const ParseResult& parsed,
                   const Netlist& nl, const PartsDb& db,
                   const ExportOptions& opts, ExportResult& out,
                   std::string& err);

/* CSV writers matching the column contract read by the MATLAB scripts. */
bool vt_export_sim_ac_csv(const std::string& path,
                          const std::vector<double>& freq_hz,
                          const std::vector<std::string>& nets,
                          const std::vector<double>& mag_db,
                          const std::vector<double>& phase_deg,
                          std::string& err);
bool vt_export_sim_tran_csv(const std::string& path,
                            const std::vector<double>& time_s,
                            const std::vector<std::string>& nets,
                            const std::vector<double>& volts,
                            std::string& err);
bool vt_export_thermal_csv(const std::string& path, const ThermalField& field,
                           std::string& err);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_EXPORT_HPP */
