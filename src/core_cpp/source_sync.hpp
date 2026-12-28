#ifndef VTRACE_CORE_SOURCE_SYNC_HPP
#define VTRACE_CORE_SOURCE_SYNC_HPP

#include <cstddef>
#include <string>
#include <vector>

namespace vtrace {

/* Byte spans of the three numeric literals in one
   "place REF at Xmm, Ymm rot DEG" statement. */
struct PlaceSpan {
    std::string ref;
    std::size_t x_start;
    std::size_t x_end;
    std::size_t y_start;
    std::size_t y_end;
    std::size_t rot_start;
    std::size_t rot_end;
    int line;

    PlaceSpan()
        : x_start(0), x_end(0), y_start(0), y_end(0),
          rot_start(0), rot_end(0), line(0) {}
};

/* Patches .vtc source in place so GUI edits (PCB drag, rotation) change only
   the targeted byte spans and leave every other byte, comment and space
   untouched. */
class SourceSync {
public:
    explicit SourceSync(std::string source);

    const std::string& source() const { return src_; }

    std::vector<PlaceSpan> collect_places() const;

    /* Splices replacement over [start, end) and writes the result to out. */
    bool patch(std::size_t start, std::size_t end, const std::string& replacement,
               std::string& out) const;

    /* Rewrites the place statement of ref. Returns false when ref has no
       place statement or a span is out of range. */
    bool set_place(const std::string& ref, double x_mm, double y_mm,
                   double rot_deg, std::string& out) const;

    static std::string format_mm(double value_mm);
    static std::string format_rot(double degrees);

private:
    std::string src_;
};

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_SOURCE_SYNC_HPP */