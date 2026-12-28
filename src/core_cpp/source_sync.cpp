#include "source_sync.hpp"

#include "lexer.hpp"

#include <cstdio>

namespace vtrace {

SourceSync::SourceSync(std::string source) : src_(std::move(source)) {}

std::vector<PlaceSpan> SourceSync::collect_places() const {
    std::vector<PlaceSpan> places;
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex(src_, diags);
    std::vector<const Token*> sig;
    for (const Token& t : toks) {
        if (t.kind != TokKind::Whitespace && t.kind != TokKind::Comment) {
            sig.push_back(&t);
        }
    }
    std::size_t i = 0;
    while (i + 8 < sig.size()) {
        const Token& t = *sig[i];
        if (t.kind == TokKind::Ident && t.text == "place" &&
            sig[i + 1]->kind == TokKind::Ident &&
            sig[i + 2]->kind == TokKind::Ident && sig[i + 2]->text == "at" &&
            sig[i + 3]->kind == TokKind::Num &&
            sig[i + 4]->kind == TokKind::Punct && sig[i + 4]->text == "," &&
            sig[i + 5]->kind == TokKind::Num &&
            sig[i + 6]->kind == TokKind::Ident && sig[i + 6]->text == "rot" &&
            sig[i + 7]->kind == TokKind::Num) {
            PlaceSpan s;
            s.ref = sig[i + 1]->text;
            s.x_start = sig[i + 3]->start;
            s.x_end = sig[i + 3]->end;
            s.y_start = sig[i + 5]->start;
            s.y_end = sig[i + 5]->end;
            s.rot_start = sig[i + 7]->start;
            s.rot_end = sig[i + 7]->end;
            s.line = t.line;
            places.push_back(s);
            i += 8;
            continue;
        }
        i++;
    }
    return places;
}

bool SourceSync::patch(std::size_t start, std::size_t end,
                       const std::string& replacement, std::string& out) const {
    if (start > end || end > src_.size()) {
        return false;
    }
    out.clear();
    out.append(src_, 0, start);
    out.append(replacement);
    out.append(src_, end, std::string::npos);
    return true;
}

std::string SourceSync::format_mm(double value_mm) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", value_mm);
    std::string out(buf);
    out += "mm";
    return out;
}

std::string SourceSync::format_rot(double degrees) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", degrees);
    return std::string(buf);
}

bool SourceSync::set_place(const std::string& ref, double x_mm, double y_mm,
                           double rot_deg, std::string& out) const {
    std::vector<PlaceSpan> places = collect_places();
    const PlaceSpan* target = nullptr;
    for (const PlaceSpan& p : places) {
        if (p.ref == ref) {
            target = &p;
        }
    }
    if (target == nullptr) {
        return false;
    }
    /* Patch from the last span to the first so earlier offsets stay valid. */
    struct Edit {
        std::size_t start;
        std::size_t end;
        std::string replacement;
    };
    const Edit edits[3] = {
        {target->rot_start, target->rot_end, format_rot(rot_deg)},
        {target->y_start, target->y_end, format_mm(y_mm)},
        {target->x_start, target->x_end, format_mm(x_mm)},
    };
    std::string work = src_;
    for (const Edit& e : edits) {
        if (e.start > e.end || e.end > work.size()) {
            return false;
        }
        work = work.substr(0, e.start) + e.replacement + work.substr(e.end);
    }
    out = work;
    return true;
}

}  /* namespace vtrace */