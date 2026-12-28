#ifndef VTRACE_CORE_LEXER_HPP
#define VTRACE_CORE_LEXER_HPP

#include <cstddef>
#include <string>
#include <vector>

namespace vtrace {

enum class TokKind {
    Whitespace,
    Comment,
    Ident,
    Num,
    Str,
    Punct,
    Invalid,
    EndOfFile,
};

struct Token {
    TokKind kind;
    std::string text;      /* exact source slice this token covers */
    std::string cooked;    /* decoded payload for Str, empty otherwise */
    std::size_t start;     /* byte offset of text in the source */
    std::size_t end;       /* byte offset just past text */
    int line;
    int col;
    double value;          /* parsed value for Num */
    std::string suffix;    /* SI suffix of Num, empty when none */
    bool is_negative;      /* Num was written with a leading minus */
};

struct Diagnostic {
    int line;
    int col;
    std::string message;
};

/* Decodes an SI suffix such as "p", "k", "kHz", "uF", "mil" or "mm" into a
   multiplicative scale. Returns false when the suffix is not recognised. */
bool vt_si_scale(const std::string& suffix, double& scale);

/* Tokenises source losslessly: the concatenation of every token text equals
   the source byte for byte. Comments, whitespace and unknown bytes are all
   preserved as tokens so that source_sync can patch the file later. */
std::vector<Token> vt_lex(const std::string& source, std::vector<Diagnostic>& diags);

}  /* namespace vtrace */

#endif  /* VTRACE_CORE_LEXER_HPP */