#include "lexer.hpp"

#include <cstdlib>

namespace vtrace {

namespace {

bool is_ident_start(char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

bool is_ident_cont(char c) {
    /* '+' and '-' continue identifiers so pin names like V+ and V- lex as
       one token; "--" stays the chain operator (handled in lex_ident). */
    return is_ident_start(c) || (c >= '0' && c <= '9') || c == '.' ||
           c == '+' || c == '-';
}

bool is_digit(char c) {
    return c >= '0' && c <= '9';
}

bool is_alpha(char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

bool is_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

bool is_punct_char(char c) {
    switch (c) {
        case '{': case '}': case '(': case ')':
        case '[': case ']': case ',': case ':':
        case ';': case '=': case '.': case '+':
        case '-': case '*': case '/': case '<':
        case '>':
            return true;
        default:
            return false;
    }
}

struct Lexer {
    const std::string& src;
    std::vector<Token>& toks;
    std::vector<Diagnostic>& diags;
    std::size_t pos = 0;
    int line = 1;
    int col = 1;

    Lexer(const std::string& s, std::vector<Token>& t, std::vector<Diagnostic>& d)
        : src(s), toks(t), diags(d) {}

    char peek(std::size_t off = 0) const {
        return pos + off < src.size() ? src[pos + off] : '\0';
    }

    void advance() {
        char c = src[pos++];
        if (c == '\n') {
            line++;
            col = 1;
        } else {
            col++;
        }
    }

    void emit(TokKind kind, std::size_t start, int start_line, int start_col,
              const std::string& cooked = std::string()) {
        Token t{};
        t.kind = kind;
        t.text = src.substr(start, pos - start);
        t.cooked = cooked;
        t.start = start;
        t.end = pos;
        t.line = start_line;
        t.col = start_col;
        toks.push_back(t);
    }

    void diagnostic(const std::string& message) {
        Diagnostic d;
        d.line = line;
        d.col = col;
        d.message = message;
        diags.push_back(d);
    }

    void lex_whitespace() {
        int tl = line, tc = col;
        std::size_t start = pos;
        while (pos < src.size() && is_space(src[pos])) {
            advance();
        }
        emit(TokKind::Whitespace, start, tl, tc);
    }

    void lex_comment() {
        int tl = line, tc = col;
        std::size_t start = pos;
        if (peek(1) == '/') {
            while (pos < src.size() && src[pos] != '\n') {
                advance();
            }
            emit(TokKind::Comment, start, tl, tc);
            return;
        }
        advance();
        advance();
        while (pos < src.size()) {
            if (peek() == '*' && peek(1) == '/') {
                advance();
                advance();
                emit(TokKind::Comment, start, tl, tc);
                return;
            }
            advance();
        }
        diagnostic("unterminated block comment");
        emit(TokKind::Invalid, start, tl, tc);
    }

    void lex_ident() {
        int tl = line, tc = col;
        std::size_t start = pos;
        while (pos < src.size() && is_ident_cont(src[pos])) {
            if (src[pos] == '-' && pos + 1 < src.size() && src[pos + 1] == '-') {
                break;
            }
            advance();
        }
        emit(TokKind::Ident, start, tl, tc);
    }

    void lex_number() {
        int tl = line, tc = col;
        std::size_t start = pos;
        bool neg = false;
        if (peek() == '-' && is_digit(peek(1))) {
            neg = true;
            advance();
        }
        while (is_digit(peek())) {
            advance();
        }
        if (peek() == '.' && is_digit(peek(1))) {
            advance();
            while (is_digit(peek())) {
                advance();
            }
        }
        if (peek() == 'e' || peek() == 'E') {
            char e1 = peek(1);
            char e2 = peek(2);
            if (is_digit(e1) || ((e1 == '+' || e1 == '-') && is_digit(e2))) {
                advance();
                if (peek() == '+' || peek() == '-') {
                    advance();
                }
                while (is_digit(peek())) {
                    advance();
                }
            }
        }
        std::string suffix;
        while (is_alpha(peek()) || peek() == '%') {
            suffix += src[pos];
            advance();
        }
        std::string body = src.substr(start, pos - start);
        if (!suffix.empty()) {
            body.erase(body.size() - suffix.size());
        }
        Token t{};
        t.kind = TokKind::Num;
        t.text = src.substr(start, pos - start);
        t.start = start;
        t.end = pos;
        t.line = tl;
        t.col = tc;
        t.value = strtod(body.c_str(), nullptr);
        t.suffix = suffix;
        t.is_negative = neg;
        toks.push_back(t);
    }

    void lex_string() {
        int tl = line, tc = col;
        std::size_t start = pos;
        advance();
        std::string cooked;
        bool closed = false;
        while (pos < src.size()) {
            char ch = src[pos];
            if (ch == '"') {
                advance();
                closed = true;
                break;
            }
            if (ch == '\\' && pos + 1 < src.size()) {
                advance();
                char esc = src[pos];
                switch (esc) {
                    case 'n': cooked += '\n'; break;
                    case 't': cooked += '\t'; break;
                    case 'r': cooked += '\r'; break;
                    case '\\': cooked += '\\'; break;
                    case '"': cooked += '"'; break;
                    default:
                        cooked += '\\';
                        cooked += esc;
                        break;
                }
                advance();
                continue;
            }
            cooked += ch;
            advance();
        }
        if (closed) {
            Token t{};
            t.kind = TokKind::Str;
            t.text = src.substr(start, pos - start);
            t.cooked = cooked;
            t.start = start;
            t.end = pos;
            t.line = tl;
            t.col = tc;
            toks.push_back(t);
        } else {
            diagnostic("unterminated string literal");
            emit(TokKind::Invalid, start, tl, tc);
        }
    }

    void run() {
        while (pos < src.size()) {
            char c = src[pos];
            if (is_space(c)) {
                lex_whitespace();
            } else if (c == '/' && peek(1) == '/') {
                lex_comment();
            } else if (c == '/' && peek(1) == '*') {
                lex_comment();
            } else if (is_ident_start(c)) {
                lex_ident();
            } else if (is_digit(c) ||
                       (c == '.' && is_digit(peek(1))) ||
                       (c == '-' && is_digit(peek(1)))) {
                lex_number();
            } else if (c == '"') {
                lex_string();
            } else if (c == '-' && peek(1) == '-') {
                int tl = line, tc = col;
                std::size_t start = pos;
                advance();
                advance();
                emit(TokKind::Punct, start, tl, tc);
            } else if (c == '-' && peek(1) == '>') {
                int tl = line, tc = col;
                std::size_t start = pos;
                advance();
                advance();
                emit(TokKind::Punct, start, tl, tc);
            } else if (c == '+' && peek(1) == '-') {
                int tl = line, tc = col;
                std::size_t start = pos;
                advance();
                advance();
                emit(TokKind::Punct, start, tl, tc);
            } else if (is_punct_char(c)) {
                int tl = line, tc = col;
                std::size_t start = pos;
                advance();
                emit(TokKind::Punct, start, tl, tc);
            } else {
                int tl = line, tc = col;
                std::size_t start = pos;
                std::string msg = "unexpected character '";
                msg += c;
                msg += "'";
                diagnostic(msg);
                advance();
                emit(TokKind::Invalid, start, tl, tc);
            }
        }
        Token eof{};
        eof.kind = TokKind::EndOfFile;
        eof.start = pos;
        eof.end = pos;
        eof.line = line;
        eof.col = col;
        toks.push_back(eof);
    }
};

}  /* namespace */

bool vt_si_scale(const std::string& suffix, double& scale) {
    struct Exact {
        const char* name;
        double scale;
    };
    static const Exact kExact[] = {
        {"", 1.0},   {"s", 1.0},    {"%", 0.01}, {"mm", 1e-3},
        {"mil", 25.4e-6}, {"um", 1e-6}, {"ohm", 1.0}, {"Hz", 1.0},
        {"V", 1.0},  {"A", 1.0},    {"W", 1.0},  {"F", 1.0}, {"H", 1.0},
    };
    for (const Exact& e : kExact) {
        if (suffix == e.name) {
            scale = e.scale;
            return true;
        }
    }

    struct Prefix {
        const char* p;
        double scale;
    };
    static const Prefix kPrefix[] = {
        {"p", 1e-12}, {"n", 1e-9}, {"u", 1e-6}, {"m", 1e-3},
        {"k", 1e3},   {"M", 1e6},  {"G", 1e9},
    };
    if (suffix.size() == 1) {
        for (const Prefix& p : kPrefix) {
            if (suffix == p.p) {
                scale = p.scale;
                return true;
            }
        }
        return false;
    }

    static const char* kUnits[] = {"Hz", "ohm", "V", "A", "W", "F", "H", "s"};
    for (const char* unit : kUnits) {
        std::size_t ulen = std::string(unit).size();
        if (suffix.size() > ulen &&
            suffix.compare(suffix.size() - ulen, ulen, unit) == 0) {
            std::string prefix = suffix.substr(0, suffix.size() - ulen);
            for (const Prefix& p : kPrefix) {
                if (prefix == p.p) {
                    scale = p.scale;
                    return true;
                }
            }
        }
    }
    return false;
}

std::vector<Token> vt_lex(const std::string& source, std::vector<Diagnostic>& diags) {
    std::vector<Token> toks;
    Lexer lex(source, toks, diags);
    lex.run();
    return toks;
}

}  /* namespace vtrace */