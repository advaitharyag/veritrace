#include "lexer.hpp"

#include <cstdio>
#include <string>

using namespace vtrace;

static int g_failures = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_failures++;                                               \
        }                                                               \
    } while (0)

static std::string join_texts(const std::vector<Token>& toks) {
    std::string out;
    for (const Token& t : toks) {
        out += t.text;
    }
    return out;
}

static void test_lossless_over_full_source(void) {
    std::string src =
        "// power rails\n"
        "VCC -- AMS1117-3.3.VIN\n"
        "/* decoupling */\n"
        "C1 = 100n ; 10 uF alternative\n"
        "U1.VDD -> \"VDD 3V3\"\n"
        "R2 = 4.7k, R3 = -10\n";
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex(src, diags);
    CHECK(diags.empty());
    CHECK(join_texts(toks) == src);
}

static void test_kinds_and_values(void) {
    std::string src = "R1 = 10k -- GND";
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex(src, diags);
    CHECK(diags.empty());
    CHECK(toks.size() == 10);
    CHECK(toks[0].kind == TokKind::Ident && toks[0].text == "R1");
    CHECK(toks[1].kind == TokKind::Whitespace);
    CHECK(toks[2].kind == TokKind::Punct && toks[2].text == "=");
    CHECK(toks[3].kind == TokKind::Whitespace);
    CHECK(toks[4].kind == TokKind::Num);
    CHECK(toks[4].value == 10.0);
    CHECK(toks[4].suffix == "k");
    CHECK(toks[5].kind == TokKind::Whitespace);
    CHECK(toks[6].kind == TokKind::Punct && toks[6].text == "--");
    CHECK(toks[7].kind == TokKind::Whitespace);
    CHECK(toks[8].kind == TokKind::Ident && toks[8].text == "GND");
    CHECK(toks[9].kind == TokKind::EndOfFile);
}

static void test_negative_number(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("-10k + -2", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Num);
    CHECK(toks[0].is_negative);
    CHECK(toks[0].value == -10.0);
    CHECK(toks[0].suffix == "k");
    /* "-2": the minus only binds when followed directly by a digit. */
    CHECK(toks[4].kind == TokKind::Num && toks[4].is_negative);
    CHECK(toks[4].value == -2.0);
}

static void test_exponent_and_leading_dot(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("1e6 2.5e-3 .5 1e", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Num);
    CHECK(toks[0].value == 1e6);
    CHECK(toks[0].suffix.empty());
    CHECK(toks[2].kind == TokKind::Num && toks[2].value == 2.5e-3);
    CHECK(toks[4].kind == TokKind::Num && toks[4].value == 0.5);
    /* Trailing "1e" keeps the e as an (invalid) suffix instead of an
       exponent, so the parser can report it clearly. */
    CHECK(toks[6].kind == TokKind::Num);
    CHECK(toks[6].value == 1.0);
    CHECK(toks[6].suffix == "e");
}

static void test_comments_and_line_cols(void) {
    std::string src = "A\n// note\n/* block\n   span */B";
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex(src, diags);
    CHECK(diags.empty());
    CHECK(join_texts(toks) == src);
    CHECK(toks[0].kind == TokKind::Ident && toks[0].line == 1 && toks[0].col == 1);
    CHECK(toks[1].kind == TokKind::Whitespace);
    CHECK(toks[2].kind == TokKind::Comment && toks[2].line == 2);
    /* Block comment spans lines 3-4; B starts on line 4, col 11. */
    size_t b_idx = 0;
    for (size_t i = 0; i < toks.size(); i++) {
        if (toks[i].kind == TokKind::Ident && toks[i].text == "B") {
            b_idx = i;
        }
    }
    CHECK(toks[b_idx].line == 4);
    CHECK(toks[b_idx].col == 11);
}

static void test_string_escapes(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("\"a\\nb\\tc\\\"d\\\\e\"", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Str);
    CHECK(toks[0].cooked == "a\nb\tc\"d\\e");
}

static void test_dotted_ident(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("U1.VIN", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Ident);
    CHECK(toks[0].text == "U1.VIN");

    /* Pin names like V+ and V- stay inside one identifier token. */
    toks = vt_lex("U4.V+", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Ident && toks[0].text == "U4.V+");
    toks = vt_lex("U4.V- -- GND", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Ident && toks[0].text == "U4.V-");
    CHECK(toks[2].kind == TokKind::Punct && toks[2].text == "--");

    /* A bare "--" chain operator never merges into an identifier. */
    toks = vt_lex("R1--R2", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Ident && toks[0].text == "R1");
    CHECK(toks[1].kind == TokKind::Punct && toks[1].text == "--");
    CHECK(toks[2].kind == TokKind::Ident && toks[2].text == "R2");
}

static void test_multi_char_punct(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("-- -> +-", diags);
    CHECK(diags.empty());
    CHECK(toks[0].kind == TokKind::Punct && toks[0].text == "--");
    CHECK(toks[2].kind == TokKind::Punct && toks[2].text == "->");
    CHECK(toks[4].kind == TokKind::Punct && toks[4].text == "+-");
}

static void test_invalid_tokens(void) {
    std::vector<Diagnostic> diags;
    std::vector<Token> toks = vt_lex("a @ b", diags);
    CHECK(diags.size() == 1);
    CHECK(diags[0].line == 1 && diags[0].col == 3);
    CHECK(toks[2].kind == TokKind::Invalid);
    CHECK(toks[2].text == "@");
    CHECK(join_texts(toks) == "a @ b");

    diags.clear();
    toks = vt_lex("/* open", diags);
    CHECK(diags.size() == 1);
    CHECK(toks[0].kind == TokKind::Invalid);
    CHECK(join_texts(toks) == "/* open");

    diags.clear();
    toks = vt_lex("\"open", diags);
    CHECK(diags.size() == 1);
    CHECK(toks[0].kind == TokKind::Invalid);
    CHECK(join_texts(toks) == "\"open");
}

static void test_si_scale(void) {
    struct Case {
        const char* suffix;
        double scale;
        bool ok;
    };
    static const Case cases[] = {
        {"", 1.0, true},        {"s", 1.0, true},       {"%", 0.01, true},
        {"mm", 1e-3, true},     {"mil", 25.4e-6, true}, {"um", 1e-6, true},
        {"p", 1e-12, true},     {"n", 1e-9, true},      {"u", 1e-6, true},
        {"m", 1e-3, true},      {"k", 1e3, true},       {"M", 1e6, true},
        {"G", 1e9, true},               {"kHz", 1e3, true},     {"MHz", 1e6, true},     {"Hz", 1.0, true},
        {"V", 1.0, true},       {"mV", 1e-3, true},     {"kV", 1e3, true},
        {"A", 1.0, true},       {"mA", 1e-3, true},     {"W", 1.0, true},
        {"F", 1.0, true},       {"uF", 1e-6, true},     {"nF", 1e-9, true},
        {"pF", 1e-12, true},    {"H", 1.0, true},       {"uH", 1e-6, true},
        {"ohm", 1.0, true},     {"kohm", 1e3, true},    {"ms", 1e-3, true},
        {"us", 1e-6, true},     {"ns", 1e-9, true},     {"xyz", 0.0, false},
        {"K", 0.0, false},      {"sec", 0.0, false},
    };
    for (const Case& c : cases) {
        double scale = 0.0;
        bool ok = vt_si_scale(c.suffix, scale);
        CHECK(ok == c.ok);
        if (ok) {
            CHECK(scale == c.scale);
        }
    }
}

int main(void) {
    test_lossless_over_full_source();
    test_kinds_and_values();
    test_negative_number();
    test_exponent_and_leading_dot();
    test_comments_and_line_cols();
    test_string_escapes();
    test_dotted_ident();
    test_multi_char_punct();
    test_invalid_tokens();
    test_si_scale();

    if (g_failures != 0) {
        std::printf("lexer tests: %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("lexer tests: all passed\n");
    return 0;
}