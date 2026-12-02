#pragma once

// Local, standalone performance tracing for the "buting_perf" instrumentation.
//
// Every emitted line starts with the literal tag "[buting_perf] " followed by a
// JSON object.  The tag is deliberately stable so the companion Python report
// tool (src/slic3r/Utils/buting_perf_report.py) can recognise our lines without
// depending on Boost.Log formatting.
//
// Design goals:
//   * independent log file, never mixed with the regular application log;
//   * BEGIN / END pairs for function / feature / flow-step measurements;
//   * low overhead: only coarse-grained operations are traced;
//   * safe no-op when disabled via BUTING_PERF=0.

#include <cstdint>
#include <string>

namespace Slic3r {
namespace ButingPerf {

// Per-run file is created lazily on the first BEGIN/MARK.  Set BUTING_PERF_LOG
// to an explicit file or directory to override the default location
// (<data_dir>/log/buting_perf_<pid>_<timestamp>.log).
bool enabled();

// Build a unique operation id, e.g. "slice-42".  Useful for correlating a
// BEGIN in one thread with the matching END in another event.
std::string new_op(const char* prefix);

struct Token
{
    uint64_t    seq      = 0;
    int64_t     start_us = 0;
    std::string module;
    std::string func;
    std::string step;
    std::string op;

    explicit operator bool() const { return seq != 0; }
};

// Opens a BEGIN line and returns the token used by end().  Thread-safe.
Token begin(const char* module, const char* func, const char* step, const char* op = nullptr, const char* detail = nullptr);

// Closes the matching BEGIN line.  `token` is cleared afterwards.  Thread-safe.
void end(Token& token, const char* result = "ok", const char* detail = nullptr);

// One-shot marker (no duration).  Useful for "trigger" events.
void mark(const char* module, const char* func, const char* step, const char* op = nullptr, const char* detail = nullptr,
          const char* result = "ok");

// RAII BEGIN/END for synchronous scopes.
class Span
{
public:
    Span(const char* module, const char* func, const char* step, const char* op = nullptr, const char* detail = nullptr);
    ~Span();

    Span(const Span&)            = delete;
    Span& operator=(const Span&) = delete;

    void set_result(const char* result) { m_result = result ? result : "ok"; }
    void set_detail(const char* detail) { m_detail = detail ? detail : ""; }

    // Close the span explicitly (e.g. before entering a blocking UI call).
    void finish(const char* result = "ok", const char* detail = nullptr);

private:
    Token       m_token;
    std::string m_result = "ok";
    std::string m_detail;
    bool        m_active = false;
};

} // namespace ButingPerf
} // namespace Slic3r

#define BUTING_PERF_CONCAT2(a, b) a##b
#define BUTING_PERF_CONCAT(a, b)  BUTING_PERF_CONCAT2(a, b)

#define BUTING_PERF_SPAN(module, func, step)                                                                 \
    ::Slic3r::ButingPerf::Span BUTING_PERF_CONCAT(_buting_perf_span_, __LINE__)((module), (func), (step))

#define BUTING_PERF_SPAN_D(module, func, step, op, detail)                                                   \
    ::Slic3r::ButingPerf::Span BUTING_PERF_CONCAT(_buting_perf_span_, __LINE__)((module), (func), (step), (op), (detail))

#define BUTING_PERF_MARK(module, func, step)                                                                 \
    ::Slic3r::ButingPerf::mark((module), (func), (step))

#define BUTING_PERF_MARK_D(module, func, step, op, detail)                                                   \
    ::Slic3r::ButingPerf::mark((module), (func), (step), (op), (detail))
