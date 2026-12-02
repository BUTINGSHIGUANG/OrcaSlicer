#include "ButingPerf.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "libslic3r/Utils.hpp"

#if defined(_WIN32)
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
#else
    #include <unistd.h>
#endif

namespace Slic3r {
namespace ButingPerf {
namespace {

using Clock = std::chrono::steady_clock;

constexpr const char* kTag = "[buting_perf] ";

struct State
{
    std::mutex          mutex;
    std::ofstream       out;
    bool                enabled     = false;
    bool                initialized = false;
    std::atomic<uint64_t> seq{0};
};

State& state()
{
    static State s;
    return s;
}

int64_t current_pid()
{
#if defined(_WIN32)
    return static_cast<int64_t>(::GetCurrentProcessId());
#else
    return static_cast<int64_t>(::getpid());
#endif
}

int64_t current_tid()
{
#if defined(_WIN32)
    return static_cast<int64_t>(::GetCurrentThreadId());
#else
    return static_cast<int64_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));
#endif
}

int64_t mono_us()
{
    static const Clock::time_point t0 = Clock::now();
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count();
}

int64_t wall_ms()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string escape_json(const std::string& value)
{
    std::string out;
    out.reserve(value.size() + 8);
    for (unsigned char c : value) {
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                out += buf;
            } else {
                out += static_cast<char>(c);
            }
            break;
        }
    }
    return out;
}

std::string timestamp_for_filename()
{
    const std::time_t now = std::time(nullptr);
    std::tm           tm{};
#if defined(_WIN32)
    localtime_s(&tm, &now);
#else
    localtime_r(&now, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}

std::filesystem::path default_log_path()
{
    std::filesystem::path dir;
    const std::string data = Slic3r::data_dir();
    if (!data.empty())
        dir = std::filesystem::path(data) / "log";
    else
        dir = std::filesystem::current_path();

    std::filesystem::create_directories(dir);
    return dir / ("buting_perf_" + std::to_string(current_pid()) + "_" + timestamp_for_filename() + ".log");
}

std::filesystem::path resolve_log_path()
{
    if (const char* custom = std::getenv("BUTING_PERF_LOG"); custom != nullptr && *custom != '\0') {
        std::filesystem::path p(custom);
        std::error_code       ec;
        if (std::filesystem::is_directory(p, ec))
            return p / ("buting_perf_" + std::to_string(current_pid()) + "_" + timestamp_for_filename() + ".log");
        if (p.has_parent_path())
            std::filesystem::create_directories(p.parent_path());
        return p;
    }
    return default_log_path();
}

bool env_disabled()
{
    const char* value = std::getenv("BUTING_PERF");
    if (value == nullptr || *value == '\0')
        return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return v == "0" || v == "false" || v == "off" || v == "no";
}

void write_header_locked()
{
    State& s = state();
    s.out << kTag << "{\"event\":\"HEADER\",\"version\":1,\"ts_ms\":" << wall_ms() << ",\"pid\":" << current_pid()
          << ",\"tid\":" << current_tid() << ",\"app\":\"Snapmaker_Orca\",\"tool\":\"buting_perf\"}\n";
    s.out.flush();
}

void ensure_initialized_locked()
{
    State& s = state();
    if (s.initialized)
        return;
    s.initialized = true;

    if (env_disabled())
        return;

    try {
        const std::filesystem::path path = resolve_log_path();
        s.out.open(path, std::ios::out | std::ios::app | std::ios::binary);
        if (!s.out.is_open())
            return;
        s.enabled = true;
        write_header_locked();
    } catch (...) {
        s.enabled = false;
    }
}

void write_line(const std::string& line)
{
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mutex);
    ensure_initialized_locked();
    if (!s.enabled || !s.out.is_open())
        return;
    try {
        s.out << line << '\n';
        s.out.flush();
    } catch (...) {
        s.enabled = false;
    }
}

std::string common_fields(const Token& t, const char* event)
{
    std::string line;
    line.reserve(256);
    line += kTag;
    line += "{\"event\":\"";
    line += event;
    line += "\",\"seq\":";
    line += std::to_string(t.seq);
    line += ",\"pid\":";
    line += std::to_string(current_pid());
    line += ",\"tid\":";
    line += std::to_string(current_tid());
    line += ",\"module\":\"";
    line += escape_json(t.module);
    line += "\",\"func\":\"";
    line += escape_json(t.func);
    line += "\",\"step\":\"";
    line += escape_json(t.step);
    line += "\",\"op\":\"";
    line += escape_json(t.op);
    line += "\"";
    return line;
}

} // namespace

bool enabled()
{
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mutex);
    ensure_initialized_locked();
    return s.enabled;
}

std::string new_op(const char* prefix)
{
    const uint64_t id = state().seq.fetch_add(1, std::memory_order_relaxed) + 1;
    std::string    out = (prefix != nullptr && *prefix != '\0') ? std::string(prefix) : std::string("op");
    out += "-";
    out += std::to_string(current_pid());
    out += "-";
    out += std::to_string(id);
    return out;
}

Token begin(const char* module, const char* func, const char* step, const char* op, const char* detail)
{
    Token t;
    if (!enabled())
        return t;

    t.seq      = state().seq.fetch_add(1, std::memory_order_relaxed) + 1;
    t.start_us = mono_us();
    t.module   = module ? module : "";
    t.func     = func ? func : "";
    t.step     = step ? step : "";
    t.op       = op ? op : "";

    std::string line = common_fields(t, "BEGIN");
    line += ",\"ts_ms\":";
    line += std::to_string(wall_ms());
    line += ",\"mono_us\":";
    line += std::to_string(t.start_us);
    if (detail != nullptr) {
        line += ",\"detail\":\"";
        line += escape_json(detail);
        line += "\"";
    }
    line += "}";
    write_line(line);
    return t;
}

void end(Token& token, const char* result, const char* detail)
{
    if (token.seq == 0)
        return;

    std::string line = common_fields(token, "END");
    line += ",\"dur_us\":";
    line += std::to_string(mono_us() - token.start_us);
    line += ",\"result\":\"";
    line += escape_json(result ? result : "ok");
    line += "\"";
    if (detail != nullptr) {
        line += ",\"detail\":\"";
        line += escape_json(detail);
        line += "\"";
    }
    line += "}";
    write_line(line);
    token = Token{};
}

void mark(const char* module, const char* func, const char* step, const char* op, const char* detail, const char* result)
{
    if (!enabled())
        return;

    Token t;
    t.seq    = state().seq.fetch_add(1, std::memory_order_relaxed) + 1;
    t.module = module ? module : "";
    t.func   = func ? func : "";
    t.step   = step ? step : "";
    t.op     = op ? op : "";

    std::string line = common_fields(t, "MARK");
    line += ",\"ts_ms\":";
    line += std::to_string(wall_ms());
    line += ",\"mono_us\":";
    line += std::to_string(mono_us());
    line += ",\"result\":\"";
    line += escape_json(result ? result : "ok");
    line += "\"";
    if (detail != nullptr) {
        line += ",\"detail\":\"";
        line += escape_json(detail);
        line += "\"";
    }
    line += "}";
    write_line(line);
}

Span::Span(const char* module, const char* func, const char* step, const char* op, const char* detail)
{
    if (!enabled())
        return;
    m_token = begin(module, func, step, op, detail);
    if (m_token)
        m_active = true;
}

Span::~Span()
{
    if (m_active)
        end(m_token, m_result.c_str(), m_detail.empty() ? nullptr : m_detail.c_str());
}

void Span::finish(const char* result, const char* detail)
{
    if (!m_active)
        return;
    m_active = false;
    end(m_token, result ? result : "ok", detail != nullptr ? detail : (m_detail.empty() ? nullptr : m_detail.c_str()));
}

} // namespace ButingPerf
} // namespace Slic3r
