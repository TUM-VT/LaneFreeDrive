#pragma once
#include <format>
#include <functional>
#include <cstddef>
#include <exception>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <zlib.h>

class DataRecorder {
    static constexpr std::size_t bufferSize = 64 * 1024;

    struct Output {
        gzFile file = nullptr;
        std::string buffer;
    };

    std::map<std::string, Output, std::less<>> outputs;

    static void flush(Output& out) {
        if (!out.file || out.buffer.empty()) return;
        if (gzfwrite(out.buffer.data(), 1, out.buffer.size(), out.file) != out.buffer.size()) {
            gzclose(out.file);
            out.file = nullptr;
            out.buffer.clear();
            throw std::runtime_error("Failed to write CSV output");
        }
        out.buffer.clear();
    }

    Output& get(std::string_view name) {
        auto it = outputs.find(name);
        if (it == outputs.end()) throw std::invalid_argument("Unknown recorder: " + std::string(name));
        return it->second;
    }

public:
    DataRecorder() = default;
    DataRecorder(const DataRecorder&) = delete;
    DataRecorder& operator=(const DataRecorder&) = delete;
    ~DataRecorder() { try { closeAll(); } catch (...) {} }

    void registerFile(const std::string& name, const std::string& path, std::string_view header) {
        if (outputs.contains(name)) throw std::invalid_argument("Duplicate recorder: " + name);
        auto& out = outputs[name];
        if (path.empty()) return;
        try {
            out.buffer.reserve(bufferSize);
            out.buffer.append(header);
            out.buffer.push_back('\n');
            out.file = gzopen(path.c_str(), path.ends_with(".gz") ? "wb3" : "wbT");
            if (!out.file) throw std::runtime_error("Cannot open " + path);
        }
        catch (...) { outputs.erase(name); throw; }
    }

    bool enabled(std::string_view name) const {
        auto it = outputs.find(name);
        return it != outputs.end() && it->second.file != nullptr;
    }

    template<class... Args>
    void write(std::string_view name, std::format_string<Args...> format, Args&&... args) {
        auto& out = get(name);
        if (!out.file) return;
        const auto start = out.buffer.size();
        try {
            std::format_to(std::back_inserter(out.buffer), format, std::forward<Args>(args)...);
            out.buffer.push_back('\n');
        }
        catch (...) { out.buffer.resize(start); throw; }
        if (out.buffer.size() >= bufferSize) flush(out);
    }

    void closeAll() {
        std::exception_ptr error;
        for (auto& [name, out] : outputs) {
            try {
                flush(out);
                if (out.file && gzclose(std::exchange(out.file, nullptr)) != Z_OK) throw std::runtime_error("Cannot close " + name);
            }
            catch (...) { if (!error) error = std::current_exception(); }
        }
        outputs.clear();
        if (error) std::rethrow_exception(error);
    }
};