#pragma once

#include <fstream>
#include <string>

inline std::ofstream& logStream() {
    static std::ofstream stream;
    return stream;
}

inline void initLogFile(const std::string& path) {
    std::ofstream& stream = logStream();
    if (stream.is_open()) {
        stream.close();
    }
    stream.open(path, std::ios::out | std::ios::trunc);
}

inline void logLine(const std::string& message) {
    std::ofstream& stream = logStream();
    if (!stream.is_open()) {
        return;
    }
    stream << message << '\n';
    stream.flush();
}
