#include "../../firmware/src/estimation/orientation.h"

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

enum class OutputFormat { Jsonl, Csv };

std::string trim(const std::string& input) {
    std::size_t start = 0;
    while (start < input.size() && std::isspace(static_cast<unsigned char>(input[start]))) {
        ++start;
    }
    std::size_t end = input.size();
    while (end > start && std::isspace(static_cast<unsigned char>(input[end - 1]))) {
        --end;
    }
    return input.substr(start, end - start);
}

bool parse_float(const std::string& token, float& out) {
    const std::string cleaned = trim(token);
    if (cleaned.empty()) {
        return false;
    }
    char* end_ptr = nullptr;
    const float value = std::strtof(cleaned.c_str(), &end_ptr);
    if (end_ptr != cleaned.c_str() + cleaned.size()) {
        return false;
    }
    out = value;
    return true;
}

bool parse_sample_csv(const std::string& line,
                      hexplorer::Vector3& accel,
                      hexplorer::Vector3& gyro,
                      float& dt) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) {
        fields.push_back(item);
    }
    if (fields.size() != 7) {
        return false;
    }
    float values[7]{};
    for (std::size_t i = 0; i < 7; ++i) {
        if (!parse_float(fields[i], values[i])) {
            return false;
        }
    }
    accel = {values[0], values[1], values[2]};
    gyro = {values[3], values[4], values[5]};
    dt = values[6];
    return true;
}

void write_result(std::ostream& out,
                  OutputFormat format,
                  std::size_t line_no,
                  bool valid,
                  const hexplorer::Attitude& attitude) {
    const float roll = attitude.roll_rad == 0.f ? 0.f : attitude.roll_rad;
    const float pitch = attitude.pitch_rad == 0.f ? 0.f : attitude.pitch_rad;
    out << std::fixed << std::setprecision(6);
    if (format == OutputFormat::Jsonl) {
        if (valid) {
            out << "{\"line\":" << line_no
                << ",\"valid\":true"
                << ",\"roll_rad\":" << roll
                << ",\"pitch_rad\":" << pitch
                << ",\"upside_down\":" << (attitude.upside_down ? "true" : "false")
                << "}\n";
        } else {
            out << "{\"line\":" << line_no
                << ",\"valid\":false"
                << ",\"roll_rad\":null"
                << ",\"pitch_rad\":null"
                << ",\"upside_down\":null}\n";
        }
        return;
    }

    if (valid) {
        out << line_no << ",1," << roll << ',' << pitch << ','
            << (attitude.upside_down ? 1 : 0) << '\n';
    } else {
        out << line_no << ",0,,,\n";
    }
}

void print_usage(const char* prog) {
    std::cerr << "Usage:\n"
              << "  " << prog << " [--format jsonl|csv] [input.csv]\n"
              << "  " << prog << " [--format jsonl|csv] --once ax,ay,az,gx,gy,gz,dt\n\n"
              << "Input CSV columns: ax,ay,az,gx,gy,gz,dt (units: m/s^2, rad/s, s).\n"
              << "Blank lines, '#' comments, and header lines are skipped.\n"
              << "A line containing 'reset' clears the orientation filter state.\n";
}

bool process_stream(std::istream& in, std::ostream& out, OutputFormat format) {
    hexplorer::Orientation filter;
    if (format == OutputFormat::Csv) {
        out << "line,valid,roll_rad,pitch_rad,upside_down\n";
    }

    std::string raw_line;
    std::size_t line_no = 0;
    while (std::getline(in, raw_line)) {
        ++line_no;
        const std::string line = trim(raw_line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (line == "reset" || line == "RESET") {
            filter = hexplorer::Orientation{};
            continue;
        }
        if (std::isalpha(static_cast<unsigned char>(line[0]))) {
            // Skip CSV header row such as: ax,ay,az,gx,gy,gz,dt
            continue;
        }

        hexplorer::Vector3 accel{};
        hexplorer::Vector3 gyro{};
        float dt = 0.f;
        if (!parse_sample_csv(line, accel, gyro, dt)) {
            std::cerr << "Error on line " << line_no
                      << ": expected 7 comma-separated numbers (ax,ay,az,gx,gy,gz,dt)\n";
            return false;
        }

        hexplorer::Attitude attitude{};
        const bool ok = filter.update(accel, gyro, dt, attitude);
        write_result(out, format, line_no, ok, attitude);
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    OutputFormat format = OutputFormat::Jsonl;
    std::string input_path;
    std::string once_sample;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        }
        if (arg == "--format") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --format\n";
                return 2;
            }
            const std::string fmt = argv[++i];
            if (fmt == "jsonl") {
                format = OutputFormat::Jsonl;
            } else if (fmt == "csv") {
                format = OutputFormat::Csv;
            } else {
                std::cerr << "Unsupported format: " << fmt << " (expected jsonl or csv)\n";
                return 2;
            }
        } else if (arg == "--once") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --once\n";
                return 2;
            }
            once_sample = argv[++i];
        } else if (!arg.empty() && arg[0] == '-' && arg != "-") {
            std::cerr << "Unknown option: " << arg << '\n';
            print_usage(argv[0]);
            return 2;
        } else if (input_path.empty()) {
            input_path = arg;
        } else {
            std::cerr << "Unexpected extra argument: " << arg << '\n';
            return 2;
        }
    }

    if (!once_sample.empty()) {
        if (!input_path.empty()) {
            std::cerr << "Cannot combine --once with an input file\n";
            return 2;
        }
        std::istringstream single(once_sample + "\n");
        return process_stream(single, std::cout, format) ? 0 : 1;
    }

    if (input_path.empty() || input_path == "-") {
        return process_stream(std::cin, std::cout, format) ? 0 : 1;
    }

    std::ifstream file(input_path);
    if (!file) {
        std::cerr << "Failed to open input file: " << input_path << '\n';
        return 1;
    }
    return process_stream(file, std::cout, format) ? 0 : 1;
}
