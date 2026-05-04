#include "deploy_trt/data_io.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace devdiffusion::trt {
namespace {

std::string Trim(const std::string& s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start])) != 0) {
        ++start;
    }

    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1])) != 0) {
        --end;
    }
    return s.substr(start, end - start);
}

std::string ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string FileExtLower(const std::string& path) {
    const std::filesystem::path p(path);
    return ToLower(p.extension().string());
}

Vec3 ParseVec3Line(const std::string& line) {
    std::string cleaned = line;
    std::replace(cleaned.begin(), cleaned.end(), ',', ' ');

    std::stringstream ss(cleaned);
    Vec3 v{0.0f, 0.0f, 0.0f};
    if (!(ss >> v[0] >> v[1] >> v[2])) {
        throw std::runtime_error("Failed to parse Vec3 line: " + line);
    }
    return v;
}

Vec3Sequence LoadVec3FromTxt(const std::string& path) {
    std::ifstream fin(path);
    if (!fin.is_open()) {
        throw std::runtime_error("Failed to open text file: " + path);
    }

    Vec3Sequence seq;
    std::string line;
    while (std::getline(fin, line)) {
        line = Trim(line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        seq.push_back(ParseVec3Line(line));
    }
    return seq;
}

std::vector<int64_t> ParseShapeTuple(const std::string& shape_text) {
    std::vector<int64_t> dims;
    std::stringstream ss(shape_text);
    std::string token;
    while (std::getline(ss, token, ',')) {
        token = Trim(token);
        if (token.empty()) {
            continue;
        }
        dims.push_back(std::stoll(token));
    }
    return dims;
}

Vec3Sequence LoadVec3FromNpy(const std::string& path) {
    std::ifstream fin(path, std::ios::binary);
    if (!fin.is_open()) {
        throw std::runtime_error("Failed to open npy file: " + path);
    }

    char magic[6] = {0};
    fin.read(magic, 6);
    if (!fin.good() || std::string(magic, 6) != "\x93NUMPY") {
        throw std::runtime_error("Invalid npy magic header: " + path);
    }

    uint8_t major = 0;
    uint8_t minor = 0;
    fin.read(reinterpret_cast<char*>(&major), 1);
    fin.read(reinterpret_cast<char*>(&minor), 1);

    uint32_t header_len = 0;
    if (major == 1) {
        uint16_t h16 = 0;
        fin.read(reinterpret_cast<char*>(&h16), sizeof(h16));
        header_len = static_cast<uint32_t>(h16);
    } else if (major == 2 || major == 3) {
        fin.read(reinterpret_cast<char*>(&header_len), sizeof(header_len));
    } else {
        throw std::runtime_error("Unsupported npy version in file: " + path);
    }

    std::string header(header_len, '\0');
    fin.read(header.data(), static_cast<std::streamsize>(header_len));
    if (!fin.good()) {
        throw std::runtime_error("Failed to read npy header: " + path);
    }

    const std::regex descr_re("'descr'\\s*:\\s*'([^']+)'");
    const std::regex shape_re("'shape'\\s*:\\s*\\(([^\\)]*)\\)");
    const std::regex fortran_re("'fortran_order'\\s*:\\s*(True|False)");

    std::smatch m;
    if (!std::regex_search(header, m, descr_re)) {
        throw std::runtime_error("Failed to parse npy descr from header: " + path);
    }
    const std::string descr = m[1].str();

    if (!std::regex_search(header, m, shape_re)) {
        throw std::runtime_error("Failed to parse npy shape from header: " + path);
    }
    const std::vector<int64_t> dims = ParseShapeTuple(m[1].str());

    if (!std::regex_search(header, m, fortran_re)) {
        throw std::runtime_error("Failed to parse npy fortran_order from header: " + path);
    }
    if (m[1].str() != "False") {
        throw std::runtime_error("Fortran-order npy is not supported: " + path);
    }

    if (descr.empty() || descr[0] == '>') {
        throw std::runtime_error("Big-endian npy is not supported: " + path);
    }

    int64_t rows = 0;
    int64_t cols = 0;
    if (dims.size() == 1) {
        if (dims[0] != 3) {
            throw std::runtime_error("Expected npy shape (3,) or (N,3), got incompatible 1D shape in: " + path);
        }
        rows = 1;
        cols = 3;
    } else if (dims.size() == 2) {
        rows = dims[0];
        cols = dims[1];
    } else {
        throw std::runtime_error("Expected npy shape (3,) or (N,3), got rank " + std::to_string(dims.size()));
    }

    if (rows <= 0 || cols != 3) {
        throw std::runtime_error("Expected npy shape (N,3), got (" + std::to_string(rows) + "," + std::to_string(cols) + ")");
    }

    const int64_t count = rows * cols;
    Vec3Sequence seq(static_cast<size_t>(rows));

    if (descr.find("f4") != std::string::npos) {
        std::vector<float> data(static_cast<size_t>(count));
        fin.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(float)));
        if (!fin.good()) {
            throw std::runtime_error("Failed to read float32 npy payload: " + path);
        }

        for (int64_t i = 0; i < rows; ++i) {
            seq[static_cast<size_t>(i)] = Vec3{
                data[static_cast<size_t>(i * 3 + 0)],
                data[static_cast<size_t>(i * 3 + 1)],
                data[static_cast<size_t>(i * 3 + 2)],
            };
        }
    } else if (descr.find("f8") != std::string::npos) {
        std::vector<double> data(static_cast<size_t>(count));
        fin.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(count * sizeof(double)));
        if (!fin.good()) {
            throw std::runtime_error("Failed to read float64 npy payload: " + path);
        }

        for (int64_t i = 0; i < rows; ++i) {
            seq[static_cast<size_t>(i)] = Vec3{
                static_cast<float>(data[static_cast<size_t>(i * 3 + 0)]),
                static_cast<float>(data[static_cast<size_t>(i * 3 + 1)]),
                static_cast<float>(data[static_cast<size_t>(i * 3 + 2)]),
            };
        }
    } else {
        throw std::runtime_error("Only float32/float64 npy is supported. descr=" + descr);
    }

    return seq;
}

}  // namespace

Vec3Sequence LoadVec3SequenceFromFile(const std::string& path) {
    if (path.empty()) {
        return Vec3Sequence{};
    }

    const std::string ext = FileExtLower(path);
    if (ext == ".txt" || ext == ".csv" || ext == ".dat") {
        return LoadVec3FromTxt(path);
    }
    if (ext == ".npy") {
        return LoadVec3FromNpy(path);
    }
    throw std::runtime_error("Unsupported trajectory file extension: " + ext + " for path " + path);
}

void SaveTrajectoryToTxt(const std::string& path, const Vec3Sequence& trajectory_world) {
    std::filesystem::path out(path);
    if (!out.parent_path().empty()) {
        std::filesystem::create_directories(out.parent_path());
    }

    std::ofstream fout(path);
    if (!fout.is_open()) {
        throw std::runtime_error("Failed to open output file for writing: " + path);
    }

    fout << "# x y z\n";
    for (const Vec3& p : trajectory_world) {
        fout << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    }
}

}  // namespace devdiffusion::trt
