#include "deploy_trt/config.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace devdiffusion::trt {
namespace {

using ConfigMap = std::unordered_map<std::string, std::string>;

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

ConfigMap ParseConfigFile(const std::string& path) {
    std::ifstream fin(path);
    if (!fin.is_open()) {
        throw std::runtime_error("Failed to open config file: " + path);
    }

    ConfigMap kv;
    std::string line;
    int line_no = 0;
    while (std::getline(fin, line)) {
        ++line_no;
        const size_t comment_pos = line.find('#');
        if (comment_pos != std::string::npos) {
            line = line.substr(0, comment_pos);
        }

        line = Trim(line);
        if (line.empty()) {
            continue;
        }

        const size_t eq_pos = line.find('=');
        if (eq_pos == std::string::npos) {
            throw std::runtime_error("Invalid config line (missing '=') at line " + std::to_string(line_no));
        }

        std::string key = Trim(line.substr(0, eq_pos));
        std::string value = Trim(line.substr(eq_pos + 1));
        if (key.empty()) {
            throw std::runtime_error("Invalid config line (empty key) at line " + std::to_string(line_no));
        }
        kv[key] = value;
    }

    return kv;
}

std::string GetString(const ConfigMap& kv, const std::string& key, const std::string& default_value, bool required) {
    const auto it = kv.find(key);
    if (it == kv.end()) {
        if (required) {
            throw std::runtime_error("Missing required config key: " + key);
        }
        return default_value;
    }
    return it->second;
}

int ParseInt(const std::string& text, const std::string& key) {
    try {
        return std::stoi(text);
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid integer value for key '" + key + "': " + text);
    }
}

float ParseFloat(const std::string& text, const std::string& key) {
    try {
        return std::stof(text);
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid float value for key '" + key + "': " + text);
    }
}

bool ParseBool(const std::string& text, const std::string& key) {
    const std::string v = ToLower(Trim(text));
    if (v == "1" || v == "true" || v == "yes" || v == "on") {
        return true;
    }
    if (v == "0" || v == "false" || v == "no" || v == "off") {
        return false;
    }
    throw std::runtime_error("Invalid bool value for key '" + key + "': " + text);
}

bool IsAbsolutePath(const std::string& path) {
    if (path.empty()) {
        return false;
    }
    if (path[0] == '/' || path[0] == '\\') {
        return true;
    }
    if (path.size() >= 2 && std::isalpha(static_cast<unsigned char>(path[0])) != 0 && path[1] == ':') {
        return true;
    }
    return false;
}

std::string ParentDir(const std::string& path) {
    const size_t pos = path.find_last_of("/\\");
    if (pos == std::string::npos) {
        return ".";
    }
    if (pos == 0) {
        return path.substr(0, 1);
    }
    return path.substr(0, pos);
}

std::string JoinPath(const std::string& a, const std::string& b) {
    if (a.empty() || a == ".") {
        return b;
    }
    const char tail = a.back();
    if (tail == '/' || tail == '\\') {
        return a + b;
    }
    return a + "/" + b;
}

std::string ResolvePathRelativeToConfig(const std::string& path, const std::string& config_dir) {
    if (path.empty() || IsAbsolutePath(path)) {
        return path;
    }
    return JoinPath(config_dir, path);
}

bool FileExists(const std::string& path) {
    std::ifstream fin(path, std::ios::binary);
    return fin.good();
}

std::vector<char> ReadAllBytes(const std::string& path) {
    std::ifstream fin(path, std::ios::binary);
    if (!fin.is_open()) {
        throw std::runtime_error("Failed to open file for reading: " + path);
    }

    fin.seekg(0, std::ios::end);
    const std::streamoff size = fin.tellg();
    fin.seekg(0, std::ios::beg);
    if (size <= 0) {
        throw std::runtime_error("Empty file: " + path);
    }

    std::vector<char> bytes(static_cast<size_t>(size));
    fin.read(bytes.data(), size);
    if (!fin.good()) {
        throw std::runtime_error("Failed to read file bytes: " + path);
    }
    return bytes;
}

bool ExtractVec3AfterKey(const std::string& blob, const std::string& key, Vec3* out_vec) {
    if (out_vec == nullptr) {
        throw std::runtime_error("ExtractVec3AfterKey received null out_vec");
    }

    size_t pos = blob.find(key);
    while (pos != std::string::npos) {
        const size_t begin = pos + key.size();
        const size_t end = std::min(blob.size(), begin + 512U);
        std::string window = blob.substr(begin, end - begin);

        for (char& c : window) {
            const bool keep_digit = std::isdigit(static_cast<unsigned char>(c)) != 0;
            const bool keep_char =
                keep_digit || c == '+' || c == '-' || c == '.' || c == 'e' || c == 'E' || c == ',' || c == ' ';
            if (!keep_char) {
                c = ' ';
            }
        }

        const std::regex vec3_re(
            R"(([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*[, ]\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*[, ]\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?))");
        std::smatch m;
        if (std::regex_search(window, m, vec3_re) && m.size() == 4) {
            try {
                *out_vec = Vec3{
                    std::stof(m[1].str()),
                    std::stof(m[2].str()),
                    std::stof(m[3].str()),
                };
                return true;
            } catch (const std::exception&) {
                // Continue scanning later occurrences of the key.
            }
        }

        pos = blob.find(key, pos + key.size());
    }
    return false;
}

bool ExtractVec3ByAnyKey(const std::string& blob, const std::vector<std::string>& keys, Vec3* out_vec) {
    if (out_vec == nullptr) {
        throw std::runtime_error("ExtractVec3ByAnyKey received null out_vec");
    }

    for (const std::string& key : keys) {
        if (ExtractVec3AfterKey(blob, key, out_vec)) {
            return true;
        }
    }
    return false;
}

bool ExtractIntAfterKey(const std::string& blob, const std::string& key, int* out_val) {
    if (out_val == nullptr) {
        throw std::runtime_error("ExtractIntAfterKey received null out_val");
    }

    size_t pos = blob.find(key);
    while (pos != std::string::npos) {
        const size_t begin = pos + key.size();
        const size_t end = std::min(blob.size(), begin + 256U);
        std::string window = blob.substr(begin, end - begin);

        for (char& c : window) {
            const bool keep_digit = std::isdigit(static_cast<unsigned char>(c)) != 0;
            const bool keep_char = keep_digit || c == '+' || c == '-';
            if (!keep_char) {
                c = ' ';
            }
        }

        const std::regex int_re(R"(([-+]?\d+))");
        std::smatch m;
        if (std::regex_search(window, m, int_re) && m.size() == 2) {
            try {
                *out_val = std::stoi(m[1].str());
                return true;
            } catch (const std::exception&) {
                // Continue scanning later occurrences of the key.
            }
        }

        pos = blob.find(key, pos + key.size());
    }
    return false;
}

bool ExtractIntByAnyKey(const std::string& blob, const std::vector<std::string>& keys, int* out_val) {
    if (out_val == nullptr) {
        throw std::runtime_error("ExtractIntByAnyKey received null out_val");
    }

    for (const std::string& key : keys) {
        if (ExtractIntAfterKey(blob, key, out_val)) {
            return true;
        }
    }
    return false;
}

bool ExtractFloatAfterKey(const std::string& blob, const std::string& key, float* out_val) {
    if (out_val == nullptr) {
        throw std::runtime_error("ExtractFloatAfterKey received null out_val");
    }

    size_t pos = blob.find(key);
    while (pos != std::string::npos) {
        const size_t begin = pos + key.size();
        const size_t end = std::min(blob.size(), begin + 256U);
        std::string window = blob.substr(begin, end - begin);

        for (char& c : window) {
            const bool keep_digit = std::isdigit(static_cast<unsigned char>(c)) != 0;
            const bool keep_char =
                keep_digit || c == '+' || c == '-' || c == '.' || c == 'e' || c == 'E';
            if (!keep_char) {
                c = ' ';
            }
        }

        const std::regex float_re(R"(([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?))");
        std::smatch m;
        if (std::regex_search(window, m, float_re) && m.size() == 2) {
            try {
                *out_val = std::stof(m[1].str());
                return true;
            } catch (const std::exception&) {
                // Continue scanning later occurrences of the key.
            }
        }

        pos = blob.find(key, pos + key.size());
    }
    return false;
}

bool ExtractFloatByAnyKey(const std::string& blob, const std::vector<std::string>& keys, float* out_val) {
    if (out_val == nullptr) {
        throw std::runtime_error("ExtractFloatByAnyKey received null out_val");
    }

    for (const std::string& key : keys) {
        if (ExtractFloatAfterKey(blob, key, out_val)) {
            return true;
        }
    }
    return false;
}

}  // namespace

Vec3 ParseVec3(const std::string& text) {
    std::string cleaned = text;
    std::replace(cleaned.begin(), cleaned.end(), ',', ' ');

    std::stringstream ss(cleaned);
    Vec3 out{0.0f, 0.0f, 0.0f};
    if (!(ss >> out[0] >> out[1] >> out[2])) {
        throw std::runtime_error("Failed to parse Vec3 from text: " + text);
    }
    return out;
}

Vec3Sequence ParseVec3SequenceInline(const std::string& text) {
    Vec3Sequence seq;
    const std::string trimmed = Trim(text);
    if (trimmed.empty()) {
        return seq;
    }

    std::stringstream ss(trimmed);
    std::string token;
    while (std::getline(ss, token, ';')) {
        token = Trim(token);
        if (token.empty()) {
            continue;
        }
        seq.push_back(ParseVec3(token));
    }
    return seq;
}

DeployConfig LoadDeployConfig(const std::string& config_path) {
    const ConfigMap kv = ParseConfigFile(config_path);
    const std::string config_dir = ParentDir(config_path);

    DeployConfig cfg;

    cfg.paths.onnx_model_path = ResolvePathRelativeToConfig(GetString(kv, "paths.onnx_model_path", "", true), config_dir);
    cfg.paths.engine_path = ResolvePathRelativeToConfig(GetString(kv, "paths.engine_path", "", true), config_dir);
    cfg.paths.output_path = ResolvePathRelativeToConfig(GetString(kv, "paths.output_path", "", true), config_dir);

    cfg.model.horizon = ParseInt(GetString(kv, "model.horizon", "64", false), "model.horizon");
    cfg.model.traj_dim = ParseInt(GetString(kv, "model.traj_dim", "3", false), "model.traj_dim");
    cfg.model.cond_dim = ParseInt(GetString(kv, "model.cond_dim", "3", false), "model.cond_dim");
    cfg.model.auto_from_onnx = ParseBool(GetString(kv, "model.auto_from_onnx", "true", false), "model.auto_from_onnx");

    cfg.diffusion.timesteps = ParseInt(GetString(kv, "diffusion.timesteps", "400", false), "diffusion.timesteps");
    cfg.diffusion.cosine_s = ParseFloat(GetString(kv, "diffusion.cosine_s", "0.008", false), "diffusion.cosine_s");
    cfg.diffusion.guidance_scale = ParseFloat(GetString(kv, "diffusion.guidance_scale", "2.0", false), "diffusion.guidance_scale");
    cfg.diffusion.grad_guidance_weight = ParseFloat(
        GetString(kv, "diffusion.grad_guidance_weight", "0.0", false),
        "diffusion.grad_guidance_weight");
    cfg.diffusion.clip_x0 = ParseFloat(GetString(kv, "diffusion.clip_x0", "5.0", false), "diffusion.clip_x0");
    cfg.diffusion.auto_from_onnx_metadata = ParseBool(
        GetString(kv, "diffusion.auto_from_onnx_metadata", "false", false),
        "diffusion.auto_from_onnx_metadata");

    cfg.runtime.use_fp16 = ParseBool(GetString(kv, "runtime.use_fp16", "true", false), "runtime.use_fp16");
    cfg.runtime.max_workspace_mb = ParseInt(GetString(kv, "runtime.max_workspace_mb", "2048", false), "runtime.max_workspace_mb");
    cfg.runtime.random_seed = ParseInt(GetString(kv, "runtime.random_seed", "42", false), "runtime.random_seed");

    cfg.stats.pos_mean = ParseVec3(GetString(kv, "stats.pos_mean", "0,0,0", false));
    cfg.stats.pos_std = ParseVec3(GetString(kv, "stats.pos_std", "1,1,1", false));
    cfg.stats.auto_from_onnx_metadata =
        ParseBool(GetString(kv, "stats.auto_from_onnx_metadata", "false", false), "stats.auto_from_onnx_metadata");

    cfg.input.start = ParseVec3(GetString(kv, "input.start", "", true));

    const std::string goal_text = GetString(kv, "input.goal", "", false);
    if (!Trim(goal_text).empty()) {
        cfg.input.goal = ParseVec3(goal_text);
        cfg.input.has_goal = true;
    }

    cfg.input.history_path = ResolvePathRelativeToConfig(GetString(kv, "input.history_path", "", false), config_dir);

    cfg.input.history_inline = ParseVec3SequenceInline(GetString(kv, "input.history_inline", "", false));

    const std::string gradient_space = ToLower(GetString(kv, "input.gradient_space", "normalized", false));
    if (gradient_space == "normalized") {
        cfg.input.gradient_space = GradientSpace::kNormalized;
    } else if (gradient_space == "world") {
        cfg.input.gradient_space = GradientSpace::kWorld;
    } else {
        throw std::runtime_error("Unsupported input.gradient_space: " + gradient_space + " (expected normalized/world)");
    }

    if (!cfg.model.auto_from_onnx && (cfg.model.horizon <= 0 || cfg.model.traj_dim <= 0 || cfg.model.cond_dim <= 0)) {
        throw std::runtime_error("Invalid model dimensions in config");
    }
    if (cfg.model.traj_dim > 0 && cfg.model.traj_dim != 3) {
        throw std::runtime_error("Only traj_dim=3 is currently supported");
    }
    if (cfg.diffusion.timesteps <= 0) {
        throw std::runtime_error("diffusion.timesteps must be > 0");
    }

    return cfg;
}

bool TryLoadStatsFromOnnxMetadata(const std::string& onnx_path, StatsConfig* out_stats) {
    if (out_stats == nullptr) {
        throw std::runtime_error("TryLoadStatsFromOnnxMetadata received null out_stats");
    }

    if (onnx_path.empty() || !FileExists(onnx_path)) {
        return false;
    }

    try {
        const std::vector<char> bytes = ReadAllBytes(onnx_path);
        const std::string blob(bytes.begin(), bytes.end());

        Vec3 mean{0.0f, 0.0f, 0.0f};
        Vec3 stdv{1.0f, 1.0f, 1.0f};
        const bool has_mean = ExtractVec3ByAnyKey(
            blob,
            std::vector<std::string>{
                "devdiffusion.stats.pos_mean",
                "stats.pos_mean",
                "pos_mean",
            },
            &mean);
        const bool has_stdv = ExtractVec3ByAnyKey(
            blob,
            std::vector<std::string>{
                "devdiffusion.stats.pos_std",
                "stats.pos_std",
                "pos_std",
            },
            &stdv);

        if (!has_mean || !has_stdv) {
            return false;
        }

        out_stats->pos_mean = mean;
        out_stats->pos_std = stdv;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool TryLoadDiffusionFromOnnxMetadata(const std::string& onnx_path, DiffusionConfig* out_diffusion) {
    if (out_diffusion == nullptr) {
        throw std::runtime_error("TryLoadDiffusionFromOnnxMetadata received null out_diffusion");
    }

    if (onnx_path.empty() || !FileExists(onnx_path)) {
        return false;
    }

    try {
        const std::vector<char> bytes = ReadAllBytes(onnx_path);
        const std::string blob(bytes.begin(), bytes.end());

        int timesteps = 0;
        float cosine_s = 0.0f;
        const bool has_timesteps = ExtractIntByAnyKey(
            blob,
            std::vector<std::string>{
                "devdiffusion.diffusion.timesteps",
                "diffusion.timesteps",
                "timesteps",
            },
            &timesteps);
        const bool has_cosine_s = ExtractFloatByAnyKey(
            blob,
            std::vector<std::string>{
                "devdiffusion.diffusion.cosine_s",
                "diffusion.cosine_s",
                "cosine_s",
            },
            &cosine_s);

        if (!has_timesteps || !has_cosine_s) {
            return false;
        }
        if (timesteps <= 0) {
            return false;
        }

        out_diffusion->timesteps = timesteps;
        out_diffusion->cosine_s = cosine_s;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

DeployConfigParser::DeployConfigParser(std::string config_path) : config_path_(std::move(config_path)) {
    if (Trim(config_path_).empty()) {
        throw std::runtime_error("DeployConfigParser requires a non-empty config path");
    }
}

DeployConfig DeployConfigParser::Parse() const {
    return LoadDeployConfig(config_path_);
}

}  // namespace devdiffusion::trt
