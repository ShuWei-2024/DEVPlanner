#include "deploy_trt/config.hpp"
#include "deploy_trt/trajectory_planner.hpp"

#include <iostream>
#include <stdexcept>
#include <string>

namespace {

std::string ParseConfigPath(int argc, char** argv) {
    std::string cfg_path = "devdiffusion/deploy_tensorrt/configs/trt_infer.cfg";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config") {
            if (i + 1 >= argc) {
                throw std::runtime_error("--config requires a file path");
            }
            cfg_path = argv[++i];
        } else {
            throw std::runtime_error("Unknown argument: " + arg + " (supported: --config)");
        }
    }
    return cfg_path;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::string config_path = ParseConfigPath(argc, argv);
        devdiffusion::trt::TrajectoryPlanner planner =
            devdiffusion::trt::TrajectoryPlanner::CreateFromConfigFile(config_path);
        planner.Initialize();

        const devdiffusion::trt::PlannerResult result = planner.RunConfiguredTestCase();

        std::cout << "Model trajectory generation time: " << result.infer_ms << " ms" << std::endl;

        planner.SaveTrajectoryToFile(planner.config().paths.output_path, result.trajectory_world);

        std::cout << "Saved trajectory points to: " << planner.config().paths.output_path << std::endl;
        if (!result.trajectory_world.empty()) {
            const auto& p0 = result.trajectory_world.front();
            const auto& p1 = result.trajectory_world.back();
            std::cout << "Trajectory first point: " << p0[0] << ", " << p0[1] << ", " << p0[2] << std::endl;
            std::cout << "Trajectory last point : " << p1[0] << ", " << p1[1] << ", " << p1[2] << std::endl;
        }

        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << std::endl;
        return 1;
    }
}
