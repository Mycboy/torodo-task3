// cli.cpp - command-line tool. This file is complete.
//
//   ejectplan <run.det> <line.cfg> <output-folder>
//
// Writes <output-folder>/<run>_commands.csv and <output-folder>/<run>_summary.txt
// and prints the summary line.
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>

#include "ejectplan/config.hpp"
#include "ejectplan/detlog.hpp"
#include "ejectplan/planner.hpp"

using namespace ejectplan;

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: ejectplan <run.det> <line.cfg> <output-folder>\n";
        return 2;
    }
    try {
        const auto start = std::chrono::steady_clock::now();
        const DetLog log = read_det(argv[1]);
        const MachineConfig cfg = load_config(argv[2]);
        const Plan plan = make_plan(log, cfg);

        const std::filesystem::path out_dir(argv[3]);
        std::filesystem::create_directories(out_dir);
        const std::string stem = std::filesystem::path(argv[1]).stem().string();
        {
            std::ofstream commands(out_dir / (stem + "_commands.csv"), std::ios::binary);
            write_commands(commands, plan.kept);
        }
        const std::string line = summary_line(plan);
        std::ofstream(out_dir / (stem + "_summary.txt"), std::ios::binary) << line << "\n";
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
        std::cout << line << "\n";
        std::cerr << "planned " << log.records.size() << " records in " << ms.count() << " ms\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "ejectplan: " << e.what() << "\n";
        return 1;
    }
}
