#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct Options {
  fs::path database;
  double voxel_size = 0.0;
  fs::path output_dir;
};

void print_usage(const char *program) {
  std::cerr << "Usage: " << program
            << " --database MAP.db [--voxel-size METERS] [--output DIR]\n"
            << "Standalone post-mapping tool: run it by hand after the "
               "mapping launch has fully exited and the .db file is closed.\n"
            << "--output is optional: if omitted, the output directory is "
               "derived from --database (see final_pcd derivation below).\n";
}

fs::path expand_user_path(const std::string &value) {
  if (value == "~" || value.rfind("~/", 0) == 0) {
    const char *home = std::getenv("HOME");
    if (home == nullptr || *home == '\0') {
      throw std::runtime_error("HOME is not set; cannot expand database path");
    }
    return value == "~" ? fs::path(home) : fs::path(home) / value.substr(2);
  }
  return fs::path(value);
}

Options parse_options(int argc, char **argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    if (argument == "--database" && i + 1 < argc) {
      options.database = expand_user_path(argv[++i]);
    } else if (argument == "--voxel-size" && i + 1 < argc) {
      options.voxel_size = std::stod(argv[++i]);
    } else if (argument == "--output" && i + 1 < argc) {
      options.output_dir = expand_user_path(argv[++i]);
    } else {
      print_usage(argv[0]);
      throw std::runtime_error("unknown or incomplete argument: " + argument);
    }
  }

  if (options.database.empty()) {
    print_usage(argv[0]);
    throw std::runtime_error("--database is required");
  }
  if (options.voxel_size < 0.0) {
    throw std::runtime_error("--voxel-size must be >= 0.0");
  }
  return options;
}

int run_process(const std::vector<std::string> &arguments) {
  std::vector<char *> argv;
  argv.reserve(arguments.size() + 1);
  for (const auto &argument : arguments) {
    argv.push_back(const_cast<char *>(argument.c_str()));
  }
  argv.push_back(nullptr);

  const pid_t child = fork();
  if (child < 0) {
    throw std::runtime_error("fork failed: errno=" + std::to_string(errno));
  }
  if (child == 0) {
    execvp(argv[0], argv.data());
    std::cerr << "failed to execute " << arguments.front()
              << ": errno=" << errno << '\n';
    _exit(127);
  }

  int status = 0;
  if (waitpid(child, &status, 0) < 0) {
    throw std::runtime_error("waitpid failed: errno=" + std::to_string(errno));
  }
  if (WIFEXITED(status)) {
    return WEXITSTATUS(status);
  }
  return 128 + (WIFSIGNALED(status) ? WTERMSIG(status) : 0);
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Options options = parse_options(argc, argv);
    const fs::path database = fs::absolute(options.database).lexically_normal();
    if (!fs::is_regular_file(database)) {
      throw std::runtime_error("database does not exist: " + database.string());
    }
    if (database.extension() != ".db") {
      throw std::runtime_error("database path must end in .db: " + database.string());
    }

    const std::string map_name = database.stem().string();
    // Default (no --output given): <DB directory's parent>/pcd/<DB stem>/<DB
    // stem>.pcd, e.g. a database at workspace/rtabmap_maps/foo.db exports to
    // workspace/pcd/foo/foo.pcd — the same curated catalog directory
    // mapping/localization launches read from. --output DIR overrides this
    // and writes <DIR>/<DB stem>.pcd instead.
    const fs::path output_directory = options.output_dir.empty()
        ? database.parent_path().parent_path() / "pcd" / map_name
        : fs::absolute(options.output_dir).lexically_normal();
    const fs::path final_pcd = output_directory / (map_name + ".pcd");
    fs::create_directories(output_directory);
    const std::string temporary_name =
        ".rtabmap_export_" + map_name + "_" + std::to_string(getpid());
    const fs::path temporary_ply =
        output_directory / (temporary_name + "_cloud.ply");
    const fs::path temporary_pcd =
        output_directory / ("." + map_name + ".pcd.tmp." + std::to_string(getpid()));

    const std::vector<std::string> export_arguments{
        "rtabmap-export", "--cloud", "--scan", "--opt", "2", "--voxel",
        std::to_string(options.voxel_size), "--output", temporary_name,
        "--output_dir", output_directory.string(), database.string(),
    };

    std::cout << "[rtabmap_export_pcd] exporting " << database
              << " with voxel=" << options.voxel_size << " m\n";
    const int export_status = run_process(export_arguments);
    if (export_status != 0) {
      throw std::runtime_error(
          "rtabmap-export failed with exit code " + std::to_string(export_status));
    }
    if (!fs::is_regular_file(temporary_ply)) {
      throw std::runtime_error(
          "rtabmap-export did not create expected PLY: " + temporary_ply.string());
    }

    pcl::PCLPointCloud2 cloud;
    if (pcl::io::loadPLYFile(temporary_ply.string(), cloud) != 0) {
      throw std::runtime_error("failed to load exported PLY: " + temporary_ply.string());
    }
    if (pcl::io::savePCDFile(
            temporary_pcd.string(), cloud, Eigen::Vector4f::Zero(),
            Eigen::Quaternionf::Identity(), true) != 0) {
      throw std::runtime_error("failed to write temporary PCD: " + temporary_pcd.string());
    }

    fs::rename(temporary_pcd, final_pcd);
    std::error_code remove_error;
    fs::remove(temporary_ply, remove_error);
    if (remove_error) {
      std::cerr << "[rtabmap_export_pcd] warning: could not remove temporary PLY: "
                << remove_error.message() << '\n';
    }

    std::cout << "[rtabmap_export_pcd] wrote " << final_pcd << " ("
              << static_cast<unsigned long long>(cloud.width) * cloud.height
              << " points)\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "[rtabmap_export_pcd] error: " << error.what() << '\n';
    return 1;
  }
}
