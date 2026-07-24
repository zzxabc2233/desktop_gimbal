#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <opencv2/opencv.hpp>
#include "io/galaxy/galaxy.hpp"
#include "tools/logger.hpp"

const std::string keys =
  "{help h usage ?  |                          | 输出命令行参数说明}"
  "{@config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o | assets/calib_images      | 输出文件夹路径   }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto output_folder = cli.get<std::string>("output-folder");

  std::filesystem::create_directory(output_folder);

  // 从配置文件读取曝光/增益（与主程序一致）
  auto yaml = YAML::LoadFile(config_path);
  double exposure_ms = yaml["camera_exposure_ms"]
    ? yaml["camera_exposure_ms"].as<double>() : 20.0;
  double gain_db = yaml["camera_gain"]
    ? yaml["camera_gain"].as<double>() : 20.0;

  io::Galaxy camera(exposure_ms, gain_db, "");
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  int count = 0;

  tools::logger()->info("曝光={:.0f}ms 增益={:.0f} | 按 s 保存图片，按 q 退出！",
                        exposure_ms, gain_db);
  
  while (true) {
    camera.read(img, timestamp);
    
    auto display_img = img.clone();
    cv::resize(display_img, display_img, {}, 0.5, 0.5);
    cv::imshow("Calibration Capture", display_img);
    
    auto key = cv::waitKey(1);
    if (key == 'q')
      break;
    else if (key == 's') {
      count++;
      auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
      cv::imwrite(img_path, img);
      tools::logger()->info("[{}] Saved to: {}", count, img_path);
    }
  }

  return 0;
}
