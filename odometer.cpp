#include "encoder.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

class Log {
  std::ifstream input;
  std::string file;
  int row = 0;
  bool next(std::string &line) {
    if (!std::getline(input, line)) {
      if (!input.eof())
        throw std::runtime_error("read failed");
      return false;
    }
    ++row;
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    return true;
  }

public:
  Log(const std::string &path, const std::string &header)
      : input(path), file(path) {
    if (!input)
      throw std::runtime_error("could not open " + path);
    std::string line;
    if (!next(line) || line != header)
      throw std::invalid_argument("expected header " + header);
  }
  template <class T, class... Rest> bool read(T &first, Rest &...values) {
    std::string line;
    if (!next(line))
      return false;
    std::istringstream parser(line);
    char delimiter;
    if (!(parser >> first) ||
        !(((parser >> delimiter) && delimiter == ',' && (parser >> values)) &&
          ...) ||
        !(parser >> std::ws).eof())
      throw std::invalid_argument(file + " row " + std::to_string(row) +
                                  " is malformed");
    return true;
  }
};

const std::string header = "left_m_per_tick,right_m_per_tick,track_m";

void calibration(const std::string &name) {
  Log data(name, "left_ticks,right_ticks,distance_m,turn_rad,tolerance_m");
  std::vector<drive::Run> runs;
  drive::Run row{};
  while (data.read(row.left_ticks, row.right_ticks, row.distance, row.turn,
                   row.tolerance)) {
    if (runs.size() == 500)
      throw std::invalid_argument("at most 500 survey runs");
    runs.push_back(row);
  }
  auto fit = drive::calibrate(runs);
  std::cerr << "inlier paired RMS " << std::setprecision(5) << fit.rms
            << " m\n";
  if (fit.omitted)
    std::cerr << "excluded run " << fit.omitted << ", residual "
              << drive::residual(fit.model, runs[fit.omitted - 1]) << " m\n";
  std::cout << header << '\n'
            << fit.model.left << ',' << fit.model.right << ','
            << fit.model.track << '\n';
}

void replay(const std::string &config, const std::string &path) {
  Log source(config, header);
  drive::Model m{};
  if (!source.read(m.left, m.right, m.track) ||
      source.read(m.left, m.right, m.track))
    throw std::invalid_argument("expected one model row");
  drive::Recorder recorder(m);
  Log data(path, "ms,left_count,right_count");
  drive::Reading row{};
  bool first = true;
  while (data.read(row.milliseconds, row.left_count, row.right_count)) {
    auto step = recorder.observe(row);
    if (first)
      std::cout << "ms,x_m,y_m,yaw_rad,speed_m_s,turn_rad_s\n";
    first = false;
    std::cout << row.milliseconds << ',' << step.pose.x << ',' << step.pose.y
              << ',' << step.pose.yaw << ',' << step.speed << ','
              << step.turn_rate << '\n';
  }
  if (first)
    throw std::invalid_argument("empty counter recording");
}

int main(int argc, char **argv) {
  try {
    std::cout << std::setprecision(17);
    if (argc == 3 && std::string(argv[1]) == "fit")
      calibration(argv[2]);
    else if (argc == 4 && std::string(argv[1]) == "trace")
      replay(argv[2], argv[3]);
    else
      throw std::invalid_argument(
          "odometer fit survey.csv | odometer trace model.csv counts.csv");
    if (!std::cout)
      throw std::runtime_error("write failed");
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
