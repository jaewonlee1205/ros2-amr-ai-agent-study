// 저장된 지도(.yaml + .pgm)에서 A* 를 돌려 보는 오프라인 도구. Nav2 없이 계획기만 시험한다.
//
//   ros2 run amr_nav_cpp astar_map_tool ~/maps/warehouse.yaml 0.0 0.0 6.6 2.9
//   ros2 run amr_nav_cpp astar_map_tool ~/maps/warehouse.yaml 0.0 0.0 6.6 2.9 --cost_weight 0 --out /tmp/a0
//
// 옵션  --cost_weight W  --heuristic_weight W  --inscribed R  --inflation R  --scaling K  --out 접두어
// 출력  화면: 상태, 길이(m), 펼친 노드 수, 계산 시간, 경로 위 최대·평균 비용
//       <out>.csv : 경로 점 (x, y, cost)
//       <out>.ppm : 비용 지도 위에 경로를 그린 그림 (빨강=경로, 회색 농도=비용)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "amr_nav_cpp/astar.hpp"
#include "amr_nav_cpp/inflation.hpp"

using namespace amr_nav_cpp;

struct MapMeta
{
  std::string image;
  double resolution = 0.05;
  double ox = 0.0, oy = 0.0;
  double occupied_thresh = 0.65, free_thresh = 0.25;
  int negate = 0;
};

static std::string trim(const std::string & s)
{
  const auto a = s.find_first_not_of(" \t\"'");
  const auto b = s.find_last_not_of(" \t\"'\r");
  return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

// map_saver 가 쓰는 단순한 yaml 만 읽는다 (key: value 한 줄씩. origin 은 [x, y, yaw] 또는 '- 값' 목록)
static MapMeta read_yaml(const std::string & path)
{
  MapMeta m;
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("지도 yaml 을 열 수 없다: " + path);}
  std::string line;
  std::vector<double> origin_items;
  bool in_origin = false;
  while (std::getline(f, line)) {
    const std::string t = trim(line);
    if (in_origin && !t.empty() && t[0] == '-') {
      origin_items.push_back(std::stod(trim(t.substr(1))));
      continue;
    }
    in_origin = false;
    const auto c = line.find(':');
    if (c == std::string::npos) {continue;}
    const std::string k = trim(line.substr(0, c));
    const std::string v = trim(line.substr(c + 1));
    if (k == "image") {m.image = v;}
    if (k == "resolution") {m.resolution = std::stod(v);}
    if (k == "negate") {m.negate = std::stoi(v);}
    if (k == "occupied_thresh") {m.occupied_thresh = std::stod(v);}
    if (k == "free_thresh") {m.free_thresh = std::stod(v);}
    if (k == "origin" && v.empty()) {
      in_origin = true;
    } else if (k == "origin") {
      std::string s = v;
      for (auto & ch : s) {if (ch == '[' || ch == ']' || ch == ',') {ch = ' ';}}
      std::istringstream is(s);
      is >> m.ox >> m.oy;
    }
  }
  if (origin_items.size() >= 2) {
    m.ox = origin_items[0];
    m.oy = origin_items[1];
  }
  if (!m.image.empty() && m.image[0] != '/') {
    const auto slash = path.find_last_of('/');
    m.image = (slash == std::string::npos ? "" : path.substr(0, slash + 1)) + m.image;
  }
  return m;
}

// P5 (binary PGM) 읽기. 반환 픽셀은 행 0 = 위쪽
static std::vector<uint8_t> read_pgm(const std::string & path, int & w, int & h)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {throw std::runtime_error("지도 그림을 열 수 없다: " + path);}
  std::string magic;
  f >> magic;
  if (magic != "P5") {throw std::runtime_error("P5 PGM 만 지원한다: " + path);}
  auto skip = [&]() {
      f >> std::ws;
      while (f.peek() == '#') {std::string c; std::getline(f, c); f >> std::ws;}
    };
  int maxv;
  skip(); f >> w; skip(); f >> h; skip(); f >> maxv;
  f.get();
  std::vector<uint8_t> px(static_cast<size_t>(w) * h);
  f.read(reinterpret_cast<char *>(px.data()), px.size());
  return px;
}

int main(int argc, char ** argv)
{
  if (argc < 6) {
    std::cerr << "사용법: astar_map_tool <map.yaml> <start_x> <start_y> <goal_x> <goal_y> [옵션]\n";
    return 2;
  }
  std::map<std::string, std::string> opt;
  for (int i = 6; i + 1 < argc; i += 2) {opt[argv[i]] = argv[i + 1];}
  auto num = [&](const std::string & k, double d) {return opt.count(k) ? std::stod(opt[k]) : d;};

  const MapMeta meta = read_yaml(argv[1]);
  int w = 0, h = 0;
  const auto px = read_pgm(meta.image, w, h);

  // 픽셀 → 점유 (0 빈 칸, 1 장애물, 2 미탐색). 코스트맵처럼 y=0 을 아래쪽으로 뒤집는다
  std::vector<uint8_t> occ(px.size());
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      const uint8_t v = px[static_cast<size_t>(r) * w + c];
      const double p = meta.negate ? v / 255.0 : (255.0 - v) / 255.0;
      uint8_t o = 2;
      if (p > meta.occupied_thresh) {o = 1;} else if (p < meta.free_thresh) {o = 0;}
      occ[static_cast<size_t>(h - 1 - r) * w + c] = o;
    }
  }
  InflationParams ip;
  ip.resolution = meta.resolution;
  ip.inscribed_radius = num("--inscribed", ip.inscribed_radius);
  ip.inflation_radius = num("--inflation", ip.inflation_radius);
  ip.cost_scaling_factor = num("--scaling", ip.cost_scaling_factor);
  const Grid grid = inflate(w, h, occ, ip);

  AStarParams ap;
  ap.cost_weight = num("--cost_weight", ap.cost_weight);
  ap.heuristic_weight = num("--heuristic_weight", ap.heuristic_weight);
  auto to_cell = [&](double x, double y) {
      return std::make_pair(static_cast<int>(std::floor((x - meta.ox) / meta.resolution)),
                            static_cast<int>(std::floor((y - meta.oy) / meta.resolution)));
    };
  const auto s = to_cell(std::stod(argv[2]), std::stod(argv[3]));
  const auto g = to_cell(std::stod(argv[4]), std::stod(argv[5]));

  const auto t0 = std::chrono::steady_clock::now();
  const Result r = plan(grid, s, g, ap);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  std::printf("지도 %dx%d (%.2f m/칸), inscribed %.2f m, inflation %.2f m, scaling %.1f\n",
              w, h, meta.resolution, ip.inscribed_radius, ip.inflation_radius, ip.cost_scaling_factor);
  std::printf("A* cost_weight=%.1f heuristic_weight=%.1f\n", ap.cost_weight, ap.heuristic_weight);
  std::printf("상태 %s, 펼친 노드 %d, 계산 %.1f ms\n", status_name(r.status), r.expansions, ms);
  if (r.status != Status::OK) {
    if (r.status == Status::START_BLOCKED || r.status == Status::GOAL_BLOCKED) {
      std::printf("  시작 칸 비용 %d, 목표 칸 비용 %d (253 이상이면 갈 수 없음)\n",
                  grid.inside(s.first, s.second) ? grid.at(s.first, s.second) : -1,
                  grid.inside(g.first, g.second) ? grid.at(g.first, g.second) : -1);
    }
    return 1;
  }
  int cmax = 0;
  double csum = 0.0;
  for (auto & c : r.cells) {
    const int v = grid.at(c.first, c.second);
    cmax = std::max(cmax, v);
    csum += v;
  }
  std::printf("길이 %.2f m (직선 %.2f m), 점 %zu개, 경로 위 비용 최대 %d 평균 %.1f\n",
              path_length(r.cells) * meta.resolution,
              std::hypot(g.first - s.first, g.second - s.second) * meta.resolution,
              r.cells.size(), cmax, csum / r.cells.size());

  const std::string out = opt.count("--out") ? opt["--out"] : "/tmp/astar_path";
  std::ofstream csv(out + ".csv");
  csv << "x,y,cost\n";
  for (auto & c : r.cells) {
    csv << meta.ox + (c.first + 0.5) * meta.resolution << ',' << meta.oy + (c.second + 0.5) * meta.resolution
        << ',' << static_cast<int>(grid.at(c.first, c.second)) << '\n';
  }
  std::ofstream ppm(out + ".ppm", std::ios::binary);
  ppm << "P6\n" << w << ' ' << h << "\n255\n";
  std::vector<uint8_t> on_path(static_cast<size_t>(w) * h, 0);
  for (auto & c : r.cells) {on_path[static_cast<size_t>(c.second) * w + c.first] = 1;}
  for (int row = 0; row < h; ++row) {
    const int y = h - 1 - row;
    for (int x = 0; x < w; ++x) {
      const size_t i = static_cast<size_t>(y) * w + x;
      uint8_t rgb[3];
      if (on_path[i]) {rgb[0] = 230; rgb[1] = 0; rgb[2] = 0;} else {
        const uint8_t c = grid.cost[i];
        const uint8_t v = c == UNKNOWN ? 160 : (c >= INSCRIBED ? 0 : static_cast<uint8_t>(255 - c * 0.7));
        rgb[0] = rgb[1] = rgb[2] = v;
        if (c == INSCRIBED) {rgb[2] = 120;}
      }
      ppm.write(reinterpret_cast<char *>(rgb), 3);
    }
  }
  std::printf("경로 %s.csv, 그림 %s.ppm\n", out.c_str(), out.c_str());
  return 0;
}
