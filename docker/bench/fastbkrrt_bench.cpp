// Headless benchmark of the FastBKRRT core (sst_star_local_planner::SSTStar)
// on synthetic local costmaps. Added for the OSRR replication; not upstream.
#include <ros/ros.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/cost_values.h>
#include <tf/tf.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <list>
#include <string>
#include <vector>
#include "sst_star.hpp"

using sst_star_local_planner::SSTStar;

struct Scenario {
  std::string name;
  float sx, sy, syaw, gx, gy;
  std::vector<std::vector<float>> boxes;  // x0,y0,x1,y1 (m), lethal
  int n_iter;  // 0 = plugin default N
};

static void fill(costmap_2d::Costmap2D &cm, const Scenario &s) {
  cm.resetMap(0, 0, cm.getSizeInCellsX(), cm.getSizeInCellsY());
  for (auto &b : s.boxes)
    for (unsigned i = 0; i < cm.getSizeInCellsX(); ++i)
      for (unsigned j = 0; j < cm.getSizeInCellsY(); ++j) {
        double wx = (i + 0.5) * cm.getResolution(), wy = (j + 0.5) * cm.getResolution();
        if (wx >= b[0] && wx <= b[2] && wy >= b[1] && wy <= b[3])
          cm.setCost(i, j, costmap_2d::LETHAL_OBSTACLE);
      }
}

static bool collides(const costmap_2d::Costmap2D &cm, double x, double y) {
  int mx = x / cm.getResolution(), my = y / cm.getResolution();
  if (mx < 0 || my < 0 || mx >= (int)cm.getSizeInCellsX() || my >= (int)cm.getSizeInCellsY()) return true;
  return cm.getCost(mx, my) > 0;
}

static double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[size_t(p * (v.size() - 1))];
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "fastbkrrt_bench", ros::init_options::NoRosout);
  int trials = argc > 1 ? atoi(argv[1]) : 50;
  // Plugin defaults from sst_star_planner.cpp initialize()
  const double goal_tol = 0.3, delta_s = 0.1, delta_BN = 0.2, T_prop = 0.5;
  const int N = getenv("FBK_N") ? atoi(getenv("FBK_N")) : 2000, min_nodes = 3, max_nodes = 5000;
  const double min_radius = 2.0, max_length = 0.5;
  const double res = 0.05, W = 10.0, H = 10.0;
  costmap_2d::Costmap2D cm(W / res, H / res, res, 0.0, 0.0);

  std::vector<Scenario> sc = {
      {"open_field", 1, 5, 0, 9, 5, {}, 0},
      {"lateral_goal", 2, 2, 0, 3, 8, {}, 0},
      {"wall_with_gap", 1, 5, 0, 9, 5, {{4.5, 0, 5.5, 4.0}, {4.5, 6.0, 5.5, 10}}, 0},
      {"slalom", 1, 2, 0, 9, 8, {{3, 0, 3.5, 6.5}, {6, 3.5, 6.5, 10}}, 20000},
  };

  int total_ok = 0, total_valid = 0, total = 0;
  for (auto &s : sc) {
    fill(cm, s);
    tf::Quaternion q; q.setRPY(0, 0, s.syaw);
    std::vector<double> minr_all; int ok = 0, valid = 0; double t_sum = 0, t_max = 0, len_sum = 0, gerr_sum = 0;
    for (int k = 0; k < trials; ++k) {
      auto t0 = std::chrono::steady_clock::now();
      SSTStar p({s.sx, s.sy}, {s.gx, s.gy}, q, &cm, goal_tol, max_nodes, min_nodes,
                W, H, delta_s, delta_BN, T_prop, s.n_iter ? s.n_iter : N, min_radius, max_length);
      std::list<geometry_msgs::PoseStamped> path;
      bool found = p.pathPlanning(path);
      double dt = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      t_sum += dt; t_max = std::max(t_max, dt);
      if (!found || path.empty()) continue;
      ++ok;
      bool free = true; double len = 0, px = s.sx, py = s.sy;
      for (auto &ps : path) {
        double x = ps.pose.position.x, y = ps.pose.position.y;
        if (collides(cm, x, y)) free = false;
        len += std::hypot(x - px, y - py); px = x; py = y;
      }
      std::vector<std::pair<double,double>> pts;
      for (auto &ps : path) {
        double x = ps.pose.position.x, y = ps.pose.position.y;
        if (pts.empty() || std::hypot(x - pts.back().first, y - pts.back().second) >= 0.1) pts.push_back({x, y});
      }
      for (size_t i = 1; i + 1 < pts.size(); ++i) {
        double ax = pts[i-1].first, ay = pts[i-1].second, bx = pts[i].first, by = pts[i].second, cx = pts[i+1].first, cy = pts[i+1].second;
        double a = std::hypot(bx-cx, by-cy), b = std::hypot(ax-cx, ay-cy), c = std::hypot(ax-bx, ay-by);
        double area2 = std::fabs((bx-ax)*(cy-ay) - (by-ay)*(cx-ax));
        if (area2 > 1e-9) minr_all.push_back(a*b*c/(2*area2));
      }
      double gerr = std::hypot(path.back().pose.position.x - s.gx, path.back().pose.position.y - s.gy);
      if (free && gerr < goal_tol) ++valid;
      len_sum += len; gerr_sum += gerr;
      if (k == 0) {
        std::string fn = "/tmp/fastbkrrt_" + s.name + ".csv";
        FILE *f = fopen(fn.c_str(), "w");
        for (auto &ps : path) fprintf(f, "%.3f,%.3f\n", ps.pose.position.x, ps.pose.position.y);
        fclose(f);
      }
    }
    printf("[bench] %-14s start=(%.1f,%.1f,%.2f) goal=(%.1f,%.1f) obstacles=%zu | success %d/%d, collision-free&at-goal %d/%d, "
           "mean time %.1f ms (max %.1f), mean path %.2f m, mean goal err %.3f m, N=%d, turning radius p5/median %.2f/%.2f m\n",
           s.name.c_str(), s.sx, s.sy, s.syaw, s.gx, s.gy, s.boxes.size(), ok, trials, valid, trials,
           t_sum / trials, t_max, ok ? len_sum / ok : 0.0, ok ? gerr_sum / ok : 0.0, s.n_iter ? s.n_iter : N, pct(minr_all, 0.05), pct(minr_all, 0.5));
    total_ok += ok; total_valid += valid; total += trials;
  }
  double rate = double(total_valid) / total;
  printf("[bench] overall: %d/%d found, %d/%d valid (%.1f%%)\n", total_ok, total, total_valid, total, 100 * rate);
  printf("[bench] RESULT: %s\n", rate >= 0.8 ? "PASS" : "FAIL");
  return rate >= 0.8 ? 0 : 1;
}
