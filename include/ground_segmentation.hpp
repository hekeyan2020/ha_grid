#pragma once
/**
 * ground_segmentation.hpp
 * Header-only ground / obstacle labeling for pointcloud_to_2d_grid.
 * Methods (exclusive): height | ransac | pmf | local_plane | csf
 */
#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>

#include <Eigen/Dense>

namespace ground_seg {

enum class Method {
  Height = 0,
  Ransac,
  Pmf,
  LocalPlane,
  Csf
};

enum class Label {
  Ignore = 0,
  Ground,
  Obstacle
};

struct Params {
  // Shared: point.z is relative to sensor; default height_above_ground = z + sensor_height,
  // with a start-frame plane fallback when the fitted ground disagrees with -sensor_height.
  double sensor_height = 0.0;
  double obstacle_threshold = 0.15;
  double max_obstacle_height = 2.0;

  // RANSAC plane
  double ransac_distance = 0.12;
  int ransac_max_iterations = 200;
  double ransac_normal_eps_deg = 20.0;

  // Progressive Morphological Filter
  int pmf_max_window_size = 20;
  double pmf_slope = 1.0;
  double pmf_initial_distance = 0.15;
  double pmf_max_distance = 3.0;
  double pmf_cell_size = 0.5;

  // Local plane / percentile ground
  double local_cell_size = 1.0;
  double local_ground_distance = 0.20;
  int local_min_points = 5;
  double local_percentile = 0.10;

  // Simplified CSF-like cloth
  double csf_cloth_resolution = 0.5;
  double csf_class_threshold = 0.5;
  int csf_rigidness = 3;
  int csf_iterations = 80;
  double csf_time_step = 0.65;
};

inline std::string toLower(std::string s) {
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

inline Method parseMethod(const std::string& raw) {
  const std::string s = toLower(raw);
  if (s.empty() || s == "height" || s == "default") return Method::Height;
  if (s == "ransac" || s == "plane" || s == "sac") return Method::Ransac;
  if (s == "pmf" || s == "morphological") return Method::Pmf;
  if (s == "local_plane" || s == "local" || s == "gpf") return Method::LocalPlane;
  if (s == "csf" || s == "cloth") return Method::Csf;
  return Method::Height;
}

inline const char* methodName(Method m) {
  switch (m) {
    case Method::Height: return "height";
    case Method::Ransac: return "ransac";
    case Method::Pmf: return "pmf";
    case Method::LocalPlane: return "local_plane";
    case Method::Csf: return "csf";
  }
  return "height";
}

inline double heightAboveGround(const pcl::PointXYZ& p, const Params& params) {
  return static_cast<double>(p.z) + params.sensor_height;
}

inline Label labelByHeightBand(double h, const Params& params) {
  if (!std::isfinite(h)) return Label::Ignore;
  if (h < params.obstacle_threshold) return Label::Ground;
  if (h <= params.max_obstacle_height) return Label::Obstacle;
  return Label::Ignore;
}

// Registered map clouds are often expressed in a start frame, so ground z is not
// always -sensor_height. Fit the dominant low plane and, when that plane disagrees
// with the sensor-height convention, measure the same height band above the plane.
inline bool fitDominantGroundPlane(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                                   double& a, double& b, double& c,
                                   double& median_x, double& median_y) {
  std::vector<double> zs, xs, ys;
  zs.reserve(cloud->size());
  xs.reserve(cloud->size());
  ys.reserve(cloud->size());
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    xs.push_back(p.x);
    ys.push_back(p.y);
    zs.push_back(p.z);
  }
  if (zs.size() < 50) return false;

  std::vector<double> zsorted = zs;
  const size_t i2 = static_cast<size_t>(0.02 * (zsorted.size() - 1));
  const size_t i60 = static_cast<size_t>(0.60 * (zsorted.size() - 1));
  std::nth_element(zsorted.begin(), zsorted.begin() + static_cast<long>(i2), zsorted.end());
  const double z_lo = zsorted[i2];
  std::nth_element(zsorted.begin(), zsorted.begin() + static_cast<long>(i60), zsorted.end());
  const double z_hi = zsorted[i60];
  if (!(z_hi > z_lo)) return false;

  const double bin = 0.05;
  const int nb = std::max(1, static_cast<int>(std::ceil((z_hi - z_lo) / bin)));
  std::vector<int> hist(static_cast<size_t>(nb), 0);
  for (double z : zs) {
    if (z < z_lo || z > z_hi) continue;
    int k = static_cast<int>((z - z_lo) / bin);
    if (k < 0) k = 0;
    if (k >= nb) k = nb - 1;
    hist[static_cast<size_t>(k)] += 1;
  }
  int best = 0;
  for (int k = 1; k < nb; ++k) {
    if (hist[static_cast<size_t>(k)] > hist[static_cast<size_t>(best)]) best = k;
  }
  const double z_peak = z_lo + (static_cast<double>(best) + 0.5) * bin;

  std::vector<char> cand(cloud->size(), 0);
  size_t n_cand = 0;
  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    if (std::abs(static_cast<double>(p.z) - z_peak) <= 0.18) {
      cand[i] = 1;
      ++n_cand;
    }
  }
  if (n_cand < 40) return false;

  std::vector<char> sel = cand;
  for (int iter = 0; iter < 4; ++iter) {
    double sxx = 0, sxy = 0, sx = 0, syy = 0, sy = 0, sz = 0, sxz = 0, syz = 0, n = 0;
    for (size_t i = 0; i < cloud->size(); ++i) {
      if (!sel[i]) continue;
      const auto& p = cloud->points[i];
      const double x = p.x, y = p.y, z = p.z;
      sxx += x * x; sxy += x * y; sx += x;
      syy += y * y; sy += y; sz += z;
      sxz += x * z; syz += y * z; n += 1.0;
    }
    if (n < 40) return false;
    // Solve normal equations for z = a x + b y + c.
    Eigen::Matrix3d M;
    M << sxx, sxy, sx,
         sxy, syy, sy,
         sx, sy, n;
    Eigen::Vector3d rhs(sxz, syz, sz);
    const Eigen::Vector3d abc = M.ldlt().solve(rhs);
    if (!abc.allFinite()) return false;
    a = abc[0];
    b = abc[1];
    c = abc[2];
    n_cand = 0;
    for (size_t i = 0; i < cloud->size(); ++i) {
      sel[i] = 0;
      if (!cand[i]) continue;
      const auto& p = cloud->points[i];
      const double resid = static_cast<double>(p.z) - (a * p.x + b * p.y + c);
      if (std::abs(resid) < 0.12) {
        sel[i] = 1;
        ++n_cand;
      }
    }
  }
  if (n_cand < 40) return false;
  const double tilt = std::atan(std::hypot(a, b)) * 180.0 / 3.14159265358979323846;
  if (tilt > 12.0) return false;

  std::nth_element(xs.begin(), xs.begin() + static_cast<long>(xs.size() / 2), xs.end());
  std::nth_element(ys.begin(), ys.begin() + static_cast<long>(ys.size() / 2), ys.end());
  median_x = xs[xs.size() / 2];
  median_y = ys[ys.size() / 2];
  return true;
}

inline void classifyByHeight(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                             const Params& params,
                             std::vector<Label>& labels) {
  labels.assign(cloud->size(), Label::Ignore);
  double a = 0, b = 0, c = 0, mx = 0, my = 0;
  bool use_plane = false;
  if (fitDominantGroundPlane(cloud, a, b, c, mx, my)) {
    const double zg = a * mx + b * my + c;
    use_plane = std::abs(zg + params.sensor_height) > 0.15;
  }
  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    const double h = use_plane ? (static_cast<double>(p.z) - (a * p.x + b * p.y + c))
                               : heightAboveGround(p, params);
    labels[i] = labelByHeightBand(h, params);
  }
}

inline void classifyByRansac(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                             const Params& params,
                             std::vector<Label>& labels) {
  labels.assign(cloud->size(), Label::Ignore);
  if (!cloud || cloud->empty()) return;

  pcl::SACSegmentation<pcl::PointXYZ> seg;
  seg.setOptimizeCoefficients(true);
  // Prefer nearly-horizontal planes (ground)
  seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setMaxIterations(std::max(1, params.ransac_max_iterations));
  seg.setDistanceThreshold(std::max(1e-3, params.ransac_distance));
  Eigen::Vector3f axis(0.f, 0.f, 1.f);
  seg.setAxis(axis);
  const double eps = params.ransac_normal_eps_deg * M_PI / 180.0;
  seg.setEpsAngle(eps);
  seg.setInputCloud(cloud);

  pcl::PointIndices inliers;
  pcl::ModelCoefficients coeffs;
  seg.segment(inliers, coeffs);

  // Fallback to unconstrained plane if perpendicular model fails
  if (inliers.indices.empty()) {
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.segment(inliers, coeffs);
  }

  std::vector<char> is_ground(cloud->size(), 0);
  for (int idx : inliers.indices) {
    if (idx >= 0 && static_cast<size_t>(idx) < is_ground.size()) is_ground[static_cast<size_t>(idx)] = 1;
  }

  // Plane: ax+by+cz+d=0; signed distance ~ height residual
  double a = 0, b = 0, c = 1, d = 0;
  if (coeffs.values.size() >= 4) {
    a = coeffs.values[0];
    b = coeffs.values[1];
    c = coeffs.values[2];
    d = coeffs.values[3];
    const double n = std::sqrt(a * a + b * b + c * c);
    if (n > 1e-9) {
      a /= n; b /= n; c /= n; d /= n;
      if (c < 0) { a = -a; b = -b; c = -c; d = -d; }
    }
  }

  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      labels[i] = Label::Ignore;
      continue;
    }
    if (is_ground[i]) {
      labels[i] = Label::Ground;
      continue;
    }
    const double dist = a * p.x + b * p.y + c * p.z + d;  // ~ height above plane
    if (dist < params.obstacle_threshold) {
      labels[i] = Label::Ground;
    } else if (dist <= params.max_obstacle_height) {
      labels[i] = Label::Obstacle;
    } else {
      labels[i] = Label::Ignore;
    }
  }
}

/** Lightweight progressive morphological-style filter (no PCL PMF dependency). */
inline void classifyByPmf(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                          const Params& params,
                          std::vector<Label>& labels) {
  labels.assign(cloud->size(), Label::Ignore);
  if (!cloud || cloud->empty()) return;

  float min_x = std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_x = -std::numeric_limits<float>::max();
  float max_y = -std::numeric_limits<float>::max();
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    min_x = std::min(min_x, p.x);
    min_y = std::min(min_y, p.y);
    max_x = std::max(max_x, p.x);
    max_y = std::max(max_y, p.y);
  }
  if (!(min_x < max_x) || !(min_y < max_y)) {
    classifyByHeight(cloud, params, labels);
    return;
  }

  const double cell = std::max(0.1, params.pmf_cell_size);
  const int nx = std::max(1, static_cast<int>(std::ceil((max_x - min_x) / cell)) + 1);
  const int ny = std::max(1, static_cast<int>(std::ceil((max_y - min_y) / cell)) + 1);
  auto flat = [nx](int ix, int iy) { return iy * nx + ix; };

  std::vector<float> min_z(static_cast<size_t>(nx * ny), std::numeric_limits<float>::max());
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    int ix = std::min(nx - 1, std::max(0, static_cast<int>((p.x - min_x) / cell)));
    int iy = std::min(ny - 1, std::max(0, static_cast<int>((p.y - min_y) / cell)));
    auto& mz = min_z[static_cast<size_t>(flat(ix, iy))];
    mz = std::min(mz, p.z);
  }

  // Progressive opening: expand window, keep morphological min as ground surface
  std::vector<float> ground = min_z;
  const int max_w = std::max(1, params.pmf_max_window_size);
  double dist_thr = std::max(0.05, params.pmf_initial_distance);
  for (int w = 1; w <= max_w; w *= 2) {
    std::vector<float> opened = ground;
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        float v = std::numeric_limits<float>::max();
        for (int dy = -w; dy <= w; ++dy) {
          for (int dx = -w; dx <= w; ++dx) {
            const int jx = ix + dx;
            const int jy = iy + dy;
            if (jx < 0 || jy < 0 || jx >= nx || jy >= ny) continue;
            v = std::min(v, ground[static_cast<size_t>(flat(jx, jy))]);
          }
        }
        opened[static_cast<size_t>(flat(ix, iy))] = v;
      }
    }
    // slope-limited lift
    for (size_t i = 0; i < opened.size(); ++i) {
      if (opened[i] < std::numeric_limits<float>::max() / 2 &&
          min_z[i] < std::numeric_limits<float>::max() / 2) {
        const float lift = static_cast<float>(dist_thr + params.pmf_slope * w * cell);
        ground[i] = std::min(min_z[i] + lift, std::max(opened[i], min_z[i]));
      }
    }
    dist_thr = std::min(params.pmf_max_distance, dist_thr * 1.5);
  }

  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      labels[i] = Label::Ignore;
      continue;
    }
    int ix = std::min(nx - 1, std::max(0, static_cast<int>((p.x - min_x) / cell)));
    int iy = std::min(ny - 1, std::max(0, static_cast<int>((p.y - min_y) / cell)));
    const float gz = ground[static_cast<size_t>(flat(ix, iy))];
    if (!(gz < std::numeric_limits<float>::max() / 2)) {
      labels[i] = labelByHeightBand(heightAboveGround(p, params), params);
      continue;
    }
    const double dh = static_cast<double>(p.z) - static_cast<double>(gz);
    if (dh < params.obstacle_threshold) {
      labels[i] = Label::Ground;
    } else if (dh <= params.max_obstacle_height) {
      labels[i] = Label::Obstacle;
    } else {
      labels[i] = Label::Ignore;
    }
  }
}

inline void classifyByLocalPlane(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                                 const Params& params,
                                 std::vector<Label>& labels) {
  labels.assign(cloud->size(), Label::Ignore);
  if (!cloud || cloud->empty()) return;

  const double cell = std::max(0.2, params.local_cell_size);
  struct CellKey {
    int ix, iy;
    bool operator==(const CellKey& o) const { return ix == o.ix && iy == o.iy; }
  };
  struct CellKeyHash {
    size_t operator()(const CellKey& k) const {
      return (static_cast<size_t>(k.ix) * 73856093u) ^ (static_cast<size_t>(k.iy) * 19349663u);
    }
  };

  std::unordered_map<CellKey, std::vector<float>, CellKeyHash> cells;
  cells.reserve(cloud->size() / 4 + 1);
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    CellKey key{static_cast<int>(std::floor(p.x / cell)), static_cast<int>(std::floor(p.y / cell))};
    cells[key].push_back(p.z);
  }

  std::unordered_map<CellKey, float, CellKeyHash> ground_z;
  ground_z.reserve(cells.size());
  const double pct = std::min(1.0, std::max(0.0, params.local_percentile));
  for (auto& kv : cells) {
    auto& zs = kv.second;
    if (static_cast<int>(zs.size()) < std::max(1, params.local_min_points)) continue;
    std::sort(zs.begin(), zs.end());
    const size_t idx = static_cast<size_t>(pct * (zs.size() - 1));
    ground_z[kv.first] = zs[idx];
  }

  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      labels[i] = Label::Ignore;
      continue;
    }
    CellKey key{static_cast<int>(std::floor(p.x / cell)), static_cast<int>(std::floor(p.y / cell))};
    auto it = ground_z.find(key);
    if (it == ground_z.end()) {
      labels[i] = labelByHeightBand(heightAboveGround(p, params), params);
      continue;
    }
    const double dh = static_cast<double>(p.z) - static_cast<double>(it->second);
    if (dh < params.local_ground_distance) {
      labels[i] = Label::Ground;
    } else if (dh <= params.max_obstacle_height) {
      labels[i] = Label::Obstacle;
    } else {
      labels[i] = Label::Ignore;
    }
  }
}

/** Simplified cloth: grid sinks toward low points then classify by residual. */
inline void classifyByCsf(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                          const Params& params,
                          std::vector<Label>& labels) {
  labels.assign(cloud->size(), Label::Ignore);
  if (!cloud || cloud->empty()) return;

  float min_x = std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_x = -std::numeric_limits<float>::max();
  float max_y = -std::numeric_limits<float>::max();
  float max_z = -std::numeric_limits<float>::max();
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    min_x = std::min(min_x, p.x);
    min_y = std::min(min_y, p.y);
    max_x = std::max(max_x, p.x);
    max_y = std::max(max_y, p.y);
    max_z = std::max(max_z, p.z);
  }
  if (!(min_x < max_x) || !(min_y < max_y)) {
    classifyByHeight(cloud, params, labels);
    return;
  }

  const double res = std::max(0.1, params.csf_cloth_resolution);
  const int nx = std::max(1, static_cast<int>(std::ceil((max_x - min_x) / res)) + 1);
  const int ny = std::max(1, static_cast<int>(std::ceil((max_y - min_y) / res)) + 1);
  std::vector<float> cloth(static_cast<size_t>(nx * ny), max_z + 1.0f);
  std::vector<float> terrain(static_cast<size_t>(nx * ny), std::numeric_limits<float>::max());

  auto flat = [nx](int ix, int iy) { return iy * nx + ix; };

  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    int ix = static_cast<int>((p.x - min_x) / res);
    int iy = static_cast<int>((p.y - min_y) / res);
    ix = std::min(nx - 1, std::max(0, ix));
    iy = std::min(ny - 1, std::max(0, iy));
    const int id = flat(ix, iy);
    terrain[static_cast<size_t>(id)] = std::min(terrain[static_cast<size_t>(id)], p.z);
  }

  // Initialize cloth above scene
  for (float& z : cloth) z = max_z + 2.0f;

  const int iters = std::max(1, params.csf_iterations);
  const float step = static_cast<float>(std::max(0.05, params.csf_time_step));
  const int rigid = std::max(1, params.csf_rigidness);

  for (int it = 0; it < iters; ++it) {
    // Gravity / drop toward terrain
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const size_t id = static_cast<size_t>(flat(ix, iy));
        if (terrain[id] < std::numeric_limits<float>::max() / 2) {
          cloth[id] = std::max(terrain[id], cloth[id] - step);
        } else {
          cloth[id] -= step * 0.5f;
        }
      }
    }
    // Neighbor smoothing (rigidity)
    std::vector<float> next = cloth;
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        float sum = 0.f;
        int cnt = 0;
        for (int dy = -rigid; dy <= rigid; ++dy) {
          for (int dx = -rigid; dx <= rigid; ++dx) {
            const int jx = ix + dx;
            const int jy = iy + dy;
            if (jx < 0 || jy < 0 || jx >= nx || jy >= ny) continue;
            sum += cloth[static_cast<size_t>(flat(jx, jy))];
            ++cnt;
          }
        }
        if (cnt > 0) {
          const size_t id = static_cast<size_t>(flat(ix, iy));
          next[id] = 0.5f * cloth[id] + 0.5f * (sum / static_cast<float>(cnt));
          if (terrain[id] < std::numeric_limits<float>::max() / 2) {
            next[id] = std::max(terrain[id], next[id]);
          }
        }
      }
    }
    cloth.swap(next);
  }

  const double thr = std::max(0.05, params.csf_class_threshold);
  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& p = cloud->points[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      labels[i] = Label::Ignore;
      continue;
    }
    int ix = static_cast<int>((p.x - min_x) / res);
    int iy = static_cast<int>((p.y - min_y) / res);
    ix = std::min(nx - 1, std::max(0, ix));
    iy = std::min(ny - 1, std::max(0, iy));
    const double cloth_z = cloth[static_cast<size_t>(flat(ix, iy))];
    const double dh = static_cast<double>(p.z) - cloth_z;
    if (dh < thr) {
      labels[i] = Label::Ground;
    } else if (dh <= params.max_obstacle_height) {
      labels[i] = Label::Obstacle;
    } else {
      labels[i] = Label::Ignore;
    }
  }
}

inline void classify(Method method,
                     const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud,
                     const Params& params,
                     std::vector<Label>& labels) {
  if (!cloud) {
    labels.clear();
    return;
  }
  switch (method) {
    case Method::Ransac:
      classifyByRansac(cloud, params, labels);
      break;
    case Method::Pmf:
      classifyByPmf(cloud, params, labels);
      break;
    case Method::LocalPlane:
      classifyByLocalPlane(cloud, params, labels);
      break;
    case Method::Csf:
      classifyByCsf(cloud, params, labels);
      break;
    case Method::Height:
    default:
      classifyByHeight(cloud, params, labels);
      break;
  }
}

}  // namespace ground_seg
