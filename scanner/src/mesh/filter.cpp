// The numbers and their reasons: web/filter.js.
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
namespace scanner::mesh {
namespace {
constexpr double kBox = 0.5, kPiece = 2, kScrapCell = 1.5, kAlone = 0.15, kDimCell = 1, kDimShare = 0.5, kSmall = 0.05;
constexpr int kNeighbors = 40, kScrap = 300;
constexpr double kDim = 0.0005;
bool dim(float w) { return double(w) < kDim; }

Cells cubes(const Points& p, double size, int threads) { return Cells(p.size(), threads, [&](size_t i) { return cell_of(&p.pos[i * 3], size); }); }

// 1 where enough other points are close.
std::vector<uint8_t> supported(const Points& p, int threads) {
  const size_t n = p.size();
  const Cells cells = cubes(p, kBox, threads);
  const auto count = cells.count();
  std::vector<uint32_t> around(cells.size());
  parallel_range(threads, cells.size(), [&](size_t a, size_t b) {
    for (size_t c = a; c < b; c++) {
      const uint64_t key = cells.key(uint32_t(c));
      for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) for (int z = -1; z <= 1; z++) { const uint32_t q = cells.find(key + uint64_t(cell_step(x, y, z))); if (q != kNone) around[c] += count[q]; }
    }
  });
  std::vector<uint32_t> sample;
  for (size_t i = 0; i < n; i += std::max<size_t>(1, n / 10000)) sample.push_back(around[cells.of[i]]);
  std::sort(sample.begin(), sample.end());
  const double usual = sample.empty() ? 0 : sample[sample.size() / 2], min = std::min<double>(kNeighbors, std::floor(usual / 10 + 0.5));
  std::vector<uint8_t> keep(n);
  parallel_range(threads, n, [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) keep[i] = around[cells.of[i]] >= min; });
  return keep;
}

// 0 for a dim point away from the bright ones, where the surface is not dark.
std::vector<uint8_t> bright(const Points& p, int threads) {
  const size_t n = p.size();
  std::vector<uint8_t> keep(n, 1);
  std::vector<uint32_t> dims;
  for (size_t i = 0; i < n; i++) if (dim(p.w[i])) dims.push_back(uint32_t(i));
  if (dims.empty()) return keep;
  const Cells lit(n, threads, [&](size_t i) { return dim(p.w[i]) ? kNoKey : cell_of(&p.pos[i * 3], kAlone); });
  std::vector<uint8_t> alone(dims.size());
  parallel_range(threads, dims.size(), [&](size_t a, size_t b) {
    for (size_t d = a; d < b; d++) {
      const uint64_t key = cell_of(&p.pos[size_t(dims[d]) * 3], kAlone);
      bool near = lit.find(key) != kNone;
      for (int x = -1; x <= 1 && !near; x++) for (int y = -1; y <= 1 && !near; y++) for (int z = -1; z <= 1 && !near; z++) near = lit.find(key + uint64_t(cell_step(x, y, z))) != kNone;
      alone[d] = !near;
    }
  });
  if (std::find(alone.begin(), alone.end(), 1) == alone.end()) return keep;
  const Cells cells = cubes(p, kDimCell, threads);
  const auto all = cells.count();
  std::vector<uint32_t> dark(cells.size());
  for (const uint32_t i : dims) dark[cells.of[i]]++;
  for (size_t d = 0; d < dims.size(); d++) { const uint32_t c = cells.of[dims[d]]; if (alone[d] && dark[c] < kDimShare * all[c]) keep[dims[d]] = 0; }
  return keep;
}

// 1 where the point belongs to a piece that is not tiny: kSmall of the largest one, but never more than `most` points.
std::vector<uint8_t> pieces(const Points& p, double size, double most, int threads) {
  const Cells cells = cubes(p, size, threads);
  const auto count = cells.count();
  std::vector<uint32_t> piece(cells.size(), kNone), stack;
  std::vector<size_t> points;
  for (uint32_t s = 0; s < cells.size(); s++) {
    if (piece[s] != kNone) continue;
    const uint32_t id = uint32_t(points.size());
    points.push_back(0);
    piece[s] = id; stack.push_back(s);
    while (!stack.empty()) {
      const uint32_t c = stack.back();
      stack.pop_back();
      points[id] += count[c];
      const uint64_t key = cells.key(c);
      for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) for (int z = -1; z <= 1; z++) { const uint32_t q = cells.find(key + uint64_t(cell_step(x, y, z))); if (q != kNone && piece[q] == kNone) { piece[q] = id; stack.push_back(q); } }
    }
  }
  size_t largest = 0;
  for (const size_t s : points) largest = std::max(largest, s);
  const double least = std::min(double(largest) * kSmall, most);
  std::vector<uint8_t> keep(p.size());
  parallel_range(threads, p.size(), [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) keep[i] = double(points[piece[cells.of[i]]]) >= least; });
  return keep;
}
}  // namespace

void filter(Points& p, double cut, int threads) {
  std::vector<uint8_t> above(p.size());
  for (size_t i = 0; i < p.size(); i++) above[i] = p.pos[i * 3 + 2] > cut;
  keep_only(p, above, threads);
  keep_only(p, supported(p, threads), threads);
  keep_only(p, bright(p, threads), threads);
  keep_only(p, pieces(p, kPiece, 1e18, threads), threads);
  keep_only(p, pieces(p, kScrapCell, kScrap, threads), threads);
}
}  // namespace scanner::mesh
