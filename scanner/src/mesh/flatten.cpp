// Takes the grain out of flat and gently curved faces and keeps edges: web/mesh.js flatten().
#include <algorithm>
#include <cmath>
#include "mesh/mesh.hpp"
#include "mesh/parallel.hpp"
#include "mesh/vec4.hpp"
namespace scanner::mesh {
void flatten(Mesh& mesh, const Options& o) {
  const std::vector<uint32_t>& tris = mesh.tris;
  const size_t nf = tris.size() / 3, nv = mesh.verts.size() / 3;
  std::vector<uint32_t> start(nv + 1), faces(tris.size());   // the triangles at each vertex
  for (const uint32_t t : tris) start[t + 1]++;
  for (size_t i = 0; i < nv; i++) start[i + 1] += start[i];
  { auto next = start; for (size_t i = 0; i < tris.size(); i++) faces[next[tris[i]]++] = uint32_t(i / 3); }
  // The triangles around each triangle (those with a corner in common), every one once: first those that share an edge, which count twice.
  std::vector<uint32_t> list(nf * 2 + 1), around;   // triangle f: twice from list[2f], once from list[2f + 1] to list[2f + 2]
  {
    const size_t ranges = size_t(std::max(o.threads, 1)) * 4;
    std::vector<std::vector<uint32_t>> parts(ranges);
    parallel_jobs(o.threads, ranges, [&](size_t r) {
      std::vector<uint32_t> all, once;
      auto& out = parts[r];
      for (size_t f = nf * r / ranges; f < nf * (r + 1) / ranges; f++) {
        all.clear(); once.clear();
        for (size_t k = 0; k < 3; k++) for (uint32_t q = start[tris[f * 3 + k]]; q < start[tris[f * 3 + k] + 1]; q++) if (faces[q] != f) all.push_back(faces[q]);
        std::sort(all.begin(), all.end());
        const size_t before = out.size();
        for (size_t a = 0; a < all.size(); a++) if (a + 1 < all.size() && all[a] == all[a + 1]) out.push_back(all[a++]); else once.push_back(all[a]);
        list[f * 2 + 1] = uint32_t(out.size() - before);
        out.insert(out.end(), once.begin(), once.end());
        list[f * 2 + 2] = uint32_t(once.size());
      }
    });
    for (size_t i = 0; i < nf * 2; i++) list[i + 1] += list[i];
    around.reserve(list.back());
    for (auto& p : parts) { around.insert(around.end(), p.begin(), p.end()); p = {}; }
  }
  // exp(-d / wide) from a table over d, the squared difference of two normals (0 to 4); far apart counts as 0
  const double rad = o.angle * 3.14159265358979323846 / 180;
  constexpr float kPer = 128, kSize = 2048;   // entries per unit, and in all: small enough to stay in the cache
  std::vector<float> weight(size_t(kSize) + 1);
  for (size_t i = 0; i < size_t(kSize); i++) weight[i] = float(std::exp(-(double(i) + 0.5) / kPer));
  const float per = float(kPer / (2 * rad * rad)), limit = float(o.limit), self = 3 * weight[0];
  std::vector<F4> V(nv), from(nv), N(nf), M(nf);   // N: the normal and, for the vertices, how far along it the middle of the triangle lies
  for (size_t i = 0; i < nv; i++) V[i] = from[i] = load3(&mesh.verts[i * 3]);
  const auto unit = [](F4 a) { a[3] = 0; const float l = std::sqrt(dot3(a, a)); return l > 0 ? a / l : a; };
  for (int r = 0; r < o.rounds; r++) {
    parallel_range(o.threads, nf, [&](size_t begin, size_t end) {
      for (size_t f = begin; f < end; f++) {
        const F4 a = V[tris[f * 3]], u = V[tris[f * 3 + 1]] - a, w = V[tris[f * 3 + 2]] - a;
        N[f] = unit(F4{u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0], 0});
      }
    });
    for (int pass = 0; pass < 6; pass++) {
      parallel_range(o.threads, nf, [&](size_t begin, size_t end) {
        for (size_t f = begin; f < end; f++) {
          const F4 me = N[f];
          const auto part = [&](uint32_t a, uint32_t b) {
            F4 sum{};
            for (uint32_t q = a; q < b; q++) { const F4 n = N[around[q]], d = n - me; sum += n * weight[size_t(std::min(dot3(d, d) * per, kSize))]; }
            return sum;
          };
          M[f] = unit(me * self + part(list[f * 2], list[f * 2 + 1]) * 2.0f + part(list[f * 2 + 1], list[f * 2 + 2]));
        }
      });
      N.swap(M);
    }
    for (int s = 0; s < 8; s++) {
      parallel_range(o.threads, nf, [&](size_t begin, size_t end) {
        for (size_t f = begin; f < end; f++) N[f][3] = dot3(N[f], V[tris[f * 3]] + V[tris[f * 3 + 1]] + V[tris[f * 3 + 2]]) / 3;
      });
      parallel_range(o.threads, nv, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; i++) {
          if (start[i + 1] == start[i]) continue;
          const F4 p = V[i];
          F4 sum{};
          for (uint32_t q = start[i]; q < start[i + 1]; q++) { const F4 n = N[faces[q]]; sum += n * (n[3] - dot3(n, p)); }
          F4 moved = p + sum / float(start[i + 1] - start[i]) - from[i];
          const float l = std::sqrt(dot3(moved, moved));
          moved = from[i] + moved * (l > limit ? limit / l : 1.0f);
          moved[3] = 0;
          V[i] = moved;
        }
      });
    }
  }
  for (size_t i = 0; i < nv; i++) for (size_t k = 0; k < 3; k++) mesh.verts[i * 3 + k] = V[i][int(k)];
}
}  // namespace scanner::mesh
