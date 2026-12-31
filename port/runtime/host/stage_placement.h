// Where a stage skin's meshes are drawn in its online form.
//
// The online form keeps every joint of the original stage (stage_graft.h). A skin whose joint sits
// elsewhere, turned or scaled, had its mesh drawn at the original's transform: a Pokemon Stadium skin
// with its scenery's root turned -90 degrees (a Z-up export) showed its ground standing up as a wall.
// No joint may change, so the difference goes into the mesh: its positions and normals are rewritten
// so that, under the original's joint, it is drawn exactly where the skin draws it.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "stage_dat_safety.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace host::cosmetics::stage_safety::placement {

using Matrix = std::array<double, 12>;   // 3x4, row major

inline Matrix identity() { return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}; }
inline Matrix multiply(const Matrix& a, const Matrix& b) {
  Matrix m{};
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 4; ++c) {
      m[r * 4 + c] = c == 3 ? a[r * 4 + 3] : 0.0;
      for (int k = 0; k < 3; ++k) m[r * 4 + c] += a[r * 4 + k] * b[k * 4 + c];
    }
  return m;
}
// False for a matrix that flattens space (a joint scaled to nothing): nothing can be placed under it.
inline bool invert(const Matrix& m, Matrix* out) {
  const double c00 = m[5] * m[10] - m[6] * m[9], c01 = m[6] * m[8] - m[4] * m[10], c02 = m[4] * m[9] - m[5] * m[8];
  const double det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  if (!std::isfinite(det) || std::fabs(det) < 1e-12) return false;
  Matrix r{};
  r[0] = c00 / det; r[1] = (m[2] * m[9] - m[1] * m[10]) / det; r[2] = (m[1] * m[6] - m[2] * m[5]) / det;
  r[4] = c01 / det; r[5] = (m[0] * m[10] - m[2] * m[8]) / det; r[6] = (m[2] * m[4] - m[0] * m[6]) / det;
  r[8] = c02 / det; r[9] = (m[1] * m[8] - m[0] * m[9]) / det; r[10] = (m[0] * m[5] - m[1] * m[4]) / det;
  for (int k = 0; k < 3; ++k) r[k * 4 + 3] = -(r[k * 4] * m[3] + r[k * 4 + 1] * m[7] + r[k * 4 + 2] * m[11]);
  *out = r;
  return true;
}
inline bool same_place(const Matrix& relative) {
  const Matrix one = identity();
  for (int k = 0; k < 12; ++k)
    if (!(std::fabs(relative[k] - one[k]) <= (k % 4 == 3 ? 1e-2 : 1e-4))) return false;
  return true;
}

// Whether an animation track's keys hold different values (HSD_FObj, fobj.c: packs of keys, each a value,
// a slope or both, then a wait; the numbers are little-endian floats or fixed point).
inline bool keys_change(const uint8_t* p, size_t size, uint8_t value_format, uint8_t slope_format) {
  size_t at = 0;
  bool first = true;
  double low = 0, high = 0;
  auto number = [&](uint8_t format, double* out) {
    const unsigned kind = format >> 5, bytes = kind == 0 ? 4 : kind <= 2 ? 2 : 1;
    if (kind > 4 || at + bytes > size) return false;
    if (kind == 0) {
      const uint32_t w = p[at] | p[at + 1] << 8 | p[at + 2] << 16 | uint32_t(p[at + 3]) << 24;
      float f; std::memcpy(&f, &w, 4); *out = f;
    } else {
      const int v = kind == 1 ? int(int16_t(p[at] | p[at + 1] << 8)) : kind == 2 ? p[at] | p[at + 1] << 8
                    : kind == 3 ? int(int8_t(p[at])) : p[at];
      *out = v / double(1u << (format & 0x1F));
    }
    at += bytes;
    return std::isfinite(*out);
  };
  while (at < size) {
    uint8_t c = p[at++];
    const unsigned op = c & 15;   // 1 constant, 2 linear, 3 and 4 curves, 5 a slope alone, 6 a value alone
    uint32_t packs = ((c >> 4) & 7) + 1;
    for (unsigned shift = 3; c & 0x80; shift += 7) {
      if (at >= size || shift > 24) return false;
      c = p[at++]; packs += uint32_t(c & 0x7F) << shift;
    }
    if (op < 1 || op > 6) break;
    for (; packs && at < size; --packs) {
      double v = 0, slope = 0;
      if (op != 5) {
        if (!number(value_format, &v)) return false;
        low = first ? v : std::min(low, v); high = first ? v : std::max(high, v); first = false;
      }
      if ((op == 4 || op == 5) && !number(slope_format, &slope)) return false;
      if (op < 5) { while (at < size && (p[at] & 0x80)) ++at; ++at; }
    }
  }
  return high - low > 1e-3;
}

// Scaled to nothing: how a skin hides a mesh.
inline bool collapsed(const Matrix& relative) {
  for (int k = 0; k < 12; ++k) if (k % 4 != 3 && !(std::fabs(relative[k]) <= 1e-6)) return false;
  return true;
}

// A joint's rotation, scale and translation (+20..+56) and its flags.
struct Local { std::array<double, 9> v{}; uint32_t flags = 0; };
// A joint's place in the world, with the scale HSD hands down to its children (HSD_JObjMakeMatrix).
struct Pose { Matrix world = identity(); std::array<double, 3> scale{1, 1, 1}; };

// Joints drawn by more than their own transform: facing the camera, inverse kinematics, an instance,
// a quaternion, a matrix set by code or free of the parent.
constexpr uint32_t kSpecialJoint = 0xE00u | 0x1000u | 0x2000u | 0x20000u | (3u << 21) | (7u << 23);

inline Pose pose(const Pose& parent, const Local& j) {
  const double sx = std::sin(j.v[0]), cx = std::cos(j.v[0]), sy = std::sin(j.v[1]), cy = std::cos(j.v[1]);
  const double sz = std::sin(j.v[2]), cz = std::cos(j.v[2]);
  const double rotation[9] = {cz * cy, cz * sx * sy - cx * sz, cz * cx * sy + sx * sz,
                              sz * cy, sz * sx * sy + cx * cz, sz * cx * sy - sx * cz,
                              -sy,     cy * sx,                cy * cx};
  Matrix local{};
  for (int r = 0; r < 3; ++r) {
    // HSD_MtxSRT: a scaled parent's scale is taken back out along the parent's axes.
    for (int c = 0; c < 3; ++c) local[r * 4 + c] = rotation[r * 3 + c] * j.v[3 + c] * parent.scale[c] / parent.scale[r];
    local[r * 4 + 3] = j.v[6 + r];
  }
  Pose out;
  out.world = multiply(parent.world, local);
  out.scale = parent.scale;
  if (!(j.flags & 0x8u)) for (int k = 0; k < 3; ++k) out.scale[k] *= j.v[3 + k];
  return out;
}

// The file being built: its data section and the offsets that hold pointers.
struct Builder {
  std::vector<uint8_t>& data;
  std::set<uint32_t>& relocs;
  bool ptr(uint32_t at) const { return relocs.count(at) != 0; }
  bool bounds(uint32_t at, uint64_t n) const { return at <= data.size() && n <= data.size() - at; }
  uint32_t get(uint32_t at) const { return word(data.data() + at); }
  uint16_t half(uint32_t at) const { return uint16_t((data[at] << 8) | data[at + 1]); }
  float real(uint32_t at) const { const uint32_t w = get(at); float f; std::memcpy(&f, &w, 4); return f; }
  void put(uint32_t at, uint32_t x) {
    for (int k = 0; k < 4; ++k) data[at + k] = uint8_t(x >> (24 - 8 * k));
  }
  void put_real(uint32_t at, double x) { const float f = (float)x; uint32_t w; std::memcpy(&w, &f, 4); put(at, w); }
  uint32_t append(size_t n) {
    data.resize((data.size() + 31) & ~size_t(31), 0);
    const uint32_t at = (uint32_t)data.size();
    data.resize(data.size() + n, 0);
    return at;
  }
  // A copy of a small object, its pointers still leading where they did.
  uint32_t clone(uint32_t from, uint32_t n) {
    const uint32_t at = append(n);
    std::copy(data.begin() + from, data.begin() + from + n, data.begin() + at);
    for (uint32_t k = 0; k < n; k += 4) if (ptr(from + k)) relocs.insert(at + k);
    return at;
  }
};

namespace detail {
constexpr uint32_t kPosition = 9, kNormal = 10, kNormalTangents = 25;
struct Attribute { uint32_t attr, type, count, format; uint8_t frac; uint16_t stride; uint32_t array; bool has_array; };
// A vertex array and how it is read: shapes that share one share its rewritten copy too.
using ArrayKey = std::tuple<uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t>;
inline ArrayKey key_of(const Attribute& d) { return {d.array, d.attr, d.count, d.format, d.frac, d.stride}; }
inline bool moves(const Attribute& d) { return d.attr == kPosition || d.attr == kNormal || d.attr == kNormalTangents; }
inline uint32_t components(const Attribute& d) {
  return d.attr == kPosition ? (d.count == 0 ? 2 : 3) : d.attr == kNormal ? 3 : 9;
}
inline uint32_t component_size(uint32_t format) { return format <= 1 ? 1 : format <= 3 ? 2 : 4; }

inline bool attributes(const Builder& f, uint32_t list, std::vector<Attribute>* out) {
  for (; out->size() < 32; list += 24) {
    if (!f.bounds(list, 24)) return false;
    if (f.get(list) == 0xFF) return true;
    out->push_back({f.get(list), f.get(list + 4), f.get(list + 8), f.get(list + 12), f.data[list + 16], f.half(list + 18),
                    f.get(list + 20), f.ptr(list + 20)});
  }
  return false;
}

// How many entries of each moved array a shape's drawing reads. False when it is not one this reads.
inline bool entries_used(const Builder& f, uint32_t pobj, const std::vector<Attribute>& list, std::map<ArrayKey, uint32_t>* used) {
  const uint32_t draw = f.get(pobj + 16), size = f.half(pobj + 14) * 32u;
  if (!f.ptr(pobj + 16) || !f.bounds(draw, size)) return false;
  for (const Attribute& d : list) {
    if (!moves(d) || d.type == 0) continue;
    if (d.type < 2 || d.type > 3 || !d.has_array || d.format > 4 || !d.stride) return false;
    if (d.attr == kNormalTangents && d.count != 1) return false;   // a separate index per vector
    used->emplace(key_of(d), 0);
  }
  for (uint32_t at = draw, end = draw + size; at < end;) {
    const uint8_t op = f.data[at];
    if (op == 0) { ++at; continue; }   // padding
    if (op < 0x80 || op >= 0xC0 || end - at < 3) return false;
    const uint32_t vertices = f.half(at + 1);
    at += 3;
    for (uint32_t v = 0; v < vertices; ++v)
      for (const Attribute& d : list) {
        uint32_t bytes = 0;
        if (d.type == 2 || d.type == 3) bytes = d.type - 1;
        else if (d.type == 1) {
          if (d.attr <= 8) bytes = 1;   // matrix numbers
          else if (d.attr == 11 || d.attr == 12) {   // colours
            static constexpr uint32_t kColour[] = {2, 3, 4, 2, 3, 4};
            if (d.format > 5) return false;
            bytes = kColour[d.format];
          } else if (d.attr >= 13 && d.attr <= 20 && d.format <= 4) {
            bytes = component_size(d.format) * (d.count ? 2 : 1);
          } else return false;
        }
        if (end - at < bytes) return false;
        if (moves(d) && d.type >= 2) {
          uint32_t& n = used->at(key_of(d));
          n = std::max(n, (bytes == 1 ? uint32_t(f.data[at]) : uint32_t(f.half(at))) + 1);
        }
        at += bytes;
      }
  }
  return true;
}

// Texture coordinates made from the position itself would slide with it.
inline bool textured_by_position(const Builder& f, uint32_t dobj) {
  if (!f.ptr(dobj + 8) || !f.bounds(f.get(dobj + 8), 24)) return false;
  const uint32_t mobj = f.get(dobj + 8);
  for (uint32_t t = f.ptr(mobj + 8) ? f.get(mobj + 8) : 0, guard = 0; t && guard < 64 && f.bounds(t, 0x44); ++guard) {
    if (f.get(t + 0xC) == 0 && (f.get(t + 0x40) & 0xF) == 0) return true;
    t = f.ptr(t + 4) ? f.get(t + 4) : 0;
  }
  return false;
}

inline uint32_t moved_array(Builder& f, const ArrayKey& key, uint32_t entries, const Matrix& relative, const Matrix& inverse) {
  const auto [array, attr, count, format, frac, stride] = key;
  const Attribute d{attr, 2, count, format, (uint8_t)frac, (uint16_t)stride, array, true};
  const uint32_t n = components(d), size = component_size(format);
  const uint32_t out_stride = attr == kNormalTangents ? 36 : 12;
  const uint32_t at = f.append(size_t(entries) * out_stride);
  const double unit = format == 4 ? 1.0 : attr == kPosition ? std::ldexp(1.0, -int(frac)) : 1.0;
  for (uint32_t i = 0; i < entries; ++i) {
    double v[9] = {};
    for (uint32_t k = 0; k < n; ++k) {
      const uint32_t from = array + i * stride + k * size;
      v[k] = unit * (format == 0 ? double(f.data[from]) : format == 1 ? double(int8_t(f.data[from])) :
                     format == 2 ? double(f.half(from)) : format == 3 ? double(int16_t(f.half(from))) : double(f.real(from)));
    }
    if (attr != kPosition && format != 4) for (double& x : v) x /= format <= 1 ? 64.0 : 16384.0;   // GX's fixed normal scale
    for (uint32_t part = 0; part * 12 < out_stride; ++part) {
      const double* p = v + part * 3;
      double q[3];
      if (attr == kPosition) {
        for (int r = 0; r < 3; ++r) q[r] = relative[r * 4] * p[0] + relative[r * 4 + 1] * p[1] + relative[r * 4 + 2] * p[2] + relative[r * 4 + 3];
      } else {   // the inverse's transpose, at the length the skin gave it
        for (int r = 0; r < 3; ++r) q[r] = inverse[r] * p[0] + inverse[4 + r] * p[1] + inverse[8 + r] * p[2];
        const double before = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]), after = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
        if (after > 0) for (double& x : q) x *= before / after;
      }
      for (int r = 0; r < 3; ++r) f.put_real(at + i * out_stride + part * 12 + r * 4, q[r]);
    }
  }
  return at;
}
}  // namespace detail

// A copy of the mesh at `head` (a chain of display objects) with `relative` applied to its positions and
// normals; materials, textures and drawing lists are shared with the original. The new head, or 0 with
// nothing written when any shape is bound to other joints, morphs, or is stored in a way this does not read.
inline uint32_t move_mesh(Builder& f, uint32_t head, const Matrix& relative) {
  using namespace detail;
  for (double x : relative) if (!std::isfinite(x)) return 0;
  // Flattened by the skin: its positions flatten the same way, and its normals stay as they are.
  Matrix inverse;
  if (!invert(relative, &inverse)) inverse = identity();
  struct Shape { uint32_t at; std::vector<Attribute> list; };
  std::vector<std::pair<uint32_t, std::vector<Shape>>> objects;
  std::map<ArrayKey, uint32_t> used;
  std::set<uint32_t> seen;
  for (uint32_t d = head; d; d = f.ptr(d + 4) ? f.get(d + 4) : 0) {
    if (!f.bounds(d, 16) || !seen.insert(d).second || seen.size() > 16384 || textured_by_position(f, d)) return 0;
    objects.push_back({d, {}});
    for (uint32_t p = f.ptr(d + 12) ? f.get(d + 12) : 0; p; p = f.ptr(p + 4) ? f.get(p + 4) : 0) {
      if (!f.bounds(p, 24) || !seen.insert(p).second || seen.size() > 16384) return 0;
      if ((f.half(p + 12) & 0x3000) || f.ptr(p + 20) || !f.ptr(p + 8)) return 0;
      Shape shape{p, {}};
      if (!attributes(f, f.get(p + 8), &shape.list) || !entries_used(f, p, shape.list, &used)) return 0;
      objects.back().second.push_back(std::move(shape));
    }
  }
  for (const auto& [key, entries] : used) {
    const auto [array, attr, count, format, frac, stride] = key;
    const Attribute d{attr, 2, count, format, (uint8_t)frac, (uint16_t)stride, array, true};
    if (entries && !f.bounds(array, uint64_t(entries - 1) * stride + components(d) * component_size(format))) return 0;
  }
  if (used.empty()) return 0;
  std::map<ArrayKey, uint32_t> moved;
  for (const auto& [key, entries] : used) if (entries) moved[key] = moved_array(f, key, entries, relative, inverse);
  uint32_t first = 0, previous = 0;
  for (const auto& [d, shapes] : objects) {
    const uint32_t copy = f.clone(d, 16);
    if (previous) f.put(previous + 4, copy); else first = copy;
    previous = copy;
    uint32_t last = 0;
    for (const Shape& shape : shapes) {
      const uint32_t pobj = f.clone(shape.at, 24);
      f.put(last ? last + 4 : copy + 12, pobj);
      last = pobj;
      const uint32_t list = f.clone(f.get(shape.at + 8), uint32_t(shape.list.size() + 1) * 24);
      f.put(pobj + 8, list);
      for (size_t k = 0; k < shape.list.size(); ++k) {
        if (!moves(shape.list[k]) || shape.list[k].type < 2) continue;
        const auto to = moved.find(key_of(shape.list[k]));
        if (to == moved.end()) continue;
        const uint32_t at = list + uint32_t(k) * 24;
        f.put(at + 8, 1);    // x, y, z (for tangents: normal, binormal, tangent)
        f.put(at + 12, 4);   // floats
        f.data[at + 16] = 0;
        f.data[at + 18] = 0; f.data[at + 19] = shape.list[k].attr == kNormalTangents ? 36 : 12;
        f.put(at + 20, to->second);
        if (shape.list[k].attr == kNormal) f.put(at + 8, 0);
      }
    }
  }
  return first;
}

}  // namespace host::cosmetics::stage_safety::placement
