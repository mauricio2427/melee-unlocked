// The stage lights and fog of a skin, online.
//
// A stage's models name the lights and the fog the stage is drawn with (model entry +24 and +28). They
// only draw: the light set is made once and followed frame by frame (Ground_801C466C, Ground_801C461C),
// with no joint, collision or random number, so the gameplay proof leaves both fields out. The online
// form is built on the original stage and had its lights: a skin that lights its own scenery (a custom
// Fountain of Dreams) was drawn darker than offline. The same goes for the lights of the fighters (the
// root map_plit): on a stage at dusk they stood in the original's daylight.
#pragma once
#include "stage_dat_safety.h"
#include <algorithm>
#include <cstring>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace host::cosmetics::stage_safety {
// `form` (an online form of `skin`) with the skin's lights and fog, in place. False leaves it as it was:
// nothing to change, or something in the skin's lights reaches more than lights. Everything else is
// proved unchanged against the form given.
inline bool skin_lights(const std::vector<uint8_t>& skin, std::vector<uint8_t>* form, unsigned* changed = nullptr) {
  Archive a{*form}, b{skin};
  if (!a.parse() || !b.parse() || !a.roots.count("map_head") || !b.roots.count("map_head")) return false;
  const uint32_t ha = a.roots.at("map_head"), hb = b.roots.at("map_head");
  if (!a.bounds(ha, 48) || !b.bounds(hb, 48) || !a.pointers.count(ha + 8) || !b.pointers.count(hb + 8)) return false;
  const uint32_t count = std::min(a.get(ha + 12), b.get(hb + 12)), ma = a.get(ha + 8), mb = b.get(hb + 8);
  if (count > 256 || !a.bounds(ma, uint64_t(count) * 52) || !b.bounds(mb, uint64_t(count) * 52)) return false;
  const auto to = [](const Archive& z, uint32_t field) { return z.pointers.count(field) ? z.get(field) : 0u; };

  // The same lights in both files: the same bytes, and pointers that lead to the same.
  const auto same = [&](uint32_t x, uint32_t y) {
    std::set<std::pair<uint32_t, uint32_t>> seen;
    std::vector<std::pair<uint32_t, uint32_t>> pending{{x, y}};
    while (!pending.empty()) {
      const auto [p, q] = pending.back(); pending.pop_back();
      if (!seen.insert({p, q}).second) continue;
      const uint32_t n = std::min(a.extent(p), b.extent(q)), m = std::max(a.extent(p), b.extent(q));
      if (seen.size() > 4096 || !n) return false;
      for (uint32_t k = 0; k < m; ++k) {
        const bool pa = k < n && a.pointers.count(p + k), pb = k < n && b.pointers.count(q + k);
        if (pa != pb) return false;
        if (pa) { pending.push_back({a.get(p + k), b.get(q + k)}); k += 3; continue; }
        const uint8_t va = k < a.extent(p) ? a.bytes[32ull + p + k] : 0, vb = k < b.extent(q) ? b.bytes[32ull + q + k] : 0;
        if (va != vb) return false;   // one file may pad an object further than the other
      }
    }
    return true;
  };
  std::set<uint32_t> tables;   // the skin's named objects: gameplay tables among them
  for (const auto& root : b.roots) if (!fighter_lights(root.first)) tables.insert(root.second);
  const auto reach = [&](uint32_t from, std::set<uint32_t>* into) {
    std::vector<uint32_t> pending{from};
    while (!pending.empty()) {
      const uint32_t at = pending.back(); pending.pop_back();
      if (at >= b.size || tables.count(at) || b.joint_offsets.count(at)) return false;
      if (!into->insert(at).second) continue;
      if (into->size() > 4096) return false;
      const uint32_t n = b.extent(at);
      const auto e = b.externs.lower_bound(at);
      if (e != b.externs.end() && e->first < uint64_t(at) + n) return false;
      for (auto p = b.pointers.lower_bound(at); p != b.pointers.end() && *p < uint64_t(at) + n; ++p) pending.push_back(b.get(*p));
    }
    return true;
  };

  std::map<uint32_t, uint32_t> fields;   // field of the form -> the skin's object, 0 for none
  std::set<uint32_t> copy;
  for (uint32_t i = 0; i < count; ++i)
    for (uint32_t k : {24u, 28u}) {
      const uint32_t x = to(a, ma + i * 52 + k), y = to(b, mb + i * 52 + k);
      if (!x && !y) continue;
      if (x && y && same(x, y)) continue;
      std::set<uint32_t> objects;
      if (y && !reach(y, &objects)) return false;
      copy.insert(objects.begin(), objects.end());
      fields[ma + i * 52 + k] = y;
    }
  // The fighters' lights: a root of its own, which leads to the skin's below.
  uint32_t fighters = 0, fighters_were = 0;
  for (const auto& [name, at] : a.roots) {
    const auto other = b.roots.find(name);
    if (!fighter_lights(name) || other == b.roots.end() || same(at, other->second) || !usable_lights(b, other->second)) continue;
    std::set<uint32_t> objects;
    if (!reach(other->second, &objects)) continue;
    copy.insert(objects.begin(), objects.end());
    fighters = other->second; fighters_were = at;
  }
  if (fields.empty() && !fighters) return false;

  std::vector<uint8_t> data(form->begin() + 32, form->begin() + 32 + a.size);
  std::set<uint32_t> relocs(a.pointers.begin(), a.pointers.end());
  const auto put = [&](uint32_t at, uint32_t v) { for (unsigned k = 0; k < 4; ++k) data[at + k] = uint8_t(v >> (24 - k * 8)); };
  const auto link = [&](uint32_t at, uint32_t target) { put(at, target); relocs.insert(at); };
  const auto align = [&] { data.resize((data.size() + 31) & ~size_t(31), 0); return (uint32_t)data.size(); };
  std::map<uint32_t, uint32_t> moved;
  for (uint32_t from : copy) {
    moved[from] = align();
    data.insert(data.end(), b.bytes.begin() + 32 + from, b.bytes.begin() + 32 + from + b.extent(from));
  }
  align();
  for (const auto& [from, at] : moved)
    for (auto p = b.pointers.lower_bound(from); p != b.pointers.end() && *p < uint64_t(from) + b.extent(from); ++p)
      link(at + (*p - from), moved.at(b.get(*p)));

  // Map header +24/+28 and +32/+36: {light, flags} and {light animation, flags}, looked up by address
  // (find_light_override, Ground_801C43C4). The skin's rows for what was copied, then the form's own, for
  // the lights that stay.
  struct Rows { std::vector<std::pair<uint32_t, uint32_t>> list; bool own = false; };   // object in the new file, flags
  const auto merged = [&](uint32_t field) {
    Rows rows;
    for (const Archive* z : {&b, &a}) {
      const bool skins = z == &b;
      const uint32_t h = skins ? hb : ha, list = to(*z, h + field), n = z->get(h + field + 4);
      for (uint32_t i = 0; list && i < n && i < 1024 && z->bounds(list + i * 8, 8); ++i) {
        const uint32_t object = to(*z, list + i * 8);
        if (!object || (skins && !moved.count(object))) continue;
        rows.list.push_back({skins ? moved.at(object) : object, z->get(list + i * 8 + 4)});
        rows.own |= skins;
      }
    }
    return rows;
  };
  const Rows lights = merged(24), motions = merged(32);
  // The game stops on a light animation its list does not hold: such lights are not taken.
  std::set<uint32_t> listed;
  for (const auto& row : motions.list) listed.insert(row.first);
  for (const auto& [field, from] : fields) {
    if (!from || (field - ma) % 52 != 24) continue;
    for (uint32_t at = from, n = 0; n < 64 && to(b, at); ++n, at += 4) {   // each {light, its animations}
      const uint32_t motion = to(b, to(b, at) + 4) ? to(b, to(b, to(b, at) + 4)) : 0;
      if (motion && !motions.list.empty() && !listed.count(moved.at(motion))) return false;
    }
  }

  std::set<uint32_t> unhooked;   // keep a pointer to every object that lost its own: object bounds are read from them
  if (fighters) unhooked.insert(fighters_were);
  for (const auto& [field, rows] : {std::pair<uint32_t, const Rows&>{24u, lights}, std::pair<uint32_t, const Rows&>{32u, motions}}) {
    if (!rows.own) continue;
    uint32_t at = align();
    if (const uint32_t old = to(a, ha + field)) unhooked.insert(old);
    link(ha + field, at); put(ha + field + 4, (uint32_t)rows.list.size());
    data.resize(data.size() + rows.list.size() * 8, 0);
    for (const auto& [object, flags] : rows.list) { link(at, object); put(at + 4, flags); at += 8; }
  }
  for (const auto& [field, from] : fields) {
    if (const uint32_t old = to(a, field)) unhooked.insert(old);
    if (from) link(field, moved.at(from));
    else { put(field, 0); relocs.erase(field); }
  }
  const uint32_t kept = align();
  data.resize(data.size() + 4 + unhooked.size() * 4, 0);
  link(kept, kept);
  uint32_t at = kept + 4;
  for (uint32_t target : unhooked) { link(at, target); at += 4; }
  align();

  std::vector<uint8_t> file(form->begin(), form->begin() + 32);
  file.insert(file.end(), data.begin(), data.end());
  const auto word_at = [&](size_t where, uint32_t v) { for (unsigned k = 0; k < 4; ++k) file[where + k] = uint8_t(v >> (24 - k * 8)); };
  for (uint32_t r : relocs) { file.resize(file.size() + 4); word_at(file.size() - 4, r); }
  file.insert(file.end(), form->begin() + 32 + a.size + size_t(word(form->data() + 8)) * 4, form->end());
  word_at(0, (uint32_t)file.size()); word_at(4, (uint32_t)data.size()); word_at(8, (uint32_t)relocs.size());
  if (fighters) {   // the root table: {object, name} each, the names after it and the externals
    const size_t roots = 32 + data.size() + relocs.size() * 4, n = word(file.data() + 12), names = roots + (n + word(file.data() + 16)) * 8;
    for (size_t i = 0; i < n; ++i) {
      const size_t name = names + word(file.data() + roots + i * 8 + 4);
      if (name < file.size() && fighter_lights(std::string((const char*)file.data() + name, strnlen((const char*)file.data() + name, file.size() - name))))
        word_at(roots + i * 8, moved.at(fighters));
    }
  }
  std::string why;
  if (!matches(*form, file, &why)) return false;
  *form = std::move(file);
  if (changed) *changed = (unsigned)fields.size() + (fighters ? 1 : 0);
  return true;
}
} // namespace host::cosmetics::stage_safety
