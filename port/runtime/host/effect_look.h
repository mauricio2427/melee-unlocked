// What an effect mod may change: how a move looks, and nothing the match reads.
// A fighter's data file (PlMr.dat) holds the models and textures of what the fighter throws or holds
// (Mario's fireball and cape, Fox's blaster) right beside its attributes, move scripts and hitboxes, and an
// effect mod ships that whole file. The disc's own file is what plays, with only the mod's textures laid in
// and, where the mod remade a model, that model (fighter_graft.h). Everything else stays the disc's, so the
// match is the same with and without the mod.
// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "fighter_graft.h"
#include <cmath>
#include <cstdio>
#include <iterator>

namespace host::cosmetics::effect_look {
using fighter_graft::Archive;

inline uint32_t gx_image_size(uint32_t width, uint32_t height, uint32_t format, uint32_t mipmap, float max_lod) {
  uint32_t block_width = 4, block_height = 4, block_bytes = 32;
  switch (format) {
    case 0: case 8: case 14: block_width = 8; block_height = 8; break;
    case 1: case 2: case 9: block_width = 8; block_height = 4; break;
    case 6: block_bytes = 64; break;
    case 3: case 4: case 5: case 10: break;
    default: return 0;
  }
  uint32_t levels = mipmap ? (uint32_t)max_lod + 1 : 1, total = 0;
  for (uint32_t level = 0; level < levels; ++level) {
    uint64_t blocks = ((uint64_t)width + block_width - 1) / block_width *
                      (((uint64_t)height + block_height - 1) / block_height);
    if (blocks > (UINT32_MAX - total) / block_bytes) return 0;
    total += (uint32_t)blocks * block_bytes;
    width = std::max(1u, width / 2); height = std::max(1u, height / 2);
  }
  return total;
}

// Files the match reads: a fighter's, the shared fighter and item files, and the effect files (their particle
// programs draw from the game's random numbers).
inline bool gameplay_root(const std::string& root) {
  return root.rfind("ftData", 0) == 0 || root == "ftLoadCommonData" || root == "itPublicData" ||
         (root.rfind("eff", 0) == 0 && root.size() > 9 && root.compare(root.size() - 9, 9, "DataTable") == 0);
}

// The pixels of an image or the colors of a palette, and the description that names them.
struct Texture { uint32_t descriptor = 0, descriptor_size = 0, target = 0, size = 0; };

// Every texture of such a file, and only textures. A pointer with plausible numbers after it is not enough
// here: in most fighter files a pointer inside a move script reads as "an image 4096 by 1" and covers
// kilobytes of scripts, hitboxes and all. So an image is one the file itself refers to by its description,
// and its pixels are a block of their own: aligned as the graphics chip needs, no pointer inside, and nothing
// else in the file pointing into the middle of it.
inline std::vector<Texture> textures(const Archive& z) {
  const auto own_block = [&](uint32_t at, uint64_t n) {
    if (!at || (at & 31) || !n || !z.bounds(at, n)) return false;
    const auto next = z.starts.upper_bound(at);
    if (next != z.starts.end() && *next < uint64_t(at) + n) return false;
    const auto inside = z.pointers.lower_bound(at);
    return inside == z.pointers.end() || *inside >= uint64_t(at) + n;
  };
  std::map<uint32_t, Texture> found;
  std::set<uint32_t> images;
  for (const uint32_t at : z.pointers) {
    if (!z.starts.count(at) || !z.bounds(at, 24)) continue;
    const uint32_t width = z.get(at + 4) >> 16, height = z.get(at + 4) & 0xFFFF, format = z.get(at + 8), mipmap = z.get(at + 12);
    float lod[2];
    for (uint32_t i = 0; i < 2; ++i) { const uint32_t bits = z.get(at + 16 + i * 4); std::memcpy(&lod[i], &bits, 4); }
    if (!width || !height || width > 4096 || height > 4096 || mipmap > 1 || !std::isfinite(lod[0]) || !std::isfinite(lod[1]) ||
        lod[0] < 0 || lod[1] < lod[0] || lod[1] > 12 || (!mipmap && (lod[0] != 0 || lod[1] != 0))) continue;
    const uint32_t size = gx_image_size(width, height, format, mipmap, lod[1]);
    if (!own_block(z.get(at), size)) continue;
    found[at] = {at, 24, z.get(at), size};
    images.insert(at);
  }
  const auto palette = [&](uint32_t at) {
    if (!z.pointers.count(at) || !z.bounds(at, 16)) return;
    const uint32_t format = z.get(at + 4), entries = z.get(at + 12) >> 16;
    if (format > 2 || !entries || entries > 16384 || !own_block(z.get(at), entries * 2ull)) return;
    found[at] = {at, 16, z.get(at), entries * 2};
  };
  for (const uint32_t at : z.pointers) {
    const uint32_t to = z.get(at);
    // A texture (HSD_TObjDesc) names its image at +0x4C and its palette at +0x50.
    if (at >= 0x4C && images.count(to) && z.pointers.count(at + 4)) palette(z.get(at + 4));
    // An animated one (HSD_TexAnim) names a list of images at +0x0C, a list of palettes at +0x10 and how many of each.
    if (!z.pointers.count(to) || !images.count(z.get(to)) || !z.pointers.count(at + 4) || !z.bounds(at, 12)) continue;
    const uint32_t list = z.get(at + 4), count = z.get(at + 8) & 0xFFFF;
    for (uint32_t i = 0; i < count && i < 4096 && z.pointers.count(list + i * 4); ++i) palette(z.get(list + i * 4));
  }
  std::vector<Texture> out;
  for (const auto& entry : found) out.push_back(entry.second);
  return out;
}

// The two files put everything in the same place: the same tables, and every pointer to the same object.
inline bool same_layout(const Archive& a, const Archive& b) {
  if (a.bytes.size() != b.bytes.size() || a.size != b.size || a.pointers != b.pointers ||
      std::memcmp(a.bytes.data(), b.bytes.data(), 32) != 0 ||
      std::memcmp(a.bytes.data() + 32 + a.size, b.bytes.data() + 32 + a.size, a.bytes.size() - 32 - a.size) != 0) return false;
  return std::all_of(a.pointers.begin(), a.pointers.end(), [&](uint32_t at) { return a.get(at) == b.get(at); });
}

// `out` gets `clean` with the textures of `mod`, which has the same layout. `changed` counts the textures that
// differ, `left` the other bytes that do and stay the disc's (`first_left` is where they start). False when a
// texture has another size or format: its pixels alone would show as noise.
inline bool take_textures(const Archive& clean, const Archive& mod, std::vector<uint8_t>* out, size_t* changed,
                          size_t* left, uint32_t* first_left) {
  *out = clean.bytes;
  *changed = *left = 0; *first_left = 0;
  std::vector<bool> texture(clean.size, false);
  for (const Texture& t : textures(clean)) {
    if (std::memcmp(clean.bytes.data() + 32 + t.descriptor, mod.bytes.data() + 32 + t.descriptor, t.descriptor_size) != 0) return false;
    if (texture[t.target]) continue;   // two descriptions of the same pixels
    std::fill(texture.begin() + t.target, texture.begin() + t.target + t.size, true);
    if (std::memcmp(clean.bytes.data() + 32 + t.target, mod.bytes.data() + 32 + t.target, t.size) == 0) continue;
    ++*changed;
    std::copy(mod.bytes.begin() + 32 + t.target, mod.bytes.begin() + 32 + t.target + t.size, out->begin() + 32 + t.target);
  }
  for (uint32_t i = 0; i < clean.size; ++i)
    if (!texture[i] && clean.bytes[32 + i] != mod.bytes[32 + i] && !(*left)++) *first_left = i;
  return true;
}

// Whether `mod` is `clean` with other textures and nothing else.
inline bool textures_only(const std::vector<uint8_t>& clean, const std::vector<uint8_t>& mod, std::string* error) {
  Archive a{clean}, b{mod};
  if (!a.parse() || !b.parse()) { *error = "Visual DAT is not a readable archive."; return false; }
  std::vector<uint8_t> merged;
  size_t changed = 0, left = 0; uint32_t at = 0;
  if (!same_layout(a, b) || !take_textures(a, b, &merged, &changed, &left, &at)) {
    *error = "Visual DAT changes layout, relocation, root, string, or GX descriptor structure."; return false;
  }
  if (left) {
    char text[96];
    std::snprintf(text, sizeof text, "Visual DAT changes non-texture data at data offset 0x%x.", at);
    *error = text; return false;
  }
  if (!changed) { *error = "Visual DAT is identical to the clean resource."; return false; }
  return true;
}

struct FighterLook {
  std::vector<uint8_t> file;   // the disc's file with the mod's look in it
  size_t textures = 0;         // how many textures came from the mod
  size_t left = 0;             // how many other changed bytes stayed the disc's (0 when the layout differs)
  bool models = false;         // remade models came too, so the file is longer than the disc's
  std::string models_note;     // which ones, by their place in the fighter's list
};
// The look of a mod's fighter file on the disc's own. False, with the reason, when nothing of it can be used.
inline bool fighter_look(const std::vector<uint8_t>& clean, const std::vector<uint8_t>& mod, FighterLook* out, std::string* error) {
  *out = {};
  Archive a{clean}, b{mod};
  if (!a.parse()) { *error = "the disc's own file could not be read"; return false; }
  if (!b.parse()) { *error = "the file is damaged or incomplete"; return false; }
  std::vector<uint8_t> base = clean;
  bool everything = false;
  if (same_layout(a, b)) {
    uint32_t at = 0;
    if (!take_textures(a, b, &base, &out->textures, &out->left, &at)) { base = clean; out->textures = out->left = 0; }
    else everything = !out->left;
  }
  if (!everything) {
    std::vector<uint8_t> grafted;
    if (fighter_graft::article_models_online(base, mod, &grafted, &out->models_note) && !grafted.empty()) {
      base = std::move(grafted);
      out->models = true;
    }
  }
  if (!out->textures && !out->models) {
    *error = "it changes no texture or item model that can be shown on the standard fighter" +
             (out->models_note.empty() ? std::string() : " (" + out->models_note + ")");
    return false;
  }
  out->file = std::move(base);
  return true;
}

// What a fighter throws or holds, by its place in the fighter file's own list (ftData +0x48), as the game's
// fighter code hands them out (ft/kinds). The key is the mod's slot, so a fireball and a cape can be on
// together; Nucleus uses the same words. A place left empty has no texture of its own on the disc.
struct Items { const char* code; std::vector<const char*> parts; };
inline const std::vector<Items>& items() {
  static const std::vector<Items> table = {
      {"mr", {"fireball", "", "cape"}},
      {"dr", {"", "pill", "", "cape"}},
      {"lg", {"fireball"}},
      {"fx", {"laser", "gun", "sideb", "sideb"}},
      {"fc", {"laser", "gun", "sideb", "sideb"}},
      {"lk", {"boomerang", "hookshot", "bomb", "bow", "bow"}},
      {"cl", {"boomerang", "hookshot", "bomb", "bow", "bow", "milk"}},
      {"kb", {"cutter", "hammer"}},
      {"mt", {"disable", "shadowball"}},
      {"ns", {"pkfire", "pkfire", "pkflash", "pkthunder", "pkthunder", "pkthunder", "pkthunder", "pkthunder", "pkflash", "bat", "yoyo"}},
      {"pe", {"", "turnip", "parasol", "toad", "toad"}},
      {"pk", {"thunder", "thunderjolt", "thunderjolt"}},
      {"pc", {"thunder", "thunderjolt", "thunderjolt"}},
      {"pp", {"iceshot", "blizzard", "belay"}},
      {"sk", {"needles", "needles", "vanish", "chain"}},
      {"ss", {"bomb", "chargeshot", "missile", "grapple", "grapple"}},
      {"ys", {"eggthrow", "star", "egglay", "egglay"}},
      {"kp", {"flame"}},
      {"zd", {"dinsfire", "dinsfire"}},
  };
  return table;
}
constexpr const char* kSeveralParts = "textures";
inline std::string part_label(const std::string& key) {
  static const std::map<std::string, const char*> labels = {
      {"upb", "Fire Fox"}, {"shine", "Reflector (Shine)"}, {"sideb", "Fox Illusion"}, {"laser", "Laser"},
      {"common_shield", "Shields"}, {"fireball", "Fireball"}, {"cape", "Cape"}, {"pill", "Megavitamin"},
      {"gun", "Blaster"}, {"boomerang", "Boomerang"}, {"hookshot", "Hookshot"}, {"bomb", "Bomb"},
      {"bow", "Bow and arrow"}, {"milk", "Milk"}, {"cutter", "Final Cutter"}, {"hammer", "Hammer"},
      {"disable", "Disable"}, {"shadowball", "Shadow Ball"}, {"pkfire", "PK Fire"}, {"pkflash", "PK Flash"},
      {"pkthunder", "PK Thunder"}, {"bat", "Bat"}, {"yoyo", "Yo-yo"}, {"turnip", "Turnip"},
      {"parasol", "Parasol"}, {"toad", "Toad"}, {"thunder", "Thunder"}, {"thunderjolt", "Thunder Jolt"},
      {"iceshot", "Ice Shot"}, {"blizzard", "Blizzard"}, {"belay", "Belay"}, {"needles", "Needles"},
      {"vanish", "Vanish"}, {"chain", "Chain"}, {"chargeshot", "Charge Shot"}, {"missile", "Missile"},
      {"grapple", "Grapple Beam"}, {"eggthrow", "Egg Throw"}, {"star", "Star"}, {"egglay", "Egg Lay"},
      {"flame", "Fire Breath"}, {"dinsfire", "Din's Fire"},
      {"effects", "Effect models"}, {"common", "Common effects"}, {kSeveralParts, "Several textures"},
  };
  const auto known = labels.find(key);
  return known == labels.end() ? key : known->second;
}
// Which part of the fighter `served` (from fighter_look) shows differently: an item's key when it is one item
// alone, else kSeveralParts. `code` is the fighter's file code in lower case ("mr").
inline std::string changed_part(const std::vector<uint8_t>& clean, const std::vector<uint8_t>& served, const std::string& code) {
  using fighter_graft::detail::ptr;
  using fighter_graft::detail::tree;
  Archive a{clean}, b{served};
  if (!a.parse() || !b.parse()) return kSeveralParts;
  // `served` keeps every object of the disc's file in its place, but nothing points at a replaced model any more:
  // without its start, the object before it would seem to reach into it and differ.
  if (served.size() != clean.size()) b.starts.insert(a.starts.begin(), a.starts.end());
  const auto root = [](const Archive& z) {
    for (const auto& entry : z.roots) if (entry.first.rfind("ftData", 0) == 0) return entry.second;
    return UINT32_MAX;
  };
  const uint32_t ra = root(a), rb = root(b);
  if (ra == UINT32_MAX || rb == UINT32_MAX || !a.bounds(ra, 0x60) || !b.bounds(rb, 0x60)) return kSeveralParts;
  std::map<uint32_t, std::string> ma, mb;
  unsigned budget_a = 400000, budget_b = 400000;
  const auto differs = [&](uint32_t at_a, uint32_t at_b) {
    const uint32_t ta = ptr(a, at_a), tb = ptr(b, at_b);
    return (ta ? tree(a, ta, ma, budget_a) : "-") != (tb ? tree(b, tb, mb, budget_b) : "-");
  };
  for (uint32_t field = 0; field < 0x60; field += 4)
    if (field != 0x48 && differs(ra + field, rb + field)) return kSeveralParts;
  const uint32_t la = ptr(a, ra + 0x48), lb = ptr(b, rb + 0x48);
  if (!la || !lb) return kSeveralParts;
  const auto known = std::find_if(items().begin(), items().end(), [&](const Items& fighter) { return code == fighter.code; });
  std::string part;
  const uint32_t count = std::min(a.extent(la), b.extent(lb)) / 4;
  for (uint32_t i = 0; i < count && i < 64; ++i) {
    if (!differs(la + i * 4, lb + i * 4)) continue;
    const std::string name = known != items().end() && i < known->parts.size() ? known->parts[i] : "";
    if (name.empty() || (!part.empty() && part != name)) return kSeveralParts;
    part = name;
  }
  return part.empty() ? kSeveralParts : part;
}
}  // namespace host::cosmetics::effect_look
