// SPDX-License-Identifier: GPL-2.0-or-later
#include "stage_dat_safety.h"
#include "stage_graft.h"
#include "stage_lights.h"
#include "stage_floor_fit.h"
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>

static void put(std::vector<uint8_t>& b, size_t at, uint32_t n) {
  b[at] = n >> 24; b[at+1] = n >> 16; b[at+2] = n >> 8; b[at+3] = n;
}
// Three public gameplay roots; one model, one joint and an arbitrary render mesh.
static std::vector<uint8_t> fixture(uint32_t shift, uint8_t mesh) {
  const uint32_t size = 384 + shift;
  const std::vector<uint32_t> reloc{8+shift, 48+shift, 96+16+shift};
  const std::vector<std::pair<std::string,uint32_t>> roots{{"map_head",shift},{"coll_data",256+shift},{"grGroundParam",288+shift}};
  const size_t table = 32 + size + reloc.size()*4, strings = table + roots.size()*8;
  std::vector<uint8_t> b(strings,0);
  for (const auto& r:roots) b.insert(b.end(),r.first.c_str(),r.first.c_str()+r.first.size()+1);
  put(b,0,(uint32_t)b.size()); put(b,4,size); put(b,8,(uint32_t)reloc.size()); put(b,12,(uint32_t)roots.size());
  put(b,32+shift+8,48+shift); put(b,32+shift+12,1);
  put(b,32+shift+48,96+shift); put(b,32+shift+96+16,192+shift);
  b[32+192+shift]=mesh;
  for(size_t i=0;i<reloc.size();++i) put(b,32+size+4*i,reloc[i]);
  uint32_t name=0;
  for(size_t i=0;i<roots.size();++i) { put(b,table+8*i,roots[i].second); put(b,table+8*i+4,name); name+=(uint32_t)roots[i].first.size()+1; }
  return b;
}
static void pointer(std::vector<uint8_t>& b, uint32_t field, uint32_t target) {
  using host::cosmetics::stage_safety::word;
  const uint32_t size = word(b.data()+4), count = word(b.data()+8);
  put(b,32ull+field,target);
  const size_t at=32ull+size+count*4ull;
  b.insert(b.begin()+at,4,0); put(b,at,field);
  put(b,0,(uint32_t)b.size()); put(b,8,count+1);
}
// A stage with one floor line from (-30, 0) to (30, 0) and one quad of art: level on the line, or
// leaning by `slope`, drawn or not (the joint's opaque pass bit). For stage_floor_fit.h.
static std::vector<uint8_t> floor_stage(float slope, bool drawn, float line_y = 0.0f, float art_y = 0.0f) {
  const uint32_t size = 0x240;
  const std::vector<uint32_t> reloc{0x008,0x040,0x090,0x0CC,0x0E8,0x0F0,0x114,0x1A0,0x1A8};
  const std::vector<std::pair<std::string,uint32_t>> roots{{"map_head",0x000},{"coll_data",0x1A0},{"grGroundParam",0x230}};
  const size_t table = 32 + size + reloc.size()*4, strings = table + roots.size()*8;
  std::vector<uint8_t> b(strings,0);
  for (const auto& r:roots) b.insert(b.end(),r.first.c_str(),r.first.c_str()+r.first.size()+1);
  put(b,0,(uint32_t)b.size()); put(b,4,size); put(b,8,(uint32_t)reloc.size()); put(b,12,(uint32_t)roots.size());
  auto f=[&](size_t at,float v){ uint32_t w; std::memcpy(&w,&v,4); put(b,32+at,w); };
  put(b,32+0x008,0x040); put(b,32+0x00C,1);                 // map_head: one model
  put(b,32+0x040,0x080);                                    // the model's joint
  put(b,32+0x084,drawn?0x40000u:0u); put(b,32+0x090,0x0C0); // joint: opaque pass bit, its mesh
  f(0x080+0x20,1); f(0x080+0x24,1); f(0x080+0x28,1);        // scale 1
  put(b,32+0x0CC,0x0E0);                                    // mesh part
  put(b,32+0x0E8,0x100); b[32+0x0EF]=1; put(b,32+0x0F0,0x180);   // vertex format, 1 block of drawing, the drawing
  put(b,32+0x100,9); put(b,32+0x104,2); put(b,32+0x108,1); put(b,32+0x10C,4);   // positions: 8-bit index, xyz, float
  b[32+0x112]=0; b[32+0x113]=12; put(b,32+0x114,0x140);
  put(b,32+0x118,0xFF);
  const float xs[4]={-30,30,30,-30}, zs[4]={-5,-5,5,5};
  for(int i=0;i<4;++i) { f(0x140+12*i,xs[i]); f(0x144+12*i,xs[i]*slope+art_y); f(0x148+12*i,zs[i]); }
  b[32+0x180]=0x80; b[32+0x182]=4; for(int i=0;i<4;++i) b[32+0x183+i]=(uint8_t)i;   // one quad
  put(b,32+0x1A0,0x200); put(b,32+0x1A4,2); put(b,32+0x1A8,0x220); put(b,32+0x1AC,1); b[32+0x1B3]=1;   // 2 points, 1 line, a floor
  f(0x200,-30); f(0x204,line_y); f(0x208,30); f(0x20C,line_y);
  b[32+0x223]=1;                                                                     // line from point 0 to 1
  for(size_t i=0;i<reloc.size();++i) put(b,32+size+4*i,reloc[i]);
  uint32_t name=0;
  for(size_t i=0;i<roots.size();++i) { put(b,table+8*i,roots[i].second); put(b,table+8*i+4,name); name+=(uint32_t)roots[i].first.size()+1; }
  return b;
}
static void put_float(std::vector<uint8_t>& b, size_t at, float v) { uint32_t w; std::memcpy(&w,&v,4); put(b,32+at,w); }
// floor_stage's joint (0x080) placed: rotation about x, scale, height.
static void place_joint(std::vector<uint8_t>& b, float turn, float scale, float y) {
  put_float(b,0x080+0x14,turn);
  for(int k=0;k<3;++k) put_float(b,0x080+0x20+4*k,scale);
  put_float(b,0x080+0x30,y);
}
// floor_stage's quad (0x140), as its joint sees it.
static void place_quad(std::vector<uint8_t>& b, const float (&v)[4][3]) {
  for(int i=0;i<4;++i) for(int k=0;k<3;++k) put_float(b,0x140+12*i+4*k,v[i][k]);
}
// Room at the end of the data section; the relocations' values are offsets and stay as they are.
static uint32_t grow(std::vector<uint8_t>& b, uint32_t n) {
  using host::cosmetics::stage_safety::word;
  const uint32_t size=word(b.data()+4);
  b.insert(b.begin()+32+size,n,0); put(b,0,(uint32_t)b.size()); put(b,4,size+n);
  return size;
}
// An animation of floor_stage's joint with one track of this type (8: scale x).
static void animate(std::vector<uint8_t>& b, uint8_t type) {
  const uint32_t at=grow(b,96), joint=at+8, animation=at+28, track=at+44, keys=at+64;
  b[32+track+12]=type; put(b,32+track+4,4);
  pointer(b,0x044,at); pointer(b,at,joint); pointer(b,joint+8,animation); pointer(b,animation+8,track); pointer(b,track+16,keys);
}
// floor_stage with its mesh on a child of the model's root; returns the child.
static uint32_t hang(std::vector<uint8_t>& b) {
  const uint32_t child=grow(b,64);
  std::memcpy(b.data()+32+child,b.data()+32+0x080,64);
  for(uint32_t k:{8u,12u,16u,56u,60u}) put(b,32+child+k,0);
  put_float(b,child+0x34,1);   // a unit deeper: not a joint its parent can draw for
  pointer(b,child+16,0x0C0); pointer(b,0x088,child); put(b,32+0x090,0);
  using host::cosmetics::stage_safety::word;   // the root's mesh slot is no pointer now
  const size_t table=32+word(b.data()+4); const uint32_t n=word(b.data()+8);
  for(uint32_t i=0;i<n;++i) if(word(b.data()+table+4*i)==0x090) {
    b.erase(b.begin()+table+4*i,b.begin()+table+4*i+4); put(b,8,n-1); put(b,0,(uint32_t)b.size()); break;
  }
  return child;
}
// Names an object of the file (a public symbol).
static void name_object(std::vector<uint8_t>& b, const char* name, uint32_t at) {
  using host::cosmetics::stage_safety::word;
  const uint32_t roots=word(b.data()+12);
  const size_t table=32ull+word(b.data()+4)+word(b.data()+8)*4ull+roots*8ull;
  b.insert(b.begin()+table,8,0);
  put(b,table,at); put(b,table+4,(uint32_t)(b.size()-(table+8)));
  b.insert(b.end(),name,name+std::strlen(name)+1);
  put(b,0,(uint32_t)b.size()); put(b,12,roots+1);
}
// An animation that turns that child about y from 0 to `to`.
static void turn_child(std::vector<uint8_t>& b, float to) {
  const uint32_t at=grow(b,112), root=at+8, child=at+28, animation=at+48, track=at+64, keys=at+84;
  b[32+track+12]=2; put(b,32+track+4,12);
  uint32_t w; std::memcpy(&w,&to,4);
  const uint8_t data[12]={0x12,0,0,0,0,100,uint8_t(w),uint8_t(w>>8),uint8_t(w>>16),uint8_t(w>>24),1,0};   // linear, two keys
  std::memcpy(b.data()+32+keys,data,12);
  pointer(b,0x044,at); pointer(b,at,root); pointer(b,root,child); pointer(b,child+8,animation);
  pointer(b,animation+8,track); pointer(b,track+16,keys);
}
int main(int argc,char** argv) {
  using host::cosmetics::stage_safety::matches;
  std::string reason;
  // --floor-fixture <out>: the synthetic level stage the floor tests use, for a look with --floor-line.
  if(argc==3 && std::string(argv[1])=="--floor-fixture") {
    const auto b=floor_stage(0.0f,true);
    std::ofstream(argv[2],std::ios::binary).write((const char*)b.data(),(std::streamsize)b.size());
    host::cosmetics::stage_safety::Archive z{b};
    std::printf("parse %s\n",z.parse()?"ok":"failed");
    return 0;
  }
  // --floor-line <file> <line>: that floor line's points, with MELEE_FLOOR_DEBUG's detail.
  if(argc==4 && std::string(argv[1])=="--floor-line") {
    using namespace host::cosmetics::stage_safety;
    std::ifstream fa(argv[2],std::ios::binary);
    const std::vector<uint8_t> file{std::istreambuf_iterator<char>(fa),{}};
    Archive z{file}; std::vector<floor_fit::Line> lines;
    if(!z.parse() || !floor_fit::floors(z,&lines)) { std::printf("unread\n"); return 1; }
    floor_fit::Mesh mesh{z}; mesh.build();
    const size_t i=(size_t)std::atoi(argv[3]);
    if(i>=lines.size()) { std::printf("no line %zu of %zu\n",i,lines.size()); return 1; }
    std::printf("line %zu: (%.1f, %.1f) to (%.1f, %.1f), %zu triangles\n",i,lines[i].x0,lines[i].y0,lines[i].x1,lines[i].y1,mesh.tris.size());
    {   // drawn triangles near the middle of the line: where its art is
      const float mx=(lines[i].x0+lines[i].x1)/2, my=(lines[i].y0+lines[i].y1)/2;
      int shown=0;
      for(const auto& t:mesh.tris) {
        float x0=1e9f,x1=-1e9f,y0=1e9f,y1=-1e9f,z0=1e9f,z1=-1e9f;
        for(const auto& v:t.v) { x0=std::min(x0,v.x); x1=std::max(x1,v.x); y0=std::min(y0,v.y); y1=std::max(y1,v.y); z0=std::min(z0,v.z); z1=std::max(z1,v.z); }
        if(x0>mx || x1<mx || y1<my-25 || y0>my+25 || shown>=12) continue;
        ++shown; std::printf("  near: x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f\n",x0,x1,y0,y1,z0,z1);
      }
      std::printf("  %d near shown\n",shown);
      int level=0, level_any=0;
      for(const auto& t:mesh.tris) {
        float x0=1e9f,x1=-1e9f,y0=1e9f,y1=-1e9f,z0=1e9f,z1=-1e9f;
        for(const auto& v:t.v) { x0=std::min(x0,v.x); x1=std::max(x1,v.x); y0=std::min(y0,v.y); y1=std::max(y1,v.y); z0=std::min(z0,v.z); z1=std::max(z1,v.z); }
        if(std::fabs(y0-my)<1 && std::fabs(y1-my)<1) { ++level_any; if(x0<=mx && x1>=mx) { ++level; std::printf("  level: x %.1f..%.1f z %.1f..%.1f\n",x0,x1,z0,z1); } }
      }
      std::printf("  %d level triangles cover the middle, %d level in all\n",level,level_any);
    }
    std::fflush(stdout);
    _putenv_s("MELEE_FLOOR_DEBUG","1");
    std::printf("score %.2f\n",floor_fit::score(mesh.tris,lines[i],kFloorFitTolerance));
    return 0;
  }
  // --floor <original> <online form> [tolerance]: each floor line's art fit (stage_floor_fit.h).
  if(argc>=4 && std::string(argv[1])=="--floor") {
    std::ifstream fa(argv[2],std::ios::binary), fb(argv[3],std::ios::binary);
    const std::vector<uint8_t> clean{std::istreambuf_iterator<char>(fa),{}}, form{std::istreambuf_iterator<char>(fb),{}};
    const float tol=argc>=5?(float)std::atof(argv[4]):host::cosmetics::stage_safety::kFloorFitTolerance;
    std::vector<float> a,b;
    const bool ra=host::cosmetics::stage_safety::floor_fit::scores(clean,&a,tol), rb=host::cosmetics::stage_safety::floor_fit::scores(form,&b,tol);
    std::printf("original%s:",ra?"":" (unread)"); for(float x:a) std::printf(" %.2f",x);
    std::printf("\nform%s:",rb?"":" (unread)"); for(float x:b) std::printf(" %.2f",x);
    std::string why; const bool fits=host::cosmetics::stage_safety::floor_art_fits(clean,form,&why,tol);
    std::printf("\n%s%s%s\n",fits?"FITS":"REFUSED",fits?"":": ",why.c_str());
    return fits?0:3;
  }
  // <original> <skin>: the skin as installed, then its online form (restore_gameplay).
  // <original> --exporter-flags <out>: the original with CLASSICAL_SCALE (0x8) and the root draw bits
  // (0x30000000) cleared on every joint, as some exporters write a stage, for a check on a real file.
  if(argc==3 || argc==4) {
    std::ifstream a(argv[1],std::ios::binary);
    const std::vector<uint8_t> clean{std::istreambuf_iterator<char>(a),{}};
    std::vector<uint8_t> skin;
    if(argc==4) {
      if(std::string(argv[2])!="--exporter-flags") return 2;
      host::cosmetics::stage_safety::Archive parsed{clean};
      if(!parsed.parse()) { std::printf("FAIL: original does not parse\n"); return 1; }
      skin=clean;
      for(uint32_t j:parsed.joint_offsets) put(skin,32ull+j+4,parsed.get(j+4)&~0x30000008u);
      std::ofstream(argv[3],std::ios::binary).write((const char*)skin.data(),(std::streamsize)skin.size());
      std::printf("%zu joints flagged\n",parsed.joint_offsets.size());
    } else {
      std::ifstream b(argv[2],std::ios::binary);
      skin.assign(std::istreambuf_iterator<char>(b),{});
    }
    const bool raw=matches(clean,skin,&reason);
    std::printf("as installed: %s: %s\n",raw?"PASS":"FAIL",reason.c_str());
    if(raw) return 0;
    std::vector<uint8_t> online;
    const bool ok=host::cosmetics::stage_safety::restore_gameplay(clean,skin,&online,&reason);
    std::printf("online form: %s: %s\n",ok?"PASS":"FAIL",reason.c_str());
    if(ok) return 0;
    // Then drawn over the original, as the game tries next: from the repaired copy, then the skin,
    // with the models the skin's file name (its stage) allows whole.
    const auto whole=host::cosmetics::stage_safety::visual_only_models(argc==3?argv[2]:argv[1]);
    for(const std::vector<uint8_t>* base:{&online,&skin}) {
      if(base->empty()) continue;
      std::vector<uint8_t> out; std::string note;
      const bool grafted=host::cosmetics::stage_safety::graft_visuals(clean,*base,&out,&note,whole,
          host::cosmetics::stage_safety::same_motion_models(argc==3?argv[2]:argv[1]));
      std::printf("drawn over the original (%s): %s: %s\n",base==&online?"repaired":"skin",grafted?"PASS":"FAIL",note.c_str());
      if(grafted) return 0;
    }
    return 1;
  }
  int failed=0;
  const auto check=[&](bool ok,const char* name) { if(!ok) { std::fprintf(stderr,"FAIL %s: %s\n",name,reason.c_str()); ++failed; } };
  auto a=fixture(0,1), b=fixture(32,2);
  check(matches(a,b,&reason),"relocated visual mesh");
  {
    using namespace host::cosmetics::stage_safety;
    auto clean=fixture(0,1), skin=fixture(32,2);
    put(clean,32+96+4,0x70000008u);
    put(skin,32+128+4,0x50000000u);
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(clean,skin,&out,&note),"graft skin with different opaque/translucent masks");
    check(word(out.data()+32+96+4)==0x50000008u,"skin draw masks survive while original transform flags stay");
    check(matches(clean,out,&reason),"draw-mask repair preserves gameplay");
    pointer(skin,224+4,128);
    check(graft_visuals(clean,skin,&out,&note),"mesh binding to a paired stage joint is supported");
    const uint32_t mesh=word(out.data()+32+96+16);
    check(word(out.data()+32+mesh+4)==96,"skin mesh binds to the original gameplay joint");
    check(matches(clean,out,&reason),"remapped mesh binding preserves gameplay");
  }
  {
    using namespace host::cosmetics::stage_safety;
    auto clean=fixture(0,1), skin=fixture(32,2);
    pointer(clean,96+8,320); pointer(clean,320+16,192); put(clean,32+320+4,8);
    pointer(skin,128+8,352); pointer(skin,352+16,224);
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(clean,skin,&out,&note),"exporter flag differences still pair an unchanged child transform");
    check(word(out.data()+32+320+16)!=0,"paired child keeps its skin mesh");
    check(word(out.data()+32+320+4)==8,"paired child retains original transform flags");
    check(matches(clean,out,&reason),"flag-tolerant pairing preserves gameplay");
  }
  {
    // A rebuilt stage that moved a platform's art half a unit (Animelee CE's Battlefield: 34.0 -> 33.5):
    // still the same joint, drawn at the original's transform.
    using namespace host::cosmetics::stage_safety;
    auto clean=fixture(0,1), skin=fixture(32,2);
    pointer(clean,96+8,320); pointer(clean,320+16,192);
    pointer(skin,128+8,352); pointer(skin,352+16,224);
    put(clean,32+320+48,0x42080000u);   // translate y 34.0
    put(skin,32+352+48,0x42060000u);    // 33.5
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(clean,skin,&out,&note),"a joint moved within tolerance still pairs");
    check(word(out.data()+32+320+16)!=0,"the near joint shows the skin mesh");
    check(word(out.data()+32+320+48)==0x42080000u,"the near joint keeps the original transform");
    check(matches(clean,out,&reason),"near pairing preserves gameplay");
    put(skin,32+352+48,0x42480000u);    // 50.0: moved far, at the same place in a branch of the same shape
    // Paired by its place (a custom Onett lowered two groups by 7 units, 11-23): drawn at the original's
    // transform, so its art sits on the original's collision; the gameplay proof still has to pass.
    check(graft_visuals(clean,skin,&out,&note) && word(out.data()+32+320+16)!=0,"a joint moved far at the same place is paired");
    check(word(out.data()+32+320+48)==0x42080000u,"the far joint keeps the original transform");
    check(matches(clean,out,&reason),"place pairing preserves gameplay");
  }
  {
    // same_motion_models (Dream Land's Whispy, ImpX 11-23): a model whose code reads only its root and
    // its animations' end is the skin's whole when the root and every animation slot are the original's.
    // Then a child the skin moved (flowers sunk below the ground) stays where the skin put it.
    using namespace host::cosmetics::stage_safety;
    auto clean=fixture(0,1), skin=fixture(32,2);
    pointer(clean,96+8,320); pointer(clean,320+16,192);
    pointer(skin,128+8,352); pointer(skin,352+16,224);
    put(clean,32+320+48,0x42080000u);   // child translate y 34.0
    put(skin,32+352+48,0x42480000u);    // 50.0
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(clean,skin,&out,&note,{},{0}) && note.find("drawn whole")!=std::string::npos,"same root and motion: the model is the skin's whole");
    const uint32_t root=word(out.data()+32+48);
    check(root!=96 && word(out.data()+32+word(out.data()+32+root+8)+48)==0x42480000u,"the moved child keeps the skin's place");
    check(matches(clean,out,&reason,{0}),"whole same-motion model passes the gameplay proof");
    auto moved_root=skin; put(moved_root,32+128+48,0x3F800000u);   // the root itself moved: not whole
    check(graft_visuals(clean,moved_root,&out,&note,{},{0}) && note.find("drawn whole")==std::string::npos,"a moved root is not taken whole");
    check(word(out.data()+32+320+48)==0x42080000u,"then the child keeps the original's place");
    // A backdrop that faces the camera (a custom Yoshi's Story): drawn so online too, the model taken
    // whole or joint by joint. The game stops on the values it does not know, so those are put back.
    const auto faces=[](const std::vector<uint8_t>& s, uint32_t joint) { return word(s.data()+32+joint+4)&0xE00u; };
    const uint32_t flags=word(clean.data()+32+96+4);
    auto facing=clean, unknown=clean, both=clean, mended=clean;
    put(facing,32+96+4,flags|0x200u); put(unknown,32+96+4,flags|0xA00u); put(both,32+96+4,(flags^0x8u)|0x200u);
    check(matches(clean,facing,&reason),"facing the camera is drawing, not gameplay");
    check(!matches(clean,unknown,&reason),"an unknown way to face is refused");
    check(restore_gameplay(clean,both,&mended,&reason) && word(mended.data()+32+96+4)==(flags|0x200u),"what is gameplay is put back beside it");
    check(restore_gameplay(clean,unknown,&mended,&reason) && faces(mended,96)==0,"and so is an unknown way to face");
    auto backdrop=skin; put(backdrop,32+128+4,word(skin.data()+32+128+4)|0x200u);
    check(graft_visuals(clean,backdrop,&out,&note,{0}) && note.find("drawn whole")!=std::string::npos,"a model that faces the camera is taken whole");
    check(faces(out,word(out.data()+32+48))==0x200u,"and still faces it");
    check(graft_visuals(clean,backdrop,&out,&note) && faces(out,96)==0x200u && matches(clean,out,&reason),"joint by joint too");
    auto new_motion=skin; put(new_motion,32+80+48,1);   // a model entry value that differs: not whole
    check(graft_visuals(clean,new_motion,&out,&note,{},{0}) && note.find("drawn whole")==std::string::npos,"other animations are not taken whole");
  }
  {
    using namespace host::cosmetics::stage_safety;
    auto clean=fixture(0,1), skin=fixture(32,2);
    pointer(clean,40,320);   // bound the unused tail without adding a gameplay joint
    pointer(skin,128+8,352); pointer(skin,352+16,256);
    std::vector<uint8_t> out; std::string note;
    const bool grafted=graft_visuals(clean,skin,&out,&note);
    reason=note;
    check(!grafted,"a conversion missing skin geometry is refused");
    check(note.find("1 of the skin's 2 meshes")!=std::string::npos,"missing geometry is explained");
    check(out.empty(),"an incomplete skin cannot be served online");
  }
  {
    // Append one draw-only sibling without moving any original joint or gameplay object.
    auto scenery = a;
    const uint32_t size = 384, nr = 3;
    scenery.insert(scenery.begin() + 32 + size, 64, 0);
    scenery.insert(scenery.begin() + 32 + size + 64 + nr * 4, 8, 0);
    put(scenery, 0, (uint32_t)scenery.size()); put(scenery, 4, size + 64); put(scenery, 8, nr + 2);
    put(scenery, 32 + 96 + 12, size);
    put(scenery, 32 + size + 16, 192);
    put(scenery, 32 + size + 64 + nr * 4, 96 + 12);
    put(scenery, 32 + size + 64 + (nr + 1) * 4, size + 16);
    check(matches(a, scenery, &reason), "trailing scenery keeps original joint indices");
    auto dangerous = scenery; put(dangerous, 32 + size + 4, 0x4000);
    check(!matches(a, dangerous, &reason), "added spline is rejected");
    dangerous = scenery; put(dangerous, 32 + size + 16, 256);
    check(!matches(a, dangerous, &reason), "added scenery cannot reach collision data");
    dangerous = scenery; put(dangerous, 32 + size + 16, size);
    check(!matches(a, dangerous, &reason), "added scenery cannot reach itself");
    {
      // The added joint's own mesh: a dobj, a pobj and an envelope list naming one bone.
      const auto weighted = [&](uint32_t bone, uint32_t type) {
        const uint32_t added = 384, dobj = 448, pobj = 480, lists = 512, list = 528, end = 560;
        auto s = a;
        s.insert(s.begin() + 32 + added, end - added, 0);
        put(s, 0, (uint32_t)s.size()); put(s, 4, end);
        pointer(s, 96 + 12, added); pointer(s, added + 16, dobj); pointer(s, dobj + 12, pobj);
        put(s, 32 + pobj + 12, type << 28);
        if (type == 2) { pointer(s, pobj + 20, lists); pointer(s, lists, list); pointer(s, list, bone); put(s, 32 + list + 4, 0x3F800000u); }
        else pointer(s, pobj + 20, bone);
        return s;
      };
      check(matches(a, weighted(384, 2), &reason), "added scenery may be weighted to its own joint");
      check(matches(a, weighted(384, 0), &reason), "added scenery may be bound to its own joint");
      check(!matches(a, weighted(96, 2), &reason), "added scenery cannot be weighted to an original joint");
      check(!matches(a, weighted(384, 1), &reason), "a joint where shapes belong is refused");
    }
    std::vector<uint8_t> grafted; std::string note;
    check(host::cosmetics::stage_safety::graft_visuals(a, scenery, &grafted, &note), "graft retains trailing scenery");
    check(matches(a, grafted, &reason), "grafted scenery retains gameplay proof");
  }
  {
    // A joint the skin hides: its drawing passes go, the flag that also switches collision stays.
    using namespace host::cosmetics::stage_safety;
    const auto stage=floor_stage(0,true);
    auto hidden=stage; put(hidden,32+0x084,word(hidden.data()+32+0x084)|0x10u);
    const uint32_t flags=word(hidden.data()+32+0x084);
    auto out=hidden;
    check((flags&0x1C0000u)!=0 && hide_undrawn(&out,"GrSt.dat")==1,"a hidden mesh is left undrawn");
    check(word(out.data()+32+0x084)==(flags&~0x1C0000u),"only its drawing passes change");
    auto same=stage; check(hide_undrawn(&same,"GrSt.dat")==0 && same==stage,"a skin that hides nothing is untouched");
    same=hidden; check(hide_undrawn(&same,"GrCs.dat")==0 && same==hidden,"a stage whose code was not read is left alone");
    for(uint8_t type:{uint8_t(11),uint8_t(12)}) {
      same=hidden; animate(same,type); const auto before=same;
      check(hide_undrawn(&same,"GrSt.dat")==0 && same==before,"a joint its animation shows is left alone");
    }
    same=hidden; animate(same,5); check(hide_undrawn(&same,"GrSt.dat")==1,"an animation that only moves it does not show it");
  }
  {
    // Skins name their own textures; only names the original stage has are gameplay tables.
    using namespace host::cosmetics::stage_safety;
    const auto stage=floor_stage(0,true);
    auto skin=stage; name_object(skin,"wall01t",0x0C0);
    std::vector<uint8_t> out; std::string note;
    check(overlay_visuals(stage,skin,&out,&note),"a model with a named texture is drawn");
    check(matches(stage,out,&reason),"and passes the gameplay proof");
    auto named=stage; name_object(named,"wall01t",0x0C0);
    check(!overlay_visuals(named,skin,&out,&note),"a model that reaches a table of the original is not copied");
  }
  {
    // The skin's lights: its own in the online form, with their rows in the two lists of the map header.
    using namespace host::cosmetics::stage_safety;
    // Light set -> {light, animations} -> light; animations -> light animation. Returns the light.
    const auto light_up=[](std::vector<uint8_t>& s, uint32_t colour, bool listed) {
      const uint32_t at=grow(s,160), entry=at+16, light=at+32, slots=at+64, motion=at+80, lights=at+112, motions=at+128;
      const uint32_t head=0;   // floor_stage's map header
      pointer(s,0x040+24,at); pointer(s,at,entry); pointer(s,entry,light); pointer(s,entry+4,slots); pointer(s,slots,motion);
      put(s,32+light+12,colour); put(s,32+motion,1);
      pointer(s,head+24,lights); put(s,32+head+28,1); pointer(s,lights,light); put(s,32+lights+4,0x40000000u);
      pointer(s,head+32,motions); put(s,32+head+36,1);
      if(listed) pointer(s,motions,motion); else pointer(s,motions,light);
      put(s,32+motions+4,0x80000000u);
      return light;
    };
    auto stage=floor_stage(0,true), skin=stage, same=stage, broken=stage;
    light_up(stage,0x4B259DFFu,true); light_up(skin,0xEBC8EBFFu,true); light_up(same,0x4B259DFFu,true); light_up(broken,0xEBC8EBFFu,false);
    auto form=stage; unsigned changed=0;
    check(!skin_lights(same,&form) && form==stage,"the same lights change nothing");
    check(!skin_lights(broken,&form) && form==stage,"lights whose animation is not listed are not taken: the game would stop");
    check(skin_lights(skin,&form,&changed) && changed==1,"the skin's lights are taken");
    const auto at=[&](uint32_t o){ return word(form.data()+32+o); };
    const uint32_t light=at(at(at(0x040+24)));
    check(at(light+12)==0xEBC8EBFFu,"the light is the skin's");
    check(at(28)==2 && at(at(24))==light && at(at(24)+4)==0x40000000u,"its row goes first, the original's stays");
    check(at(36)==2 && at(at(32))==at(at(at(at(0x040+24))+4)),"so does its animation's");
    check(matches(stage,form,&reason),"lights leave the gameplay as it was");
  }
  {
    // A skin's floor keeps the fighters' shadows: its materials are marked, not only the original's.
    using namespace host::cosmetics::stage_safety;
    auto stage=floor_stage(0,true); auto skin=stage;
    const uint32_t mobj=grow(skin,64); pointer(skin,0x0C0+8,mobj); put(skin,32+mobj+4,0x12); pointer(skin,40,mobj+32); put(skin,32+44,1); pointer(skin,mobj+32,mobj);
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(stage,skin,&out,&note),"a skin with a shadowed floor is drawn");
    const auto at=[&](uint32_t o){ return word(out.data()+32+o); };
    check(at(at(at(0x080+16)+8)+4)==(0x12u|0x04000000u),"its floor takes shadows");
  }
  {
    // A joint the skin moved, between two that did not move, in a list the skin made longer: its mesh stays
    // on the original's joint, drawn where the skin has it, and is not hung after everything else.
    using namespace host::cosmetics::stage_safety;
    const auto beside=[](std::vector<uint8_t>& s, uint32_t last, float x, float y) {
      const uint32_t next=grow(s,64);
      std::memcpy(s.data()+32+next,s.data()+32+last,64);
      for(uint32_t k:{8u,12u,16u}) put(s,32+next+k,0);
      put_float(s,next+0x2C,x); put_float(s,next+0x30,y);
      pointer(s,next+16,0x0C0); pointer(s,last+12,next);
      return next;
    };
    auto stage=floor_stage(0,true); const uint32_t first=hang(stage); auto skin=stage;
    const uint32_t middle=beside(stage,first,100,0); beside(stage,middle,200,0);
    beside(skin,beside(skin,beside(skin,first,100,30),200,0),300,0);
    std::vector<uint8_t> out; std::string note; unsigned moved=0;
    check(graft_visuals(stage,skin,&out,&note,{},{},{},true,&moved),"a longer list with one joint moved is drawn");
    check(moved==1 && word(out.data()+32+middle+16)!=0,"the moved joint's mesh stays on its joint, in its turn");
    check(matches(stage,out,&reason),"with the original's gameplay");
  }
  {
    // A texture the skin scrolls and the original does not: drawn from a copy after the model's root, where
    // the game plays the skin's animation. Only where nothing of the game's touches the joint.
    using namespace host::cosmetics::stage_safety;
    const auto scroll=[](std::vector<uint8_t>& s, bool loops) {   // model 0's root: {child,next,material}, {next,animation,texture,render}
      const uint32_t at=grow(s,128), node=at+8, material=at+20, texture=at+36, animation=at+60, track=at+76, keys=at+96;
      put(s,32+animation,loops?0x20000000u:0u); s[32+track+12]=1; put(s,32+track+4,4);
      pointer(s,0x048,at); pointer(s,at,node); pointer(s,node+8,material); pointer(s,material+8,texture);
      pointer(s,texture+8,animation); pointer(s,animation+8,track); pointer(s,track+16,keys);
      return material;
    };
    const auto played=[](const std::vector<uint8_t>& s) { Archive z{s}; return z.parse() && z.roots.count("mu_skin_anim")!=0; };
    const std::set<std::pair<uint32_t,int>> free, root_moved{{0,0}}, model_shown{{0,-1}};
    const auto stage=floor_stage(0,true); auto skin=stage, once=stage; scroll(skin,true); scroll(once,false);
    std::vector<uint8_t> out; std::string note;
    const auto graft=[&](const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, const std::set<std::pair<uint32_t,int>>* code, const std::set<uint32_t>& unplayed={}) {
      return graft_visuals(a,b,&out,&note,{},{},{},true,nullptr,unplayed,code) && matches(a,out,&reason);
    };
    check(graft(stage,skin,&free) && played(out) && note.find("1 play the skin's animation")!=std::string::npos,"a texture only the skin scrolls plays");
    Archive z{out}; check(z.parse(),"the form reads");
    const uint32_t copy=z.get(0x080+12), table=z.roots.count("mu_skin_anim")?z.roots.at("mu_skin_anim"):0;
    check(copy && z.get(copy+16) && !z.get(0x080+16),"its mesh is drawn from the copy, once");
    check(z.get(table)==0 && z.get(table+4)==1 && z.get(table+8)==1 && z.get(z.get(table+16)+8) && z.get(table+24)==0xFFFFFFFFu,"one row, with its material animation");
    check(graft(stage,skin,nullptr) && !played(out),"not on a stage whose code was not read");
    check(graft(stage,skin,&root_moved) && !played(out),"nor on a joint the stage's code moves");
    check(graft(stage,skin,&model_shown) && !played(out),"nor in a model it shows and hides");
    check(graft(stage,skin,&free,{0}) && !played(out),"nor in one it does not animate online");
    check(graft(stage,once,&free) && !played(out),"nor an animation that plays once");
    check(graft(skin,skin,&free) && !played(out),"nor where the original has its own");
    auto turning=floor_stage(0,true), on_it=turning; hang(turning); on_it=turning; turn_child(turning,1.0f); turn_child(on_it,1.0f);
    const uint32_t material=scroll(on_it,true), node=material-12, below=grow(on_it,12);
    pointer(on_it,node,below); pointer(on_it,below+8,material); put(on_it,32+node+8,0);
    check(graft(turning,on_it,&free) && !played(out),"nor on a joint the original's animation moves");
  }
  {
    // The lights the fighters are drawn with are the skin's; an empty list, which stops the game, is refused.
    using namespace host::cosmetics::stage_safety;
    const auto lit=[](uint32_t colour, bool empty) {
      auto s=floor_stage(0,true); const uint32_t at=grow(s,96), entry=at+16, light=at+32;
      put(s,32+light+12,colour); pointer(s,entry,light); if(!empty) pointer(s,at,entry); else pointer(s,at+8,entry);
      name_object(s,"map_plit",at); return s;
    };
    const auto stage=lit(0xFFFFFFFFu,false), dusk=lit(0xFF8040FFu,false), none=lit(0xFF8040FFu,true);
    check(matches(stage,dusk,&reason),"the fighters' lights are drawing");
    check(!matches(stage,none,&reason),"an empty list of lights is refused");
    auto form=stage; unsigned changed=0;
    check(!skin_lights(stage,&form) && form==stage,"the same fighters' lights change nothing");
    check(!skin_lights(none,&form) && form==stage,"nor does an empty list");
    check(skin_lights(dusk,&form,&changed) && changed==1,"the skin's fighters' lights are taken");
    Archive z{form}; check(z.parse() && z.get(z.get(z.get(z.roots.at("map_plit")))+12)==0xFF8040FFu,"by their name");
    check(matches(stage,form,&reason),"with the original's gameplay");
  }
  {
    // A mesh the skin animates about another place: hung after the root with the skin's own animation.
    using namespace host::cosmetics::stage_safety;
    auto stage=floor_stage(0,true); hang(stage); turn_child(stage,1.0f);
    auto skin=stage; const uint32_t child=word(skin.data()+32+0x088);
    put_float(skin,child+0x30,-20);
    std::vector<uint8_t> out; std::string note;
    check(graft_visuals(stage,skin,&out,&note),"a turning mesh the skin put elsewhere is drawn");
    Archive z{out}; check(z.parse() && z.roots.count("mu_skin_anim"),"with an animation of its own");
    const uint32_t copy=z.get(0x080+12), leaf=copy?z.get(copy+8):0;
    check(copy && leaf && z.get(leaf+0x30)==word(skin.data()+32+child+0x30) && !z.get(child+16),"where the skin has it, and only there");
    check(matches(stage,out,&reason),"and the gameplay is the original's");
    check(graft_visuals(stage,skin,&out,&note,{},{},{},true,nullptr,{0}),"a model the game does not animate online");
    Archive still{out}; check(still.parse() && !still.roots.count("mu_skin_anim"),"has it at rest");
  }
  auto changed=b; changed[32+256+32]=1;
  check(!matches(a,changed,&reason),"changed collision");
  changed=b; changed[32+288+32]=1;
  check(!matches(a,changed,&reason),"changed stage parameters");
  changed=b; changed[32+96+32+44]=1;
  check(!matches(a,changed,&reason),"changed platform transform");
  changed=b; put(changed,32+96+32+4,0x4000);
  check(!matches(a,changed,&reason),"spline behavior flag");
  changed=b; put(changed,32+96+32+4,0x10);
  check(!matches(a,changed,&reason),"hidden collision joint");
  // Stage exporters can change CLASSICAL_SCALE (0x8) on every joint. Online must
  // restore the original flag while keeping the skin's render mesh, rather than
  // either accepting changed transforms or discarding most meshes during grafting.
  {
    using host::cosmetics::stage_safety::restore_gameplay;
    auto exported = b;
    put(exported, 32 + 96 + 32 + 4, 0x30000008u);
    check(!matches(a, exported, &reason), "raw classical-scale change remains unsafe");
    std::vector<uint8_t> repaired;
    check(restore_gameplay(a, exported, &repaired, &reason), "restore exporter transform flag for online");
    check(matches(a, repaired, &reason), "repaired joint passes full gameplay comparison");
    check(repaired.size() == exported.size() && repaired[32 + 192 + 32] == 2,
          "repair retains the skin mesh and archive layout");
    check(host::cosmetics::stage_safety::word(repaired.data() + 32 + 96 + 32 + 4) == 0x30000000u,
          "repair retains visual flags and restores the original gameplay flags");
    auto moved = exported;
    moved[32 + 96 + 32 + 44] = 1;
    check(!restore_gameplay(a, moved, &repaired, &reason), "changed joint position still fails gameplay proof");
  }
  changed=b; put(changed,32+32+8,0xfffffffc);
  check(!matches(a,changed,&reason),"out of bounds pointer");
  changed=b; put(changed,16,1);
  check(!matches(a,changed,&reason),"external reference");
  changed=b; changed.resize(16);
  check(!matches(a,changed,&reason),"truncation");
  // A skin drawn over the original stage: the original's gameplay, the skin's mesh.
  {
    using host::cosmetics::stage_safety::graft_visuals;
    std::vector<uint8_t> out; std::string note;
    const bool grafted = graft_visuals(a, b, &out, &note);
    reason = note;
    check(grafted, "graft of a mesh-only skin");
    check(grafted && matches(a, out, &reason), "the grafted stage matches the original's gameplay");
    // The joint's mesh now points at the skin's mesh (its first byte is the skin's 2).
    const auto word = [&](size_t at) { return uint32_t(out[at]) << 24 | uint32_t(out[at+1]) << 16 | uint32_t(out[at+2]) << 8 | out[at+3]; };
    check(grafted && out.size() > a.size() && out[32 + word(32 + 96 + 16)] == 2, "the grafted joint draws the skin's mesh");
    auto moved = b; moved[32 + 256 + 32 + 0x10] = 1;   // a collision line range of the skin
    check(!graft_visuals(a, moved, &out, &note), "a skin that changes the collision is not grafted");
  }
  // Final Destination's models 4 to 9 belong to the match's background transformation (grlast.c), which
  // plays their animations by index and waits for each to end: only the backdrop (1, 2) is taken whole.
  check(host::cosmetics::stage_safety::visual_only_models("Sys/GrNLa.dat")==std::set<uint32_t>{1,2},
        "Final Destination takes only its backdrop whole");
  {
    // stage_floor_fit.h (CHARA 11-23: 20XX's tilting Battlefield online): art on the floor line fits;
    // art leaning across it, or not drawn at all, is refused; a short line is not judged.
    using namespace host::cosmetics::stage_safety;
    const auto level=floor_stage(0.0f,true), leaning=floor_stage(0.3f,true), hidden=floor_stage(0.0f,false);
    std::vector<float> scores;
    check(floor_fit::scores(level,&scores,kFloorFitTolerance) && scores.size()==1 && scores[0]>=0.95f,"level art scores on its line");
    std::string why;
    check(floor_art_fits(level,level,&why),"level art fits");
    check(!floor_art_fits(level,leaning,&why) && why.find("floor 0")!=std::string::npos,"art leaning across the floor is refused");
    check(!floor_art_fits(level,hidden,&why),"art not drawn (no pass bit) is refused");
    check(floor_art_fits(level,std::vector<uint8_t>{1,2,3},&why),"a form this cannot read is left to the other checks");
    // stage_placement.h: a skin's mesh is drawn where the skin draws it, whatever its joint's transform.
    {
      const float kQuarter=-1.57079633f;   // a Z-up export: the model's root turned -90 degrees about x
      const float lying[4][3]={{-30,5,0},{30,5,0},{30,-5,0},{-30,-5,0}};   // level once turned
      auto turned=floor_stage(0.0f,true); place_joint(turned,kQuarter,1,0); place_quad(turned,lying);
      std::vector<uint8_t> out; std::string note; unsigned placed=0;
      check(floor_art_fits(level,turned,&why),"the turned skin's floor is level as installed");
      check(graft_visuals(level,turned,&out,&note,{},{},{},false,&placed) && placed==0 && !floor_art_fits(level,out,&why),
            "at the original's transform its floor stands up as a wall");
      check(graft_visuals(level,turned,&out,&note,{},{},{},true,&placed) && placed==1 && floor_art_fits(level,out,&why),
            "a mesh under a turned root is drawn as the skin draws it");
      check(matches(level,out,&reason),"placing a mesh keeps every joint the original's");
      check(word(out.data()+32+0x080+0x14)==0,"the joint itself is not turned");

      // Twice the size and 10 up, stored as 16-bit fixed point: the same floor.
      auto scaled=floor_stage(0.0f,true); place_joint(scaled,0,2,10);
      put(scaled,32+0x10C,3); scaled[32+0x110]=4; scaled[32+0x112]=0; scaled[32+0x113]=6;
      const int16_t half[4][3]={{-15,-5,-3},{15,-5,-3},{15,-5,3},{-15,-5,3}};
      for(int i=0;i<4;++i) for(int k=0;k<3;++k) {
        const uint16_t v=(uint16_t)(half[i][k]*16); scaled[32+0x140+6*i+2*k]=uint8_t(v>>8); scaled[33+0x140+6*i+2*k]=uint8_t(v);
      }
      check(graft_visuals(level,scaled,&out,&note,{},{},{},true,&placed) && placed==1 && floor_art_fits(level,out,&why),
            "scale and position are the skin's, from fixed-point positions");
      check(graft_visuals(level,scaled,&out,&note,{},{},{},false) && !floor_art_fits(level,out,&why),"which the original's transform lost");

      // A joint that carries collision keeps the original's position; its art stays where players stand.
      auto raised=floor_stage(0.0f,true); place_joint(raised,0,1,40);
      check(graft_visuals(level,raised,&out,&note,{},{},{{0,0}},true,&placed) && placed==0 && floor_art_fits(level,out,&why),
            "art on a joint with collision stays on it");
      check(graft_visuals(level,raised,&out,&note,{},{},{},true,&placed) && placed==1 && !floor_art_fits(level,out,&why),
            "without collision it goes where the skin has it");
      auto listed=level, listed_skin=raised;   // the same said by the model entry's own list (+32)
      for(auto* b:{&listed,&listed_skin}) { const uint32_t at=grow(*b,32); pointer(*b,0x040+32,at); put(*b,32+0x040+36,1); }
      check(graft_visuals(listed,listed_skin,&out,&note,{},{},{},true,&placed) && placed==0,"the file's own collision list counts too");
      check(collision_joints("Sys/GrIz.usd")==std::set<std::pair<uint32_t,uint32_t>>{{3,1},{3,2},{3,3}} && collision_joints("GrXx.dat").empty(),
            "Fountain of Dreams' platforms carry collision");

      // An animated joint is where its animation puts it, not at its rest transform.
      auto moving=level, moving_skin=level; place_joint(moving_skin,0,3,0);
      check(graft_visuals(moving,moving_skin,&out,&note,{},{},{},true,&placed) && placed==1,"a still joint takes the skin's scale");
      animate(moving,8); animate(moving_skin,8);
      check(graft_visuals(moving,moving_skin,&out,&note,{},{},{},true,&placed) && placed==0,"an animated one keeps the original's");
      reason=note;

      // Within a hair of the original's: untouched, so an ordinary skin's file does not change.
      auto close=level; place_joint(close,0,1,0.5f);
      std::vector<uint8_t> plain;
      check(graft_visuals(level,close,&out,&note,{},{},{},true,&placed) && placed==0 &&
            graft_visuals(level,close,&plain,&note,{},{},{},false) && plain==out,"a joint within a hair is left as it was");

      // Hidden by the skin (scaled to nothing), and a mesh weighted to other joints, which cannot be moved.
      auto hiding=level; place_joint(hiding,0,0,0);
      check(graft_visuals(level,hiding,&out,&note,{},{},{},true,&placed) && placed==1 && word(out.data()+32+0x080+16)==0,
            "a mesh the skin scaled to nothing is not drawn");
      auto weighted=turned; weighted[32+0x0EC]=0x20;
      check(graft_visuals(level,weighted,&out,&note,{},{},{},true,&placed) && placed==0 && note.find("1 left at the original's place")!=std::string::npos,
            "a weighted mesh is left, and said so");
    }
    {
      // A joint the original turns: a skin's still mesh there would turn with it (a custom Final
      // Destination's platform), so it hangs beside it. One the skin turns too stays on it.
      std::vector<uint8_t> out; std::string note;
      auto turning=floor_stage(0.0f,true), still=turning, same=turning, rests=turning;
      const uint32_t child=hang(turning);
      check(hang(still)==child && hang(same)==child && hang(rests)==child,"test stages share a layout");
      turn_child(turning,6.28f); turn_child(same,6.28f); turn_child(rests,0.0f);
      auto mesh=[&](uint32_t joint){ return word(out.data()+32+joint+16); };
      check(graft_visuals(turning,still,&out,&note,{},{},{},false) && mesh(child)!=0,"before, a still mesh turned with the original's joint");
      check(graft_visuals(turning,still,&out,&note) && mesh(child)==0,"a still mesh leaves a turning joint");
      const uint32_t beside=word(out.data()+32+child+12);
      check(beside!=0 && mesh(beside)!=0 && matches(turning,out,&reason) && floor_art_fits(turning,out,&why),"and is drawn beside it");
      check(graft_visuals(turning,rests,&out,&note) && mesh(child)==0,"an animation that changes nothing is still");
      check(graft_visuals(turning,same,&out,&note) && mesh(child)!=0,"a mesh the skin turns too stays on the joint");
      check(graft_visuals(rests,still,&out,&note) && mesh(child)!=0,"a joint the original keeps still is kept");
    }
    {
      using placement::keys_change;   // u8 with 4 fraction bits: 1.0 held, then 1.0 to 2.0; a cut-off track
      const uint8_t held[]={0x11,16,10,16,10}, ramp[]={0x12,16,0x8A,1,32,10};
      check(!keys_change(held,sizeof held,0x84,0) && keys_change(ramp,sizeof ramp,0x84,0) && !keys_change(ramp,1,0x84,0),
            "a track's keys are read as the game reads them");
    }
    {
      // The normals turn with the surface and keep their length: up stays up under uneven scale.
      using namespace placement;
      std::vector<uint8_t> data(0x100,0); std::set<uint32_t> relocs{0x01C,0x028,0x030,0x054,0x06C};
      Builder f{data,relocs};
      f.put(0x01C,0x020); f.put(0x028,0x040); f.data[0x02F]=1; f.put(0x030,0x0A0);   // object, shape, its drawing
      f.put(0x040,9); f.put(0x044,2); f.put(0x048,1); f.put(0x04C,4); f.data[0x053]=12; f.put(0x054,0x0C0);
      f.put(0x058,10); f.put(0x05C,2); f.put(0x064,1); f.data[0x06B]=3; f.put(0x06C,0x0D0); f.put(0x070,0xFF);
      f.data[0x0A0]=0x90; f.data[0x0A2]=1; f.put_real(0x0C0,1); f.put_real(0x0C4,2); f.put_real(0x0C8,3); f.data[0x0D1]=64;
      const float c=std::cos(0.5f), s=std::sin(0.5f);
      const uint32_t moved=move_mesh(f,0x010,{c*4,-s,0,10, s*4,c,0,20, 0,0,1,30});   // 4 times as wide, turned, moved
      check(moved!=0,"a mesh with normals is moved");
      const uint32_t list=f.get(f.get(moved+12)+8), at=f.get(list+20), normal=f.get(list+44);
      auto near=[](float x,float y){ return std::fabs(x-y)<1e-4f; };
      check(near(f.real(at),c*4-s*2+10) && near(f.real(at+4),s*4+c*2+20) && near(f.real(at+8),33),"its position is the matrix's");
      check(near(f.real(normal),-s) && near(f.real(normal+4),c) && near(f.real(normal+8),0),"its normal stays square to the surface");
      check(f.real(0x0C0)==1 && f.data[0x0D1]==64,"the arrays it came from are not touched");
    }
    // A skin whose own collision has a floor the original does not (Melee 3D's rebuilt stages): its art
    // standing on that floor would show a platform nobody can stand on online.
    const auto extra=floor_stage(0.0f,true,40.0f,0.0f), art_high=floor_stage(0.0f,true,0.0f,40.0f);
    check(added_floors_undrawn(level,level,level,&why),"no floor of its own: nothing to judge");
    check(added_floors_undrawn(level,extra,level,&why),"a floor of its own with no art on it is not shown");
    check(!added_floors_undrawn(level,extra,art_high,&why) && why.find("platform of its own")!=std::string::npos,
          "art standing on a floor only the skin has is refused");
    check(added_floors_undrawn(level,floor_stage(0.0f,true,1.5f,0.0f),level,&why),
          "a floor within 2.5 units of the original's is the original's");
    // Collision cover: the skin's lines hold every original line (a rounded corner may move it 2.5 units).
    Archive o{level}, near_skin{floor_stage(0.0f,true,1.5f)}, far_skin{extra};
    check(o.parse() && near_skin.parse() && far_skin.parse(),"floor stages parse");
    check(graft_detail::collision_covers(o,o.roots.at("coll_data"),near_skin,near_skin.roots.at("coll_data")),
          "a line within 2.5 units covers the original's");
    check(!graft_detail::collision_covers(o,o.roots.at("coll_data"),far_skin,far_skin.roots.at("coll_data")),
          "a line 40 units away does not");
  }
  if(!failed) std::puts("stage gameplay safety tests passed");
  return failed?1:0;
}
