// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for the placer (tm::place).
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <set>

#include "core/rng.hpp"
#include "crules/engine.hpp"
#include "io/kicad/board_editor.hpp"
#include "io/kicad/board_reader.hpp"
#include "io/kicad/project_reader.hpp"
#include "place/anneal.hpp"
#include "place/closure.hpp"
#include "place/global.hpp"
#include "place/groups.hpp"
#include "place/legalize.hpp"
#include "place/lower_bound.hpp"
#include "place/place_advice.hpp"
#include "place/placer.hpp"
#include "place/routable.hpp"
#include "place/tidy.hpp"
#include "place/wirelength.hpp"

using namespace tmk;
using namespace tmk::place;

namespace {

constexpr Coord MM = 1'000'000;

// A synthetic board: rectangular outline [0, w] x [0, h].
Problem board(Coord w, Coord h) {
  Problem p;
  p.outline = {{0, 0}, {w, 0}, {w, h}, {0, h}};
  p.edges.push_back(Shape::polyline({{0, 0}, {w, 0}, {w, h}, {0, h}, {0, 0}}, 0));
  p.region = Box{0, 0, w, h};
  p.clearance = 250'000;
  p.max_need = 200'000;
  // A fixed copper text block in one corner.
  p.fixed_copper.push_back(CopperShape{Shape::polygon({{MM, MM}, {3 * MM, MM}, {3 * MM, 2 * MM}, {MM, 2 * MM}}), 1, 0, 200'000});
  return p;
}

// Adds a part with a rectangular courtyard (half sizes hx, hy around the origin) and pins at `offs`.
int add_part(Problem& p, Point pos, Coord hx, Coord hy, const std::vector<Point>& offs, bool movable, int side = 0) {
  Part pt;
  pt.fp = static_cast<int>(p.parts.size());
  pt.ref = "U" + std::to_string(p.parts.size());
  pt.lib_id = "lib:" + std::to_string(hx) + "x" + std::to_string(hy);
  pt.movable = movable;
  pt.side = side;
  pt.pos0 = pos;
  pt.pad_count = static_cast<int>(offs.size());
  pt.shape_key = std::hash<std::string>{}(pt.lib_id) * 31u + static_cast<std::uint64_t>(side);
  for (int r = 0; r < 4; ++r) {
    std::vector<Point> c = {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
    for (auto& q : c) q = rot90(q, r);
    auto& g = pt.geom[z(r)];
    g.cy[z(side)].push_back(Shape::polygon(c, 0));
    g.body = g.cy[z(side)].back().box;
    g.edge_box = g.body;
    for (const auto& o : offs) {
      g.pads.push_back(Shape::point(rot90(o, r), 100'000));
      g.edge_box.add(g.pads.back().box);
      g.copper.push_back(CopperShape{g.pads.back(), 1, 0, 200'000});  // no net: clearance to every other pad
      g.copper_box.add(g.pads.back().box);
    }
    g.body.add(g.copper_box);
  }
  pt.area = (2 * hx + p.clearance) * (2 * hy + p.clearance);
  p.parts.push_back(pt);
  return static_cast<int>(p.parts.size()) - 1;
}

// Connects (part, pin offset index) pairs into a net.
void add_net(Problem& p, const std::vector<std::pair<int, Point>>& pins, int weight = kSignalWeight) {
  PNet n;
  n.name = "N" + std::to_string(p.nets.size());
  n.weight = weight;
  n.signal = weight == kSignalWeight;
  const int ni = static_cast<int>(p.nets.size());
  for (const auto& [part, off] : pins) {
    Pin q;
    q.part = part;
    q.net = ni;
    for (int r = 0; r < 4; ++r) q.off[z(r)] = rot90(off, r);
    n.pins.push_back(static_cast<int>(p.pins.size()));
    p.parts[z(part)].pins.push_back(static_cast<int>(p.pins.size()));
    p.pins.push_back(q);
  }
  p.nets.push_back(n);
}

// A random synthetic problem: n movable two-pin parts plus 4 fixed anchors, random nets.
Problem random_problem(int n, std::uint64_t seed, Coord size = 40 * MM) {
  Problem p = board(size, size);
  const RngStream rng(seed, 1, 0);
  std::uint64_t k = 0;
  auto u = [&] { return rng.uniform(k++); };
  const Point anchors[4] = {{2 * MM, 2 * MM}, {size - 2 * MM, 2 * MM}, {size - 2 * MM, size - 2 * MM}, {2 * MM, size - 2 * MM}};
  for (const auto& a : anchors) add_part(p, a, 1 * MM, 1 * MM, {{0, 0}}, false);
  for (int i = 0; i < n; ++i) {
    const Coord hx = static_cast<Coord>(0.5e6 + u() * 1.5e6), hy = static_cast<Coord>(0.4e6 + u() * 0.8e6);
    const Point pos{static_cast<Coord>((0.1 + 0.8 * u()) * static_cast<double>(size)), static_cast<Coord>((0.1 + 0.8 * u()) * static_cast<double>(size))};
    add_part(p, pos, hx, hy, {{-hx / 2, 0}, {hx / 2, 0}}, true);
  }
  const int parts = static_cast<int>(p.parts.size());
  for (int e = 0; e < n + 4; ++e) {
    std::vector<std::pair<int, Point>> pins;
    const int deg = 2 + static_cast<int>(u() * 3);
    for (int d = 0; d < deg; ++d) {
      const int part = static_cast<int>(u() * parts) % parts;
      const Part& pt = p.parts[z(part)];
      const Point off = pt.movable ? Point{(u() < 0.5 ? -1 : 1) * (pt.geom[0].cy[0].front().box.x1 / 2), 0} : Point{0, 0};
      pins.emplace_back(part, off);
    }
    add_net(p, pins, e % 7 == 0 ? kPowerWeight : kSignalWeight);
  }
  return p;
}

}  // namespace

TEST_CASE("rot90 matches KiCad rotation", "[place]") {
  const Point q{3, -7};
  for (int r = 0; r < 4; ++r) CHECK(rot90(q, r) == geom::rotate(q, 90.0 * r));
}

TEST_CASE("convex hull", "[place]") {
  const auto h = convex_hull({{0, 0}, {10, 0}, {10, 10}, {0, 10}, {5, 5}, {5, 0}, {0, 0}});
  CHECK(h.size() == 4);
}

// M24: a cross-shaped courtyard (a QFP's notched outline) drawn as twelve lines in shuffled order and directions is one outline that keeps
// its corners free; an outline with a gap is not one (KiCad: malformed courtyard).
TEST_CASE("courtyard outlines: chained lines keep a cross shape's corners", "[place]") {
  const std::vector<Point> cross{{2, 0}, {8, 0}, {8, 2}, {10, 2}, {10, 8}, {8, 8}, {8, 10}, {2, 10}, {2, 8}, {0, 8}, {0, 2}, {2, 2}};
  std::vector<model::Graphic> g(cross.size());
  for (std::size_t i = 0; i < cross.size(); ++i) {
    g[i].kind = model::Graphic::Kind::Line;
    g[i].layer = "F.CrtYd";
    const Point c = cross[i], d = cross[(i + 1) % cross.size()];
    const Point a{c.x * 1'000'000, c.y * 1'000'000}, b{d.x * 1'000'000, d.y * 1'000'000};
    g[i].a = i % 2 ? b : a;  // every other line drawn backwards
    g[i].b = i % 2 ? a : b;
  }
  std::vector<const model::Graphic*> gs;
  for (std::size_t i : {3u, 0u, 7u, 11u, 1u, 5u, 9u, 2u, 6u, 10u, 4u, 8u}) gs.push_back(&g[i]);
  const auto loops = courtyard_outlines(gs);
  REQUIRE(loops.size() == 1);
  CHECK(loops[0].size() == 12);
  CHECK_FALSE(geom::point_in_polygon(Point{1'000'000, 1'000'000}, loops[0]));  // a corner notch is free
  CHECK(geom::point_in_polygon(Point{5'000'000, 5'000'000}, loops[0]));
  g[4].b = g[4].b + Point{100'000, 0};  // a 0.1 mm gap
  CHECK(courtyard_outlines(gs).empty());
}

TEST_CASE("power-like net names", "[place]") {
  for (const char* s : {"GND", "/power/GNDA", "+3V3", "+5V", "VCC", "VBUS", "3V3", "12V", "-12V", "AGND"}) CHECK(power_like_name(s));
  for (const char* s : {"SDA", "/MCU/PA3", "Net-(R1-Pad2)", "VSYNC_IN", "RESET"}) CHECK_FALSE(power_like_name(s));
}

TEST_CASE("ground-like net names", "[place]") {
  for (const char* s : {"GND", "/power/GNDA", "AGND", "VSS", "0V"}) CHECK(ground_like_name(s));
  for (const char* s : {"+3V3", "VCC", "VBUS", "SDA"}) CHECK_FALSE(ground_like_name(s));
}

TEST_CASE("translated closer() agrees with geom::closer_than", "[place]") {
  const RngStream rng(5, 2, 0);
  std::uint64_t k = 0;
  auto u = [&] { return rng.uniform(k++); };
  for (int it = 0; it < 3000; ++it) {
    std::vector<Point> a, b;
    for (int i = 0; i < 4; ++i) a.push_back({static_cast<Coord>(u() * 4e6), static_cast<Coord>(u() * 4e6)});
    a = place::convex_hull(a);
    if (a.size() < 3) continue;
    b = {{0, 0}, {1'000'000, 0}, {1'000'000, 500'000}, {0, 500'000}};
    const Shape sa = Shape::polygon(a), sb = Shape::polygon(b);
    const Point da{static_cast<Coord>(u() * 2e6), static_cast<Coord>(u() * 2e6)}, db{static_cast<Coord>(u() * 4e6), static_cast<Coord>(u() * 4e6)};
    const Coord c = static_cast<Coord>(u() * 5e5) + 1;
    CHECK(closer(sa, da, sb, db, c) == geom::closer_than(translated(sa, da), translated(sb, db), c));
  }
}

TEST_CASE("min-cost flow on a small graph", "[place]") {
  MinCostFlow g(4);
  g.add_arc(0, 1, 1, 2);
  g.add_arc(0, 2, 5, 2);
  g.add_arc(1, 3, 1, 1);
  g.add_arc(1, 2, -1, 5);
  g.add_arc(2, 3, 2, 5);
  const auto [flow, cost] = g.solve(0, 3, 4);
  CHECK(flow == 4);
  // Two units via 0-1 (one to 3 directly: 2, one via 2: 1-1+2=2), two via 0-2-3: 7 each.
  CHECK(cost == 2 + 2 + 7 + 7);
}

TEST_CASE("HPWL lower bound is exact on a chain and bounds random placements", "[place]") {
  Problem p = board(20 * MM, 20 * MM);
  const int a = add_part(p, {2 * MM, 10 * MM}, MM / 2, MM / 2, {{0, 0}}, false);
  const int b = add_part(p, {12 * MM, 10 * MM}, MM / 2, MM / 2, {{0, 0}}, false);
  const int m = add_part(p, {5 * MM, 3 * MM}, 2 * MM, MM / 2, {{-MM, 0}, {MM, 0}}, true);
  add_net(p, {{a, {0, 0}}, {m, {-MM, 0}}});
  add_net(p, {{m, {MM, 0}}, {b, {0, 0}}});
  Placement pl = Placement::initial(p);
  // The part spans 2 mm of the 10 mm gap: minimum 8 mm (x) + 0 (y), weight 10.
  CHECK(hpwl_lower_bound(p, pl, RotationModel::Fixed) == 8 * MM * kSignalWeight);
  // Any rotation: the bound may only be weaker.
  CHECK(hpwl_lower_bound(p, pl, RotationModel::Any) <= 8 * MM * kSignalWeight);
  // The B2B quadratic optimum reaches it here.
  quadratic_place(p, pl, 8);
  CHECK(std::llabs(weighted_hpwl(p, pl) - 8 * MM * kSignalWeight) < 10'000);

  for (std::uint64_t s = 1; s <= 5; ++s) {
    Problem q = random_problem(25, s);
    Placement ql = Placement::initial(q);
    const auto lb_any = hpwl_lower_bound(q, ql, RotationModel::Any);
    const auto lb_fix = hpwl_lower_bound(q, ql, RotationModel::Fixed);
    CHECK(lb_any <= lb_fix);
    CHECK(lb_fix <= weighted_hpwl(q, ql));
    quadratic_place(q, ql, 8);
    CHECK(lb_fix <= weighted_hpwl(q, ql));
    // Random rotations and positions never beat the any-rotation bound.
    const RngStream rng(s, 3, 0);
    for (std::size_t i = 0; i < q.parts.size(); ++i)
      if (q.parts[i].movable) ql.rot[i] = static_cast<std::uint8_t>(rng.u64(i) & 3);
    CHECK(lb_any <= weighted_hpwl(q, ql));
  }
}

TEST_CASE("raster fast path is conservative (raster free implies exactly legal)", "[place]") {
  Problem p = random_problem(60, 11, 30 * MM);
  Placement pl = Placement::initial(p);
  // Insert half the parts, then probe random candidate positions for the others.
  Legality L(p);
  Raster R(p, 50'000);
  for (std::size_t i = 0; i < p.parts.size(); i += 2) {
    L.insert(static_cast<int>(i), pl.pos[i], pl.rot[i]);
    R.add(static_cast<int>(i), pl.pos[i], pl.rot[i], +1);
  }
  const RngStream rng(3, 4, 0);
  std::uint64_t k = 0;
  int free_count = 0;
  for (int it = 0; it < 20000; ++it) {
    const int part = 1 + 2 * static_cast<int>(rng.u64(k++) % (p.parts.size() / 2));
    if (z(part) >= p.parts.size()) continue;
    const Point q{static_cast<Coord>(rng.uniform(k++) * 30e6), static_cast<Coord>(rng.uniform(k++) * 30e6)};
    const int r = static_cast<int>(rng.u64(k++) & 3);
    const bool f = R.free(part, q, r);
    REQUIRE(f == R.free_reference(part, q, r));  // summed-area tables agree with the cell scan
    if (f) {
      ++free_count;
      REQUIRE(L.legal(part, q, r));
    }
  }
  CHECK(free_count > 100);
}

TEST_CASE("legalisation removes every overlap", "[place]") {
  for (std::uint64_t s = 1; s <= 3; ++s) {
    Problem p = random_problem(80, s, 40 * MM);
    Placement pl = Placement::initial(p);
    const Violations v0 = check_all(p, pl);
    CHECK(v0.overlaps > 0);  // random placement is illegal
    const LegaliseStats st = legalise(p, pl, false);
    CHECK(st.failed == 0);
    const Violations v = check_all(p, pl);
    CHECK(v.overlaps == 0);
    CHECK(v.outside == 0);
  }
}

TEST_CASE("recording a placement never changes it", "[place]") {
  Problem p = random_problem(40, 23, 32 * MM);
  for (const bool tempering : {false, true}) {
    PlaceOptions o;
    o.threads = 3;
    o.runs = 3;
    o.effort = 0.5;
    o.tempering = tempering;
    Placement a = Placement::initial(p), b = Placement::initial(p);
    tmk::place::place(p, a, o);
    std::vector<std::string> stages;
    Placement last;
    o.trace = [&](const std::string& st, const Placement& x, double) {
      stages.push_back(st);
      last = x;
    };
    tmk::place::place(p, b, o);
    CHECK(a.pos == b.pos);
    CHECK(a.rot == b.rot);
    REQUIRE(!stages.empty());
    CHECK(stages.front() == "input");
    CHECK(stages.back() == "placed");
    CHECK(std::count(stages.begin(), stages.end(), "annealing") > 10);
    CHECK(last.pos == b.pos);
  }
}

TEST_CASE("full pipeline: legal, deterministic, incremental cost exact", "[place]") {
  Problem p = random_problem(50, 21, 35 * MM);
  PlaceOptions o;
  o.threads = 4;
  o.runs = 4;
  o.effort = 0.5;
  Placement a = Placement::initial(p), b = Placement::initial(p);
  const PlaceReport ra = tmk::place::place(p, a, o);
  const PlaceReport rb = tmk::place::place(p, b, o);
  CHECK(ra.legal);
  CHECK(ra.after.overlaps == 0);
  CHECK(a.pos == b.pos);
  CHECK(a.rot == b.rot);
  // The annealer's incrementally tracked best cost equals the cost recomputed from scratch.
  CHECK(ra.anneal.cost == anneal_cost(p, a, o.alpha_cross_mm));
  CHECK(ra.after.whpwl >= ra.lb_any_rot);
  // Different thread counts give the same answer (budgets are in moves, runs are independent).
  o.threads = 1;
  Placement c = Placement::initial(p);
  tmk::place::place(p, c, o);
  CHECK(a.pos == c.pos);
  // Refine never makes the annealing cost worse than its legal start.
  o.mode = "refine";
  Placement d = a;
  const PlaceReport rd = tmk::place::place(p, d, o);
  CHECK(rd.legal);
  CHECK(anneal_cost(p, d, o.alpha_cross_mm) <= anneal_cost(p, a, o.alpha_cross_mm));
}

TEST_CASE("rotation descent is monotone", "[place]") {
  Problem p = random_problem(40, 8);
  Placement pl = Placement::initial(p);
  const auto before = weighted_hpwl(p, pl);
  optimise_rotations(p, pl);
  CHECK(weighted_hpwl(p, pl) <= before);
}

TEST_CASE("extraction from a KiCad board", "[place][fixture]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/1Bitsy_1bitsy/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  const Problem p = extract(lb.board, rules, path);
  CHECK(!p.outline.empty());
  CHECK(p.movable_count() > 10);
  CHECK(!p.nets.empty());
  for (const auto& pt : p.parts) CHECK((!pt.geom[0].cy[0].empty() || !pt.geom[0].cy[1].empty()));
  // Pins at rotation 0 reproduce the absolute pad positions.
  for (const auto& q : p.pins) {
    const Point abs = p.parts[z(q.part)].pos0 + q.off[0];
    bool found = false;
    for (int pi : lb.board.footprints[z(p.parts[z(q.part)].fp)].pads) found |= lb.board.pads[z(pi)].pos == abs;
    CHECK(found);
  }
  // The human placement is a valid input: the bound is below its HPWL.
  const Placement pl = Placement::initial(p);
  CHECK(hpwl_lower_bound(p, pl, RotationModel::Fixed) <= weighted_hpwl(p, pl));
}

TEST_CASE("parts dropped beside the board are placed; parts overhanging the edge stay", "[place]") {
  // R1 on the 20 x 10 mm board, R2/R3 beside it, R4 straddling the right edge.
  auto fp = [](const char* ref, double x, double y) {
    return std::string("  (footprint \"R\" (layer \"F.Cu\") (at ") + std::to_string(x) + " " + std::to_string(y) + ")\n" +
           "    (property \"Reference\" \"" + ref + "\" (at 0 0) (layer \"F.SilkS\"))\n" +
           "    (pad \"1\" smd rect (at -1 0) (size 1 1) (layers \"F.Cu\") (net 1 \"A\"))\n" +
           "    (pad \"2\" smd rect (at 1 0) (size 1 1) (layers \"F.Cu\") (net 2 \"B\"))\n  )\n";
  };
  const std::string text = "(kicad_pcb (version 20240108) (generator \"pcbnew\")\n"
                           "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal) (37 \"F.SilkS\" user) (44 \"Edge.Cuts\" user))\n"
                           "  (net 0 \"\") (net 1 \"A\") (net 2 \"B\")\n" +
                           fp("R1", 5, 5) + fp("R2", 40, 5) + fp("R3", 60, 20) + fp("R4", 21, 5) +
                           "  (gr_rect (start 0 0) (end 20 10) (layer \"Edge.Cuts\") (stroke (width 0.1) (type solid)))\n)\n";
  const auto dir = std::filesystem::temp_directory_path() / ("tmk_place_offboard_" + std::to_string(::getpid()));  // per process
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const std::string path = (dir / "b.kicad_pcb").string();
  {
    std::ofstream(path) << text;
  }
  const auto lb = io::read_board_file(path);
  const Problem p = extract(lb.board, io::read_design_rules(path), path);
  std::filesystem::remove_all(dir);
  // Off-board pads must not prevent accepting the Edge.Cuts loop.
  REQUIRE(!p.outline.empty());
  auto part = [&](const char* ref) -> const Part& {
    for (const auto& pt : p.parts)
      if (pt.ref == ref) return pt;
    FAIL("no part " << ref);
    return p.parts.front();
  };
  CHECK(part("R1").movable);
  CHECK(part("R2").movable);
  CHECK(part("R3").movable);
  CHECK_FALSE(part("R4").movable);
  CHECK(part("R4").fixed_reason == "overhangs the board edge in the input");
  Placement pl = Placement::initial(p);
  PlaceOptions o;
  o.mode = "full";
  o.runs = 2;
  o.threads = 2;
  o.effort = 0.5;
  const PlaceReport r = tmk::place::place(p, pl, o);
  CHECK(r.legal);
  CHECK(r.legalise_failed == 0);
  for (std::size_t i = 0; i < p.parts.size(); ++i) {
    if (!p.parts[i].movable) continue;
    const Box& body = p.parts[i].geom[pl.rot[i]].body;
    const Point q = pl.pos[i];
    CHECK(q.x + body.x0 >= 0);
    CHECK(q.x + body.x1 <= 20 * MM);
    CHECK(q.y + body.y0 >= 0);
    CHECK(q.y + body.y1 <= 10 * MM);
  }
}

TEST_CASE("decoupling capacitors are tied to an IC supply pin, objective only", "[place][fixture]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/ChirpHardware_chirp/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  const Problem on = extract(lb.board, rules, path);
  ExtractOptions eo;
  eo.decap_affinity = false;
  const Problem off = extract(lb.board, rules, path, eo);
  int tied = 0;
  for (const auto& n : on.nets) {
    if (!n.affinity) continue;
    ++tied;
    REQUIRE(n.pins.size() == 2);
    CHECK_FALSE(n.signal);
    CHECK(n.weight == kSignalWeight);
    CHECK(on.parts[z(on.pins[z(n.pins[0])].part)].ref.starts_with("C"));
    const std::string ic = on.parts[z(on.pins[z(n.pins[1])].part)].ref;
    CHECK((ic.starts_with("U") || ic.starts_with("IC")));
  }
  CHECK(tied > 0);
  CHECK(on.nets.size() == off.nets.size() + static_cast<std::size_t>(tied));
  // Reported wirelength ignores the pseudo-nets; the objective includes them.
  const Placement a = Placement::initial(on), b = Placement::initial(off);
  CHECK(total_hpwl(on, a) == total_hpwl(off, b));
  CHECK(weighted_hpwl(on, a) > weighted_hpwl(off, b));
  CHECK(count_crossings(on, a) == count_crossings(off, b));
}

TEST_CASE("D171: decoupling ties spread only for unplaced caps; the standoff target is outside the IC", "[place][fixture]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/ice40_stm32_fsmc_test_pcb_fsmc_ice40/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  // (cap part, IC part, IC-side offset) of every decoupling tie.
  auto ties = [](const Problem& p) {
    std::vector<std::tuple<int, int, Point>> v;
    for (const auto& n : p.nets)
      if (n.affinity && n.name.starts_with("~decap ")) {
        const Pin& a = p.pins[z(n.pins[0])];
        const Pin& c = p.pins[z(n.pins[1])];
        v.emplace_back(a.part, c.part, c.off[0]);
      }
    return v;
  };
  ExtractOptions on, off;
  CHECK_FALSE(off.decap_spread);  // off by default
  on.decap_spread = true;
  on.decap_standoff = 0;
  // A real placement: the caps are on the board, so nothing changes.
  CHECK(ties(extract(lb.board, rules, path, on)) == ties(extract(lb.board, rules, path, off)));
  // From scratch: the ties are spread, over more distinct IC pins than nearest-pin gives.
  on.scratch = off.scratch = true;
  const Problem ps = extract(lb.board, rules, path, on), pn = extract(lb.board, rules, path, off);
  const auto ts = ties(ps), tn = ties(pn);
  REQUIRE(ts.size() == tn.size());
  REQUIRE(!ts.empty());
  auto distinct = [](const std::vector<std::tuple<int, int, Point>>& v) {
    std::set<std::pair<int, std::pair<Coord, Coord>>> s;
    for (const auto& [c, ic, o] : v) s.insert({ic, {o.x, o.y}});
    return s.size();
  };
  CHECK(distinct(ts) >= distinct(tn));
  // With a standoff, a tie to an IC of 48+ pads ends that far outside the IC's body on one axis, inside its span on the other.
  ExtractOptions so = on;
  so.decap_standoff = 2 * MM;
  // Off (the default) is the old behaviour whatever the standoff.
  ExtractOptions off_so = off;
  off_so.decap_standoff = 2 * MM;
  CHECK(ties(extract(lb.board, rules, path, off_so)) == tn);
  const Problem pso = extract(lb.board, rules, path, so);
  int big = 0;
  for (const auto& [c, ic, o] : ties(pso)) {
    const Part& pt = pso.parts[z(ic)];
    if (static_cast<int>(lb.board.footprints[z(pt.fp)].pads.size()) < kDecapStandoffPins) continue;
    ++big;
    const Box& bx = pt.geom[0].body;
    const bool on_x = o.x == bx.x1 + 2 * MM || o.x == bx.x0 - 2 * MM;
    const bool on_y = o.y == bx.y1 + 2 * MM || o.y == bx.y0 - 2 * MM;
    CHECK(on_x != on_y);
    if (on_x) CHECK((o.y >= bx.y0 && o.y <= bx.y1));
    if (on_y) CHECK((o.x >= bx.x0 && o.x <= bx.x1));
  }
  CHECK(big > 0);
}

TEST_CASE("component-rule proximity pseudo-nets are objective only and skip D25-tied parts", "[place][fixture][crules]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/1Bitsy_1bitsy/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  const auto& cat = crules::builtin_catalogue();
  const auto det = crules::detect(lb.board, cat);
  ExtractOptions eo;
  for (const auto& a : crules::placement_affinities(lb.board, cat, det, crules::Mode::Soft)) eo.affinities.push_back({a.pad_a, a.pad_b, a.weight, a.name});
  REQUIRE(!eo.affinities.empty());
  const Problem off = extract(lb.board, rules, path);
  const Problem on = extract(lb.board, rules, path, eo);
  int extra = 0, xtal = 0;
  for (std::size_t n = off.nets.size(); n < on.nets.size(); ++n) {
    const auto& net = on.nets[n];
    REQUIRE(net.affinity);
    CHECK_FALSE(net.signal);
    REQUIRE(net.pins.size() == 2);
    CHECK(on.pins[z(net.pins[0])].part != on.pins[z(net.pins[1])].part);
    // No part D25 already tied is pulled again.
    const std::string& sat = on.parts[z(on.pins[z(net.pins[0])].part)].ref;
    for (const auto& m : off.nets)
      if (m.affinity) CHECK(off.parts[z(off.pins[z(m.pins[0])].part)].ref != sat);
    xtal += net.name.starts_with("~XTAL-") ? 1 : 0;
    ++extra;
  }
  CHECK(extra > 0);
  CHECK(xtal > 0);
  CHECK(extra <= static_cast<int>(eo.affinities.size()));
  const Placement a = Placement::initial(on), b = Placement::initial(off);
  CHECK(total_hpwl(on, a) == total_hpwl(off, b));
  CHECK(count_crossings(on, a) == count_crossings(off, b));
  CHECK(weighted_hpwl(on, a) > weighted_hpwl(off, b));
}

// ---- Connector edge pulls (doc 15 CONN-01, --edge-attraction) ---------------------------------------------------

namespace {

// One-pin pseudo-net from a pin at `off` of `part` to the vertical line x = ax (or horizontal y = ay).
void add_pull(Problem& p, int part, Point off, bool vertical, Coord at, int weight) {
  add_net(p, {{part, off}}, weight);
  PNet& n = p.nets.back();
  n.name = "~pull " + std::to_string(part);
  n.signal = false;
  n.affinity = true;
  if (vertical) n.has_ax = true, n.ax = at;
  else n.has_ay = true, n.ay = at;
}

}  // namespace

TEST_CASE("edge pulls: one-pin anchored nets, exact incremental cost, objective only", "[place][crules]") {
  const Problem base = random_problem(40, 77, 35 * MM);
  Problem p = base;
  std::vector<int> pulled;
  for (std::size_t i = 0; i < p.parts.size() && pulled.size() < 6; ++i)
    if (p.parts[i].movable) pulled.push_back(static_cast<int>(i));
  for (std::size_t k = 0; k < pulled.size(); ++k)  // alternate left edge (x = 0) and top edge (y = 0)
    add_pull(p, pulled[k], {0, 0}, k % 2 == 0, 0, 4 * kSignalWeight);
  // HPWL of a pull = distance of the pin to the line on its axis.
  const Placement s = Placement::initial(p);
  for (std::size_t k = 0; k < pulled.size(); ++k) {
    const int n = static_cast<int>(base.nets.size() + k);
    const Point at = s.pin(p, p.nets[z(n)].pins[0]);
    CHECK(net_hpwl(p, s, n) == (k % 2 == 0 ? at.x : at.y));
  }
  // Reported wirelength and crossings ignore the pulls; the objective counts them.
  CHECK(total_hpwl(p, s) == total_hpwl(base, Placement::initial(base)));
  CHECK(count_crossings(p, s) == count_crossings(base, Placement::initial(base)));
  CHECK(weighted_hpwl(p, s) > weighted_hpwl(base, Placement::initial(base)));
  // The annealer's incremental cost stays exact (independent runs, tempering, LNS) and the result is deterministic.
  PlaceOptions o;
  o.threads = 2;
  o.runs = 2;
  o.effort = 0.5;
  Placement a = Placement::initial(p), b = Placement::initial(p);
  const PlaceReport ra = tmk::place::place(p, a, o);
  tmk::place::place(p, b, o);
  CHECK(ra.legal);
  CHECK(a.pos == b.pos);
  CHECK(ra.anneal.cost == anneal_cost(p, a, o.alpha_cross_mm));
  o.tempering = true;  // (lns_polish runs after the annealer and is checked through lns_improve below)
  Placement t = Placement::initial(p);
  const PlaceReport rt = tmk::place::place(p, t, o);
  CHECK(rt.anneal.cost == anneal_cost(p, t, o.alpha_cross_mm));
  Placement start = Placement::initial(p);
  legalise(p, start, false);
  AnnealOptions ao;
  ao.lns_window = 6;
  ao.exact_window = 3;
  const LnsResult r = lns_improve(p, start, ao, 40);
  CHECK(r.cost_before == anneal_cost(p, start, ao.alpha_cross_mm));
  CHECK(r.cost_after == anneal_cost(p, r.pl, ao.alpha_cross_mm));
  CHECK(r.cost_after <= r.cost_before);
  // The pulls work: the pulled parts end up closer to their edges than without them.
  Placement free_pl = Placement::initial(base);
  o.tempering = false;
  tmk::place::place(base, free_pl, o);
  Coord with = 0, without = 0;
  for (std::size_t k = 0; k < pulled.size(); ++k) {
    with += k % 2 == 0 ? a.pos[z(pulled[k])].x : a.pos[z(pulled[k])].y;
    without += k % 2 == 0 ? free_pl.pos[z(pulled[k])].x : free_pl.pos[z(pulled[k])].y;
  }
  CHECK(with < without);
  // The HPWL lower bound ignores the pulls, so it stays a lower bound of the objective.
  CHECK(ra.after.whpwl >= ra.lb_any_rot);
}

TEST_CASE("edge pulls from component rules: movable connectors only, objective only", "[place][fixture][crules]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/1Bitsy_1bitsy/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  const auto& cat = crules::builtin_catalogue();
  const auto det = crules::detect(lb.board, cat);
  CHECK(crules::edge_attractions(lb.board, cat, det, crules::Mode::Report).empty());
  const auto pulls = crules::edge_attractions(lb.board, cat, det, crules::Mode::Soft);
  REQUIRE(!pulls.empty());
  std::set<int> fps;
  for (const auto& e : pulls) {
    CHECK(fps.insert(e.footprint).second);  // once per footprint
    CHECK_FALSE(lb.board.footprints[z(e.footprint)].locked);
    CHECK(lb.board.footprints[z(e.footprint)].lib_id.find("Pin_Header") == std::string::npos);
    CHECK_FALSE(e.body.empty());
  }
  ExtractOptions eo;
  eo.fix_edge_connectors = false;  // make every connector movable so pulls are added
  for (const auto& e : pulls) eo.edge_pulls.push_back({e.footprint, e.body, e.weight, e.name});
  ExtractOptions plain;
  plain.fix_edge_connectors = false;
  const Problem off = extract(lb.board, rules, path, plain);
  const Problem on = extract(lb.board, rules, path, eo);
  int added = 0;
  for (std::size_t n = off.nets.size(); n < on.nets.size(); ++n) {
    const auto& net = on.nets[n];
    CHECK(net.affinity);
    CHECK_FALSE(net.signal);
    CHECK(net.pins.size() == 1);
    CHECK(net.has_ax != net.has_ay);
    CHECK(on.parts[z(on.pins[z(net.pins[0])].part)].movable);
    ++added;
  }
  CHECK(added > 0);
  CHECK(added <= static_cast<int>(pulls.size()));
  const Placement a = Placement::initial(on), b = Placement::initial(off);
  CHECK(total_hpwl(on, a) == total_hpwl(off, b));
  CHECK(count_crossings(on, a) == count_crossings(off, b));
}

// ---- M8: routability term, parallel tempering, LNS, exact windows, ECO, routability loop -----------------------

namespace {

bool all_legal(const Problem& p, const Placement& pl) {
  const Violations v = check_all(p, pl);
  return v.overlaps == 0 && v.outside == 0;
}

// A legal start: the random problem legalised.
Placement legal_start(const Problem& p) {
  Placement pl = Placement::initial(p);
  legalise(p, pl, false);
  return pl;
}

// A synthetic router: each net is one connection, routed when its HPWL is at most `limit`.
RouteFn fake_router(const Problem& p, Coord limit, int* calls = nullptr) {
  return [&p, limit, calls](const Placement& pl) {
    if (calls) ++*calls;
    RouteEval e;
    e.ok = true;
    for (std::size_t n = 0; n < p.nets.size(); ++n) {
      if (p.nets[n].pins.size() < 2) continue;
      ++e.connections;
      if (net_hpwl(p, pl, static_cast<int>(n)) <= limit) {
        ++e.routed;
        continue;
      }
      RouteEval::Failure f;
      f.net = p.nets[n].name;
      f.part_a = p.pins[z(p.nets[n].pins[0])].part;
      f.part_b = p.pins[z(p.nets[n].pins[1])].part;
      f.a = pl.pin(p, p.nets[n].pins[0]);
      f.b = pl.pin(p, p.nets[n].pins[1]);
      e.failed.push_back(f);
    }
    return e;
  };
}

}  // namespace

TEST_CASE("RUDY map: capacity inside the outline, scaling, incremental demand equals the reference", "[place][m8]") {
  Problem p = random_problem(40, 31, 30 * MM);
  CongestionMap m = make_congestion_map(p);
  std::int64_t cap = 0;
  for (auto c : m.cap) cap += c;
  CHECK(cap > 0);
  const Placement pl = legal_start(p);
  const auto d = rudy_demand(p, pl, m);
  std::int64_t total = 0;
  for (auto v : d) total += v;
  CHECK(total > 0);
  // Shrinking capacity can only raise the overflow.
  const auto o0 = rudy_overflow(p, pl, m);
  scale_bins(m, {{15 * MM, 15 * MM}}, 5 * MM, 0.1);
  CHECK(rudy_overflow(p, pl, m) >= o0);
  // The annealer's incremental cost with the routability term equals the from-scratch cost.
  AnnealOptions o;
  o.runs = 2;
  o.threads = 2;
  o.effort = 0.3;
  o.refine = true;
  o.beta_congestion = 2.0;
  o.congestion = &m;
  const AnnealResult r = anneal(p, pl, o);
  CHECK(r.cost == anneal_cost(p, r.pl, o.alpha_cross_mm, o.beta_congestion, &m));
  CHECK(r.overflow == rudy_overflow(p, r.pl, m));
  CHECK(all_legal(p, r.pl));
}

TEST_CASE("parallel tempering: legal, exact cost, identical for any thread count", "[place][m8]") {
  Problem p = random_problem(45, 41, 35 * MM);
  const Placement start = legal_start(p);
  AnnealOptions o;
  o.runs = 4;
  o.effort = 0.2;
  o.tempering = true;
  o.lns_rate = 0.01;
  o.threads = 1;
  const AnnealResult a = anneal(p, start, o);
  o.threads = 4;
  const AnnealResult b = anneal(p, start, o);
  o.threads = 3;
  const AnnealResult c = anneal(p, start, o);
  o.threads = 16;  // more threads than replicas (clamped)
  const AnnealResult d = anneal(p, start, o);
  CHECK(a.pl.pos == d.pl.pos);
  // P2 (doc 14): fixed parts never move.
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (!p.parts[i].movable) CHECK(a.pl.pos[i] == start.pos[i]);
  CHECK(a.pl.pos == b.pl.pos);
  CHECK(a.pl.rot == b.pl.rot);
  CHECK(a.pl.pos == c.pl.pos);
  CHECK(a.cost == b.cost);
  CHECK(a.exchanges_tried > 0);
  CHECK(a.exchanges_accepted == b.exchanges_accepted);
  CHECK(a.lns_tried > 0);
  CHECK(all_legal(p, a.pl));
  CHECK(a.cost == anneal_cost(p, a.pl, o.alpha_cross_mm));
  CHECK(a.cost <= anneal_cost(p, start, o.alpha_cross_mm));
  // The whole pipeline with tempering is deterministic across thread counts too.
  PlaceOptions po;
  po.tempering = true;
  po.runs = 4;
  po.effort = 0.1;
  po.lns_polish = 20;
  po.threads = 1;
  Placement x = Placement::initial(p), y = Placement::initial(p);
  const PlaceReport rx = tmk::place::place(p, x, po);
  po.threads = 4;
  tmk::place::place(p, y, po);
  CHECK(rx.legal);
  CHECK(x.pos == y.pos);
  CHECK(x.rot == y.rot);
}

TEST_CASE("LNS never worsens the cost and keeps the placement legal", "[place][m8]") {
  for (std::uint64_t s = 1; s <= 3; ++s) {
    Problem p = random_problem(40, 50 + s, 30 * MM);
    const Placement start = legal_start(p);
    CongestionMap m = make_congestion_map(p);
    AnnealOptions o;
    o.seed = s;
    o.lns_window = 8;
    o.exact_window = 3;
    o.beta_congestion = s == 2 ? 1.0 : 0.0;
    o.congestion = &m;
    const LnsResult r = lns_improve(p, start, o, 60);
    CHECK(r.tried == 60);
    CHECK(r.cost_after <= r.cost_before);
    CHECK(r.cost_before == anneal_cost(p, start, o.alpha_cross_mm, o.beta_congestion, &m));
    CHECK(r.cost_after == anneal_cost(p, r.pl, o.alpha_cross_mm, o.beta_congestion, &m));
    CHECK(all_legal(p, r.pl));
    if (s == 1) CHECK(r.improved > 0);
    // Deterministic.
    const LnsResult r2 = lns_improve(p, start, o, 60);
    CHECK(r2.pl.pos == r.pl.pos);
  }
}

TEST_CASE("exact window: branch and bound equals full enumeration and never worsens", "[place][m8]") {
  Problem p = random_problem(30, 61, 25 * MM);
  const Placement start = legal_start(p);
  AnnealOptions o;
  int improved = 0;
  for (int seed_part = 4; seed_part < 34; seed_part += 6) {
    std::vector<int> w;
    for (int i = seed_part; i < seed_part + 4 && z(i) < p.parts.size(); ++i) w.push_back(i);
    Placement a = start, b = start;
    const WindowResult ra = solve_window(p, a, w, o, true);
    const WindowResult rb = solve_window(p, b, w, o, false);
    CHECK(ra.proven);
    CHECK(rb.proven);
    CHECK(ra.cost_after == rb.cost_after);  // the bound only prunes, it never changes the optimum
    CHECK(ra.leaves <= rb.leaves);
    CHECK(ra.cost_after <= ra.cost_before);
    CHECK(ra.cost_after == anneal_cost(p, a, o.alpha_cross_mm));
    CHECK(all_legal(p, a));
    // Parts outside the window do not move.
    for (std::size_t i = 0; i < p.parts.size(); ++i)
      if (std::find(w.begin(), w.end(), static_cast<int>(i)) == w.end()) CHECK(a.pos[i] == start.pos[i]);
    improved += ra.improved ? 1 : 0;
  }
  CHECK(improved > 0);
}

TEST_CASE("ECO: only improving moves, locked parts never move, legal", "[place][m8]") {
  Problem p = random_problem(35, 71, 30 * MM);
  Placement start = legal_start(p);
  // Lock a third of the movable parts (as a KiCad lock would).
  std::vector<int> locked;
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (p.parts[i].movable && i % 3 == 0) {
      p.parts[i].movable = false;
      locked.push_back(static_cast<int>(i));
    }
  int calls = 0;
  const RouteFn route = fake_router(p, 12 * MM, &calls);
  const RouteEval e0 = route(start);
  REQUIRE(e0.unrouted() > 0);
  EcoOptions o;
  o.rounds = 4;
  o.candidates = 6;
  const EcoResult r = eco_place(p, start, e0, o, route);
  CHECK(r.eval.unrouted() <= e0.unrouted());
  CHECK(r.committed == static_cast<int>(r.moves.size()));
  if (r.committed > 0) CHECK(r.eval.unrouted() < e0.unrouted());
  CHECK(r.routes <= o.rounds * o.candidates);
  for (int i : locked) {
    CHECK(r.pl.pos[z(i)] == start.pos[z(i)]);
    CHECK(r.pl.rot[z(i)] == start.rot[z(i)]);
  }
  CHECK(all_legal(p, r.pl));
  // The reported result is what the router says about the returned placement.
  CHECK(route(r.pl).unrouted() == r.eval.unrouted());
  // Deterministic.
  const EcoResult r2 = eco_place(p, start, e0, o, route);
  CHECK(r2.pl.pos == r.pl.pos);
  // P8 (doc 14): one round moves at most one part (two for a swap), and only a part near a failed connection.
  o.rounds = 1;
  const EcoResult r1 = eco_place(p, start, e0, o, route);
  std::vector<int> moved;
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (r1.pl.pos[i] != start.pos[i] || r1.pl.rot[i] != start.rot[i]) moved.push_back(static_cast<int>(i));
  CHECK(moved.size() <= 2);
  int near_count = 0;
  for (int i : moved) {
    bool near = false;
    const Box& g = p.parts[z(i)].geom[start.rot[z(i)]].body;
    const Box body{g.x0 + start.pos[z(i)].x, g.y0 + start.pos[z(i)].y, g.x1 + start.pos[z(i)].x, g.y1 + start.pos[z(i)].y};
    for (const auto& f : e0.failed) {
      Box fb;
      fb.add(f.a);
      fb.add(f.b);
      near |= f.part_a == i || f.part_b == i || fb.inflated(o.corridor).intersects(body);
    }
    near_count += near ? 1 : 0;
  }
  // A swap partner need not be near (it takes the near part's place); at least one moved part must be.
  if (!moved.empty()) CHECK(near_count >= 1);
}

TEST_CASE("P5: byte-identical board for 1, 3 and 16 threads (tempering + LNS + RUDY, refine)", "[place][m8][fixture]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/1Bitsy_1bitsy/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto rules = io::read_design_rules(path);
  std::vector<std::string> out;
  for (int threads : {1, 3, 16}) {
    auto lb = io::read_board_file(path);
    ExtractOptions eo;
    eo.default_clearance = 0;
    const Problem p = extract(lb.board, rules, path, eo);
    Placement pl = Placement::initial(p);
    PlaceOptions o;
    o.mode = "refine";
    o.runs = 4;
    o.threads = threads;
    o.effort = 0.3;
    o.tempering = true;
    o.lns_rate = 0.02;
    o.beta_congestion = 1.0;
    const PlaceReport r = tmk::place::place(p, pl, o);
    CHECK(r.legal);
    for (std::size_t i = 0; i < p.parts.size(); ++i)
      if (!p.parts[i].movable) CHECK((pl.pos[i] == p.parts[i].pos0 && pl.rot[i] == 0));  // P2
    io::BoardEditor ed(lb, 1);
    for (std::size_t i = 0; i < p.parts.size(); ++i)
      if (pl.pos[i] != p.parts[i].pos0 || pl.rot[i] != 0)
        ed.move_footprint(static_cast<std::size_t>(p.parts[i].fp), pl.pos[i], p.parts[i].angle0 + 90.0 * pl.rot[i]);
    out.push_back(ed.write());
  }
  CHECK(out[0] == out[1]);
  CHECK(out[0] == out[2]);
}

TEST_CASE("routability loop: never worse than its best seed, locked parts fixed", "[place][m8]") {
  Problem p = random_problem(30, 81, 30 * MM);
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (p.parts[i].movable && i % 4 == 0) p.parts[i].movable = false;
  const Placement start = legal_start(p);
  const RouteFn route = fake_router(p, 10 * MM);
  LoopOptions o;
  o.place.threads = 2;
  o.place.runs = 2;
  o.place.effort = 0.3;
  o.rounds = 2;
  o.eco_candidates = 3;
  std::vector<Candidate> seeds{{"input", start, {}, 0}};
  const LoopResult r = routability_loop(p, seeds, o, route);
  REQUIRE(!r.tried.empty());
  CHECK(r.best.eval.unrouted() <= r.tried.front().eval.unrouted());
  for (const auto& t : r.tried) CHECK(t.eval.ok);
  CHECK(all_legal(p, r.best.pl));
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (!p.parts[i].movable) CHECK(r.best.pl.pos[i] == start.pos[i]);
  CHECK(route(r.best.pl).unrouted() == r.best.eval.unrouted());
}

TEST_CASE("routability loop: with absolute seed legality illegal seeds are reference only unless the input is accepted as it is", "[place][m8]") {
  Problem p = random_problem(30, 83, 30 * MM);
  const Placement legal = legal_start(p);
  // Overlapping parts give the fake router the shortest wires.
  Placement piled = legal;
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (p.parts[i].movable) piled.pos[i] = Point{15 * MM, 15 * MM};
  REQUIRE(measure(p, piled).overlaps > 0);
  const RouteFn route = fake_router(p, 10 * MM);
  REQUIRE(route(piled).unrouted() < route(legal).unrouted());
  LoopOptions o;
  o.place.threads = 2;
  o.place.runs = 2;
  o.place.effort = 0.3;
  o.rounds = 1;
  o.eco_candidates = 2;
  {
    // Default: the input is compared as it is, conflicts and all, and wins on routing.
    const LoopResult r = routability_loop(p, {{"input", piled, {}, 0}, {"legal", legal, {}, 0}}, o, route);
    CHECK(r.tried.front().label == "input");
    CHECK_FALSE(r.tried.front().legal);
    CHECK(r.best.eval.unrouted() <= route(piled).unrouted());  // the incumbent started from the input, not from "legal"
    CHECK(r.best.eval.unrouted() < route(legal).unrouted());
  }
  o.absolute_seed_legality = true;  // --repair-input
  {
    const LoopResult r = routability_loop(p, {{"input", piled, {}, 0}, {"legal", legal, {}, 0}}, o, route);
    REQUIRE(r.tried.size() >= 2);
    CHECK_FALSE(r.tried.front().legal);
    CHECK(r.best.legal);
    CHECK(r.best.label != "input");
    CHECK(all_legal(p, r.best.pl));
  }
  {
    // With no legal seed, return the input without improving it.
    const LoopResult r = routability_loop(p, {{"input", piled, {}, 0}}, o, route);
    CHECK(r.best.label == "input");
    CHECK_FALSE(r.best.legal);
    CHECK(r.rounds == 0);
    CHECK(r.best.pl.pos == piled.pos);
  }
  {
    // The no-repair exception admits the first seed despite its conflicts.
    LoopOptions oa = o;
    oa.accept_first_seed_conflicts = true;
    const LoopResult r = routability_loop(p, {{"input", piled, {}, 0}, {"legal", legal, {}, 0}}, oa, route);
    CHECK(r.best.label == "input");
    CHECK_FALSE(r.best.legal);
  }
}

TEST_CASE("placement closure: only improving trials kept, locked parts fixed, legal, deterministic, learns", "[place][closure]") {
  Problem p = random_problem(30, 81, 30 * MM);
  std::vector<int> locked;
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (p.parts[i].movable && i % 4 == 0) {
      p.parts[i].movable = false;
      locked.push_back(static_cast<int>(i));
    }
  const Placement start = legal_start(p);
  int calls = 0;
  const RouteFn route = fake_router(p, 10 * MM, &calls);
  const RouteEval e0 = route(start);
  REQUIRE(e0.unrouted() > 0);
  ClosureOptions o;
  o.max_routes = 25;
  o.stall = 4;
  o.place.threads = 2;
  o.place.runs = 2;
  o.place.effort = 0.3;
  int radical_calls = 0;
  o.radical = [&](int k) -> std::optional<Placement> {  // a "whole-board placement": the start legalised again with another seed
    ++radical_calls;
    if (k >= 2) return std::nullopt;
    PlaceOptions po;
    po.mode = "refine";
    po.seed = 100 + static_cast<std::uint64_t>(k);
    po.threads = 2;
    po.runs = 2;
    po.effort = 0.3;
    Placement x = start;
    return tmk::place::place(p, x, po).legal ? x : Placement{};
  };
  calls = 0;
  const ClosureResult r = placement_closure(p, start, e0, o, route);
  CHECK(r.routes == calls);
  CHECK(r.routes <= o.max_routes);
  CHECK(r.eval.unrouted() <= e0.unrouted());
  CHECK(route(r.pl).unrouted() == r.eval.unrouted());  // the reported result is the router's on the returned placement
  CHECK(all_legal(p, r.pl));
  for (int i : locked) {
    CHECK(r.pl.pos[z(i)] == start.pos[z(i)]);
    CHECK(r.pl.rot[z(i)] == start.rot[z(i)]);
  }
  // Each kept trial strictly improves on the one before; statistics add up.
  int last = e0.unrouted(), pulls = 0, wins = 0;
  for (const auto& t : r.trials)
    if (t.accepted) {
      CHECK(t.after < t.before);
      CHECK(t.before == last);
      last = t.after;
    }
  CHECK(last == r.eval.unrouted());
  for (const auto& s : r.stats) {
    pulls += s.pulls;
    wins += s.wins;
  }
  CHECK(wins == r.accepted);
  CHECK(pulls >= r.routes);
  if (r.eval.unrouted() > 0) CHECK((r.stop == "route budget" || r.stop == "no candidates"));
  else CHECK(r.stop == "complete");
  // Deterministic.
  const ClosureResult r2 = placement_closure(p, start, e0, o, route);
  CHECK(r2.pl.pos == r.pl.pos);
  CHECK(r2.pl.rot == r.pl.rot);
  CHECK(r2.trials.size() == r.trials.size());
  // A complete input is returned as it is, without a route.
  RouteEval done = e0;
  done.routed = done.connections;
  done.failed.clear();
  calls = 0;
  CHECK(placement_closure(p, start, done, o, route).routes == 0);
  CHECK(calls == 0);
  // A learned prior that says only "rotate" pays steers the first trial there.
  ArmTable prior{};
  for (auto& a : prior) a = {50, 0};
  prior[kRotate] = {50, 40};
  o.prior = &prior;
  o.max_routes = 1;
  const ClosureResult r3 = placement_closure(p, start, e0, o, route);
  REQUIRE(r3.trials.size() == 1);
  CHECK(r3.trials[0].arm == kRotate);
}

TEST_CASE("placement closure: a start with overlaps gets no new one (a moved part must be conflict-free)", "[place][closure]") {
  Problem p = random_problem(30, 81, 30 * MM);
  Placement bad = legal_start(p);
  // Overlap pairs of movable parts, as hand placements often have in the placer's conservative model.
  int made = 0;
  for (std::size_t i = 0; i + 1 < p.parts.size() && made < 4; i += 2)
    if (p.parts[i].movable && p.parts[i + 1].movable) {
      bad.pos[i] = bad.pos[i + 1];
      ++made;
    }
  REQUIRE(measure(p, bad).overlaps > 0);
  const RouteFn route = fake_router(p, 10 * MM);
  const RouteEval e0 = route(bad);
  REQUIRE(e0.unrouted() > 0);
  ClosureOptions o;
  o.max_routes = 20;
  o.place.threads = 2;
  o.place.runs = 2;
  o.place.effort = 0.3;
  const ClosureResult r = placement_closure(p, bad, e0, o, route);
  const Metrics m = measure(p, r.pl, &bad);
  CHECK(m.new_overlaps == 0);
  CHECK(m.new_outside == 0);
}

TEST_CASE("placement closure: the stall rule escalates to a radical trial", "[place][closure]") {
  Problem p = random_problem(30, 81, 30 * MM);
  const Placement start = legal_start(p);
  // A router that never improves: every trial fails, so after `stall` trials a radical arm must be chosen.
  const RouteFn fixed = fake_router(p, 10 * MM);
  const RouteEval e0 = fixed(start);
  REQUIRE(e0.unrouted() > 0);
  const RouteFn never = [&](const Placement&) { return e0; };
  ClosureOptions o;
  o.max_routes = 6;
  o.stall = 3;
  o.radical = [&](int) -> std::optional<Placement> { return start; };
  const ClosureResult r = placement_closure(p, start, e0, o, never);
  REQUIRE(r.trials.size() >= 4);
  for (int i = 0; i < 3; ++i) CHECK_FALSE(r.trials[z(i)].forced);
  CHECK(r.trials[3].forced);
  CHECK((r.trials[3].arm == kWindow || r.trials[3].arm == kReplace));
  CHECK(r.accepted == 0);
  CHECK(r.pl.pos == start.pos);
}

TEST_CASE("minimal repair: only parts in a conflict move, and the result is legal", "[place][m8]") {
  Problem p = random_problem(30, 85, 30 * MM);
  const Placement legal = legal_start(p);
  // Drop two movable parts onto two others: four parts in conflict, the rest untouched.
  std::vector<int> mov;
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (p.parts[i].movable) mov.push_back(static_cast<int>(i));
  REQUIRE(mov.size() >= 4);
  Placement bad = legal;
  bad.pos[z(mov[0])] = legal.pos[z(mov[1])];
  bad.pos[z(mov[2])] = legal.pos[z(mov[3])];
  const Metrics before = measure(p, bad);
  REQUIRE(before.overlaps > 0);
  std::set<std::string> in_conflict;
  for (const auto& c : before.conflicts) {
    const auto slash = c.find('/');
    in_conflict.insert(c.substr(0, slash));
    in_conflict.insert(c.substr(slash + 1));
  }
  int moved = -1;
  const auto rep = repaired(p, bad, &moved);
  REQUIRE(rep.has_value());
  CHECK(all_legal(p, *rep));
  CHECK(moved >= 1);
  for (std::size_t i = 0; i < p.parts.size(); ++i)
    if (!in_conflict.count(p.parts[i].ref)) {
      CHECK(rep->pos[i] == bad.pos[i]);
      CHECK(rep->rot[i] == bad.rot[i]);
    }
  // Legal input needs no repair.
  const auto same = repaired(p, legal, &moved);
  REQUIRE(same.has_value());
  CHECK(same->pos == legal.pos);
  CHECK(moved == 0);
}

// ---- Side assignment (doc 04 §3 C/E, D48) ----------------------------------------------------------------------

namespace {

ExtractOptions flip_options(const io::LoadedBoard& lb) {
  ExtractOptions eo;
  eo.flip = true;
  eo.flip_ok.assign(lb.board.footprints.size(), 0);
  for (std::size_t i = 0; i < lb.board.footprints.size(); ++i) eo.flip_ok[i] = io::flip_supported(lb, i) ? 1 : 0;
  return eo;
}

bool near(Point a, Point b, Coord tol = 2) { return std::llabs(a.x - b.x) <= tol && std::llabs(a.y - b.y) <= tol; }
bool near(const Box& a, const Box& b, Coord tol = 2) { return near(Point{a.x0, a.y0}, Point{b.x0, b.y0}, tol) && near(Point{a.x1, a.y1}, Point{b.x1, b.y1}, tol); }

}  // namespace

TEST_CASE("flip: the placer's mirrored geometry is what the KiCad writer produces", "[place][fixture][flip]") {
  for (const char* name : {"1Bitsy_1bitsy", "ChirpHardware_chirp"}) {
    const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/" + name + "/unrouted.kicad_pcb";
    if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
    auto lb = io::read_board_file(path);
    const auto rules = io::read_design_rules(path);
    const ExtractOptions eo = flip_options(lb);
    const Problem p = extract(lb.board, rules, path, eo);
    REQUIRE(p.flippable_count() > 5);
    // Every flippable part to a flipped state (all four turns occur) at a shifted origin, written KiCad style.
    Placement pl = Placement::initial(p);
    io::BoardEditor ed(lb, 1);
    int k = 0;
    for (std::size_t i = 0; i < p.parts.size(); ++i) {
      const Part& pt = p.parts[i];
      if (!pt.may_flip()) {
        CHECK(pt.flip_reason.empty() == !pt.movable);  // a movable part that may not flip says why
        continue;
      }
      pl.rot[i] = static_cast<std::uint8_t>(kFlipBit | (k++ & 3));
      pl.pos[i] = pt.pos0 + Point{1'000'000, -2'000'000};
      ed.flip_footprint(static_cast<std::size_t>(pt.fp), pl.pos[i], pt.angle_of(pl.rot[i]));
    }
    // Read back (text round trip) and extract without flipping: each part's input state must equal our state.
    const auto b2 = io::read_board(sexpr::Document::parse(lb.doc.write()));
    const Problem q = extract(b2, rules, path);
    REQUIRE(q.parts.size() == p.parts.size());
    REQUIRE(q.pins.size() == p.pins.size());
    for (std::size_t i = 0; i < p.parts.size(); ++i) {
      const Part& a = p.parts[i];
      const Part& c = q.parts[i];
      if (!flipped(pl.rot[i])) continue;
      CHECK(c.side == 1 - a.side);
      CHECK(c.side == a.side_in(pl.rot[i]));
      CHECK(std::fmod(c.angle0 - a.angle_of(pl.rot[i]) + 720.0, 360.0) < 1e-6);
      const PartGeom& ga = a.geom[pl.rot[i]];
      const PartGeom& gc = c.geom[0];
      for (int s = 0; s < 2; ++s) {
        REQUIRE(ga.cy[z(s)].size() == gc.cy[z(s)].size());
        for (std::size_t j = 0; j < ga.cy[z(s)].size(); ++j) CHECK(near(ga.cy[z(s)][j].box, gc.cy[z(s)][j].box));
      }
      REQUIRE(ga.pads.size() == gc.pads.size());
      for (std::size_t j = 0; j < ga.pads.size(); ++j) CHECK(near(ga.pads[j].box, gc.pads[j].box));
      REQUIRE(ga.copper.size() == gc.copper.size());
      for (std::size_t j = 0; j < ga.copper.size(); ++j) {
        CHECK(near(ga.copper[j].s.box, gc.copper[j].s.box));
        CHECK(ga.copper[j].layers == gc.copper[j].layers);
      }
    }
    const Placement qi = Placement::initial(q);
    for (std::size_t j = 0; j < p.pins.size(); ++j)
      // Real pads only: decoupling ties pick the nearest IC pad of the input, which moved.
      if (flipped(pl.rot[z(p.pins[j].part)]) && !p.nets[z(p.pins[j].net)].affinity) {
        const Point u = pl.pin(p, static_cast<int>(j)), v = qi.pin(q, static_cast<int>(j));
        INFO(name << " " << p.parts[z(p.pins[j].part)].ref << " net " << p.nets[z(p.pins[j].net)].name << " " << u.x << "," << u.y << " vs " << v.x << "," << v.y);
        CHECK(near(u, v));
      }
  }
}

TEST_CASE("flip: legal, exact incremental cost with the via term, deterministic, only allowed parts flip", "[place][fixture][flip]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/ChirpHardware_chirp/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  ExtractOptions eo = flip_options(lb);
  const Problem p0 = extract(lb.board, rules, path, eo);
  std::string pinned;
  for (const auto& pt : p0.parts)
    if (pt.may_flip()) pinned = pt.ref;  // the user pins one part to its side (--keep-side)
  eo.keep_side = {pinned};
  const Problem p = extract(lb.board, rules, path, eo);
  std::vector<Placement> res;
  for (int threads : {1, 3}) {
    PlaceOptions o;
    o.mode = "full";
    o.runs = 3;
    o.threads = threads;
    o.effort = 0.3;
    o.flip = true;
    Placement pl = Placement::initial(p);
    const PlaceReport r = tmk::place::place(p, pl, o);
    CHECK(r.legal);
    CHECK(r.after.flipped > 0);
    CHECK(r.anneal.cost == anneal_cost(p, r.anneal.pl, o.alpha_cross_mm, 0, nullptr, o.via_mm));
    CHECK(r.after.whpwl >= r.lb_any_rot);  // the any-rotation bound covers both sides of flippable parts
    for (std::size_t i = 0; i < p.parts.size(); ++i) {
      const Part& pt = p.parts[i];
      if (!pt.may_flip()) CHECK_FALSE(flipped(pl.rot[i]));  // locked, fixed, through-hole, pinned (rule 6)
      if (!pt.movable) CHECK((pl.pos[i] == pt.pos0 && pl.rot[i] == 0));
      if (pt.ref == pinned) CHECK_FALSE(flipped(pl.rot[i]));
    }
    res.push_back(pl);
  }
  CHECK(res[0].pos == res[1].pos);
  CHECK(res[0].rot == res[1].rot);
}

TEST_CASE("flip: with no part allowed to flip, --flip changes nothing", "[place][flip]") {
  Problem p = random_problem(30, 5, 30 * MM);
  PlaceOptions o;
  o.runs = 2;
  o.threads = 2;
  o.effort = 0.3;
  Placement a = Placement::initial(p), b = Placement::initial(p);
  tmk::place::place(p, a, o);
  o.flip = true;
  tmk::place::place(p, b, o);
  CHECK(a.pos == b.pos);
  CHECK(a.rot == b.rot);
}

TEST_CASE("flip: swap states exchange absolute poses on either side", "[place][flip]") {
  Part a, b;
  a.angle0 = 0;
  b.angle0 = 90;  // dk = 1
  for (int sb = 0; sb < kStates; ++sb) {
    const int sa = swap_state(sb, 1);
    CHECK(flipped(sa) == flipped(sb));
    CHECK(std::fmod(a.angle_of(sa) - b.angle_of(sb) + 720.0, 360.0) == 0.0);
    const int back = swap_state(sa, -1);
    CHECK(std::fmod(b.angle_of(back) - a.angle_of(sa) + 720.0, 360.0) == 0.0);
  }
}

TEST_CASE("custom clearance rules that name only net classes apply per class", "[place][rules]") {
  model::DesignRules r;
  auto rule = [&](const std::string& condition, Coord min) {
    model::CustomRule cr;
    cr.condition = condition;
    cr.constraints.push_back(model::Constraint{"clearance", min, {}, {}, {}});
    r.custom.push_back(cr);
  };
  rule("A.NetClass == 'AIRCRAFT_IN' || A.NetClass == 'AIRCRAFT_IN_2A'", 1'500'000);
  rule("A.NetClass == 'HV'", 600'000);
  rule("A.NetClass == 'HV' && B.Type == 'Pad'", 400'000);  // not evaluated: every pad
  Coord other = 0;
  const auto need = class_clearance_rules(r, other);
  CHECK(need.size() == 3);
  CHECK(need.at("AIRCRAFT_IN") == 1'500'000);
  CHECK(need.at("AIRCRAFT_IN_2A") == 1'500'000);
  CHECK(need.at("HV") == 600'000);
  CHECK(other == 400'000);
}

TEST_CASE("low parts may enter low-ok keep-outs, other parts may not", "[place]") {
  Problem p = board(20 * MM, 20 * MM);
  const int lo = add_part(p, {5 * MM, 5 * MM}, MM, MM, {{0, 0}}, true);
  const int hi = add_part(p, {15 * MM, 5 * MM}, MM, MM, {{0, 0}}, true);
  p.parts[z(lo)].low = true;
  Keepout k;
  k.poly = Shape::polygon({{6 * MM, 8 * MM}, {14 * MM, 8 * MM}, {14 * MM, 16 * MM}, {6 * MM, 16 * MM}}, 0);
  k.side[0] = true;
  k.low_ok = true;
  p.keepouts.push_back(k);
  const Point in{10 * MM, 12 * MM};
  {
    Legality L(p);
    Raster R(p, 50'000);
    CHECK(L.inside_ok(lo, in, 0));
    CHECK(R.free(lo, in, 0));
    CHECK(!L.inside_ok(hi, in, 0));
    CHECK(!R.free(hi, in, 0));
  }
  p.keepouts[0].low_ok = false;  // a plain keep-out keeps every part out
  Legality L(p);
  Raster R(p, 50'000);
  CHECK(!L.inside_ok(lo, in, 0));
  CHECK(!R.free(lo, in, 0));
}

TEST_CASE("each closed courtyard shape gets its own hull", "[place][kicad]") {
  // A module footprint: a connector rectangle and a corner-hole circle 7 mm away (KiCad 10.99 transform).
  const auto doc = sexpr::Document::parse(R"((kicad_pcb (version 20260624) (generator "pcbnew") (general (thickness 1.6))
    (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))
    (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A")
    (footprint "t:M" (layer "F.Cu") (transform (translate 10 10) (rotate 0) (scale 1 1))
      (property "Reference" "M1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -3 -1) (end 3 1) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (fp_circle (center 7 0) (end 8 0) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "A"))
      (pad "2" smd rect (at 2 0) (size 1 1) (layers "F.Cu") (net 1 "A")))
    (gr_rect (start 0 0) (end 30 30) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill no))))");
  const auto b = io::read_board(doc);
  const auto rules = io::read_design_rules("/nonexistent/board.kicad_pcb");
  const Problem p = extract(b, rules, "/nonexistent/board.kicad_pcb", ExtractOptions{});
  const auto it = std::find_if(p.parts.begin(), p.parts.end(), [](const Part& pt) { return pt.ref == "M1"; });
  REQUIRE(it != p.parts.end());
  const auto& cy = it->geom[0].cy[0];
  REQUIRE(cy.size() == 2);
  // Between the rectangle (x <= 3) and the circle (x >= 6) nothing is courtyard: the old single hull covered it.
  const Shape probe = Shape::point({4'500'000, 0}, 0);
  for (const auto& s : cy) CHECK(!geom::closer_than(s, probe, 1));
}

namespace {

// A board with one footprint F1 at (20, 20) turned by `angle`, whose F.CrtYd is drawn by `crtyd` (fp_line items).
Problem courtyard_board(const std::string& angle, const std::string& crtyd) {
  const auto doc = sexpr::Document::parse(R"((kicad_pcb (version 20260624) (generator "pcbnew") (general (thickness 1.6))
    (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))
    (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "GND")
    (footprint "t:F" (layer "F.Cu") (transform (translate 20 20) (rotate )" + angle + R"() (scale 1 1))
      (property "Reference" "F1" (at 0 0 0) (layer "F.SilkS")))" + crtyd + R"(
      (pad "1" smd rect (at -7.5 0) (size 1 1) (layers "F.Cu") (net 1 "GND"))
      (pad "2" smd rect (at 7.5 0) (size 1 1) (layers "F.Cu") (net 1 "GND")))
    (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill no))))");
  const auto b = io::read_board(doc);
  const auto rules = io::read_design_rules("/nonexistent/board.kicad_pcb");
  return extract(b, rules, "/nonexistent/board.kicad_pcb", ExtractOptions{});
}

std::string crtyd_line(double x0, double y0, double x1, double y1) {
  return "(fp_line (start " + std::to_string(x0) + " " + std::to_string(y0) + ") (end " + std::to_string(x1) + " " + std::to_string(y1) +
         ") (layer \"F.CrtYd\") (stroke (width 0.05) (type solid)))\n";
}

std::string crtyd_square(double h) {
  return crtyd_line(-h, -h, h, -h) + crtyd_line(h, -h, h, h) + crtyd_line(h, h, -h, h) + crtyd_line(-h, h, -h, -h);
}

}  // namespace

TEST_CASE("a shield can frame courtyard (two nested rectangles) is a ring of four bands", "[place][kicad]") {
  // Laird BMI-S-202-F style: outer 16.5 mm square, inner one 1.5 mm inside it, as 8 fp_line segments.
  for (const char* angle : {"0", "30"}) {
    const Problem p = courtyard_board(angle, crtyd_square(8.25) + crtyd_square(6.75));
    const auto it = std::find_if(p.parts.begin(), p.parts.end(), [](const Part& pt) { return pt.ref == "F1"; });
    REQUIRE(it != p.parts.end());
    const auto& cy = it->geom[0].cy[0];
    REQUIRE(cy.size() == 4);
    const double a = std::stod(angle);
    auto covered = [&](Point local) {
      const Shape probe = Shape::point(geom::rotate(local, a), 0);
      return std::any_of(cy.begin(), cy.end(), [&](const Shape& s) { return geom::closer_than(s, probe, 1); });
    };
    CHECK(!covered({0, 0}));                       // the middle is free for the parts under the can
    CHECK(!covered({6 * MM, 6 * MM}));
    CHECK(covered({7'500'000, 0}));                // inside the wall
    CHECK(covered({0, -7'500'000}));
    CHECK(covered({8 * MM, 8 * MM}));
    if (a == 0) {                                  // the body box is still the outer square
      const Box& body = it->geom[0].body;
      CHECK((body.x0 == -8'250'000 && body.y0 == -8'250'000 && body.x1 == 8'250'000 && body.y1 == 8'250'000));
    }
  }
}

TEST_CASE("courtyard segments that close no loop keep one hull", "[place][kicad]") {
  // Three sides of a 6 x 2 mm rectangle: no loop, so one hull over all of their points (the whole rectangle).
  const Problem p = courtyard_board("0", crtyd_line(-3, -1, 3, -1) + crtyd_line(3, -1, 3, 1) + crtyd_line(3, 1, -3, 1));
  const auto it = std::find_if(p.parts.begin(), p.parts.end(), [](const Part& pt) { return pt.ref == "F1"; });
  REQUIRE(it != p.parts.end());
  const auto& cy = it->geom[0].cy[0];
  REQUIRE(cy.size() == 1);
  CHECK((cy[0].box.x0 == -3 * MM && cy[0].box.y0 == -MM && cy[0].box.x1 == 3 * MM && cy[0].box.y1 == MM));
  CHECK(geom::closer_than(cy[0], Shape::point({0, 0}, 0), 1));
}

// ------------------------------------------------------------------------------------------------ tidy pass

namespace {
// Every conflicting pair after is one that existed before (tidy moves parts only onto exactly legal spots).
void check_no_new_violation(const Violations& before, const Violations& after) {
  CHECK(after.overlaps <= before.overlaps);
  CHECK(after.outside <= before.outside);
  for (const auto& pr : after.pairs) CHECK(std::find(before.pairs.begin(), before.pairs.end(), pr) != before.pairs.end());
  for (const int a : after.outside_parts) CHECK(std::find(before.outside_parts.begin(), before.outside_parts.end(), a) != before.outside_parts.end());
}
}  // namespace

TEST_CASE("tidy: grid snap puts free parts on the grid, keeps blocked ones, adds no conflict", "[place][tidy]") {
  Problem p = board(20 * MM, 20 * MM);
  const std::vector<Point> two = {{-MM / 4, 0}, {MM / 4, 0}};
  const int f1 = add_part(p, {8'050'000, 10 * MM}, MM, MM, {{0, 0}}, false);   // courtyard right edge at 9.05
  const int f2 = add_part(p, {11'600'000, 10 * MM}, MM, MM, {{0, 0}}, false);  // left edge at 10.60
  const int b = add_part(p, {9'820'000, 10 * MM}, MM / 2, MM / 2, two, true);  // legal for x in [9.80, 9.85] only
  const int a = add_part(p, {4'130'000, 15'370'000}, MM / 2, MM / 4, two, true);
  const int c = add_part(p, {15'610'000, 4'120'000}, MM / 2, MM / 4, two, true);
  Placement pl = Placement::initial(p);
  REQUIRE(check_all(p, pl).overlaps == 0);
  TidyOptions o;
  o.align = 0;
  o.orient = false;
  const TidyStats st = tidy(p, pl, o);
  CHECK(st.snapped == 2);
  CHECK(pl.pos[z(a)] == Point{4'250'000, 15'250'000});
  CHECK(pl.pos[z(c)] == Point{15'500'000, 4'000'000});
  CHECK(pl.pos[z(b)] == p.parts[z(b)].pos0);  // 9.75 and 10.00 both conflict: stays
  CHECK(pl.pos[z(f1)] == p.parts[z(f1)].pos0);
  CHECK(pl.pos[z(f2)] == p.parts[z(f2)].pos0);
  const Violations v = check_all(p, pl);
  CHECK(v.overlaps == 0);
  CHECK(v.outside == 0);

  // Random problems, overlapping (as generated) and legalised: never a new conflict, snapped parts on the grid.
  for (const bool legalised : {false, true}) {
    Problem q = random_problem(60, 7, 30 * MM);
    Placement ql = Placement::initial(q);
    if (legalised) legalise(q, ql, false);
    const Violations v0 = check_all(q, ql);
    const TidyStats ts = tidy(q, ql, o);
    CHECK(ts.snapped > 0);
    check_no_new_violation(v0, check_all(q, ql));
    int on_grid = 0;
    for (std::size_t i = 0; i < q.parts.size(); ++i)
      if (q.parts[i].movable) on_grid += ql.pos[i].x % o.grid == 0 && ql.pos[i].y % o.grid == 0 ? 1 : 0;
    CHECK(on_grid >= ts.snapped);
  }
}

TEST_CASE("tidy: alignment makes nearly aligned pairs exact, the lighter part moves", "[place][tidy]") {
  Problem p = board(30 * MM, 30 * MM);
  auto small = [&](Point at) { return add_part(p, at, MM / 2, 300'000, {{-MM / 4, 0}, {MM / 4, 0}}, true); };
  const int f = add_part(p, {10 * MM, 10 * MM}, MM, MM, {{0, 0}}, false);
  const int a = small({10'300'000, 13 * MM});                                         // 0.3 mm off the fixed part in x
  const int big = add_part(p, {20 * MM, 20 * MM}, MM, MM / 2, {{-MM / 2, 0}, {MM / 2, 0}}, true);
  const int c = small({23 * MM, 20'200'000});                                         // 0.2 mm off the larger part in y
  const int d = small({5 * MM, 25 * MM}), e = small({8 * MM, 25'600'000});            // 0.6 mm: beyond the tolerance
  const int g = small({25 * MM, 5 * MM}), h = small({25'300'000, 12 * MM});           // 7 mm apart in y: no partners
  Placement pl = Placement::initial(p);
  REQUIRE(check_all(p, pl).overlaps == 0);
  TidyOptions o;
  o.grid = 0;
  o.orient = false;
  const TidyStats st = tidy(p, pl, o);
  CHECK(st.aligned == 2);
  CHECK(pl.pos[z(a)] == Point{10 * MM, 13 * MM});
  CHECK(pl.pos[z(c)] == Point{23 * MM, 20 * MM});
  for (const int i : {f, big, d, e, g, h}) CHECK(pl.pos[z(i)] == p.parts[z(i)].pos0);
  CHECK(check_all(p, pl).overlaps == 0);
}

TEST_CASE("tidy: a cluster of two-pad passives takes the majority axis unless HPWL rises", "[place][tidy]") {
  Problem p = board(30 * MM, 30 * MM);
  // Capacitors in a row at 0°, 180°, 0° and 90°: 180° is the same axis, the 90° one is the minority.
  std::vector<int> caps;
  for (int k = 0; k < 4; ++k) {
    caps.push_back(add_part(p, {(5 + 2 * k) * MM, 5 * MM}, MM / 2, 300'000, {{-MM / 4, 0}, {MM / 4, 0}}, true));
    p.parts[z(caps.back())].ref = "C" + std::to_string(k + 1);
  }
  // Resistors: three at 90°, the one at 0° is wired along x to both sides, so turning it costs 2 mm of HPWL.
  std::vector<int> res;
  for (int k = 0; k < 4; ++k) {
    res.push_back(add_part(p, {(14 + 3 * k) * MM, 15 * MM}, MM, MM / 2, {{-MM / 2, 0}, {MM / 2, 0}}, true));
    p.parts[z(res.back())].ref = "R" + std::to_string(k + 1);
  }
  const int left = add_part(p, {8 * MM, 15 * MM}, MM / 2, MM / 2, {{0, 0}}, false);
  const int right = add_part(p, {28 * MM, 15 * MM}, MM / 2, MM / 2, {{0, 0}}, false);
  add_net(p, {{res[0], {-MM / 2, 0}}, {left, {0, 0}}});
  add_net(p, {{res[0], {MM / 2, 0}}, {right, {0, 0}}});
  Placement pl = Placement::initial(p);
  pl.rot[z(caps[1])] = 2;
  pl.rot[z(caps[3])] = 1;
  for (int k = 1; k < 4; ++k) pl.rot[z(res[z(k)])] = 1;
  REQUIRE(check_all(p, pl).overlaps == 0);
  const std::int64_t hpwl0 = total_hpwl(p, pl);
  const TidyStats st = tidy(p, pl);
  CHECK(st.snapped == 0);
  CHECK(st.aligned == 0);
  CHECK(st.reoriented == 1);
  CHECK((pl.rot[z(caps[3])] & 1) == 0);  // turned to 0° or 180°
  CHECK(pl.rot[z(caps[1])] == 2);        // 180° already had the majority axis
  CHECK(pl.rot[z(res[0])] == 0);         // turning it would cost 2 mm > 0.5 mm
  CHECK(total_hpwl(p, pl) == hpwl0);
  for (const int i : caps) CHECK(pl.pos[z(i)] == p.parts[z(i)].pos0);
  CHECK(check_all(p, pl).overlaps == 0);
}

TEST_CASE("tidy: the whole pass never adds a violation, moves only movable parts on their side, is deterministic", "[place][tidy]") {
  for (std::uint64_t s = 1; s <= 3; ++s)
    for (const bool legalised : {false, true}) {
      Problem p = random_problem(80, s, 40 * MM);
      for (std::size_t i = 0; i < p.parts.size(); ++i)
        if (p.parts[i].movable) {  // one two-pad footprint, so orientation clusters form
          p.parts[i].ref = "R" + std::to_string(i);
          p.parts[i].lib_id = "Resistor_SMD:R_0402";
        }
      Placement pl = Placement::initial(p);
      for (std::size_t i = 0; i < p.parts.size(); ++i)
        if (p.parts[i].movable) pl.rot[i] = static_cast<std::uint8_t>(i % 2);
      if (legalised) legalise(p, pl, false);
      const Placement in = pl;
      const Violations v0 = check_all(p, pl);
      const TidyStats st = tidy(p, pl);
      CHECK(st.snapped + st.aligned + st.reoriented > 0);
      check_no_new_violation(v0, check_all(p, pl));
      for (std::size_t i = 0; i < p.parts.size(); ++i) {
        if (!p.parts[i].movable) CHECK((pl.pos[i] == in.pos[i] && pl.rot[i] == in.rot[i]));
        CHECK(flipped(pl.rot[i]) == flipped(in.rot[i]));
      }
      Placement again = in;
      tidy(p, again);
      CHECK(again.pos == pl.pos);
      CHECK(again.rot == pl.rot);
    }
}

TEST_CASE("a shield can frame drawn as two nested rectangles is a ring of four bands too", "[place][kicad]") {
  auto rect = [](double h) {
    return "(fp_rect (start " + std::to_string(-h) + " " + std::to_string(-h) + ") (end " + std::to_string(h) + " " + std::to_string(h) +
           ") (layer \"F.CrtYd\") (stroke (width 0.05) (type solid)) (fill no))\n";
  };
  for (const char* angle : {"0", "30"}) {
    const Problem p = courtyard_board(angle, rect(8.25) + rect(6.75));
    const auto it = std::find_if(p.parts.begin(), p.parts.end(), [](const Part& pt) { return pt.ref == "F1"; });
    REQUIRE(it != p.parts.end());
    const auto& cy = it->geom[0].cy[0];
    REQUIRE(cy.size() == 4);
    const double a = std::stod(angle);
    auto covered = [&](Point local) {
      const Shape probe = Shape::point(geom::rotate(local, a), 0);
      return std::any_of(cy.begin(), cy.end(), [&](const Shape& s) { return geom::closer_than(s, probe, 1); });
    };
    CHECK(!covered({0, 0}));
    CHECK(!covered({6 * MM, 6 * MM}));
    CHECK(covered({7'500'000, 0}));
    CHECK(covered({0, -7'500'000}));
  }
}

TEST_CASE("groups: a composite carries its members' courtyards and pins, followers keep their offsets", "[place][groups]") {
  Problem p = board(40 * MM, 40 * MM);
  const int ic = add_part(p, {10 * MM, 10 * MM}, 2 * MM, 2 * MM, {{-MM, 0}, {MM, 0}}, true);    // U0
  const int c1 = add_part(p, {13 * MM, 10 * MM}, MM / 2, MM / 4, {{-MM / 4, 0}, {MM / 4, 0}}, true);  // U1
  const int c2 = add_part(p, {10 * MM, 13 * MM}, MM / 2, MM / 4, {{-MM / 4, 0}, {MM / 4, 0}}, true);  // U2
  add_net(p, {{ic, {MM, 0}}, {c1, {-MM / 4, 0}}});    // pins 0 (U0), 1 (U1)
  add_net(p, {{ic, {-MM, 0}}, {c2, {-MM / 4, 0}}});   // pins 2 (U0), 3 (U2)
  REQUIRE(merge_groups(p, {{"U0", "U1", "U2"}}) == 1);
  CHECK(p.parts[z(c1)].leader == ic);
  CHECK(p.parts[z(c2)].leader == ic);
  CHECK_FALSE(p.parts[z(c1)].movable);
  CHECK(p.parts[z(c1)].pins.empty());
  CHECK(p.parts[z(c1)].geom[0].cy[0].empty());
  CHECK_FALSE(p.parts[z(ic)].flippable);
  CHECK(p.parts[z(ic)].pins.size() == 4);
  CHECK(p.parts[z(ic)].pad_count == 6);
  REQUIRE(p.parts[z(ic)].geom[0].cy[0].size() == 3);
  for (int r = 0; r < 4; ++r) {      // the member's courtyard sits at its offset in every turn
    const Box b = p.parts[z(ic)].geom[z(r)].cy[0][1].box;
    CHECK(Point{(b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2} == rot90(Point{3 * MM, 0}, r));
  }
  // At the input pose every pin is where it was.
  const Placement pl0 = Placement::initial(p);
  CHECK(pl0.pin(p, 1) == Point{13 * MM - MM / 4, 10 * MM});
  CHECK(pl0.pin(p, 3) == Point{10 * MM - MM / 4, 13 * MM});
  // Moving and turning the leader carries the members.
  Placement pl = pl0;
  pl.pos[z(ic)] = {20 * MM, 20 * MM};
  pl.rot[z(ic)] = 1;
  place_followers(p, pl);
  CHECK(pl.pos[z(c1)] == Point{20 * MM, 20 * MM} + rot90(Point{3 * MM, 0}, 1));
  CHECK(pl.pos[z(c2)] == Point{20 * MM, 20 * MM} + rot90(Point{0, 3 * MM}, 1));
  CHECK(pl.rot[z(c1)] == 1);
  CHECK(pl.pin(p, 1) == pl.pos[z(ic)] + rot90(Point{3 * MM - MM / 4, 0}, 1));
}

TEST_CASE("groups: a composite is low only when the leader and every member are low", "[place][groups]") {
  Problem p = board(40 * MM, 40 * MM);
  const int a = add_part(p, {10 * MM, 10 * MM}, 2 * MM, 2 * MM, {{0, 0}}, true);    // U0
  const int b = add_part(p, {13 * MM, 10 * MM}, MM / 2, MM / 4, {{0, 0}}, true);    // U1
  const int c = add_part(p, {10 * MM, 20 * MM}, 2 * MM, 2 * MM, {{0, 0}}, true);    // U2
  const int d = add_part(p, {13 * MM, 20 * MM}, MM / 2, MM / 4, {{0, 0}}, true);    // U3
  for (int i : {a, b, c}) p.parts[z(i)].low = true;    // U3 is not low
  REQUIRE(merge_groups(p, {{"U0", "U1"}, {"U2", "U3"}}) == 2);
  CHECK(p.parts[z(a)].low);
  CHECK_FALSE(p.parts[z(c)].low);
  (void)d;
}

TEST_CASE("groups: a group with a fixed, missing, repeated or other-side part is left alone", "[place][groups]") {
  Problem p = board(40 * MM, 40 * MM);
  add_part(p, {10 * MM, 10 * MM}, 2 * MM, 2 * MM, {{0, 0}}, true);       // U0
  add_part(p, {13 * MM, 10 * MM}, MM / 2, MM / 4, {{0, 0}}, false);      // U1 fixed
  add_part(p, {16 * MM, 10 * MM}, MM / 2, MM / 4, {{0, 0}}, true, 1);    // U2 on the back
  add_part(p, {19 * MM, 10 * MM}, MM / 2, MM / 4, {{0, 0}}, true);       // U3
  add_part(p, {22 * MM, 10 * MM}, MM / 2, MM / 4, {{0, 0}}, true);       // U4
  CHECK(merge_groups(p, {{"U0", "U1"}, {"U0", "U2"}, {"U0", "U9"}, {"U0", "U3", "U3"}, {"U0"}}) == 0);
  for (const auto& pt : p.parts) CHECK(pt.leader < 0);
  CHECK(merge_groups(p, {{"U0", "U3"}}) == 1);
  CHECK(merge_groups(p, {{"U4", "U0"}}) == 0);    // U0 already leads
  CHECK(p.parts[0].leader < 0);
  CHECK(merge_groups(p, {{"U3", "U0"}}) == 0);    // U0 leads a group now, U3 is a member
}

TEST_CASE("groups: the placer moves a composite as one and the result is legal", "[place][groups]") {
  Problem p = random_problem(20, 5, 40 * MM);
  const int ic = add_part(p, {20 * MM, 20 * MM}, 2 * MM, 2 * MM, {{-MM, 0}, {MM, 0}}, true);
  const int c1 = add_part(p, {23 * MM, 20 * MM}, MM / 2, MM / 4, {{-MM / 4, 0}, {MM / 4, 0}}, true);
  const int c2 = add_part(p, {17 * MM, 20 * MM}, MM / 2, MM / 4, {{-MM / 4, 0}, {MM / 4, 0}}, true);
  add_net(p, {{ic, {MM, 0}}, {c1, {-MM / 4, 0}}});
  add_net(p, {{ic, {-MM, 0}}, {c2, {MM / 4, 0}}});
  add_net(p, {{c1, {MM / 4, 0}}, {0, {0, 0}}});     // a fixed anchor pulls the group
  REQUIRE(merge_groups(p, {{p.parts[z(ic)].ref, p.parts[z(c1)].ref, p.parts[z(c2)].ref}}) == 1);
  PlaceOptions o;
  o.threads = 2;
  o.runs = 2;
  o.effort = 0.3;
  Placement pl = Placement::initial(p);
  const PlaceReport r = tmk::place::place(p, pl, o);
  CHECK(r.legal);
  place_followers(p, pl);
  for (int k : {c1, c2})
    CHECK(pl.pos[z(k)] == pl.pos[z(ic)] + rot90(p.parts[z(k)].group_off, pl.rot[z(ic)] & 3));
  CHECK(check_all(p, pl).pairs.empty());
}

TEST_CASE("groups: read_groups reads a JSON array of reference arrays", "[place][groups]") {
  const auto path = std::filesystem::temp_directory_path() / "tm_groups_test.json";
  {
    std::ofstream f(path);
    f << R"([["U1", "C1", "C2"], ["U2", "R3"]])";
  }
  const auto g = read_groups(path.string());
  REQUIRE(g.size() == 2);
  CHECK(g[0] == std::vector<std::string>{"U1", "C1", "C2"});
  CHECK(g[1] == std::vector<std::string>{"U2", "R3"});
  std::filesystem::remove(path);
  CHECK_THROWS(read_groups(path.string()));
  {
    std::ofstream f(path);
    f << R"({"a": ["U1", "C1"]})";
  }
  CHECK_THROWS(read_groups(path.string()));
  std::filesystem::remove(path);
}

TEST_CASE("groups: extract merges ExtractOptions::groups on a KiCad board", "[place][groups][fixture]") {
  const std::string path = std::string(TM_SOURCE_DIR) + "/bench/data/freerouting/scripts/benchmark/fixtures/PCBench/ChirpHardware_chirp/unrouted.kicad_pcb";
  if (!std::filesystem::exists(path)) SKIP("fixture missing: " + path);
  const auto lb = io::read_board_file(path);
  const auto rules = io::read_design_rules(path);
  const Problem plain = extract(lb.board, rules, path);
  // The first movable IC and the first two movable capacitors on its side.
  std::vector<std::string> g;
  for (const auto& pt : plain.parts)
    if (pt.movable && pt.ref.starts_with("U")) { g.push_back(pt.ref); break; }
  REQUIRE(g.size() == 1);
  const int side = std::find_if(plain.parts.begin(), plain.parts.end(), [&](const Part& pt) { return pt.ref == g[0]; })->side;
  for (const auto& pt : plain.parts)
    if (g.size() < 3 && pt.movable && pt.side == side && pt.ref.starts_with("C")) g.push_back(pt.ref);
  REQUIRE(g.size() == 3);
  ExtractOptions eo;
  eo.groups = {g};
  const Problem p = extract(lb.board, rules, path, eo);
  int members = 0;
  for (const auto& pt : p.parts) members += pt.leader >= 0 ? 1 : 0;
  CHECK(members == 2);
  CHECK(p.movable_count() == plain.movable_count() - 2);
  CHECK(std::any_of(p.notes.begin(), p.notes.end(), [](const std::string& n) { return n.starts_with("groups: 1 of 1"); }));
}

TEST_CASE("a custom pad's primitive polygon is as large as KiCad draws it with its outline width", "[place][kicad]") {
  // Q1's pad is a custom pad: a 2 x 2 mm gr_poly with a 0.2 mm outline, so KiCad's copper reaches 1.1 mm from the
  // centre. (TI's VSON-CLIP-8 drain pad has a 0.01 mm outline: sensor_ts r24 and r40 placed parts exactly at the
  // 1.5 mm AIRCRAFT_IN clearance from the bare polygon, and KiCad's DRC measured 1.495 mm.) U1's pad is 1 x 1 mm.
  const auto doc = sexpr::Document::parse(R"((kicad_pcb (version 20260624) (generator "pcbnew") (general (thickness 1.6))
    (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))
    (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")
    (footprint "t:Q" (layer "F.Cu") (transform (translate 10 10) (rotate 0) (scale 1 1))
      (property "Reference" "Q1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -1.1 -1.1) (end 1.1 1.1) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd custom (at 0 0) (size 0.5 0.5) (layers "F.Cu") (net 1 "A") (options (clearance outline) (anchor rect))
        (primitives (gr_poly (pts (xy -1 -1) (xy 1 -1) (xy 1 1) (xy -1 1)) (width 0.2) (fill yes)))))
    (footprint "t:U" (layer "F.Cu") (transform (translate 20 10) (rotate 0) (scale 1 1))
      (property "Reference" "U1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -0.5 -0.5) (end 0.5 0.5) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "B")))
    (gr_rect (start 0 0) (end 30 30) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill no))))");
  const auto b = io::read_board(doc);
  const auto rules = io::read_design_rules("/nonexistent/board.kicad_pcb");
  ExtractOptions eo;
  eo.courtyard_clearance = 0;    // only the copper decides
  const Problem p = extract(b, rules, "/nonexistent/board.kicad_pcb", eo);
  auto index = [&](const std::string& ref) {
    const auto it = std::find_if(p.parts.begin(), p.parts.end(), [&](const Part& pt) { return pt.ref == ref; });
    REQUIRE(it != p.parts.end());
    return static_cast<int>(it - p.parts.begin());
  };
  const int q = index("Q1"), u = index("U1");
  Coord need = 0;
  for (const auto& cs : p.parts[z(q)].geom[0].copper) need = std::max(need, cs.need);
  REQUIRE(need > 100'000);
  Legality L(p);
  const Point pq{10 * MM, 10 * MM};
  // 0.05 mm short of the clearance from KiCad's pad edge (0.05 mm beyond it from the bare polygon): a conflict.
  const Point near = pq + Point{1'100'000 + 500'000 + need - 50'000, 0};
  CHECK(L.pair_conflict(q, pq, 0, u, near, 0));
  CHECK(L.pair_conflict(u, near, 0, q, pq, 0));
  // 0.05 mm beyond it: legal.
  CHECK_FALSE(L.pair_conflict(q, pq, 0, u, near + Point{100'000, 0}, 0));
}

TEST_CASE("a closed outline with round corners is the board even when most parts are parked beside it", "[place][kicad]") {
  // The layout farm's outline (four lines, four 3 mm arcs) with one part on the board and the unplaced ones parked to
  // its right, as in a --scratch input. sensor_ts r23-r43 had 51-57 % of the pad centres inside, below the 80 % the
  // outline needed, so it fell back to the Edge.Cuts box and never checked the round corners. Pads outside that box
  // are off the board either way and do not vote.
  const auto doc = sexpr::Document::parse(R"((kicad_pcb (version 20260624) (generator "pcbnew") (general (thickness 1.6))
    (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))
    (setup (pad_to_mask_clearance 0)) (net 0 "")
    (footprint "t:R" (layer "F.Cu") (transform (translate 15 10) (rotate 0) (scale 1 1))
      (property "Reference" "R1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -1 -0.5) (end 1 0.5) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu")) (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu")))
    (footprint "t:R" (layer "F.Cu") (transform (translate 60 10) (rotate 0) (scale 1 1))
      (property "Reference" "R2" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -1 -0.5) (end 1 0.5) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu")) (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu")))
    (footprint "t:R" (layer "F.Cu") (transform (translate 60 15) (rotate 0) (scale 1 1))
      (property "Reference" "R3" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -1 -0.5) (end 1 0.5) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu")) (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu")))
    (gr_line (start 3 0) (end 27 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_arc (start 27 0) (mid 29.12132 0.87868) (end 30 3) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_line (start 30 3) (end 30 17) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_arc (start 30 17) (mid 29.12132 19.12132) (end 27 20) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_line (start 27 20) (end 3 20) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_arc (start 3 20) (mid 0.87868 19.12132) (end 0 17) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_line (start 0 17) (end 0 3) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
    (gr_arc (start 0 3) (mid 0.87868 0.87868) (end 3 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))))");
  const auto b = io::read_board(doc);
  const Problem p = extract(b, io::read_design_rules("/nonexistent/board.kicad_pcb"), "/nonexistent/board.kicad_pcb");
  CHECK(std::none_of(p.notes.begin(), p.notes.end(), [](const std::string& n) { return n.starts_with("Edge.Cuts do not form"); }));
  REQUIRE(p.outline.size() > 8);   // the arcs are flattened into the loop
  CHECK(p.cutouts.empty());
  CHECK(geom::point_in_polygon(Point{15 * MM, 10 * MM}, p.outline));
  CHECK_FALSE(geom::point_in_polygon(Point{300'000, 300'000}, p.outline));   // the corner outside the arc
}

TEST_CASE("a plated through pad keeps clear of the other side's courtyard, also on a composite's leader", "[place][kicad]") {
  // sensor_ts r43: U38 (top, three 0.45 mm plated vias in its paddle, pad 9 on *.Cu) over the bottom courtyards of U33
  // and R118. TraceMaker's model flags that pose; the farm's fill() had put U38 there. U1 is U38's paddle and middle
  // via; B1 a bottom 0402 courtyard; C1 a top member for the composite case.
  const auto doc = sexpr::Document::parse(R"((kicad_pcb (version 20260624) (generator "pcbnew") (general (thickness 1.6))
    (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))
    (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "GND") (net 2 "A")
    (footprint "t:U" (layer "F.Cu") (transform (translate 10 10) (rotate 0) (scale 1 1))
      (property "Reference" "U1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -1.33 -1.62) (end 1.33 1.62) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at 0 -0.9) (size 0.3 0.6) (layers "F.Cu") (net 2 "A"))
      (pad "9" thru_hole circle (at 0 0) (size 0.45 0.45) (drill 0.254) (layers "*.Cu") (net 1 "GND"))
      (pad "9" smd roundrect (at 0 0) (size 1.6 0.7) (layers "F.Cu") (roundrect_rratio 0.25) (net 1 "GND")))
    (footprint "t:C" (layer "F.Cu") (transform (translate 14 10) (rotate 0) (scale 1 1))
      (property "Reference" "C1" (at 0 0 0) (layer "F.SilkS"))
      (fp_rect (start -0.93 -0.47) (end 0.93 0.47) (layer "F.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu") (net 2 "A")) (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu") (net 1 "GND")))
    (footprint "t:B" (locked yes) (layer "B.Cu") (transform (translate 20 20) (rotate 0) (scale 1 1))
      (property "Reference" "B1" (at 0 0 0) (layer "B.SilkS"))
      (fp_rect (start -0.93 -0.47) (end 0.93 0.47) (layer "B.CrtYd") (stroke (width 0.05) (type solid)) (fill no))
      (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "B.Cu")) (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "B.Cu")))
    (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill no))))");
  const auto b = io::read_board(doc);
  const auto rules = io::read_design_rules("/nonexistent/board.kicad_pcb");
  for (const bool grouped : {false, true}) {
    ExtractOptions eo;
    if (grouped) eo.groups = {{"U1", "C1"}};
    const Problem p = extract(b, rules, "/nonexistent/board.kicad_pcb", eo);
    auto index = [&](const std::string& ref) {
      const auto it = std::find_if(p.parts.begin(), p.parts.end(), [&](const Part& pt) { return pt.ref == ref; });
      REQUIRE(it != p.parts.end());
      return static_cast<int>(it - p.parts.begin());
    };
    const int u = index("U1"), b1 = index("B1");
    REQUIRE(p.parts[z(u)].movable);
    REQUIRE(p.parts[z(u)].leader < 0);
    CHECK((p.parts[z(index("C1"))].leader == u) == grouped);
    Legality L(p);
    Placement pl = Placement::initial(p);
    if (grouped) place_followers(p, pl);
    L.reset(pl);
    // B1's courtyard edge x = 20.93; the via's copper reaches 0.225 mm from U1's origin, KiCad's margin is none,
    // TraceMaker's kThroughMargin 0.1 mm. 0.05 mm inside that margin: a conflict, found through the index too.
    const Point over{20'930'000 + 225'000 + kThroughMargin - 50'000, 20 * MM};
    CHECK(L.pair_conflict(u, over, 0, b1, pl.pos[z(b1)], 0));
    CHECK(L.find_conflict(u, over, 0) == b1);
    // 0.05 mm beyond it: legal, though U1's top courtyard lies over B1's bottom one (surface-mount copper only there).
    const Point clear = over + Point{100'000, 0};
    CHECK_FALSE(L.pair_conflict(u, clear, 0, b1, pl.pos[z(b1)], 0));
    CHECK(L.find_conflict(u, clear, 0) < 0);
  }
}

TEST_CASE("Legality::in_board: the per-cell cache answers as the exact test does", "[place]") {
  // Round corners flattened at 0.1 µm (as the reader does), a round cut-out and a slot, and the outline closed by a
  // 4 mm chamfer no Edge.Cuts piece covers (a loop closed with a gap tolerance): only the cells its edges enter may
  // need the exact test.
  const Coord W = 40 * MM, H = 30 * MM, R = 3 * MM, k = 878'680;   // k = R (1 - sqrt(1/2))
  std::vector<Point> o;
  auto add = [&](const std::vector<Point>& pts) { o.insert(o.end(), pts.begin() + (o.empty() ? 0 : 1), pts.end()); };
  add({{R, 0}, {W - R, 0}});
  add(geom::arc_points({W - R, 0}, {W - k, k}, {W, R}, 100));
  add({{W, R}, {W, H - R}});
  add(geom::arc_points({W, H - R}, {W - k, H - k}, {W - R, H}, 100));
  add({{W - R, H}, {R, H}});
  add(geom::arc_points({R, H}, {k, H - k}, {0, H - R}, 100));
  add({{0, H - R}, {0, R + 300'000}});
  Problem p;
  p.outline = o;
  p.cutouts = {geom::circle_points({20 * MM, 15 * MM}, 2 * MM, 100), {{30 * MM, 10 * MM}, {31 * MM, 10 * MM}, {31 * MM, 20 * MM}, {30 * MM, 20 * MM}}};
  p.edges.push_back(Shape::polyline(o, 0));
  for (auto c : p.cutouts) {
    c.push_back(c.front());
    p.edges.push_back(Shape::polyline(c, 0));
  }
  for (const auto& q : o) p.region.add(q);
  const Legality L(p);
  std::vector<Point> probes;
  for (Coord y = -MM; y <= H + MM; y += 100'000)
    for (Coord x = -MM; x <= W + MM; x += 100'000) probes.push_back({x, y});
  for (const auto* l : {&p.outline, &p.cutouts[0], &p.cutouts[1]})   // on the edges: vertices and edge midpoints
    for (std::size_t i = 0, j = l->size() - 1; i < l->size(); j = i++) {
      probes.push_back((*l)[i]);
      probes.push_back(Point{((*l)[i].x + (*l)[j].x) / 2, ((*l)[i].y + (*l)[j].y) / 2});
    }
  int differ = 0;
  for (const auto& q : probes) differ += L.in_board(q) != L.in_board_exact(q) ? 1 : 0;
  CHECK(differ == 0);
  CHECK(L.in_board({10 * MM, 10 * MM}));
  CHECK_FALSE(L.in_board({20 * MM, 15 * MM}));      // in the round cut-out
  CHECK_FALSE(L.in_board({200'000, 200'000}));      // past the chamfer
  CHECK_FALSE(L.in_board({W - 200'000, 200'000}));  // past a round corner
  CHECK_FALSE(L.in_board({100 * MM, 15 * MM}));     // off the grid
}

TEST_CASE("placement advice: strict parsing, locked parts refused, rotation states", "[place][advice]") {
  Problem p = board(30 * MM, 30 * MM);
  const int a = add_part(p, {10 * MM, 10 * MM}, MM, MM, {{0, 0}}, true);
  const int b = add_part(p, {20 * MM, 20 * MM}, MM, MM, {{0, 0}}, false);
  p.parts[z(b)].fixed_reason = "locked";
  p.parts[z(a)].angle0 = 90;
  const std::string ra = p.parts[z(a)].ref, rb = p.parts[z(b)].ref;
  const auto adv = parse_place_advice(R"({"version": 1, "note": "n", "seeds": [{"name": "s", "moves": [{"ref": ")" + ra +
                                          R"(", "at": [12.5, 9], "rotate": 270}]}], "eco": [{"ref": ")" + ra + R"(", "at": [11, 10]}]})", p);
  REQUIRE(adv.seeds.size() == 1);
  CHECK(adv.seeds[0].moves[0].pos == Point{12'500'000, 9'000'000});
  CHECK(adv.seeds[0].moves[0].rot == 2);  // 90 + 2 x 90
  CHECK(adv.eco[0].rot == 0);             // unchanged orientation
  CHECK(adv.note == "n");
  const Placement t = apply_seed(Placement::initial(p), adv.seeds[0]);
  CHECK(t.pos[z(a)] == Point{12'500'000, 9'000'000});
  CHECK(t.pos[z(b)] == p.parts[z(b)].pos0);
  auto refused = [&](const std::string& text, const std::string& needle) {
    try {
      parse_place_advice(text, p, "f.json");
    } catch (const std::runtime_error& e) {
      INFO(e.what());
      CHECK(std::string(e.what()).find(needle) != std::string::npos);
      return true;
    }
    return false;
  };
  CHECK(refused(R"({"version": 1, "eco": [{"ref": ")" + rb + R"(", "at": [1, 1]}]})", "may not move (locked)"));  // rule 6
  CHECK(refused(R"({"version": 1, "eco": [{"ref": "NOPE", "at": [1, 1]}]})", "eco[0].ref"));
  CHECK(refused(R"({"version": 1, "eco": [{"ref": ")" + ra + R"(", "at": [1, 1], "rotate": 45}]})", "eco[0].rotate"));
  CHECK(refused(R"({"version": 1, "seeds": [{"moves": [{"ref": ")" + ra + R"(", "at": [1, 1], "flip": true}]}]})", "unknown key \"flip\""));
  CHECK(refused(R"({"version": 2})", "version"));
  CHECK(refused(R"({"version": 1, "eco": [{"ref": ")" + ra + R"(", "at": [1]}]})", "eco[0].at"));
  CHECK(refused(R"({"version": 1, "seeds": [{"moves": []}]})", "seeds[0].moves"));
  CHECK(refused(R"({"version": 1, "seeds": [{"moves": [{"ref": ")" + ra + R"(", "at": [1, 1]}, {"ref": ")" + ra + R"(", "at": [2, 2]}]}]})", "already moved"));
  CHECK(refused("{", "not valid JSON"));
}

TEST_CASE("placement advice: an advised seed or ECO move is kept only when it routes more", "[place][advice][m8]") {
  // Two parts joined by one net, 16 mm apart; the synthetic router routes nets of HPWL <= 6 mm.
  Problem p = board(30 * MM, 30 * MM);
  const int a = add_part(p, {5 * MM, 15 * MM}, MM, MM, {{0, 0}}, true);
  const int b = add_part(p, {21 * MM, 15 * MM}, MM, MM, {{0, 0}}, false);
  add_net(p, {{a, {0, 0}}, {b, {0, 0}}});
  const RouteFn route = fake_router(p, 6 * MM);
  const Placement start = Placement::initial(p);
  const RouteEval e0 = route(start);
  REQUIRE(e0.unrouted() == 1);
  const std::string ra = p.parts[z(a)].ref;
  // Seeds: a good one (next to b) is kept; a bad one (farther away) is routed but not kept.
  const auto adv = parse_place_advice(R"({"version": 1, "seeds": [{"name": "far", "moves": [{"ref": ")" + ra + R"(", "at": [3, 15]}]},
                                                                 {"name": "near", "moves": [{"ref": ")" + ra + R"(", "at": [17, 15]}]}]})", p);
  std::vector<Candidate> seeds{{"input", start, {}, 0}};
  for (const auto& s : adv.seeds) seeds.push_back(Candidate{"advice: " + s.name, apply_seed(start, s), {}, 0});
  LoopOptions lo;
  lo.rounds = 0;
  const LoopResult r = routability_loop(p, seeds, lo, route);
  CHECK(r.best.label == "advice: near");
  CHECK(r.best.eval.unrouted() == 0);
  CHECK(r.tried.size() == 3);
  // ECO: the advised move is routed first and committed; a useless advised move alone commits nothing.
  const auto good = parse_place_advice(R"({"version": 1, "eco": [{"ref": ")" + ra + R"(", "at": [17, 15]}]})", p);
  EcoOptions eo;
  eo.rounds = 1;
  eo.candidates = 0;  // only the advice is routed
  eo.advised = &good.eco;
  const EcoResult er = eco_place(p, start, e0, eo, route);
  CHECK(er.committed == 1);
  CHECK(er.routes == 1);
  CHECK(er.pl.pos[z(a)] == Point{17 * MM, 15 * MM});
  REQUIRE(!er.moves.empty());
  CHECK(er.moves[0].find("advice: ") == 0);
  const auto bad = parse_place_advice(R"({"version": 1, "eco": [{"ref": ")" + ra + R"(", "at": [3, 15]}]})", p);
  eo.advised = &bad.eco;
  const EcoResult eb = eco_place(p, start, e0, eo, route);
  CHECK(eb.committed == 0);
  CHECK(eb.pl.pos == start.pos);
  // An advised move onto the fixed part is not legal and is not routed.
  const auto clash = parse_place_advice(R"({"version": 1, "eco": [{"ref": ")" + ra + R"(", "at": [21, 15]}]})", p);
  eo.advised = &clash.eco;
  CHECK(eco_place(p, start, e0, eo, route).routes == 0);
}
