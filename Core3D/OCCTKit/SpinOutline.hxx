#pragma once

// Spin (lathe) outline maths, N/SPIN-TOOL-SPEC-DRAFT-20261130.md section 4.
// Pure 2D: no document, no display, no history. A Spin outline is a list of
// user points (out = distance from the centre line, up = height) with a Line
// or a Curve between neighbours. Expand turns it into the existing closed
// line-and-arc profile loop (ProfileCurveStructure.hxx) with the identifier
// table of spec section 3; Admit makes the revolve definition (plane XZ, 360
// degrees) and runs the existing full admission; Recognize reads a saved
// profile back and accepts it only when expanding the read-back points gives
// the saved loop again, piece for piece: the user's points, identifiers and
// piece kinds exactly, the derived arc numbers and joints within 1e-9 (CTO 30
// Nov 20:34, decision 2 changed, so a later maths library keeps saved Spins).
#include "ProfileDefinition.hxx"
#include <gp_Pnt2d.hxx>
#include <cmath>
#include <cstdint>
#include <set>
#include <vector>

namespace core3d::spin_outline {

enum class Piece : std::uint8_t { Line = 0, Curve = 1 };
struct Point { double out = 0, up = 0; bool corner = false; }; // document units
struct Definition {
    std::vector<Point> points;
    std::vector<Piece> pieces; // pieces.size() == points.size() - 1
};
enum class Status {
    Accepted, TooFewPoints, TooManyPoints, BadNumber, LeftOfCentre, SamePlace,
    SameEndHeight, TouchesCentreInside, CurveCrossesCentre, SharpCurve, TooThin, CrossesItself
};
struct Result { Status status = Status::BadNumber; int where = 0; ProfileCurveLoop loop; };

inline const char* StatusName(Status s) noexcept {
    switch (s) {
        case Status::Accepted: return "Accepted";
        case Status::TooFewPoints: return "TooFewPoints";
        case Status::TooManyPoints: return "TooManyPoints";
        case Status::BadNumber: return "BadNumber";
        case Status::LeftOfCentre: return "LeftOfCentre";
        case Status::SamePlace: return "SamePlace";
        case Status::SameEndHeight: return "SameEndHeight";
        case Status::TouchesCentreInside: return "TouchesCentreInside";
        case Status::CurveCrossesCentre: return "CurveCrossesCentre";
        case Status::SharpCurve: return "SharpCurve";
        case Status::TooThin: return "TooThin";
        case Status::CrossesItself: return "CrossesItself";
    }
    return "BadNumber";
}

// Identifier table (spec section 3).
constexpr ProfileCurveID kLoop = 1;
inline ProfileCurveID PointID(int k, bool corner) { return ProfileCurveID((corner ? 200 : 100) + k); }
inline ProfileCurveID JointID(int k) { return ProfileCurveID(300 + k); }
constexpr ProfileCurveID kFirstClosePoint = 401, kLastClosePoint = 402;
inline ProfileCurveID LineID(int k) { return ProfileCurveID(1000 + k); }
inline ProfileCurveID FirstArcID(int k) { return ProfileCurveID(2000 + k); }
inline ProfileCurveID SecondArcID(int k) { return ProfileCurveID(3000 + k); }
constexpr ProfileCurveID kFirstFlat = 4001, kCentreLine = 4002, kLastFlat = 4003;
constexpr int kMinimumPoints = 2, kMaximumPoints = 24;
constexpr double kLimit = 1e6, kApart = 1e-3;

namespace detail {
struct V { double x = 0, y = 0; };
inline V add(V a, V b) { return {a.x + b.x, a.y + b.y}; }
inline V sub(V a, V b) { return {a.x - b.x, a.y - b.y}; }
inline V mul(V a, double k) { return {a.x * k, a.y * k}; }
inline double dot(V a, V b) { return a.x * b.x + a.y * b.y; }
inline double cross(V a, V b) { return a.x * b.y - a.y * b.x; }
inline double length(V a) { return std::hypot(a.x, a.y); }
inline V unit(V a) { const double l = length(a); return l > 0 ? V{a.x / l, a.y / l} : V{}; }
inline V perp(V a) { return {-a.y, a.x}; }
inline double pi() { return std::acos(-1.0); }

struct Tangent { bool set = false; V direction; };

// One piece of the expanded loop between two loop vertices.
struct Element {
    ProfileCurveKind kind = ProfileCurveKind::Line;
    ProfileCurveID identifier = 0;
    gp_Pnt2d center; double radius = 0, startDegrees = 0, sweepDegrees = 0;
};

// The arc from A to B whose tangent is known at one end (the anchor). The
// centre is placed from the anchor so an anchor on the centre line with a
// level tangent keeps its centre exactly at out = 0 (risk point A). Returns
// false for an arc of 180 degrees or more; writes a line when the arc is
// almost straight (radius above 100,000 chords, or a radius or centre beyond
// the profile's own limit of 1,000,000: CTO 30 Nov 20:34 item 1).
inline bool ArcWithTangent(V a, V b, V tangent, bool anchoredAtStart,
                           ProfileCurveID identifier, Element& out) {
    const V w = sub(b, a);
    const double chord2 = dot(w, w), chord = std::sqrt(chord2);
    const double s = anchoredAtStart ? cross(tangent, w) : cross(w, tangent);
    out = {};
    out.identifier = identifier;
    if (!(chord > 0)) return false;
    // Tangent pointing back along the chord: half a turn or more.
    if (dot(tangent, w) <= 0) return false;
    if (std::abs(s) * 2.0 * 1e5 * chord <= chord2) { out.kind = ProfileCurveKind::Line; return true; }
    const double signedRadius = chord2 / (2.0 * s);
    const V anchor = anchoredAtStart ? a : b;
    const V p = perp(tangent);
    // perp(t) * signedRadius, without turning an exact zero into a tiny value.
    const V c{anchor.x + (p.x == 0 ? 0.0 : p.x * signedRadius),
              anchor.y + (p.y == 0 ? 0.0 : p.y * signedRadius)};
    const double radius = std::abs(signedRadius);
    if (!(radius <= kLimit) || !(std::abs(c.x) <= kLimit) || !(std::abs(c.y) <= kLimit)) {
        out.kind = ProfileCurveKind::Line; return true;
    }
    const double toDegrees = 180.0 / pi();
    const double first = std::atan2(a.y - c.y, a.x - c.x);
    const double last = std::atan2(b.y - c.y, b.x - c.x);
    double sweep = last - first;
    const bool ccw = s > 0;
    if (ccw) { while (sweep <= 0) sweep += 2 * pi(); while (sweep > 2 * pi()) sweep -= 2 * pi(); }
    else { while (sweep >= 0) sweep -= 2 * pi(); while (sweep < -2 * pi()) sweep += 2 * pi(); }
    if (std::abs(sweep) >= pi()) return false;
    out.kind = ProfileCurveKind::CircularArc;
    out.center = gp_Pnt2d(c.x, c.y);
    out.radius = radius;
    out.startDegrees = first * toDegrees;   // atan2: inside -180..180
    out.sweepDegrees = sweep * toDegrees;
    return true;
}

// Leftmost "out" an arc reaches (its end points and its 180-degree extreme).
inline double ArcLeftmost(const Element& e, V a, V b) {
    double left = std::min(a.x, b.x);
    if (e.kind != ProfileCurveKind::CircularArc) return left;
    const double first = e.startDegrees, last = e.startDegrees + e.sweepDegrees;
    const double low = std::min(first, last), high = std::max(first, last);
    for (int turn = -2; turn <= 2; ++turn) {
        const double theta = 180.0 + 360.0 * turn;
        if (theta > low && theta < high) left = std::min(left, e.center.X() - e.radius);
    }
    return left;
}

// Direction of the circle through a, p, b at p, in travel direction a -> b;
// the straight direction when the three are in line.
inline V CircleTangent(V a, V p, V b) {
    const V u = sub(p, a), w = sub(b, p);
    const double lu = length(u), lw = length(w);
    if (!(lu > 0) || !(lw > 0)) return unit(sub(b, a));
    // Tangent at p of the circumcircle: weight each chord by the other's length.
    const V t = add(mul(u, lw / lu), mul(w, lu / lw));
    return unit(t);
}
} // namespace detail

// Expand: rules 1-4, 6, 7 of spec section 2, then the curve rules, then the
// closed loop. `where` is the 1-based point number a refusal is about.
inline Result Expand(const Definition& d) noexcept {
    using namespace detail;
    Result r;
    try {
        const int n = int(d.points.size());
        if (n < kMinimumPoints) { r.status = Status::TooFewPoints; return r; }
        if (n > kMaximumPoints) { r.status = Status::TooManyPoints; return r; }
        if (int(d.pieces.size()) != n - 1) { r.status = Status::BadNumber; return r; }
        for (int i = 0; i < n; ++i) {
            const auto& p = d.points[i];
            if (!std::isfinite(p.out) || !std::isfinite(p.up)
                || std::abs(p.out) > kLimit || std::abs(p.up) > kLimit) { r.status = Status::BadNumber; r.where = i + 1; return r; }
            if (p.out < 0) { r.status = Status::LeftOfCentre; r.where = i + 1; return r; }
        }
        for (int i = 0; i + 1 < n; ++i) {
            const auto& a = d.points[i]; const auto& b = d.points[i + 1];
            if (std::hypot(b.out - a.out, b.up - a.up) < kApart) { r.status = Status::SamePlace; r.where = i + 1; return r; }
        }
        if (std::abs(d.points.front().up - d.points.back().up) < kApart) { r.status = Status::SameEndHeight; r.where = n; return r; }
        for (int i = 1; i + 1 < n; ++i)
            if (d.points[i].out == 0) { r.status = Status::TouchesCentreInside; r.where = i + 1; return r; }

        auto P = [&](int i) { return V{d.points[i].out, d.points[i].up}; };
        // Tangent at point i for a Curve piece; travel direction is increasing i.
        auto tangentAt = [&](int i) -> Tangent {
            const auto& p = d.points[i];
            if (p.corner) return {};
            if (i == 0 || i == n - 1) {
                if (p.out != 0) return {};
                // On the centre line: level, away from it at the first point,
                // toward it at the last.
                return {true, i == 0 ? V{1, 0} : V{-1, 0}};
            }
            const bool before = d.pieces[i - 1] == Piece::Curve;
            const bool after = d.pieces[i] == Piece::Curve;
            if (before && after) return {true, CircleTangent(P(i - 1), P(i), P(i + 1))};
            if (!before) return {true, unit(sub(P(i), P(i - 1)))};
            return {true, unit(sub(P(i + 1), P(i)))};
        };

        ProfileCurveLoop loop; loop.identifier = kLoop;
        std::vector<Element> elements; // elements[j] runs from vertex j to vertex j+1 (cyclic)
        const bool closeFirst = d.points.front().out != 0;
        const bool closeLast = d.points.back().out != 0;
        if (closeFirst) {
            loop.vertices.push_back({kFirstClosePoint, gp_Pnt2d(0.0, d.points.front().up)});
            Element e; e.identifier = kFirstFlat; elements.push_back(e);
        }
        for (int i = 0; i < n; ++i) {
            const int k = i + 1;
            loop.vertices.push_back({PointID(k, d.points[i].corner), gp_Pnt2d(d.points[i].out, d.points[i].up)});
            if (i == n - 1) break;
            const V a = P(i), b = P(i + 1);
            if (d.pieces[i] == Piece::Line) { Element e; e.identifier = LineID(k); elements.push_back(e); continue; }
            // CTO decision 11 (30 Nov 16:08): a Curve always ends round on the centre line; a point there
            // needs a Line (the arc-made point's STEP file read back with no part). Sharp corner on at an end
            // that sits on the centre line and touches this Curve is refused at that point.
            if (i == 0 && d.points[0].out == 0 && d.points[0].corner) { r.status = Status::SharpCurve; r.where = 1; return r; }
            if (i + 1 == n - 1 && d.points[n - 1].out == 0 && d.points[n - 1].corner) { r.status = Status::SharpCurve; r.where = n; return r; }
            const Tangent t0 = tangentAt(i), t1 = tangentAt(i + 1);
            if (t0.set && t1.set) {
                const V v = sub(b, a), t = add(t0.direction, t1.direction);
                const double c = dot(t0.direction, t1.direction);
                double dd;
                if (1.0 - c < 1e-12) {
                    const double vt = dot(v, t0.direction);
                    if (!(vt > 0)) { r.status = Status::SharpCurve; r.where = k; return r; }
                    dd = dot(v, v) / (4.0 * vt);
                } else {
                    const double vt = dot(v, t);
                    dd = (-vt + std::sqrt(vt * vt + 2.0 * (1.0 - c) * dot(v, v))) / (2.0 * (1.0 - c));
                }
                if (!(dd > 0) || !std::isfinite(dd)) { r.status = Status::SharpCurve; r.where = k; return r; }
                const V joint = mul(add(add(a, mul(t0.direction, dd)), sub(b, mul(t1.direction, dd))), 0.5);
                Element first, second;
                if (!ArcWithTangent(a, joint, t0.direction, true, FirstArcID(k), first)
                    || !ArcWithTangent(joint, b, t1.direction, false, SecondArcID(k), second)) {
                    r.status = Status::SharpCurve; r.where = k; return r;
                }
                if (ArcLeftmost(first, a, joint) < 0 || ArcLeftmost(second, joint, b) < 0) {
                    r.status = Status::CurveCrossesCentre; r.where = k; return r;
                }
                if (first.kind == ProfileCurveKind::Line && second.kind == ProfileCurveKind::Line) {
                    // Both halves straight: one line, no joint.
                    Element e; e.identifier = FirstArcID(k); elements.push_back(e); continue;
                }
                elements.push_back(first);
                loop.vertices.push_back({JointID(k), gp_Pnt2d(joint.x, joint.y)});
                elements.push_back(second);
            } else if (t0.set || t1.set) {
                Element e;
                if (!ArcWithTangent(a, b, t0.set ? t0.direction : t1.direction, t0.set, FirstArcID(k), e)) {
                    r.status = Status::SharpCurve; r.where = k; return r;
                }
                if (ArcLeftmost(e, a, b) < 0) { r.status = Status::CurveCrossesCentre; r.where = k; return r; }
                elements.push_back(e);
            } else {
                Element e; e.identifier = FirstArcID(k); elements.push_back(e); // a curve with nothing to follow is straight
            }
        }
        if (closeLast) {
            Element e; e.identifier = kLastFlat; elements.push_back(e);
            loop.vertices.push_back({kLastClosePoint, gp_Pnt2d(0.0, d.points.back().up)});
        }
        { Element e; e.identifier = kCentreLine; elements.push_back(e); }
        if (elements.size() != loop.vertices.size()) { r.status = Status::BadNumber; return r; }
        for (std::size_t j = 0; j < elements.size(); ++j) {
            const auto& e = elements[j];
            ProfileCurveSegment s;
            s.identifier = e.identifier;
            s.startVertex = loop.vertices[j].identifier;
            s.endVertex = loop.vertices[(j + 1) % loop.vertices.size()].identifier;
            s.kind = e.kind;
            if (e.kind == ProfileCurveKind::CircularArc) {
                s.center = e.center; s.radius = e.radius;
                s.startDegrees = e.startDegrees; s.sweepDegrees = e.sweepDegrees;
            }
            loop.segments.push_back(s);
        }
        r.status = Status::Accepted; r.loop = std::move(loop);
        return r;
    } catch (...) { r = {}; r.status = Status::BadNumber; return r; }
}

// Expand, then plane XZ (1), revolve, 360 degrees, then the existing full
// admission and expected volume. A failing admission is TooThin when the loop
// encloses (almost) nothing, otherwise CrossesItself.
inline Result Admit(const Definition& d, ProfileDefinition& out) noexcept {
    out = {};
    Result r = Expand(d);
    if (r.status != Status::Accepted) return r;
    try {
        std::set<ProfileCurveID> ids; std::size_t v = 0, s = 0;
        ProfileCurveLoopInspection inspection;
        const bool structured = InspectProfileCurveLoopStructure(
            r.loop, r.loop.vertices.front().point, ids, v, s, inspection);
        ProfileDefinition candidate;
        candidate.curves = ProfileCurveSection{r.loop, {}};
        candidate.plane = 1; candidate.depth = 360; candidate.revolve = true;
        double area = 0, volume = 0;
        if (!structured || std::abs(inspection.signedArea) < 1e-6) { r.status = Status::TooThin; return r; }
        if (!ProfileDefinitionExpectedVolume(candidate, area, volume)) { r.status = Status::CrossesItself; return r; }
        out = std::move(candidate);
        return r;
    } catch (...) { out = {}; r.status = Status::CrossesItself; return r; }
}

// Identifiers, piece kinds, counts and the user's points (101-124, 201-224)
// must match exactly; joints, closing points and arc numbers are derived by
// atan2/hypot/sqrt and may differ in their last digits between builds, so they
// are compared within kDerived (CTO 30 Nov 20:34 item 2).
constexpr double kDerived = 1e-9;
inline bool SameLoop(const ProfileCurveLoop& a, const ProfileCurveLoop& b) noexcept {
    const auto near = [](double x, double y) { return std::abs(x - y) <= kDerived; };
    const auto userPoint = [](ProfileCurveID id) {
        return (id > 100 && id <= 100 + ProfileCurveID(kMaximumPoints))
            || (id > 200 && id <= 200 + ProfileCurveID(kMaximumPoints));
    };
    if (a.identifier != b.identifier || a.vertices.size() != b.vertices.size()
        || a.segments.size() != b.segments.size()) return false;
    for (std::size_t i = 0; i < a.vertices.size(); ++i) {
        const auto& x = a.vertices[i]; const auto& y = b.vertices[i];
        if (x.identifier != y.identifier) return false;
        if (userPoint(x.identifier) ? (x.point.X() != y.point.X() || x.point.Y() != y.point.Y())
                                    : (!near(x.point.X(), y.point.X()) || !near(x.point.Y(), y.point.Y()))) return false;
    }
    for (std::size_t i = 0; i < a.segments.size(); ++i) {
        const auto& x = a.segments[i]; const auto& y = b.segments[i];
        if (x.identifier != y.identifier || x.startVertex != y.startVertex || x.endVertex != y.endVertex
            || x.kind != y.kind || !near(x.center.X(), y.center.X()) || !near(x.center.Y(), y.center.Y())
            || !near(x.radius, y.radius) || !near(x.startDegrees, y.startDegrees)
            || !near(x.sweepDegrees, y.sweepDegrees)) return false;
    }
    return true;
}

// The inverse of Expand. True only for a 360-degree revolve on plane XZ with
// one loop whose identifiers fit the table AND whose re-expansion equals the
// saved loop (SameLoop: exact points and identifiers, derived numbers within
// 1e-9); anything else is not a Spin.
inline bool Recognize(const ProfileDefinition& p, Definition& out) noexcept {
    out = {};
    try {
        if (!p.curves || !p.revolve || p.plane != 1 || p.depth != 360 || !p.curves->inner.empty()
            || !p.points.empty() || p.circle || !p.holes.empty()) return false;
        const auto& loop = p.curves->outer;
        if (loop.identifier != kLoop) return false;
        Definition d;
        for (const auto& v : loop.vertices) {
            const auto id = v.identifier;
            if (id > 100 && id <= 100 + ProfileCurveID(kMaximumPoints)) {
                if (int(id - 100) != int(d.points.size()) + 1) return false;
                d.points.push_back({v.point.X(), v.point.Y(), false});
            } else if (id > 200 && id <= 200 + ProfileCurveID(kMaximumPoints)) {
                if (int(id - 200) != int(d.points.size()) + 1) return false;
                d.points.push_back({v.point.X(), v.point.Y(), true});
            } else if (!(id > 300 && id <= 300 + ProfileCurveID(kMaximumPoints))
                       && id != kFirstClosePoint && id != kLastClosePoint) return false;
        }
        if (int(d.points.size()) < kMinimumPoints) return false;
        d.pieces.assign(d.points.size() - 1, Piece::Line);
        for (const auto& s : loop.segments) {
            const auto id = s.identifier;
            if (id > 1000 && id < 1000 + ProfileCurveID(kMaximumPoints)) continue;
            if ((id > 2000 && id < 2000 + ProfileCurveID(kMaximumPoints))
                || (id > 3000 && id < 3000 + ProfileCurveID(kMaximumPoints))) {
                const int k = int(id % 1000);
                if (k < 1 || k > int(d.pieces.size())) return false;
                d.pieces[k - 1] = Piece::Curve;
                continue;
            }
            if (id != kFirstFlat && id != kCentreLine && id != kLastFlat) return false;
        }
        const Result again = Expand(d);
        if (again.status != Status::Accepted || !SameLoop(again.loop, loop)) return false;
        out = std::move(d);
        return true;
    } catch (...) { out = {}; return false; }
}

} // namespace core3d::spin_outline
