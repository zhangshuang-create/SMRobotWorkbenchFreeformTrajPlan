// Headless measurement of adaptive (AA-mode) slice placement along the
// projected center line. Mirrors BurTrajPlan::generateCuttingPlanes:
//   step = centerLength / (count + 1) when count > 0, otherwise minStep.
// Usage:
//   FreeformTrajPlanAdaptiveSlicingDistributionTest <stl> <count> [epsilon] [minStep] [csvPrefix]
// Without arguments it runs a synthetic self-check (straight + arc + noise).
#include <SlicingTrajPlan/BoundaryDetector.h>
#include <SlicingTrajPlan/BurTrajPlan.h>
#include <SlicingTrajPlan/STLProcessor.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

using namespace ModelTrajPlan;

namespace {

std::vector<double> arcLengths(const std::vector<LinePoint>& line)
{
    std::vector<double> arc(line.size(), 0.0);
    for (size_t i = 1; i < line.size(); ++i)
        arc[i] = arc[i - 1] + (line[i].position - line[i - 1].position).norm();
    return arc;
}

// Arc position of a point on a dense polyline (nearest projection).
double projectArc(const std::vector<LinePoint>& line, const std::vector<double>& arc,
                  const Eigen::Vector3d& p)
{
    double best = std::numeric_limits<double>::infinity();
    double s = 0.0;
    for (size_t i = 0; i + 1 < line.size(); ++i) {
        const Eigen::Vector3d a = line[i].position, b = line[i + 1].position;
        const Eigen::Vector3d ab = b - a;
        const double len2 = ab.squaredNorm();
        const double t = len2 > 0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
        const double d = (a + t * ab - p).norm();
        if (d < best) { best = d; s = arc[i] + t * std::sqrt(len2); }
    }
    return s;
}

// Adjacent AA contours can cross on one side of the mesh even when their
// centers are well separated. Test the actual closed polylines in slice order.
constexpr double kContourContactMm = 1e-7;

double pointSegmentDistanceSquared(const Eigen::Vector3d& point,
    const Eigen::Vector3d& start, const Eigen::Vector3d& edge)
{
    const double t = edge.squaredNorm() > 0.0
        ? std::clamp((point - start).dot(edge) / edge.squaredNorm(), 0.0, 1.0) : 0.0;
    return ((point - start) - t * edge).squaredNorm();
}

bool contourEdgesTouch(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
    const Eigen::Vector3d& c, const Eigen::Vector3d& d)
{
    const double tol2 = kContourContactMm * kContourContactMm;
    const Eigen::Vector3d ab = b-a, cd = d-c;
    if (pointSegmentDistanceSquared(a, c, cd) <= tol2 || pointSegmentDistanceSquared(b, c, cd) <= tol2 ||
        pointSegmentDistanceSquared(c, a, ab) <= tol2 || pointSegmentDistanceSquared(d, a, ab) <= tol2)
        return true;
    const Eigen::Vector3d axis = ab.cross(cd);
    const double denom = axis.squaredNorm();
    if (denom == 0.0) return false; // parallel overlap already covered by endpoints
    const Eigen::Vector3d offset = c-a;
    const double t = offset.cross(cd).dot(axis) / denom;
    const double u = offset.cross(ab).dot(axis) / denom;
    return t > 0.0 && t < 1.0 && u > 0.0 && u < 1.0 &&
        (t * ab - u * cd - offset).squaredNorm() <= tol2;
}

bool adjacentContoursTouch(const BoundaryLine& first, const BoundaryLine& second, const SlicePlane& plane)
{
    const auto& a = first.points;
    const auto& b = second.points;
    if (a.size() < 2 || b.size() < 2) return false;
    const Eigen::Vector3d normal = plane.normal.normalized();
    const auto height = [&](const Eigen::Vector3d& p) { return normal.dot(p - plane.point); };
    double previous = height(a.back().position);
    for (size_t i = 0, last = a.size()-1; i < a.size(); last = i++) {
        const double h = height(a[i].position);
        const bool missesPlane = std::min(previous, h) > kContourContactMm ||
            std::max(previous, h) < -kContourContactMm;
        previous = h;
        if (missesPlane) continue;
        for (size_t j = 0, k = b.size()-1; j < b.size(); k = j++) {
            if (contourEdgesTouch(a[last].position, a[i].position, b[k].position, b[j].position))
                return true;
        }
    }
    return false;
}
// End-to-end geometry acceptance, kept separate from the centerline measurements.
// Usage: --check-contours <stl> <count> [minimumStepMm]
int checkActualContours(const char* path, int count, double step)
{
    GeneralData doc;
    STLProcessor loader;
    BurTrajPlan planner;
    if (!loader.preprocessSTL(path, doc.modelDataManager_)) return 3;
    doc.processingState_.isSTLProcessed = true;
    doc.slicingData_.managedParams_.mode = SlicingMode::AA;
    doc.slicingData_.managedParams_.maxSliceCount = count;
    doc.boundaryData_.epsilon_ = 5.0;
    doc.boundaryData_.minStep_ = step;
    if (!planner.generateCuttingPlanes(doc)) return 4;
    const auto& cuts = doc.slicingData_.cuttingPlanes_;
    const auto& rings = doc.slicingData_.currentSliceResult_.internalBoundaries;
    if (cuts.empty() || cuts.size() != rings.size() ||
        (count > 0 && cuts.size() != static_cast<size_t>(count)) ||
        doc.boundaryData_.projectedContourLines_.size() < 3) return 5;
    const auto& center = doc.boundaryData_.projectedContourLines_[2];
    const auto arc = arcLengths(center);
    std::vector<std::pair<double, size_t>> order;
    for (size_t i = 0; i < cuts.size(); ++i) {
        const auto& pts = rings[i].points;
        if (pts.size() < 4 || (pts.front().position - pts.back().position).norm() > kContourContactMm)
            return 5;
        order.emplace_back(projectArc(center, arc, cuts[i].center), i);
    }
    std::sort(order.begin(), order.end());
    for (size_t i = 1; i < order.size(); ++i) {
        const size_t prev = order[i-1].second, cur = order[i].second;
        if (adjacentContoursTouch(rings[prev], rings[cur], {cuts[cur].center, cuts[cur].normal})) {
            std::cerr << "Adjacent contours " << i << " and " << i+1 << " intersect.\n";
            return 6;
        }
    }
    std::cout << cuts.size() << " closed contours; adjacent sections disjoint.\n";
    return 0;
}

struct Report {
    int planes = 0;
    double length = 0.0, meanGap = 0.0, minGap = 0.0, maxGap = 0.0, cv = 0.0;
    double halfFraction = 0.0; // fraction of planes inside the densest 25% window
};

Report evaluate(const Epiphyseal& lines, const Epiphyseal& slicingNodes,
                std::vector<double>& planeArcs)
{
    Report r;
    planeArcs.clear();
    const auto& center = lines[2];
    const auto arc = arcLengths(center);
    r.length = arc.back();
    if (slicingNodes.size() < 3) return r;
    const auto& nodes = slicingNodes[2];
    // Projected mode: every interior node becomes one plane.
    for (size_t i = 1; i + 1 < nodes.size(); ++i)
        planeArcs.push_back(projectArc(center, arc, nodes[i].position));
    std::sort(planeArcs.begin(), planeArcs.end());
    r.planes = static_cast<int>(planeArcs.size());
    std::vector<double> gaps;
    double prev = 0.0;
    for (double s : planeArcs) { gaps.push_back(s - prev); prev = s; }
    gaps.push_back(r.length - prev);
    r.meanGap = std::accumulate(gaps.begin(), gaps.end(), 0.0) / gaps.size();
    r.minGap = *std::min_element(gaps.begin(), gaps.end());
    r.maxGap = *std::max_element(gaps.begin(), gaps.end());
    double var = 0.0;
    for (double g : gaps) var += (g - r.meanGap) * (g - r.meanGap);
    r.cv = std::sqrt(var / gaps.size()) / std::max(1e-12, r.meanGap);
    // Densest window covering 25% of the length.
    const double w = 0.25 * r.length;
    int best = 0;
    for (size_t i = 0; i < planeArcs.size(); ++i) {
        int c = 0;
        for (size_t j = i; j < planeArcs.size() && planeArcs[j] <= planeArcs[i] + w; ++j) ++c;
        best = std::max(best, c);
    }
    r.halfFraction = r.planes ? static_cast<double>(best) / r.planes : 0.0;
    return r;
}

void printCurvatureStats(const std::vector<LinePoint>& center)
{
    std::vector<double> k;
    for (const auto& p : center) k.push_back(p.curvature);
    std::sort(k.begin(), k.end());
    auto q = [&](double f) { return k[std::min(k.size() - 1, static_cast<size_t>(f * (k.size() - 1)))]; };
    std::cout << "  center samples=" << center.size() << " curvature p50=" << q(0.5)
              << " p90=" << q(0.9) << " p99=" << q(0.99) << " max=" << k.back() << "\n";
}

bool run(BoundaryDetector& detector, const Epiphyseal& lines, int count, double epsilon,
         double minStep, const std::string& csvPrefix)
{
    double step = minStep;
    if (count > 0) {
        double length = arcLengths(lines[2]).back();
        step = length / (count + 1);
    }
    Epiphyseal adaptive, slicing;
    const bool a = detector.generateAdaptiveNodes(lines, adaptive, epsilon, step, count);
    const bool b = a && detector.buildSlicingNodes(lines, adaptive, slicing, step, count);
    if (!a || !b) { std::cout << "  adaptive=" << a << " slicing=" << b << " FAILED\n"; return false; }
    std::vector<double> planeArcs;
    const Report r = evaluate(lines, slicing, planeArcs);
    std::cout << std::fixed << std::setprecision(3)
              << "  count=" << count << " eps=" << epsilon << " step=" << step
              << " | planes=" << r.planes << " length=" << r.length
              << " meanGap=" << r.meanGap << " minGap=" << r.minGap << " maxGap=" << r.maxGap
              << " max/mean=" << r.maxGap / std::max(1e-12, r.meanGap)
              << " CV=" << r.cv << " densest25%=" << r.halfFraction * 100.0 << "%\n";
    if (count > 0 && (r.planes != count || r.minGap <= 0.0 || !std::isfinite(r.maxGap))) {
        std::cerr << "Invalid fixed-count section coverage\n";
        return false;
    }
    if (!csvPrefix.empty()) {
        std::ofstream f(csvPrefix + "_planes_c" + std::to_string(count) + ".csv");
        f << "arc\n";
        for (double s : planeArcs) f << s << "\n";
    }
    return true;
}

Epiphyseal syntheticRibbon(unsigned seed, double noiseMm)
{
    // Center: 400 mm straight, R=60 mm quarter arc, 400 mm straight, dense 0.5 mm.
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, noiseMm);
    std::vector<Eigen::Vector3d> c;
    for (double s = 0; s < 400; s += 0.5) c.emplace_back(s, 0, 0);
    const double R = 60.0;
    for (double t = 0; t < 1.5707963267948966; t += 0.5 / R) c.emplace_back(400 + R * std::sin(t), R - R * std::cos(t), 0);
    for (double s = 0; s <= 400; s += 0.5) c.emplace_back(400 + R, R + s, 0);
    Epiphyseal lines(3);
    for (auto p : c) {
        p += Eigen::Vector3d(noise(rng), noise(rng), 0);
        LinePoint lp{};
        lp.position = p + Eigen::Vector3d(0, 0, -50); lines[0].push_back(lp);
        lp.position = p + Eigen::Vector3d(0, 0, 50);  lines[1].push_back(lp);
        lp.position = p;                               lines[2].push_back(lp);
    }
    return lines;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc > 1 && std::string(argv[1]) == "--check-contours") {
        if (argc < 4 || argc > 5) return 2;
        return checkActualContours(argv[2], std::stoi(argv[3]), argc == 5 ? std::stod(argv[4]) : 50.0);
    }
    BoundaryDetector detector;
    if (argc < 3) {
        int failures = 0;
        for (double noise : {0.0, 0.05}) {
            Epiphyseal lines = syntheticRibbon(7, noise);
            detector.computeLineAttributes(lines);
            std::cout << "Synthetic ribbon noise=" << noise << " mm\n";
            printCurvatureStats(lines[2]);
            for (int count : {10, 20}) failures += run(detector, lines, count, 5.0, 50.0, "") ? 0 : 1;
        }
        return failures;
    }

    const std::string stl = argv[1];
    const int count = std::stoi(argv[2]);
    const double epsilon = argc > 3 ? std::stod(argv[3]) : 5.0;
    const double minStep = argc > 4 ? std::stod(argv[4]) : 50.0;
    const std::string csv = argc > 5 ? argv[5] : "";

    STLProcessor loader;
    ModelData model;
    if (!loader.preprocessSTL(stl, model)) { std::cerr << "load failed\n"; return 3; }
    BoundaryData boundaries;
    Epiphyseal intersections;
    if (!detector.detectBoundaries(model, boundaries, intersections) ||
        boundaries.projectedContourLines_.size() != 3) {
        std::cerr << "no projected contour lines\n";
        return 4;
    }
    const auto& lines = boundaries.projectedContourLines_;
    std::cout << "Model " << stl << "\n";
    printCurvatureStats(lines[2]);
    if (!csv.empty()) {
        const auto arc = arcLengths(lines[2]);
        std::ofstream f(csv + "_center.csv");
        f << "arc,curvature\n";
        for (size_t i = 0; i < lines[2].size(); ++i) f << arc[i] << "," << lines[2][i].curvature << "\n";
    }
    return run(detector, lines, count, epsilon, minStep, csv) ? 0 : 5;
}
