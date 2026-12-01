///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/ Copyright (c) Prusa Research 2016 - 2023 Vojtěch Bubník @bubnikv, Pavel Mikuš @Godrak, Lukáš Hejl @hejllukas
///|/ Copyright (c) Slic3r 2014 - 2015 Alessandro Ranellucci @alranel
///|/ Copyright (c) 2015 Maksim Derbasov @ntfshard
///|/
///|/ ported from lib/Slic3r/Layer.pm:
///|/ Copyright (c) Prusa Research 2016 - 2022 Vojtěch Bubník @bubnikv
///|/ Copyright (c) Slic3r 2011 - 2016 Alessandro Ranellucci @alranel
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#include "Layer.hpp"

#include <boost/log/trivial.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iterator>
#include <numeric>
#include <tuple>
#include <cassert>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "ClipperZUtils.hpp"
#include "ClipperUtils.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "Print.hpp"
#include "ShortestPath.hpp"
#include "SVG.hpp"
#include "BoundingBox.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExtrusionRole.hpp"
#include "libslic3r/LayerRegion.hpp"
#include "libslic3r/PerimeterGenerator.hpp"

#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/libslic3r.h"

namespace Slic3r
{

Layer::~Layer()
{
    this->lower_layer = this->upper_layer = nullptr;
    for (LayerRegion *region : m_regions)
        delete region;
    m_regions.clear();
}

// Test whether whether there are any slices assigned to this layer.
bool Layer::empty() const
{
    for (const LayerRegion *layerm : m_regions)
        if (layerm != nullptr && !layerm->slices().empty())
            // Non empty layer.
            return false;
    return true;
}

LayerRegion *Layer::add_region(const PrintRegion *print_region)
{
    m_regions.emplace_back(new LayerRegion(this, print_region));
    return m_regions.back();
}

// merge all regions' slices to get islands
void Layer::make_slices()
{
    {
        ExPolygons slices;
        if (m_regions.size() == 1)
        {
            // optimization: if we only have one region, take its slices
            slices = to_expolygons(m_regions.front()->slices().surfaces);
        }
        else
        {
            Polygons slices_p;
            for (LayerRegion *layerm : m_regions)
                polygons_append(slices_p, to_polygons(layerm->slices().surfaces));
            slices = union_safety_offset_ex(slices_p);
        }
        // lslices are sorted by topological order from outside to inside from the clipper union used above
        this->lslices = slices;
    }

    this->lslice_indices_sorted_by_print_order = chain_expolygons(this->lslices);
}

// used by Layer::build_up_down_graph()
// Shrink source polygons one by one, so that they will be separated if they were touching
// at vertices (non-manifold situation).
// Then convert them to Z-paths with Z coordinate indicating index of the source expolygon.
[[nodiscard]] static ClipperZUtils::ZPaths expolygons_to_zpaths_shrunk(const ExPolygons &expolygons, coord_t isrc)
{
    size_t num_paths = 0;
    for (const ExPolygon &expolygon : expolygons)
        num_paths += expolygon.num_contours();

    ClipperZUtils::ZPaths out;
    out.reserve(num_paths);

    Clipper2Lib::Paths64 contours;
    Clipper2Lib::Paths64 holes;
    Clipper2Lib::Clipper64 clipper;
    Clipper2Lib::ClipperOffset co;
    Clipper2Lib::Paths64 out2;

    // Top / bottom surfaces must overlap more than 2um to be chained into a Z graph.
    // Also a larger offset will likely be more robust on non-manifold input polygons.
    static constexpr const float delta = scaled<float>(0.001);
    // Don't scale the miter limit, it is a factor, not an absolute length!
    co.MiterLimit(3.);
    // Use the default zero edge merging distance. For this kind of safety offset the accuracy of normal direction is not important.
    //    co.ShortestEdgeLength = delta * ClipperOffsetShortestEdgeFactor;
    //    static constexpr const double accept_area_threshold_ccw = sqr(scaled<double>(0.1 * delta));
    // Such a small hole should not survive the shrinkage, it should grow over
    //    static constexpr const double accept_area_threshold_cw  = sqr(scaled<double>(0.2 * delta));

    for (const ExPolygon &expoly : expolygons)
    {
        contours.clear();
        co.Clear();
        co.AddPath(Slic3rPoints_to_ClipperPath(expoly.contour.points), JoinType::Miter, EndType::Polygon);
        co.Execute(-delta, contours); // Clipper2: delta first, result second
        //        size_t num_prev = out.size();
        if (!contours.empty())
        {
            holes.clear();
            for (const Polygon &hole : expoly.holes)
            {
                co.Clear();
                co.AddPath(Slic3rPoints_to_ClipperPath(hole.points), JoinType::Miter, EndType::Polygon);
                // Execute reorients the contours so that the outer most contour has a positive area. Thus the output
                // contours will be CCW oriented even though the input paths are CW oriented.
                // Offset is applied after contour reorientation, thus the signum of the offset value is reversed.
                out2.clear();
                co.Execute(delta, out2); // Clipper2: delta first, result second
                append(holes, std::move(out2));
            }
            // Subtract holes from the contours.
            if (!holes.empty())
            {
                clipper.Clear();
                clipper.AddSubject(contours);
                clipper.AddClip(holes);
                contours.clear();
                clipper.Execute(Clipper2Lib::ClipType::Difference, Clipper2Lib::FillRule::NonZero, contours);
            }
            for (const auto &contour : contours)
            {
                bool accept = true;
                // Trying to get rid of offset artifacts, that may be created due to numerical issues in offsetting algorithm
                // or due to self-intersections in the source polygons.
                //FIXME how reliable is it? Is it helpful or harmful? It seems to do more harm than good as it tends to punch holes
                // into existing ExPolygons.
#if 0
                if (contour.size() < 8) {
                    // Only accept contours with area bigger than some threshold.
                    double a = Clipper2Lib::Area(contour);
                    // Polygon has to be bigger than some threshold to be accepted.
                    // Hole to be accepted has to have an area slightly bigger than the non-hole, so it will not happen due to rounding errors,
                    // that a hole will be accepted without its outer contour.
                    accept = a > 0 ? a > accept_area_threshold_ccw : a < - accept_area_threshold_cw;
                }
#endif
                if (accept)
                {
                    out.emplace_back();
                    ClipperZUtils::ZPath &path = out.back();
                    path.reserve(contour.size());
                    for (const Clipper2Lib::Point64 &p : contour)
                        path.push_back({p.x, p.y, isrc});
                }
            }
        }
#if 0   // #ifndef NDEBUG
        // Test whether the expolygons in a single layer overlap.
        Polygons test;
        for (size_t i = num_prev; i < out.size(); ++ i)
            test.emplace_back(ClipperZUtils::from_zpath(out[i]));
        Polygons outside = diff(test, to_polygons(expoly));
        if (! outside.empty()) {
            BoundingBox bbox(get_extents(expoly));
            bbox.merge(get_extents(test));
            SVG svg(debug_out_path("expolygons_to_zpaths_shrunk-self-intersections.svg").c_str(), bbox);
            svg.draw(expoly, "blue");
            svg.draw(test, "green");
            svg.draw(outside, "red");
        }
        assert(outside.empty());
#endif  // NDEBUG
        ++isrc;
    }

    return out;
}

// This function reads Z values directly from polytree points to identify layer slice intersections.
// Re-enabled now that USINGZ is enabled in Clipper2.
// used by Layer::build_up_down_graph()
static void connect_layer_slices(Layer &below, Layer &above, const Clipper2Lib::PolyTree64 &polytree,
                                 const std::vector<std::pair<coord_t, coord_t>> &intersections,
                                 const coord_t offset_below, const coord_t offset_above
#ifndef NDEBUG
                                 ,
                                 const coord_t offset_end
#endif // NDEBUG
)
{
    class Visitor
    {
    public:
        Visitor(const std::vector<std::pair<coord_t, coord_t>> &intersections, Layer &below, Layer &above,
                const coord_t offset_below, const coord_t offset_above
#ifndef NDEBUG
                ,
                const coord_t offset_end
#endif // NDEBUG
                )
            : m_intersections(intersections)
            , m_below(below)
            , m_above(above)
            , m_offset_below(offset_below)
            , m_offset_above(offset_above)
#ifndef NDEBUG
            , m_offset_end(offset_end)
#endif // NDEBUG
        {
        }

        void visit(const Clipper2Lib::PolyPath64 &polynode)
        {
#ifndef NDEBUG
            auto assert_intersection_valid = [this](int i, int j)
            {
                assert(i < j);
                assert(i >= m_offset_below);
                assert(i < m_offset_above);
                assert(j >= m_offset_above);
                assert(j < m_offset_end);
                return true;
            };
#endif // NDEBUG
            if (polynode.Polygon().size() >= 3)
            {
                // If there is an intersection point, it should indicate which contours (one from layer below, the other from layer above) intersect.
                // Otherwise the contour is fully inside another contour.
                auto [i, j] = this->find_top_bottom_contour_ids_strict(polynode);
                bool found = false;
                if (i < 0 && j < 0)
                {
                    // This should not happen. It may only happen if the source contours had just self intersections or intersections with contours at the same layer.
                    // We may safely ignore such cases where the intersection area is meager.
                    double a = Clipper2Lib::Area(polynode.Polygon());
                    if (a < sqr(scaled<double>(0.001)))
                    {
                        // Ignore tiny overlaps. They are not worth resolving.
                    }
                    else
                    {
                        // We should not ignore large cases. Try to resolve the conflict by a majority of references.
                        std::tie(i, j) = this->find_top_bottom_contour_ids_approx(polynode);
                        // At least top or bottom should be resolved.
                        assert(i >= 0 || j >= 0);
                    }
                }
                if (j < 0)
                {
                    if (i < 0)
                    {
                        // this->find_top_bottom_contour_ids_approx() shoudl have made sure this does not happen.
                        assert(false);
                    }
                    else
                    {
                        assert(i >= m_offset_below && i < m_offset_above);
                        i -= m_offset_below;
                        j = this->find_other_contour_costly(polynode, m_above, j == -2);
                        found = j >= 0;
                    }
                }
                else if (i < 0)
                {
                    assert(j >= m_offset_above && j < m_offset_end);
                    j -= m_offset_above;
                    i = this->find_other_contour_costly(polynode, m_below, i == -2);
                    found = i >= 0;
                }
                else
                {
                    assert(assert_intersection_valid(i, j));
                    i -= m_offset_below;
                    j -= m_offset_above;
                    assert(i >= 0 && i < m_below.lslices_ex.size());
                    assert(j >= 0 && j < m_above.lslices_ex.size());
                    found = true;
                }
                if (found)
                {
                    assert(i >= 0 && i < m_below.lslices_ex.size());
                    assert(j >= 0 && j < m_above.lslices_ex.size());
                    // Subtract area of holes from the area of outer contour.
                    double area = Clipper2Lib::Area(polynode.Polygon());
                    for (int icontour = 0; icontour < polynode.Count(); ++icontour)
                        area -= Clipper2Lib::Area(polynode[icontour]->Polygon());
                    // Store the links and area into the contours.
                    LayerSlice::Links &links_below = m_below.lslices_ex[i].overlaps_above;
                    LayerSlice::Links &links_above = m_above.lslices_ex[j].overlaps_below;
                    LayerSlice::Link key{j};
                    auto it_below = std::lower_bound(links_below.begin(), links_below.end(), key,
                                                     [](auto &l, auto &r) { return l.slice_idx < r.slice_idx; });
                    if (it_below != links_below.end() && it_below->slice_idx == j)
                    {
                        it_below->area += area;
                    }
                    else
                    {
                        auto it_above = std::lower_bound(links_above.begin(), links_above.end(), key,
                                                         [](auto &l, auto &r) { return l.slice_idx < r.slice_idx; });
                        if (it_above != links_above.end() && it_above->slice_idx == i)
                        {
                            it_above->area += area;
                        }
                        else
                        {
                            // Insert into one of the two vectors.
                            bool take_below = false;
                            if (links_below.size() < LayerSlice::LinksStaticSize)
                                take_below = false;
                            else if (links_above.size() >= LayerSlice::LinksStaticSize)
                            {
                                size_t shift_below = links_below.end() - it_below;
                                size_t shift_above = links_above.end() - it_above;
                                take_below = shift_below < shift_above;
                            }
                            if (take_below)
                                links_below.insert(it_below, {j, float(area)});
                            else
                                links_above.insert(it_above, {i, float(area)});
                        }
                    }
                }
            }
            for (size_t i = 0; i < polynode.Count(); ++i)
                for (size_t j = 0; j < (*polynode[i]).Count(); ++j)
                    this->visit(*(*polynode[i])[j]);
        }

    private:
        // Find the indices of the contour below & above for an expolygon created as an intersection of two expolygons, one below, the other above.
        // Returns -1 if there is no point on the intersection refering bottom resp. top source expolygon.
        // Returns -2 if the intersection refers to multiple source expolygons on bottom resp. top layers.
        std::pair<int32_t, int32_t> find_top_bottom_contour_ids_strict(const Clipper2Lib::PolyPath64 &polynode) const
        {
            // If there is an intersection point, it should indicate which contours (one from layer below, the other from layer above) intersect.
            // Otherwise the contour is fully inside another contour.
            int32_t i = -1, j = -1;
            auto process_i = [&i, &j](coord_t k)
            {
                if (i == -1)
                    i = k;
                else if (i >= 0)
                {
                    if (i != k)
                    {
                        // Error: Intersection contour contains points of two or more source bottom contours.
                        i = -2;
                        if (j == -2)
                            // break
                            return true;
                    }
                }
                else
                    assert(i == -2);
                return false;
            };
            auto process_j = [&i, &j](coord_t k)
            {
                if (j == -1)
                    j = k;
                else if (j >= 0)
                {
                    if (j != k)
                    {
                        // Error: Intersection contour contains points of two or more source top contours.
                        j = -2;
                        if (i == -2)
                            // break
                            return true;
                    }
                }
                else
                    assert(j == -2);
                return false;
            };
            for (int icontour = 0; icontour <= polynode.Count(); ++icontour)
            {
                const Clipper2Lib::Path64 &contour = icontour == 0 ? polynode.Polygon()
                                                                   : polynode[icontour - 1]->Polygon();
                if (contour.size() >= 3)
                {
                    for (const Clipper2Lib::Point64 &pt : contour)
                        if (coord_t k = pt.z; k < 0)
                        {
                            const auto &intersection = m_intersections[-k - 1];
                            assert(intersection.first <= intersection.second);
                            if (intersection.first < m_offset_above ? process_i(intersection.first)
                                                                    : process_j(intersection.first))
                                goto end;
                            if (intersection.second < m_offset_above ? process_i(intersection.second)
                                                                     : process_j(intersection.second))
                                goto end;
                        }
                        else if (k < m_offset_above ? process_i(k) : process_j(k))
                            goto end;
                }
            }
        end:
            return {i, j};
        }

        // Find the indices of the contour below & above for an expolygon created as an intersection of two expolygons, one below, the other above.
        // This variant expects that the source expolygon assingment is not unique, it counts the majority.
        // Returns -1 if there is no point on the intersection refering bottom resp. top source expolygon.
        // Returns -2 if the intersection refers to multiple source expolygons on bottom resp. top layers.
        std::pair<int32_t, int32_t> find_top_bottom_contour_ids_approx(const Clipper2Lib::PolyPath64 &polynode) const
        {
            // 1) Collect histogram of contour references.
            struct HistoEl
            {
                int32_t id;
                int32_t count;
            };
            std::vector<HistoEl> histogram;
            {
                auto increment_counter = [&histogram](const int32_t i)
                {
                    auto it = std::lower_bound(histogram.begin(), histogram.end(), i,
                                               [](auto l, auto r) { return l.id < r; });
                    if (it == histogram.end() || it->id != i)
                        histogram.insert(it, HistoEl{i, int32_t(1)});
                    else
                        ++it->count;
                };
                for (int icontour = 0; icontour <= polynode.Count(); ++icontour)
                {
                    const Clipper2Lib::Path64 &contour = icontour == 0 ? polynode.Polygon()
                                                                       : polynode[icontour - 1]->Polygon();
                    if (contour.size() >= 3)
                    {
                        for (const Clipper2Lib::Point64 &pt : contour)
                            if (coord_t k = pt.z; k < 0)
                            {
                                const auto &intersection = m_intersections[-k - 1];
                                assert(intersection.first <= intersection.second);
                                increment_counter(intersection.first);
                                increment_counter(intersection.second);
                            }
                            else
                                increment_counter(k);
                    }
                }
                assert(!histogram.empty());
            }
            int32_t i = -1;
            int32_t j = -1;
            if (!histogram.empty())
            {
                // 2) Split the histogram to bottom / top.
                auto mid = std::upper_bound(histogram.begin(), histogram.end(), m_offset_above,
                                            [](auto l, auto r) { return l < r.id; });
                // 3) Sort the bottom / top parts separately.
                auto bottom_begin = histogram.begin();
                auto bottom_end = mid;
                auto top_begin = mid;
                auto top_end = histogram.end();
                std::sort(bottom_begin, bottom_end, [](auto l, auto r) { return l.count > r.count; });
                std::sort(top_begin, top_end, [](auto l, auto r) { return l.count > r.count; });
                double i_quality = 0;
                double j_quality = 0;
                if (bottom_begin != bottom_end)
                {
                    i = bottom_begin->id;
                    i_quality = std::next(bottom_begin) == bottom_end
                                    ? std::numeric_limits<double>::max()
                                    : double(bottom_begin->count) / std::next(bottom_begin)->count;
                }
                if (top_begin != top_end)
                {
                    j = top_begin->id;
                    j_quality = std::next(top_begin) == top_end
                                    ? std::numeric_limits<double>::max()
                                    : double(top_begin->count) / std::next(top_begin)->count;
                }
                // Expected to be called only if there are duplicate references to be resolved by the histogram.
                assert(i >= 0 || j >= 0);
                assert(i_quality < std::numeric_limits<double>::max() ||
                       j_quality < std::numeric_limits<double>::max());
                if (i >= 0 && i_quality < j_quality)
                {
                    // Force the caller to resolve the bottom references the costly but robust way.
                    assert(j >= 0);
                    // Twice the number of references for the best contour.
                    assert(j_quality >= 2.);
                    i = -2;
                }
                else if (j >= 0)
                {
                    // Force the caller to resolve the top reference the costly but robust way.
                    assert(i >= 0);
                    // Twice the number of references for the best contour.
                    assert(i_quality >= 2.);
                    j = -2;
                }
            }
            return {i, j};
        }

        static int32_t find_other_contour_costly(const Clipper2Lib::PolyPath64 &polynode, const Layer &other_layer,
                                                 bool other_has_duplicates)
        {
            if (!other_has_duplicates)
            {
                // The contour below is likely completely inside another contour above. Look-it up in the island above.
                Point pt(polynode.Polygon().front().x, polynode.Polygon().front().y);
                for (int i = int(other_layer.lslices_ex.size()) - 1; i >= 0; --i)
                    if (other_layer.lslices_ex[i].bbox.contains(pt) && other_layer.lslices[i].contains(pt))
                        return i;
                // The following shall not happen now as the source expolygons are being shrunk a bit before intersecting,
                // thus each point of each intersection polygon should fit completely inside one of the original (unshrunk) expolygons.
                assert(false);
            }
            // The comment below may not be valid anymore, see the comment above. However the code is used in case the polynode contains multiple references
            // to other_layer expolygons, thus the references are not unique.
            //
            // The check above might sometimes fail when the polygons overlap only on points, which causes the clipper to detect no intersection.
            // The problem happens rarely, mostly on simple polygons (in terms of number of points), but regardless of size!
            // example of failing link on two layers, each with single polygon without holes.
            // layer A = Polygon{(-24931238,-11153865),(-22504249,-8726874),(-22504249,11477151),(-23261469,12235585),(-23752371,12727276),(-25002495,12727276),(-27502745,10227026),(-27502745,-12727274),(-26504645,-12727274)}
            // layer B = Polygon{(-24877897,-11100524),(-22504249,-8726874),(-22504249,11477151),(-23244827,12218916),(-23752371,12727276),(-25002495,12727276),(-27502745,10227026),(-27502745,-12727274),(-26504645,-12727274)}
            // note that first point is not identical, and the check above picks (-24877897,-11100524) as the first contour point (polynode.Contour.front()).
            // that point is sadly slightly outisde of the layer A, so no link is detected, eventhough they are overlaping "completely"
            // polynode.Polygon() returns Path64 (no Z) so we can't use from_zpath
            // Convert Path64 to Points directly
            Points pts;
            pts.reserve(polynode.Polygon().size());
            for (const auto &pt : polynode.Polygon())
                pts.emplace_back(pt.x, pt.y);
            Polygons contour_poly{Polygon{std::move(pts)}};
            BoundingBox contour_aabb{contour_poly.front().points};
            int32_t i_largest = -1;
            double a_largest = 0;
            for (int i = int(other_layer.lslices_ex.size()) - 1; i >= 0; --i)
                if (contour_aabb.overlap(other_layer.lslices_ex[i].bbox))
                    // it is potentially slow, but should be executed rarely
                    if (Polygons overlap = intersection(contour_poly, other_layer.lslices[i]); !overlap.empty())
                    {
                        if (other_has_duplicates)
                        {
                            // Find the contour with the largest overlap. It is expected that the other overlap will be very small.
                            double a = area(overlap);
                            if (a > a_largest)
                            {
                                a_largest = a;
                                i_largest = i;
                            }
                        }
                        else
                        {
                            // Most likely there is just one contour that overlaps, however it is not guaranteed.
                            i_largest = i;
                            break;
                        }
                    }
            assert(i_largest >= 0);
            return i_largest;
        }

        const std::vector<std::pair<coord_t, coord_t>> &m_intersections;
        Layer &m_below;
        Layer &m_above;
        const coord_t m_offset_below;
        const coord_t m_offset_above;
#ifndef NDEBUG
        const coord_t m_offset_end;
#endif // NDEBUG
    } visitor(intersections, below, above, offset_below, offset_above
#ifndef NDEBUG
              ,
              offset_end
#endif // NDEBUG
    );

    for (size_t i = 0; i < polytree.Count(); ++i)
        visitor.visit(*polytree[i]);

#ifndef NDEBUG
    // Verify that only one directional link is stored: either from bottom slice up or from upper slice down.
    for (int32_t islice = 0; islice < below.lslices_ex.size(); ++islice)
    {
        LayerSlice::Links &links1 = below.lslices_ex[islice].overlaps_above;
        for (LayerSlice::Link &link1 : links1)
        {
            LayerSlice::Links &links2 = above.lslices_ex[link1.slice_idx].overlaps_below;
            assert(!std::binary_search(links2.begin(), links2.end(), link1,
                                       [](auto &l, auto &r) { return l.slice_idx < r.slice_idx; }));
        }
    }
    for (int32_t islice = 0; islice < above.lslices_ex.size(); ++islice)
    {
        LayerSlice::Links &links1 = above.lslices_ex[islice].overlaps_below;
        for (LayerSlice::Link &link1 : links1)
        {
            LayerSlice::Links &links2 = below.lslices_ex[link1.slice_idx].overlaps_above;
            assert(!std::binary_search(links2.begin(), links2.end(), link1,
                                       [](auto &l, auto &r) { return l.slice_idx < r.slice_idx; }));
        }
    }
#endif // NDEBUG

    // Scatter the links, but don't sort them yet.
    for (int32_t islice = 0; islice < int32_t(below.lslices_ex.size()); ++islice)
        for (LayerSlice::Link &link : below.lslices_ex[islice].overlaps_above)
            above.lslices_ex[link.slice_idx].overlaps_below.push_back({islice, link.area});
    for (int32_t islice = 0; islice < int32_t(above.lslices_ex.size()); ++islice)
        for (LayerSlice::Link &link : above.lslices_ex[islice].overlaps_below)
            below.lslices_ex[link.slice_idx].overlaps_above.push_back({islice, link.area});
    // Sort the links.
    for (LayerSlice &lslice : below.lslices_ex)
        std::sort(lslice.overlaps_above.begin(), lslice.overlaps_above.end(),
                  [](const LayerSlice::Link &l, const LayerSlice::Link &r) { return l.slice_idx < r.slice_idx; });
    for (LayerSlice &lslice : above.lslices_ex)
        std::sort(lslice.overlaps_below.begin(), lslice.overlaps_below.end(),
                  [](const LayerSlice::Link &l, const LayerSlice::Link &r) { return l.slice_idx < r.slice_idx; });
}

void Layer::build_up_down_graph(Layer &below, Layer &above)
{
    coord_t paths_below_offset = 0;
    ClipperZUtils::ZPaths paths_below = expolygons_to_zpaths_shrunk(below.lslices, paths_below_offset);
    coord_t paths_above_offset = paths_below_offset + coord_t(below.lslices.size());
    ClipperZUtils::ZPaths paths_above = expolygons_to_zpaths_shrunk(above.lslices, paths_above_offset);
#ifndef NDEBUG
    coord_t paths_end = paths_above_offset + coord_t(above.lslices.size());
#endif // NDEBUG

    // With USINGZ enabled, Z values are preserved through clipping operations.
    // Z encodes the source contour index.

    Clipper2Lib::Clipper64 clipper;
    Clipper2Lib::PolyTree64 result;
    ClipperZUtils::ClipperZIntersectionVisitor::Intersections intersections;
    ClipperZUtils::ClipperZIntersectionVisitor visitor(intersections);
    clipper.SetZCallback(visitor.clipper_callback());

    // Convert ZPaths to Paths64 with Z preserved
    Clipper2Lib::Paths64 paths_below_64 = ClipperZUtils::zpaths_to_paths64(paths_below);
    Clipper2Lib::Paths64 paths_above_64 = ClipperZUtils::zpaths_to_paths64(paths_above);

    clipper.AddSubject(paths_below_64);
    clipper.AddClip(paths_above_64);
    clipper.Execute(Clipper2Lib::ClipType::Intersection, Clipper2Lib::FillRule::NonZero, result);

    // With USINGZ enabled, use the original connect_layer_slices which reads Z directly
    connect_layer_slices(below, above, result, intersections, paths_below_offset, paths_above_offset
#ifndef NDEBUG
                         ,
                         paths_end
#endif // NDEBUG
    );
}

static inline bool layer_needs_raw_backup(const Layer *layer)
{
    return !(layer->regions().size() == 1 &&
             (layer->id() > 0 || layer->object()->config().elefant_foot_compensation.value == 0));
}

void Layer::backup_untyped_slices()
{
    if (layer_needs_raw_backup(this))
    {
        for (LayerRegion *layerm : m_regions)
            layerm->m_raw_slices = to_expolygons(layerm->slices().surfaces);
    }
    else
    {
        assert(m_regions.size() == 1);
        m_regions.front()->m_raw_slices.clear();
    }
}

void Layer::restore_untyped_slices()
{
    if (layer_needs_raw_backup(this))
    {
        for (LayerRegion *layerm : m_regions)
            layerm->m_slices.set(layerm->m_raw_slices, stInternal);
    }
    else
    {
        assert(m_regions.size() == 1);
        m_regions.front()->m_slices.set(this->lslices, stInternal);
    }
}

// Similar to Layer::restore_untyped_slices()
// To improve robustness of detect_surfaces_type() when reslicing (working with typed slices), see GH issue #7442.
// Only resetting layerm->slices if Slice::extra_perimeters is always zero or it will not be used anymore
// after the perimeter generator.
void Layer::restore_untyped_slices_no_extra_perimeters()
{
    if (layer_needs_raw_backup(this))
    {
        for (LayerRegion *layerm : m_regions)
            if (!layerm->region().config().extra_perimeters.value)
                layerm->m_slices.set(layerm->m_raw_slices, stInternal);
    }
    else
    {
        assert(m_regions.size() == 1);
        LayerRegion *layerm = m_regions.front();
        // This optimization is correct, as extra_perimeters are only reused by prepare_infill() with multi-regions.
        //if (! layerm->region().config().extra_perimeters.value)
        layerm->m_slices.set(this->lslices, stInternal);
    }
}

ExPolygons Layer::merged(float offset_scaled) const
{
    assert(offset_scaled >= 0.f);
    // If no offset is set, apply EPSILON offset before union, and revert it afterwards.
    float offset_scaled2 = 0;
    if (offset_scaled == 0.f)
    {
        offset_scaled = float(EPSILON);
        offset_scaled2 = float(-EPSILON);
    }
    Polygons polygons;
    for (LayerRegion *layerm : m_regions)
    {
        const PrintRegionConfig &config = layerm->region().config();
        // Our users learned to bend Slic3r to produce empty volumes to act as subtracters. Only add the region if it is non-empty.
        if (config.bottom_solid_layers > 0 || config.top_solid_layers > 0 || config.fill_density > 0. ||
            config.perimeters > 0)
            append(polygons, offset(layerm->slices().surfaces, offset_scaled));
    }
    ExPolygons out = union_ex(polygons);
    if (offset_scaled2 != 0.f)
        out = offset_ex(out, offset_scaled2);
    return out;
}

// If there is any incompatibility, separate LayerRegions have to be created.
inline bool has_compatible_dynamic_overhang_speed(const PrintRegionConfig &config,
                                                  const PrintRegionConfig &other_config)
{
    bool dynamic_overhang_speed_compatibility = config.enable_dynamic_overhang_speeds ==
                                                other_config.enable_dynamic_overhang_speeds;
    if (dynamic_overhang_speed_compatibility && config.enable_dynamic_overhang_speeds)
    {
        dynamic_overhang_speed_compatibility = config.overhang_speed_0 == other_config.overhang_speed_0 &&
                                               config.overhang_speed_1 == other_config.overhang_speed_1 &&
                                               config.overhang_speed_2 == other_config.overhang_speed_2 &&
                                               config.overhang_speed_3 == other_config.overhang_speed_3;
    }

    return dynamic_overhang_speed_compatibility;
}

// If there is any incompatibility, separate LayerRegions have to be created.
inline bool has_compatible_layer_regions(const PrintRegionConfig &config, const PrintRegionConfig &other_config)
{
    // Different cones must stay apart. Merged perimeters are stored on one region and would
    // all be written with that region's slope.
    return config.conical_slicing == other_config.conical_slicing &&
           config.conical_angle == other_config.conical_angle &&
           config.conical_slice_height == other_config.conical_slice_height &&
           config.perimeter_extruder == other_config.perimeter_extruder &&
           config.perimeters == other_config.perimeters && config.perimeter_speed == other_config.perimeter_speed &&
           config.external_perimeter_speed == other_config.external_perimeter_speed &&
           config.overhangs == other_config.overhangs &&
           config.opt_serialize("perimeter_extrusion_width") ==
               other_config.opt_serialize("perimeter_extrusion_width") &&
           config.thin_walls == other_config.thin_walls &&
           config.external_perimeters_first == other_config.external_perimeters_first &&
           config.outer_wall_layer_height == other_config.outer_wall_layer_height &&
           config.outer_wall_slope_antialiasing == other_config.outer_wall_slope_antialiasing &&
           config.outer_wall_scv == other_config.outer_wall_scv &&
           config.outer_wall_scv_ranges == other_config.outer_wall_scv_ranges &&
           config.zaa_enabled == other_config.zaa_enabled && config.zaa_min_height == other_config.zaa_min_height &&
           config.inner_wall_wave_amplitude == other_config.inner_wall_wave_amplitude &&
           config.inner_wall_wave_frequency == other_config.inner_wall_wave_frequency &&
           config.inner_wall_wave_phase == other_config.inner_wall_wave_phase &&
           config.interlock_wave_amplitude == other_config.interlock_wave_amplitude &&
           config.interlock_wave_frequency == other_config.interlock_wave_frequency &&
           config.interlock_wave_phase == other_config.interlock_wave_phase &&
           config.infill_overlap == other_config.infill_overlap &&
           has_compatible_dynamic_overhang_speed(config, other_config);
}

// Here the perimeters are created cummulatively for all layer regions sharing the same parameters influencing the perimeters.
// The perimeter paths and the thin fills (ExtrusionEntityCollection) are assigned to the first compatible layer region.
// The resulting fill surface is split back among the originating regions.
namespace
{

// Kuipers-style side blend for a painted 2-way or 3-way mix. The layer already
// prints one filament. Its share of the recipe sets how far the outer wall
// recedes: a full share stays at the surface, a small share pulls inward so
// the prouder layer underneath stays visible. The inner edge of the bead does
// not move.
struct ColorMixOverhangJob
{
    const ExPolygons *area;
    const std::vector<int> *pattern;
};

bool point_in_expolygons(const ExPolygons &area, const Point &point)
{
    for (const ExPolygon &polygon : area)
        if (polygon.contains(point, false))
            return true;
    return false;
}

int overhang_job_at(const Point &point, const std::vector<ColorMixOverhangJob> &jobs, int filament)
{
    for (size_t i = 0; i < jobs.size(); ++i)
    {
        bool used = false;
        for (int slot : *jobs[i].pattern)
            if (slot == filament)
            {
                used = true;
                break;
            }
        if (used && point_in_expolygons(*jobs[i].area, point))
            return int(i);
    }
    return -1;
}

float filament_share(const std::vector<int> &pattern, int filament)
{
    if (pattern.empty())
        return 1.f;
    int hits = 0;
    for (int slot : pattern)
        if (slot == filament)
            ++hits;
    return float(hits) / float(pattern.size());
}

bool probe_outside(const Point &origin, const Vec2d &direction, double distance_mm, const ExPolygons &slices)
{
    const Point probe(origin.x() + coord_t(std::llround(direction.x() * scale_(distance_mm))),
                      origin.y() + coord_t(std::llround(direction.y() * scale_(distance_mm))));
    return !point_in_expolygons(slices, probe);
}

Vec2d outward_normal(const Point &from, const Point &to, const ExPolygons &slices)
{
    const double dx = double(to.x() - from.x());
    const double dy = double(to.y() - from.y());
    const double length = std::hypot(dx, dy);
    if (length < 1.0)
        return Vec2d::Zero();
    const Vec2d right(dy / length, -dx / length);
    const Point mid(coord_t(std::llround((double(from.x()) + double(to.x())) * 0.5)),
                    coord_t(std::llround((double(from.y()) + double(to.y())) * 0.5)));
    const bool right_out = probe_outside(mid, right, 2.0, slices);
    const bool left_out = probe_outside(mid, Vec2d(-right.x(), -right.y()), 2.0, slices);
    if (right_out && !left_out)
        return right;
    if (left_out && !right_out)
        return Vec2d(-right.x(), -right.y());
    // Contours travel counterclockwise, so the right-hand side is outside.
    return right;
}

void shift_polyline_outward(Polyline &polyline, float outward_mm, const ExPolygons &slices)
{
    if (polyline.size() < 2 || std::abs(outward_mm) < 1e-4f)
        return;
    const double distance = scale_(double(outward_mm));
    const bool closed = polyline.points.front() == polyline.points.back();
    std::vector<Vec2d> normals(polyline.size(), Vec2d::Zero());
    const size_t segment_count = closed ? polyline.size() - 1 : polyline.size();
    for (size_t i = 1; i < segment_count; ++i)
    {
        const Vec2d normal = outward_normal(polyline.points[i - 1], polyline.points[i], slices);
        normals[i - 1] += normal;
        normals[i] += normal;
    }
    if (closed && polyline.size() > 2)
    {
        const Vec2d normal = outward_normal(polyline.points[polyline.size() - 2], polyline.points.back(), slices);
        normals[polyline.size() - 2] += normal;
        normals.front() += normal;
        normals.back() = normals.front();
    }
    for (size_t i = 0; i < polyline.size(); ++i)
    {
        const double length = normals[i].norm();
        if (length < 1e-8)
            continue;
        normals[i] /= length;
        polyline.points[i].x() += coord_t(std::llround(normals[i].x() * distance));
        polyline.points[i].y() += coord_t(std::llround(normals[i].y() * distance));
    }
}

struct OverhangRun
{
    Polyline polyline;
    int job{-1};
};

std::vector<OverhangRun> split_overhang_runs(const Polyline &polyline, const std::vector<ColorMixOverhangJob> &jobs,
                                             int filament)
{
    std::vector<Point> samples;
    samples.reserve(polyline.size());
    samples.push_back(polyline.points.front());
    for (size_t i = 1; i < polyline.size(); ++i)
    {
        const Point &from = polyline.points[i - 1];
        const Point &to = polyline.points[i];
        const double length_mm = unscale<double>(std::hypot(double(to.x() - from.x()), double(to.y() - from.y())));
        const int steps = std::max(1, int(std::ceil(length_mm)));
        for (int step = 1; step <= steps; ++step)
        {
            if (step == steps)
                samples.push_back(to);
            else
                samples.emplace_back(
                    coord_t(std::llround(double(from.x()) + double(to.x() - from.x()) * step / steps)),
                    coord_t(std::llround(double(from.y()) + double(to.y() - from.y()) * step / steps)));
        }
    }

    std::vector<OverhangRun> runs;
    OverhangRun current;
    current.job = overhang_job_at(samples.front(), jobs, filament);
    current.polyline.points.push_back(samples.front());
    for (size_t i = 1; i < samples.size(); ++i)
    {
        const int job = overhang_job_at(samples[i], jobs, filament);
        if (job != current.job)
        {
            current.polyline.points.push_back(samples[i]);
            if (current.polyline.size() >= 2)
                runs.push_back(std::move(current));
            current = OverhangRun{};
            current.job = job;
            current.polyline.points.push_back(samples[i]);
        }
        else
            current.polyline.points.push_back(samples[i]);
    }
    if (current.polyline.size() >= 2)
        runs.push_back(std::move(current));
    return runs;
}

void recess_outer_wall(ExtrusionPath &path, float weight, float nozzle_mm, const ExPolygons &slices)
{
    const float nominal = path.width();
    if (!(nominal > 0.05f))
        return;
    const float max_recede = std::min(nominal * 0.65f, nozzle_mm * 0.75f);
    const float recede = max_recede * (1.f - std::clamp(weight, 0.f, 1.f));
    const float new_width = std::max(nominal * 0.35f, nominal - recede);
    if (nominal - new_width <= 0.02f)
        return;
    shift_polyline_outward(path.polyline, -0.5f * (nominal - new_width), slices);
    path.attributes().width = new_width;
    path.attributes().mm3_per_mm *= double(new_width / nominal);
}

// True when `path` must be replaced by `out`. A uniform wall is edited in place.
bool modulate_outer_wall(ExtrusionPath &path, std::vector<ExtrusionPath> &out,
                         const std::vector<ColorMixOverhangJob> &jobs, int filament, float nozzle_mm,
                         const ExPolygons &slices)
{
    out.clear();
    if (!path.role().is_external_perimeter() || path.role().is_bridge() || path.polyline.size() < 2)
        return false;
    const auto runs = split_overhang_runs(path.polyline, jobs, filament);
    bool painted = false;
    for (const OverhangRun &run : runs)
        if (run.job >= 0)
            painted = true;
    if (!painted)
        return false;

    if (runs.size() == 1)
    {
        recess_outer_wall(path, filament_share(*jobs[runs.front().job].pattern, filament), nozzle_mm, slices);
        return false;
    }

    out.reserve(runs.size());
    for (const OverhangRun &run : runs)
    {
        ExtrusionPath piece(run.polyline, path.attributes());
        if (run.job >= 0)
            recess_outer_wall(piece, filament_share(*jobs[run.job].pattern, filament), nozzle_mm, slices);
        out.push_back(std::move(piece));
    }
    return true;
}

bool modulate_wall_paths(ExtrusionPaths &paths, std::vector<ExtrusionPath> &out,
                         const std::vector<ColorMixOverhangJob> &jobs, int filament, float nozzle_mm,
                         const ExPolygons &slices)
{
    bool split = false;
    std::vector<ExtrusionPath> produced;
    for (ExtrusionPath &path : paths)
    {
        std::vector<ExtrusionPath> pieces;
        if (modulate_outer_wall(path, pieces, jobs, filament, nozzle_mm, slices))
        {
            split = true;
            for (ExtrusionPath &piece : pieces)
                produced.push_back(std::move(piece));
        }
        else
            produced.push_back(path);
    }
    if (split)
        out = std::move(produced);
    return split;
}

void apply_color_mix_overhang_collection(ExtrusionEntityCollection &collection,
                                         const std::vector<ColorMixOverhangJob> &jobs, int filament, float nozzle_mm,
                                         const ExPolygons &slices)
{
    ExtrusionEntitiesPtr kept;
    kept.reserve(collection.entities.size());
    for (ExtrusionEntity *entity : collection.entities)
    {
        if (auto *child = dynamic_cast<ExtrusionEntityCollection *>(entity))
        {
            apply_color_mix_overhang_collection(*child, jobs, filament, nozzle_mm, slices);
            kept.push_back(entity);
            continue;
        }

        std::vector<ExtrusionPath> pieces;
        bool split = false;
        if (auto *loop = dynamic_cast<ExtrusionLoop *>(entity))
            split = modulate_wall_paths(loop->paths, pieces, jobs, filament, nozzle_mm, slices);
        else if (auto *multi = dynamic_cast<ExtrusionMultiPath *>(entity))
            split = modulate_wall_paths(multi->paths, pieces, jobs, filament, nozzle_mm, slices);
        else if (auto *path = dynamic_cast<ExtrusionPath *>(entity))
            split = modulate_outer_wall(*path, pieces, jobs, filament, nozzle_mm, slices);

        if (!split)
        {
            kept.push_back(entity);
            continue;
        }
        delete entity;
        for (ExtrusionPath &piece : pieces)
            kept.push_back(new ExtrusionPath(std::move(piece)));
    }
    collection.entities.swap(kept);
}

// The first coex tool stays on the original wall. The second translates by about
// half a line width along the rotation line. A third tool translates the same
// distance perpendicular to that line, so two partners sit outward in different
// directions. rotation_deg spins the arrangement.
Vec2d coex_wall_shift_mm(int filament, const std::vector<int> &tools, uint8_t count, float rotation_deg,
                         float nozzle_mm)
{
    if (count < 2 || tools.size() < 2)
        return Vec2d::Zero();
    if (filament == tools[0])
        return Vec2d::Zero();
    const float reach = std::clamp(0.5f * nozzle_mm, 0.15f, 0.5f);
    const double rad = double(rotation_deg) * (M_PI / 180.0);
    const Vec2d along(std::cos(rad), std::sin(rad));
    if (filament == tools[1])
        return along * double(reach);
    if (count >= 3 && tools.size() >= 3 && filament == tools[2])
        return Vec2d(-along.y(), along.x()) * double(reach);
    return Vec2d::Zero();
}

struct CoexShiftJob
{
    const ExPolygons *area{nullptr};
    // Tool offset in mm. The first coex tool stays put; partner tools translate the
    // painted shell (outer, inner, infill) by this vector. remove drops the bead
    // instead, so another tool can print it once on this layer.
    Vec2d shift_mm{Vec2d::Zero()};
    bool remove{false};
    // Inner perimeters and gap fill in a coex island are rehomed onto this layer's
    // coex tool. Those jobs only match inner paths; outer jobs only match outer walls.
    bool inner{false};
};

// Which coextruded tool owns this layer's single outer wall. Two tools alternate.
// Three tools cycle. The other tools do not print a wall on this layer.
int coex_layer_tool(const std::vector<int> &tools, uint8_t count, size_t layer_id,
                    const std::vector<int> &schedule)
{
    if (schedule.size() >= 2)
        return schedule[layer_id % schedule.size()];
    const int n = std::min(int(count), int(tools.size()));
    if (n < 2)
        return -1;
    return tools[layer_id % size_t(n)];
}

int coex_shift_job_at(const Point &point, const std::vector<CoexShiftJob> &jobs, bool inner)
{
    for (size_t i = 0; i < jobs.size(); ++i)
        if (jobs[i].inner == inner && jobs[i].area != nullptr && point_in_expolygons(*jobs[i].area, point))
            return int(i);
    return -1;
}

bool is_coex_inner_path(const ExtrusionPath &path)
{
    if (path.polyline.size() < 2 || path.role().is_bridge())
        return false;
    if (path.role() == ExtrusionRole::GapFill)
        return true;
    return path.role().is_perimeter() && !path.role().is_external_perimeter() &&
           !path.role().has(ExtrusionRoleModifier::Interlocking) &&
           !path.role().has(ExtrusionRoleModifier::Serpentine);
}

// Translate a coex wall by the tool-offset vector. Inner walls move with the outer
// wall so the shell stays nested; inward-only clipping used to hide this shift.
void nudge_outer_wall(Polyline &polyline, const Vec2d &shift_mm, const ExPolygons & /*slices*/)
{
    if (polyline.size() < 2 || shift_mm.squaredNorm() < 1e-8)
        return;
    const coord_t dx = coord_t(std::llround(scale_(shift_mm.x())));
    const coord_t dy = coord_t(std::llround(scale_(shift_mm.y())));
    if (dx == 0 && dy == 0)
        return;
    for (Point &point : polyline.points)
    {
        point.x() += dx;
        point.y() += dy;
    }
}

// True when `path` must be replaced by `out`. Outer walls are shifted or dropped so
// the layer's coex tool prints them once. Inner walls in the same island are dropped
// here and re-emitted on that tool so the outer bead has the same filament inside.
bool shift_coex_wall(ExtrusionPath &path, std::vector<ExtrusionPath> &out, const std::vector<CoexShiftJob> &jobs,
                     const ExPolygons &slices)
{
    out.clear();
    const bool inner = is_coex_inner_path(path);
    const bool outer = path.role().is_external_perimeter() && !path.role().is_bridge() && path.polyline.size() >= 2;
    if ((!inner && !outer) || path.polyline.size() < 2)
        return false;
    std::vector<Point> samples;
    samples.reserve(path.polyline.size());
    samples.push_back(path.polyline.points.front());
    for (size_t i = 1; i < path.polyline.size(); ++i)
    {
        const Point &from = path.polyline.points[i - 1];
        const Point &to = path.polyline.points[i];
        const double length_mm = unscale<double>(std::hypot(double(to.x() - from.x()), double(to.y() - from.y())));
        const int steps = std::max(1, int(std::ceil(length_mm)));
        for (int step = 1; step <= steps; ++step)
        {
            if (step == steps)
                samples.push_back(to);
            else
                samples.emplace_back(
                    coord_t(std::llround(double(from.x()) + double(to.x() - from.x()) * step / steps)),
                    coord_t(std::llround(double(from.y()) + double(to.y() - from.y()) * step / steps)));
        }
    }

    struct Run
    {
        Polyline polyline;
        int job{-1};
    };
    std::vector<Run> pieces;
    Run current;
    current.job = coex_shift_job_at(samples.front(), jobs, inner);
    current.polyline.points.push_back(samples.front());
    for (size_t i = 1; i < samples.size(); ++i)
    {
        const int job = coex_shift_job_at(samples[i], jobs, inner);
        if (job != current.job)
        {
            current.polyline.points.push_back(samples[i]);
            if (current.polyline.size() >= 2)
                pieces.push_back(std::move(current));
            current = Run{};
            current.job = job;
            current.polyline.points.push_back(samples[i]);
        }
        else
            current.polyline.points.push_back(samples[i]);
    }
    if (current.polyline.size() >= 2)
        pieces.push_back(std::move(current));

    bool painted = false;
    for (const Run &run : pieces)
        if (run.job >= 0)
            painted = true;
    if (!painted)
        return false;

    if (pieces.size() == 1)
    {
        const int job = pieces.front().job;
        if (job < 0)
            return false;
        if (jobs[size_t(job)].remove)
        {
            out.clear();
            return true;
        }
        nudge_outer_wall(path.polyline, jobs[size_t(job)].shift_mm, slices);
        return false;
    }

    out.reserve(pieces.size());
    for (const Run &run : pieces)
    {
        if (run.job >= 0 && jobs[size_t(run.job)].remove)
            continue;
        ExtrusionPath piece(run.polyline, path.attributes());
        if (run.job >= 0)
            nudge_outer_wall(piece.polyline, jobs[size_t(run.job)].shift_mm, slices);
        out.push_back(std::move(piece));
    }
    return true;
}

bool shift_coex_wall_paths(ExtrusionPaths &paths, std::vector<ExtrusionPath> &out, const std::vector<CoexShiftJob> &jobs,
                           const ExPolygons &slices)
{
    bool split = false;
    std::vector<ExtrusionPath> produced;
    for (ExtrusionPath &path : paths)
    {
        std::vector<ExtrusionPath> pieces;
        if (shift_coex_wall(path, pieces, jobs, slices))
        {
            split = true;
            for (ExtrusionPath &piece : pieces)
                produced.push_back(std::move(piece));
        }
        else
            produced.push_back(path);
    }
    if (split)
        out = std::move(produced);
    return split;
}

void apply_coex_wall_shift_collection(ExtrusionEntityCollection &collection, const std::vector<CoexShiftJob> &jobs,
                                      const ExPolygons &slices)
{
    if (jobs.empty())
        return;
    ExtrusionEntitiesPtr kept;
    kept.reserve(collection.entities.size());
    for (ExtrusionEntity *entity : collection.entities)
    {
        if (auto *child = dynamic_cast<ExtrusionEntityCollection *>(entity))
        {
            apply_coex_wall_shift_collection(*child, jobs, slices);
            kept.push_back(entity);
            continue;
        }

        std::vector<ExtrusionPath> pieces;
        bool split = false;
        if (auto *loop = dynamic_cast<ExtrusionLoop *>(entity))
            split = shift_coex_wall_paths(loop->paths, pieces, jobs, slices);
        else if (auto *multi = dynamic_cast<ExtrusionMultiPath *>(entity))
            split = shift_coex_wall_paths(multi->paths, pieces, jobs, slices);
        else if (auto *path = dynamic_cast<ExtrusionPath *>(entity))
            split = shift_coex_wall(*path, pieces, jobs, slices);

        if (!split)
        {
            kept.push_back(entity);
            continue;
        }
        delete entity;
        for (ExtrusionPath &piece : pieces)
            kept.push_back(new ExtrusionPath(std::move(piece)));
    }
    collection.entities.swap(kept);
}

// Copy the outer wall, still on its original path, for the other coextrusion tools,
// and the inner walls that will be rehomed onto this layer's coex tool so the outer
// bead has the same filament to bond to. The home tool is nudged in place afterwards.
// Partners and rehomed inner walls are emitted later as extra beads, so the infill
// underneath is never replaced by a fresh perimeter shell.
void capture_coex_partner_walls(Layer &layer, const std::vector<const Layer::ColorMixTopStripe *> &stripes)
{
    layer.coex_partner_walls.clear();
    layer.coex_anchor_stripes.clear();
    if (stripes.empty())
        return;

    for (const Layer::ColorMixTopStripe *stripe : stripes)
    {
        if (stripe == nullptr || stripe->area.empty() || stripe->pattern.size() < 2)
            continue;
        Layer::CoexAnchorStripe anchor;
        anchor.area = stripe->area;
        anchor.tools = stripe->pattern;
        anchor.coex_count = stripe->coex_count;
        anchor.schedule = stripe->schedule;
        anchor.rotation_deg = stripe->coex_rotation_deg;
        layer.coex_anchor_stripes.push_back(std::move(anchor));
    }

    auto stripe_at = [&](const Point &point) -> int
    {
        for (size_t i = 0; i < stripes.size(); ++i)
            if (stripes[i] != nullptr && point_in_expolygons(stripes[i]->area, point))
                return int(i);
        return -1;
    };

    auto take_path = [&](const ExtrusionPath &path, int home_filament, int slice_index, int island_index)
    {
        const bool inner = is_coex_inner_path(path);
        const bool outer = path.role().is_external_perimeter() && !path.role().is_bridge() && path.polyline.size() >= 2;
        if (!inner && !outer)
            return;

        std::vector<Point> samples;
        samples.reserve(path.polyline.size());
        samples.push_back(path.polyline.points.front());
        for (size_t i = 1; i < path.polyline.size(); ++i)
        {
            const Point &from = path.polyline.points[i - 1];
            const Point &to = path.polyline.points[i];
            const double length_mm =
                unscale<double>(std::hypot(double(to.x() - from.x()), double(to.y() - from.y())));
            const int steps = std::max(1, int(std::ceil(length_mm)));
            for (int step = 1; step <= steps; ++step)
            {
                if (step == steps)
                    samples.push_back(to);
                else
                    samples.emplace_back(
                        coord_t(std::llround(double(from.x()) + double(to.x() - from.x()) * step / steps)),
                        coord_t(std::llround(double(from.y()) + double(to.y() - from.y()) * step / steps)));
            }
        }

        struct Run
        {
            Polyline polyline;
            int stripe{-1};
        };
        std::vector<Run> pieces;
        Run current;
        current.stripe = stripe_at(samples.front());
        current.polyline.points.push_back(samples.front());
        for (size_t i = 1; i < samples.size(); ++i)
        {
            const int stripe = stripe_at(samples[i]);
            if (stripe != current.stripe)
            {
                current.polyline.points.push_back(samples[i]);
                if (current.polyline.size() >= 2 && current.stripe >= 0)
                    pieces.push_back(std::move(current));
                current = Run{};
                current.stripe = stripe;
                current.polyline.points.push_back(samples[i]);
            }
            else
                current.polyline.points.push_back(samples[i]);
        }
        if (current.polyline.size() >= 2 && current.stripe >= 0)
            pieces.push_back(std::move(current));

        for (Run &run : pieces)
        {
            const Layer::ColorMixTopStripe &stripe = *stripes[size_t(run.stripe)];
            Layer::CoexPartnerWall wall;
            wall.polyline = std::move(run.polyline);
            wall.attrs = path.attributes();
            wall.home_filament = home_filament;
            wall.slice_index = slice_index;
            wall.island_index = island_index;
            wall.tools = stripe.pattern;
            wall.coex_count = stripe.coex_count;
            wall.rotation_deg = stripe.coex_rotation_deg;
            wall.schedule = stripe.schedule;
            wall.inner = inner;
            layer.coex_partner_walls.push_back(std::move(wall));
        }
    };

    std::function<void(const ExtrusionEntity *, int, int, int)> walk =
        [&](const ExtrusionEntity *entity, int home_filament, int slice_index, int island_index)
    {
        if (entity == nullptr)
            return;
        if (const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity))
        {
            for (const ExtrusionEntity *child : collection->entities)
                walk(child, home_filament, slice_index, island_index);
            return;
        }
        if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(entity))
        {
            for (const ExtrusionPath &path : loop->paths)
                take_path(path, home_filament, slice_index, island_index);
            return;
        }
        if (const auto *multi = dynamic_cast<const ExtrusionMultiPath *>(entity))
        {
            for (const ExtrusionPath &path : multi->paths)
                take_path(path, home_filament, slice_index, island_index);
            return;
        }
        if (const auto *path = dynamic_cast<const ExtrusionPath *>(entity))
            take_path(*path, home_filament, slice_index, island_index);
    };

    for (size_t slice_index = 0; slice_index < layer.lslices_ex.size(); ++slice_index)
    {
        const LayerSlice &lslice = layer.lslices_ex[slice_index];
        for (size_t island_index = 0; island_index < lslice.islands.size(); ++island_index)
        {
            const LayerIsland &island = lslice.islands[island_index];
            if (island.perimeters.empty())
                continue;
            LayerRegion *home = layer.get_region(int(island.perimeters.region()));
            const int home_filament = home->region().config().perimeter_extruder.value - 1;
            for (uint32_t entity_index : island.perimeters)
            {
                if (entity_index >= home->perimeters().entities.size())
                    continue;
                walk(home->perimeters().entities[entity_index], home_filament, int(slice_index), int(island_index));
            }
        }
    }
}

} // namespace

void Layer::emit_coex_partner_walls()
{
    if (coex_partner_walls.empty())
        return;

    const ConfigOptionFloats &nozzles = object()->print()->config().nozzle_diameter;
    struct Bucket
    {
        int slice{0};
        int island{0};
        int region{0};
        ExtrusionEntityCollection *collection{nullptr};
    };
    std::vector<Bucket> buckets;

    auto bucket_for = [&](int slice, int island, int region) -> ExtrusionEntityCollection *
    {
        for (const Bucket &bucket : buckets)
            if (bucket.slice == slice && bucket.island == island && bucket.region == region)
                return bucket.collection;
        auto *collection = new ExtrusionEntityCollection();
        collection->no_sort = true;
        LayerRegion *dest = get_region(region);
        const uint32_t begin = uint32_t(dest->m_fills.entities.size());
        dest->m_fills.entities.push_back(collection);
        if (slice >= 0 && size_t(slice) < lslices_ex.size())
        {
            LayerSlice &lslice = lslices_ex[size_t(slice)];
            if (island >= 0 && size_t(island) < lslice.islands.size())
                lslice.islands[size_t(island)].add_fill_range(
                    LayerExtrusionRange{uint32_t(region), {begin, begin + 1}});
        }
        buckets.push_back(Bucket{slice, island, region, collection});
        return collection;
    };

    for (const CoexPartnerWall &src : coex_partner_walls)
    {
        const int tool = coex_layer_tool(src.tools, src.coex_count, id(), src.schedule);
        if (tool < 0 || tool == src.home_filament)
            continue;
        const float nozzle_mm = nozzles.values.empty()
                                    ? 0.4f
                                    : float(nozzles.values[size_t(std::min(tool, int(nozzles.values.size()) - 1))]);
        const Vec2d shift = coex_wall_shift_mm(tool, src.tools, src.coex_count, src.rotation_deg, nozzle_mm);
        if (!src.inner && shift.squaredNorm() < 1e-8)
            continue;
        int dest = -1;
        for (size_t i = 0; i < m_regions.size(); ++i)
        {
            if (m_regions[i]->region().config().perimeter_extruder.value == tool + 1)
            {
                dest = int(i);
                break;
            }
        }
        if (dest < 0)
            continue;
        Polyline polyline = src.polyline;
        nudge_outer_wall(polyline, shift, lslices);
        if (polyline.size() < 2)
            continue;
        bucket_for(src.slice_index, src.island_index, dest)
            ->entities.push_back(new ExtrusionPath(std::move(polyline), src.attrs));
    }
    coex_partner_walls.clear();
}

void Layer::rehome_coex_infill()
{
    if (coex_anchor_stripes.empty())
        return;

    const ConfigOptionFloats &nozzles = object()->print()->config().nozzle_diameter;
    auto nozzle_for = [&](int tool) -> float
    {
        if (nozzles.values.empty())
            return 0.4f;
        return float(nozzles.values[size_t(std::min(std::max(tool, 0), int(nozzles.values.size()) - 1))]);
    };

    auto region_for_tool = [&](int filament) -> int
    {
        if (filament < 0)
            return -1;
        const int want = filament + 1;
        int fallback = -1;
        for (size_t i = 0; i < m_regions.size(); ++i)
        {
            const auto &cfg = m_regions[i]->region().config();
            if (cfg.solid_infill_extruder.value == want)
                return int(i);
            if (fallback < 0 && (cfg.infill_extruder.value == want || cfg.perimeter_extruder.value == want))
                fallback = int(i);
        }
        return fallback;
    };

    auto skip_role = [](const ExtrusionRole &role)
    {
        if (role.is_bridge() || role.is_external_perimeter())
            return true;
        if (role.is_perimeter() && role != ExtrusionRole::GapFill)
            return true;
        if (role.has(ExtrusionRoleModifier::Ironing))
            return true;
        return !role.is_infill() && role != ExtrusionRole::GapFill;
    };

    struct Bucket
    {
        int slice{0};
        int island{0};
        int region{0};
        ExtrusionEntityCollection *collection{nullptr};
    };
    std::vector<Bucket> buckets;
    auto bucket_for = [&](int slice, int island, int region) -> ExtrusionEntityCollection *
    {
        for (const Bucket &bucket : buckets)
            if (bucket.slice == slice && bucket.island == island && bucket.region == region)
                return bucket.collection;
        auto *collection = new ExtrusionEntityCollection();
        collection->no_sort = true;
        LayerRegion *dest = get_region(region);
        const uint32_t begin = uint32_t(dest->m_fills.entities.size());
        dest->m_fills.entities.push_back(collection);
        if (slice >= 0 && size_t(slice) < lslices_ex.size())
        {
            LayerSlice &lslice = lslices_ex[size_t(slice)];
            if (island >= 0 && size_t(island) < lslice.islands.size())
                lslice.islands[size_t(island)].add_fill_range(
                    LayerExtrusionRange{uint32_t(region), {begin, begin + 1}});
        }
        buckets.push_back(Bucket{slice, island, region, collection});
        return collection;
    };

    auto emit_piece = [&](int slice, int island, int dest, Polyline &&pl, const ExtrusionAttributes &attrs,
                          bool oriented)
    {
        if (pl.size() < 2 || dest < 0)
            return;
        if (oriented)
            bucket_for(slice, island, dest)->entities.push_back(new ExtrusionPathOriented(std::move(pl), attrs));
        else
            bucket_for(slice, island, dest)->entities.push_back(new ExtrusionPath(std::move(pl), attrs));
    };

    auto split_path = [&](const ExtrusionPath &path, int current_region, int slice, int island,
                          std::vector<ExtrusionPath> &kept) -> bool
    {
        if (skip_role(path.role()) || path.polyline.size() < 2)
            return false;
        const ExtrusionAttributes attrs = path.attributes();
        Polylines remaining{path.polyline};
        bool moved = false;
        for (const CoexAnchorStripe &stripe : coex_anchor_stripes)
        {
            const int tool = coex_layer_tool(stripe.tools, stripe.coex_count, id(), stripe.schedule);
            const int dest = region_for_tool(tool);
            if (tool < 0 || stripe.area.empty())
                continue;
            const Vec2d shift = coex_wall_shift_mm(tool, stripe.tools, stripe.coex_count, stripe.rotation_deg,
                                                   nozzle_for(tool));
            const bool rehome = dest >= 0 && dest != current_region;
            if (!rehome && shift.squaredNorm() < 1e-8)
                continue;
            Polylines next_remaining;
            next_remaining.reserve(remaining.size());
            for (Polyline &pl : remaining)
            {
                if (pl.size() < 2)
                    continue;
                Polylines inside = intersection_pl(pl, stripe.area);
                Polylines outside = diff_pl(pl, stripe.area);
                for (Polyline &piece : inside)
                {
                    if (piece.size() < 2)
                        continue;
                    nudge_outer_wall(piece, shift, lslices);
                    if (piece.size() < 2)
                        continue;
                    if (rehome)
                    {
                        emit_piece(slice, island, dest, std::move(piece), attrs, !path.can_reverse());
                        moved = true;
                    }
                    else
                    {
                        next_remaining.push_back(std::move(piece));
                        moved = true;
                    }
                }
                for (Polyline &piece : outside)
                    if (piece.size() >= 2)
                        next_remaining.push_back(std::move(piece));
            }
            remaining = std::move(next_remaining);
        }
        if (!moved)
            return false;
        kept.reserve(remaining.size());
        for (Polyline &pl : remaining)
            if (pl.size() >= 2)
                kept.emplace_back(std::move(pl), attrs);
        return true;
    };

    auto append_kept = [](ExtrusionEntitiesPtr &rebuilt, std::vector<ExtrusionPath> &kept, bool oriented)
    {
        for (ExtrusionPath &piece : kept)
        {
            if (oriented)
                rebuilt.push_back(new ExtrusionPathOriented(std::move(piece.polyline), piece.attributes()));
            else
                rebuilt.push_back(new ExtrusionPath(std::move(piece)));
        }
    };

    for (size_t slice_index = 0; slice_index < lslices_ex.size(); ++slice_index)
    {
        LayerSlice &lslice = lslices_ex[slice_index];
        for (size_t island_index = 0; island_index < lslice.islands.size(); ++island_index)
        {
            LayerIsland &island = lslice.islands[island_index];
            const size_t n_ranges = island.fills.size();
            for (size_t ri = 0; ri < n_ranges; ++ri)
            {
                const LayerExtrusionRange range = island.fills[ri];
                if (range.region() >= m_regions.size())
                    continue;
                const int current_region = int(range.region());
                LayerRegion *lr = get_region(current_region);
                for (uint32_t ei = *range.begin(); ei < *range.end(); ++ei)
                {
                    if (ei >= lr->m_fills.entities.size())
                        continue;
                    auto *eec = dynamic_cast<ExtrusionEntityCollection *>(lr->m_fills.entities[ei]);
                    if (eec == nullptr)
                        continue;
                    ExtrusionEntitiesPtr rebuilt;
                    rebuilt.reserve(eec->entities.size());
                    bool changed = false;
                    for (ExtrusionEntity *child : eec->entities)
                    {
                        if (auto *path = dynamic_cast<ExtrusionPath *>(child))
                        {
                            std::vector<ExtrusionPath> kept;
                            if (!split_path(*path, current_region, int(slice_index), int(island_index), kept))
                            {
                                rebuilt.push_back(child);
                                continue;
                            }
                            changed = true;
                            const bool oriented = !path->can_reverse();
                            delete child;
                            append_kept(rebuilt, kept, oriented);
                            continue;
                        }
                        if (auto *multi = dynamic_cast<ExtrusionMultiPath *>(child))
                        {
                            ExtrusionPaths produced;
                            bool split = false;
                            for (ExtrusionPath &path : multi->paths)
                            {
                                std::vector<ExtrusionPath> kept;
                                if (!split_path(path, current_region, int(slice_index), int(island_index), kept))
                                    produced.push_back(path);
                                else
                                {
                                    split = true;
                                    for (ExtrusionPath &piece : kept)
                                        produced.push_back(std::move(piece));
                                }
                            }
                            if (!split)
                            {
                                rebuilt.push_back(child);
                                continue;
                            }
                            changed = true;
                            delete child;
                            for (ExtrusionPath &piece : produced)
                                rebuilt.push_back(new ExtrusionPath(std::move(piece)));
                            continue;
                        }
                        rebuilt.push_back(child);
                    }
                    if (changed)
                        eec->entities.swap(rebuilt);
                }
            }
        }
    }
    coex_anchor_stripes.clear();
}

void Layer::make_perimeters()
{
    BOOST_LOG_TRIVIAL(trace) << "Generating perimeters for layer " << this->id();

    // keep track of regions whose perimeters we have already generated
    std::vector<unsigned char> done(m_regions.size(), false);
    std::vector<uint32_t> layer_region_ids;
    std::vector<std::pair<ExtrusionRange, ExtrusionRange>> perimeter_and_gapfill_ranges;
    ExPolygons fill_expolygons;
    std::vector<ExPolygonRange> fill_expolygons_ranges;
    SurfacesPtr surfaces_to_merge;
    SurfacesPtr surfaces_to_merge_temp;

    auto layer_region_reset_perimeters = [](LayerRegion &layerm)
    {
        layerm.m_perimeters.clear();
        layerm.m_fills.clear();
        layerm.m_thin_fills.clear();
        layerm.m_fill_expolygons.clear();
        layerm.m_fill_expolygons_bboxes.clear();
        layerm.m_fill_expolygons_composite.clear();
        layerm.m_fill_expolygons_composite_bboxes.clear();
        layerm.m_wave_overhang_filled_area.clear();
        // CRITICAL: When fill_density or infill settings change, m_fill_surfaces MUST be cleared.
        // This collection contains ALL surface types (sparse infill, solid infill, top, bottom, etc.)
        // and is regenerated by prepare_fill_surfaces() based on density thresholds and surface classifications.
        // Stale surfaces cause crashes/corruption in BOTH sparse (Grid, etc.) and solid fill patterns
        // because geometry, indices, and spatial structures become mismatched across reslices.
        // Root cause of: Grid 30%→50% crashes, solid infill rendering issues, non-deterministic failures.
        layerm.m_fill_surfaces.clear();
    };

    // Remove layer islands, remove references to perimeters and fills from these layer islands to LayerRegion ExtrusionEntities.
    for (LayerSlice &lslice : this->lslices_ex)
        lslice.islands.clear();

    for (auto it_curr_region = m_regions.cbegin(); it_curr_region != m_regions.cend(); ++it_curr_region)
    {
        const size_t curr_region_id = std::distance(m_regions.cbegin(), it_curr_region);
        if (done[curr_region_id])
        {
            continue;
        }

        LayerRegion &curr_region = **it_curr_region;
        layer_region_reset_perimeters(curr_region);

        if (curr_region.slices().empty())
        {
            continue;
        }

        BOOST_LOG_TRIVIAL(trace) << "Generating perimeters for layer " << this->id() << ", region " << curr_region_id;
        done[curr_region_id] = true;
        const PrintRegionConfig &curr_config = curr_region.region().config();

        perimeter_and_gapfill_ranges.clear();
        fill_expolygons.clear();
        fill_expolygons_ranges.clear();
        surfaces_to_merge.clear();

        // Find compatible regions.
        layer_region_ids.clear();
        layer_region_ids.push_back(curr_region_id);

        PerimeterRegions perimeter_regions;
        for (auto it_next_region = std::next(it_curr_region); it_next_region != m_regions.cend(); ++it_next_region)
        {
            const size_t next_region_id = std::distance(m_regions.cbegin(), it_next_region);
            LayerRegion &next_region = **it_next_region;
            const PrintRegionConfig &next_config = next_region.region().config();
            if (next_region.slices().empty())
            {
                continue;
            }

            if (!has_compatible_layer_regions(curr_config, next_config))
            {
                continue;
            }

            // Now, we are sure that we want to merge LayerRegions in any case.
            layer_region_reset_perimeters(next_region);
            layer_region_ids.push_back(next_region_id);
            done[next_region_id] = true;

            // If any parameters affecting just perimeters are incompatible, then we also create PerimeterRegion.
            if (!PerimeterRegion::has_compatible_perimeter_regions(curr_config, next_config))
            {
                perimeter_regions.emplace_back(next_region);
            }
        }

        // When fuzzy skin is painted, we add the painted areas as PerimeterRegions with the fuzzy-enabled
        // config. This allows polygon_segmentation() to apply fuzzy skin to painted perimeter segments
        // without modifying the underlying slice geometry (no "geometry theft").
        if (!this->fuzzy_skin_painted_areas.empty())
        {
            const auto &layer_ranges = m_object->shared_regions()->layer_ranges;
            // Find the layer range for this layer's slice_z
            auto it_layer_range = lower_bound_by_predicate(layer_ranges.begin(), layer_ranges.end(),
                                                           [this](const PrintObjectRegions::LayerRangeRegions &lr)
                                                           { return lr.layer_height_range.second < this->slice_z; });

            if (it_layer_range != layer_ranges.end() && it_layer_range->layer_height_range.first <= this->slice_z &&
                this->slice_z <= it_layer_range->layer_height_range.second)
            {
                // Get the combined slices for the current region(s)
                ExPolygons curr_slices = to_expolygons(curr_region.slices().surfaces);
                BoundingBox curr_slices_bbox = get_extents(curr_slices);
                BoundingBox painted_bbox = get_extents(this->fuzzy_skin_painted_areas);

                // Only process if bounding boxes overlap
                if (curr_slices_bbox.overlap(painted_bbox))
                {
                    for (const auto &fuzzy_region : it_layer_range->fuzzy_skin_painted_regions)
                    {
                        // Create PerimeterRegion for the intersection of painted areas with current slices
                        ExPolygons fuzzy_expolygons = intersection_ex(this->fuzzy_skin_painted_areas, curr_slices);
                        if (!fuzzy_expolygons.empty())
                        {
                            perimeter_regions.emplace_back(fuzzy_region.region, std::move(fuzzy_expolygons));
                        }
                    }
                }
            }
        }

        if (layer_region_ids.size() == 1)
        { // Optimization.
            curr_region.make_perimeters(curr_region.slices(), perimeter_regions, perimeter_and_gapfill_ranges,
                                        fill_expolygons, fill_expolygons_ranges);
            this->sort_perimeters_into_islands(curr_region.slices(), curr_region_id, perimeter_and_gapfill_ranges,
                                               std::move(fill_expolygons), fill_expolygons_ranges, layer_region_ids);
        }
        else
        {
            SurfaceCollection new_slices;
            // Use the region with highest infill rate, as the make_perimeters() function below decides on the gap fill based on the infill existence.
            uint32_t region_id_config = layer_region_ids.front();
            LayerRegion *layerm_config = m_regions[region_id_config];
            {
                // Merge slices (surfaces) according to number of extra perimeters.
                for (uint32_t region_id : layer_region_ids)
                {
                    LayerRegion &layerm = *m_regions[region_id];
                    for (const Surface &surface : layerm.slices())
                        surfaces_to_merge.emplace_back(&surface);
                    if (layerm.region().config().fill_density > layerm_config->region().config().fill_density)
                    {
                        region_id_config = region_id;
                        layerm_config = &layerm;
                    }
                }

                std::sort(surfaces_to_merge.begin(), surfaces_to_merge.end(),
                          [](const Surface *l, const Surface *r) { return l->extra_perimeters < r->extra_perimeters; });
                for (size_t i = 0; i < surfaces_to_merge.size();)
                {
                    size_t j = i;
                    const Surface &first = *surfaces_to_merge[i];
                    size_t extra_perimeters = first.extra_perimeters;
                    for (; j < surfaces_to_merge.size() && surfaces_to_merge[j]->extra_perimeters == extra_perimeters;
                         ++j)
                        ;

                    if (i + 1 == j)
                    {
                        // Nothing to merge, just copy.
                        new_slices.surfaces.emplace_back(*surfaces_to_merge[i]);
                    }
                    else
                    {
                        surfaces_to_merge_temp.assign(surfaces_to_merge.begin() + i, surfaces_to_merge.begin() + j);
                        new_slices.append(offset_ex(surfaces_to_merge_temp, ClipperSafetyOffset), first);
                    }

                    i = j;
                }
            }

            // Try to merge compatible PerimeterRegions.
            if (perimeter_regions.size() > 1)
            {
                PerimeterRegion::merge_compatible_perimeter_regions(perimeter_regions);
            }

            // Make perimeters.
            layerm_config->make_perimeters(new_slices, perimeter_regions, perimeter_and_gapfill_ranges, fill_expolygons,
                                           fill_expolygons_ranges);
            this->sort_perimeters_into_islands(new_slices, region_id_config, perimeter_and_gapfill_ranges,
                                               std::move(fill_expolygons), fill_expolygons_ranges, layer_region_ids);
        }
    }

    this->check_generated_widths_against_warning(true);

    if (!this->color_mix_top_stripes.empty())
    {
        std::vector<ColorMixOverhangJob> jobs;
        std::vector<const ColorMixTopStripe *> coex_stripes;
        jobs.reserve(this->color_mix_top_stripes.size());
        for (const ColorMixTopStripe &stripe : this->color_mix_top_stripes)
        {
            if (stripe.z_only || stripe.skip_overhang || stripe.area.empty() || stripe.pattern.size() < 2)
                continue;
            if (stripe.coex_count >= 2)
                coex_stripes.push_back(&stripe);
            else
                jobs.push_back(ColorMixOverhangJob{&stripe.area, &stripe.pattern});
        }
        if (!coex_stripes.empty())
            capture_coex_partner_walls(*this, coex_stripes);
        const ConfigOptionFloats &nozzles = this->object()->print()->config().nozzle_diameter;
        for (LayerRegion *region : m_regions)
        {
            const int filament = region->region().config().perimeter_extruder.value - 1;
            if (filament < 0 || region->m_perimeters.empty())
                continue;
            const float nozzle_mm = nozzles.values.empty()
                                        ? 0.4f
                                        : float(nozzles.values[size_t(std::min(filament, int(nozzles.values.size()) - 1))]);
            if (!jobs.empty())
                apply_color_mix_overhang_collection(region->m_perimeters, jobs, filament, nozzle_mm, this->lslices);
            std::vector<CoexShiftJob> shifts;
            for (const ColorMixTopStripe *stripe : coex_stripes)
            {
                const int active = coex_layer_tool(stripe->pattern, stripe->coex_count, this->id(), stripe->schedule);
                if (active < 0)
                    continue;
                if (filament == active)
                {
                    // Partner tools translate by half a line width. The first tool stays
                    // on the original wall. Inner walls take the same shift so the shell stays nested.
                    const Vec2d shift_mm = coex_wall_shift_mm(active, stripe->pattern, stripe->coex_count,
                                                              stripe->coex_rotation_deg, nozzle_mm);
                    if (shift_mm.squaredNorm() < 1e-8)
                        continue;
                    shifts.push_back(CoexShiftJob{&stripe->area, shift_mm, false, false});
                    shifts.push_back(CoexShiftJob{&stripe->area, shift_mm, false, true});
                }
                else
                {
                    // This layer's outer wall belongs to the other color. Drop it here so it
                    // is printed once, by that color. Inner walls in the same island go with
                    // it so the outer bead has the same filament to bond to.
                    shifts.push_back(CoexShiftJob{&stripe->area, Vec2d::Zero(), true, false});
                    shifts.push_back(CoexShiftJob{&stripe->area, Vec2d::Zero(), true, true});
                }
            }
            apply_coex_wall_shift_collection(region->m_perimeters, shifts, this->lslices);
        }
    }

    BOOST_LOG_TRIVIAL(trace) << "Generating perimeters for layer " << this->id() << " - Done";
}

void Layer::check_generated_widths_against_warning(const bool include_perimeters)
{
    PrintObject *print_object = this->object();
    if (print_object->width_overrun_tripped())
        return;
    const PrintConfig &print_config = print_object->print()->config();

    struct WidthLimit
    {
        double limit_mm;
        double nozzle;
        double warn_pct;
    };
    auto limit_for = [&print_config](int extruder_1based) -> WidthLimit
    {
        const size_t i = extruder_1based > 0 ? size_t(extruder_1based - 1) : size_t(0);
        const double nozzle = print_config.nozzle_diameter.get_at(i);
        const double pct = print_config.nozzle_width_warning_max.get_at(i);
        return {nozzle * 0.01 * pct, nozzle, pct};
    };

    // Interlocking perimeters are exempt: their wide bonding beads are the pattern's structure.
    // A fills tree mixes sparse and solid roles printed by possibly different extruders, so the
    // limit is picked per path role. The comparison carries the same 1e-5 mm tolerance as the
    // editing-time check: wide enough that a bead clamped to exactly the ceiling cannot read as
    // exceeding it through float-to-double noise, narrow enough that a threshold set any
    // UI-expressible amount below the generated width still trips.
    std::function<bool(const ExtrusionEntity &, const WidthLimit &, const WidthLimit *)> scan =
        [&](const ExtrusionEntity &entity, const WidthLimit &primary, const WidthLimit *sparse_alt) -> bool
    {
        if (const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(&entity))
        {
            for (const ExtrusionEntity *child : collection->entities)
                if (child != nullptr && scan(*child, primary, sparse_alt))
                    return true;
            return false;
        }
        auto check_path = [&](const ExtrusionPath &path)
        {
            if (path.role().has(ExtrusionRoleModifier::Interlocking))
                return false;
            const WidthLimit &l = sparse_alt != nullptr && path.role().has(ExtrusionRoleModifier::Infill) &&
                                          !path.role().has(ExtrusionRoleModifier::Solid)
                                      ? *sparse_alt
                                      : primary;
            if (const float w = path.width(); double(w) > l.limit_mm + 1e-5)
            {
                print_object->warn_on_width_overrun(w, l.nozzle, l.warn_pct, this->print_z);
                return true;
            }
            return false;
        };
        if (const auto *path = dynamic_cast<const ExtrusionPath *>(&entity))
            return check_path(*path);
        if (const auto *multi = dynamic_cast<const ExtrusionMultiPath *>(&entity))
        {
            for (const ExtrusionPath &p : multi->paths)
                if (check_path(p))
                    return true;
            return false;
        }
        if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(&entity))
        {
            for (const ExtrusionPath &p : loop->paths)
                if (check_path(p))
                    return true;
            return false;
        }
        return false;
    };

    for (const LayerRegion *layerm : m_regions)
    {
        const PrintRegionConfig &region_config = layerm->region().config();
        const WidthLimit solid = limit_for(region_config.solid_infill_extruder);
        const WidthLimit sparse = limit_for(region_config.infill_extruder);
        if (include_perimeters && scan(layerm->perimeters(), limit_for(region_config.perimeter_extruder), nullptr))
            return;
        if (scan(layerm->fills(), solid, &sparse))
            return;
    }
}

void Layer::sort_perimeters_into_islands(
    // Slices for which perimeters and fill_expolygons were just created.
    // The slices may have been created by merging multiple source slices with the same perimeter parameters.
    const SurfaceCollection &slices,
    // Region where the perimeters, gap fills and fill expolygons are stored.
    const uint32_t region_id,
    // Perimeters and gap fills produced by the perimeter generator for the slices,
    // sorted by the source slices.
    const std::vector<std::pair<ExtrusionRange, ExtrusionRange>> &perimeter_and_gapfill_ranges,
    // Fill expolygons produced for all source slices above.
    ExPolygons &&fill_expolygons,
    // Fill expolygon ranges sorted by the source slices.
    const std::vector<ExPolygonRange> &fill_expolygons_ranges,
    // If the current layer consists of multiple regions, then the fill_expolygons above are split by the source LayerRegion surfaces.
    const std::vector<uint32_t> &layer_region_ids)
{
    assert(perimeter_and_gapfill_ranges.size() == fill_expolygons_ranges.size());
    assert(!layer_region_ids.empty());

    LayerRegion &this_layer_region = *m_regions[region_id];

    // Bounding boxes of fill_expolygons.
    BoundingBoxes fill_expolygons_bboxes;
    fill_expolygons_bboxes.reserve(fill_expolygons.size());
    for (const ExPolygon &expolygon : fill_expolygons)
        fill_expolygons_bboxes.emplace_back(get_extents(expolygon));

    // Take one sample point for each source slice, to be used to sort source slices into layer slices.
    // source slice index + its sample.
    std::vector<std::pair<uint32_t, Point>> perimeter_slices_queue;
    perimeter_slices_queue.reserve(slices.size());
    for (uint32_t islice = 0; islice < uint32_t(slices.size()); ++islice)
    {
        const std::pair<ExtrusionRange, ExtrusionRange> &extrusions = perimeter_and_gapfill_ranges[islice];
        Point sample;
        bool sample_set = false;
        // Take a sample deep inside its island if available. Infills are usually quite far from the island boundary.
        for (uint32_t iexpoly : fill_expolygons_ranges[islice])
            if (const ExPolygon &expoly = fill_expolygons[iexpoly]; !expoly.empty())
            {
                sample = expoly.contour.points[expoly.contour.points.size() / 2];
                sample_set = true;
                break;
            }
        if (!sample_set)
        {
            // If there is no infill, take a sample of some inner perimeter.
            for (uint32_t iperimeter : extrusions.first)
            {
                const ExtrusionEntity &ee = *this_layer_region.perimeters().entities[iperimeter];
                if (ee.is_collection())
                {
                    for (const ExtrusionEntity *ee2 : dynamic_cast<const ExtrusionEntityCollection &>(ee).entities)
                        if (!ee2->role().is_external())
                        {
                            sample = ee2->middle_point();
                            sample_set = true;
                            goto loop_end;
                        }
                }
                else if (!ee.role().is_external())
                {
                    sample = ee.middle_point();
                    sample_set = true;
                    break;
                }
            }
        loop_end:
            if (!sample_set)
            {
                if (!extrusions.second.empty())
                {
                    // If there is no inner perimeter, take a sample of some gap fill extrusion.
                    sample = this_layer_region.thin_fills().entities[*extrusions.second.begin()]->middle_point();
                    sample_set = true;
                }
                if (!sample_set && !extrusions.first.empty())
                {
                    // As a last resort, take a sample of some external perimeter.
                    sample = this_layer_region.perimeters().entities[*extrusions.first.begin()]->middle_point();
                    sample_set = true;
                }
            }
        }
        // There may be a valid empty island.
        // assert(sample_set);
        if (sample_set)
            perimeter_slices_queue.emplace_back(islice, sample);
    }

    // Map of source fill_expolygon into region and fill_expolygon of that region.
    // -1: not set
    struct RegionWithFillIndex
    {
        int region_id{-1};
        int fill_in_region_id{-1};
    };
    std::vector<RegionWithFillIndex> map_expolygon_to_region_and_fill;
    const bool has_multiple_regions = layer_region_ids.size() > 1;
    assert(has_multiple_regions || layer_region_ids.size() == 1);
    // assign fill_surfaces to each layer
    if (!fill_expolygons.empty())
    {
        if (has_multiple_regions)
        {
            // Sort the bounding boxes lexicographically.
            std::vector<uint32_t> fill_expolygons_bboxes_sorted(fill_expolygons_bboxes.size());
            std::iota(fill_expolygons_bboxes_sorted.begin(), fill_expolygons_bboxes_sorted.end(), 0);
            std::sort(fill_expolygons_bboxes_sorted.begin(), fill_expolygons_bboxes_sorted.end(),
                      [&fill_expolygons_bboxes](uint32_t lhs, uint32_t rhs)
                      {
                          const BoundingBox &bbl = fill_expolygons_bboxes[lhs];
                          const BoundingBox &bbr = fill_expolygons_bboxes[rhs];
                          return bbl.min < bbr.min || (bbl.min == bbr.min && bbl.max < bbr.max);
                      });
            map_expolygon_to_region_and_fill.assign(fill_expolygons.size(), {});
            for (uint32_t region_idx : layer_region_ids)
            {
                LayerRegion &l = *m_regions[region_idx];
                l.m_fill_expolygons = intersection_ex(l.slices().surfaces, fill_expolygons);
                l.m_fill_expolygons_bboxes.reserve(l.fill_expolygons().size());
                for (const ExPolygon &expolygon : l.fill_expolygons())
                {
                    BoundingBox bbox = get_extents(expolygon);
                    l.m_fill_expolygons_bboxes.emplace_back(bbox);
                    auto it_bbox = std::lower_bound(fill_expolygons_bboxes_sorted.begin(),
                                                    fill_expolygons_bboxes_sorted.end(), bbox,
                                                    [&fill_expolygons_bboxes](uint32_t lhs, const BoundingBox &bbr)
                                                    {
                                                        const BoundingBox &bbl = fill_expolygons_bboxes[lhs];
                                                        return bbl.min < bbr.min ||
                                                               (bbl.min == bbr.min && bbl.max < bbr.max);
                                                    });
                    if (it_bbox != fill_expolygons_bboxes_sorted.end())
                        if (uint32_t fill_id = *it_bbox; fill_expolygons_bboxes[fill_id] == bbox)
                        {
                            // With a very high probability the two expolygons match exactly. Confirm that.
                            if (expolygons_match(expolygon, fill_expolygons[fill_id]))
                            {
                                RegionWithFillIndex &ref = map_expolygon_to_region_and_fill[fill_id];
                                // Only one expolygon produced by intersection with LayerRegion surface may match an expolygon of fill_expolygons.
                                assert(ref.region_id == -1 && ref.fill_in_region_id == -1);
                                ref.region_id = region_idx;
                                ref.fill_in_region_id = int(&expolygon - l.fill_expolygons().data());
                            }
                        }
                }
            }
            // Check whether any island contains multiple fills that fall into the same region, but not they are not contiguous.
            // If so, sort fills in that particular region so that fills of an island become contiguous.
            // Index of a region to sort.
            int sort_region_id = -1;
            // Temporary vector of fills for reordering.
            ExPolygons fills_temp;
            // Temporary vector of fill_bboxes for reordering.
            BoundingBoxes fill_bboxes_temp;
            // Vector of new positions of the above.
            std::vector<int> new_positions;
            do
            {
                sort_region_id = -1;
                for (size_t source_slice_idx = 0; source_slice_idx < fill_expolygons_ranges.size(); ++source_slice_idx)
                    if (const ExPolygonRange fill_range = fill_expolygons_ranges[source_slice_idx];
                        fill_range.size() > 1)
                    {
                        // More than one expolygon exists for a single island. Check whether they are contiguous inside a single LayerRegion::fill_expolygons() vector.
                        uint32_t fill_idx = *fill_range.begin();
                        if (const int fill_regon_id = map_expolygon_to_region_and_fill[fill_idx].region_id;
                            fill_regon_id != -1)
                        {
                            int fill_in_region_id = map_expolygon_to_region_and_fill[fill_idx].fill_in_region_id;
                            bool needs_sorting = false;
                            for (++fill_idx; fill_idx != *fill_range.end(); ++fill_idx)
                            {
                                if (const RegionWithFillIndex &ref = map_expolygon_to_region_and_fill[fill_idx];
                                    ref.region_id != fill_regon_id)
                                {
                                    // This island has expolygons split among multiple regions.
                                    needs_sorting = false;
                                    break;
                                }
                                else if (ref.fill_in_region_id != ++fill_in_region_id)
                                {
                                    // This island has all expolygons stored inside the same region, but not sorted.
                                    needs_sorting = true;
                                }
                            }
                            if (needs_sorting)
                            {
                                sort_region_id = fill_regon_id;
                                break;
                            }
                        }
                    }
                if (sort_region_id != -1)
                {
                    // Reorder fills in region with sort_region index.
                    LayerRegion &layerm = *m_regions[sort_region_id];
                    new_positions.assign(layerm.fill_expolygons().size(), -1);
                    int last = 0;
                    for (RegionWithFillIndex &ref : map_expolygon_to_region_and_fill)
                        if (ref.region_id == sort_region_id)
                        {
                            new_positions[ref.fill_in_region_id] = last;
                            ref.fill_in_region_id = last++;
                        }
                    for (auto &new_pos : new_positions)
                        if (new_pos == -1)
                            // Not referenced by any map_expolygon_to_region_and_fill.
                            new_pos = last++;
                    // Move just the content of m_fill_expolygons to fills_temp, but don't move the container vector.
                    auto &fills = layerm.m_fill_expolygons;
                    auto &fill_bboxes = layerm.m_fill_expolygons_bboxes;

                    assert(fills.size() == fill_bboxes.size());
                    assert(last == int(fills.size()));

                    fills_temp.resize(fills.size());
                    fills_temp.assign(std::make_move_iterator(fills.begin()), std::make_move_iterator(fills.end()));

                    fill_bboxes_temp.resize(fill_bboxes.size());
                    fill_bboxes_temp.assign(std::make_move_iterator(fill_bboxes.begin()),
                                            std::make_move_iterator(fill_bboxes.end()));

                    // Move / reorder the ExPolygons and BoundingBoxes back into m_fill_expolygons and m_fill_expolygons_bboxes.
                    for (size_t old_pos = 0; old_pos < new_positions.size(); ++old_pos)
                    {
                        fills[new_positions[old_pos]] = std::move(fills_temp[old_pos]);
                        fill_bboxes[new_positions[old_pos]] = std::move(fill_bboxes_temp[old_pos]);
                    }
                }
            } while (sort_region_id != -1);
        }
        else
        {
            this_layer_region.m_fill_expolygons = std::move(fill_expolygons);
            this_layer_region.m_fill_expolygons_bboxes = std::move(fill_expolygons_bboxes);
        }
    }

    auto insert_into_island = [
                                  // Region where the perimeters, gap fills and fill expolygons are stored.
                                  region_id,
                                  // Whether there are infills with different regions generated for this LayerSlice.
                                  has_multiple_regions,
                                  // Layer split into surfaces
                                  &slices,
                                  // Perimeters and gap fills to be sorted into islands.
                                  &perimeter_and_gapfill_ranges,
                                  // Infill regions to be sorted into islands.
                                  &fill_expolygons, &fill_expolygons_bboxes, &fill_expolygons_ranges,
                                  // Mapping of fill_expolygon to region and its infill.
                                  &map_expolygon_to_region_and_fill,
                                      // Output
                                      &regions = m_regions,
                                  &lslices_ex = this->lslices_ex](int lslice_idx, int source_slice_idx)
    {
        lslices_ex[lslice_idx].islands.push_back({});
        LayerIsland &island = lslices_ex[lslice_idx].islands.back();
        island.perimeters = LayerExtrusionRange(region_id, perimeter_and_gapfill_ranges[source_slice_idx].first);
        island.boundary = slices.surfaces[source_slice_idx].expolygon;
        island.thin_fills = perimeter_and_gapfill_ranges[source_slice_idx].second;
        if (ExPolygonRange fill_range = fill_expolygons_ranges[source_slice_idx]; !fill_range.empty())
        {
            if (has_multiple_regions)
            {
                // Check whether the fill expolygons of this island were split into multiple regions.
                island.fill_region_id = LayerIsland::fill_region_composite_id;
                for (uint32_t fill_idx : fill_range)
                {
                    if (const int fill_regon_id = map_expolygon_to_region_and_fill[fill_idx].region_id;
                        fill_regon_id == -1 || (island.fill_region_id != LayerIsland::fill_region_composite_id &&
                                                int(island.fill_region_id) != fill_regon_id))
                    {
                        island.fill_region_id = LayerIsland::fill_region_composite_id;
                        break;
                    }
                    else
                        island.fill_region_id = fill_regon_id;
                }
                if (island.fill_expolygons_composite())
                {
                    // They were split, thus store the unsplit "composite" expolygons into the region of perimeters.
                    LayerRegion &this_layer_region = *regions[region_id];
                    auto begin = uint32_t(this_layer_region.fill_expolygons_composite().size());
                    this_layer_region.m_fill_expolygons_composite.reserve(
                        this_layer_region.fill_expolygons_composite().size() + fill_range.size());
                    std::move(fill_expolygons.begin() + *fill_range.begin(),
                              fill_expolygons.begin() + *fill_range.end(),
                              std::back_inserter(this_layer_region.m_fill_expolygons_composite));
                    this_layer_region.m_fill_expolygons_composite_bboxes.insert(
                        this_layer_region.m_fill_expolygons_composite_bboxes.end(),
                        fill_expolygons_bboxes.begin() + *fill_range.begin(),
                        fill_expolygons_bboxes.begin() + *fill_range.end());
                    island.fill_expolygons =
                        ExPolygonRange(begin, uint32_t(this_layer_region.fill_expolygons_composite().size()));
                }
                else
                {
                    // All expolygons are stored inside a single LayerRegion in a contiguous range.
                    island.fill_expolygons =
                        ExPolygonRange(map_expolygon_to_region_and_fill[*fill_range.begin()].fill_in_region_id,
                                       map_expolygon_to_region_and_fill[*fill_range.end() - 1].fill_in_region_id + 1);
                }
            }
            else
            {
                // Layer island is made of one fill region only.
                island.fill_expolygons = fill_range;
                island.fill_region_id = region_id;
            }
        }
    };

    // First sort into islands using exact fit.
    // Traverse the slices in an increasing order of bounding box size, so that the islands inside another islands are tested first,
    // so we can just test a point inside ExPolygon::contour and we may skip testing the holes.
    auto point_inside_surface =
        [&lslices = this->lslices, &lslices_ex = this->lslices_ex](size_t lslice_idx, const Point &point)
    {
        const BoundingBox &bbox = lslices_ex[lslice_idx].bbox;
        return point.x() >= bbox.min.x() && point.x() < bbox.max.x() && point.y() >= bbox.min.y() &&
               point.y() < bbox.max.y() &&
               // Exact match: Don't just test whether a point is inside the outer contour of an island,
               // test also whether the point is not inside some hole of the same expolygon.
               // This is unfortunatelly necessary because the point may be inside an expolygon of one of this expolygon's hole
               // and missed due to numerical issues.
               lslices[lslice_idx].contains(point);
    };
    for (int lslice_idx = int(lslices_ex.size()) - 1; lslice_idx >= 0 && !perimeter_slices_queue.empty(); --lslice_idx)
        for (auto it_source_slice = perimeter_slices_queue.begin(); it_source_slice != perimeter_slices_queue.end();
             ++it_source_slice)
            if (point_inside_surface(lslice_idx, it_source_slice->second))
            {
                insert_into_island(lslice_idx, it_source_slice->first);
                if (std::next(it_source_slice) != perimeter_slices_queue.end())
                    // Remove the current slice & point pair from the queue.
                    *it_source_slice = perimeter_slices_queue.back();
                perimeter_slices_queue.pop_back();
                break;
            }
    if (!perimeter_slices_queue.empty())
    {
        // If the slice sample was not fitted into any slice using exact fit, try to find a closest island as a last resort.
        // This should be a rare event especially if the sample point was taken from infill or inner perimeter,
        // however we may land here for external perimeter only islands with fuzzy skin applied.
        // Check whether fuzzy skin was enabled and adjust the bounding box accordingly.
        const PrintConfig &print_config = this->object()->print()->config();
        const PrintRegionConfig &region_config = this_layer_region.region().config();
        const auto bbox_eps = scaled<coord_t>(
            EPSILON + print_config.gcode_resolution.value +
            (region_config.fuzzy_skin.value == FuzzySkinType::None
                 ? 0.
                 : region_config.fuzzy_skin_thickness.value
                       //FIXME it looks as if Arachne could extend open lines by fuzzy_skin_point_dist, which does not seem right.
                       + region_config.fuzzy_skin_point_dist.value));
        auto point_inside_surface_dist2 = [&lslices = this->lslices, &lslices_ex = this->lslices_ex,
                                           bbox_eps](const size_t lslice_idx, const Point &point)
        {
            const BoundingBox &bbox = lslices_ex[lslice_idx].bbox;
            return point.x() < bbox.min.x() - bbox_eps || point.x() > bbox.max.x() + bbox_eps ||
                           point.y() < bbox.min.y() - bbox_eps || point.y() > bbox.max.y() + bbox_eps
                       ? std::numeric_limits<double>::max()
                       : (lslices[lslice_idx].point_projection(point) - point).cast<double>().squaredNorm();
        };
        for (auto it_source_slice = perimeter_slices_queue.begin(); it_source_slice != perimeter_slices_queue.end();
             ++it_source_slice)
        {
            double d2min = std::numeric_limits<double>::max();
            int lslice_idx_min = -1;
            for (int lslice_idx = int(lslices_ex.size()) - 1; lslice_idx >= 0; --lslice_idx)
                if (double d2 = point_inside_surface_dist2(lslice_idx, it_source_slice->second); d2 < d2min)
                {
                    d2min = d2;
                    lslice_idx_min = lslice_idx;
                }
            if (lslice_idx_min == -1)
            {
                // This should not happen, but Arachne seems to produce a perimeter point far outside its source contour.
                // As a last resort, find the closest source contours to the sample point.
                for (int lslice_idx = int(lslices_ex.size()) - 1; lslice_idx >= 0; --lslice_idx)
                    if (double d2 = (lslices[lslice_idx].point_projection(it_source_slice->second) -
                                     it_source_slice->second)
                                        .cast<double>()
                                        .squaredNorm();
                        d2 < d2min)
                    {
                        d2min = d2;
                        lslice_idx_min = lslice_idx;
                    }
            }
            assert(lslice_idx_min != -1);
            insert_into_island(lslice_idx_min, it_source_slice->first);
        }
    }
}

void Layer::export_region_slices_to_svg(const char *path) const
{
    BoundingBox bbox;
    for (const auto *region : m_regions)
        for (const auto &surface : region->slices())
            bbox.merge(get_extents(surface.expolygon));
    Point legend_size = export_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));

    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (const auto *region : m_regions)
        for (const auto &surface : region->slices())
            svg.draw(surface.expolygon, surface_type_to_color_name(surface.surface_type), transparency);
    export_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}

// Export to "out/LayerRegion-name-%d.svg" with an increasing index with every export.
void Layer::export_region_slices_to_svg_debug(const char *name) const
{
    static size_t idx = 0;
    this->export_region_slices_to_svg(debug_out_path("Layer-slices-%s-%d.svg", name, idx++).c_str());
}

void Layer::export_region_fill_surfaces_to_svg(const char *path) const
{
    BoundingBox bbox;
    for (const auto *region : m_regions)
        for (const auto &surface : region->slices())
            bbox.merge(get_extents(surface.expolygon));
    Point legend_size = export_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));

    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (const auto *region : m_regions)
        for (const auto &surface : region->slices())
            svg.draw(surface.expolygon, surface_type_to_color_name(surface.surface_type), transparency);
    export_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}

// Export to "out/LayerRegion-name-%d.svg" with an increasing index with every export.
void Layer::export_region_fill_surfaces_to_svg_debug(const char *name) const
{
    static size_t idx = 0;
    this->export_region_fill_surfaces_to_svg(debug_out_path("Layer-fill_surfaces-%s-%d.svg", name, idx++).c_str());
}

BoundingBox get_extents(const LayerRegion &layer_region)
{
    BoundingBox bbox;
    if (!layer_region.slices().empty())
    {
        bbox = get_extents(layer_region.slices().surfaces.front());
        for (auto it = layer_region.slices().surfaces.cbegin() + 1; it != layer_region.slices().surfaces.cend(); ++it)
            bbox.merge(get_extents(*it));
    }
    return bbox;
}

BoundingBox get_extents(const LayerRegionPtrs &layer_regions)
{
    BoundingBox bbox;
    if (!layer_regions.empty())
    {
        bbox = get_extents(*layer_regions.front());
        for (auto it = layer_regions.begin() + 1; it != layer_regions.end(); ++it)
            bbox.merge(get_extents(**it));
    }
    return bbox;
}

// ============================================================================
// RoleIndex Method Implementations
// ============================================================================

void Layer::RoleIndex::build_from_layer(const Layer *layer)
{
    role_regions.clear();

    if (!layer)
        return;

    // Use 0.6x perimeter width for search radius. This is larger than half-width (0.5x) to account
    // for polygon approximation and quantization errors, but small enough to avoid false positives.

    double perimeter_width_mm = 0.0;

    if (!layer->regions().empty())
    {
        // Get perimeter width from layer's first region
        const LayerRegion *first_region = layer->regions()[0];
        const Flow perimeter_flow = first_region->flow(frPerimeter);
        perimeter_width_mm = perimeter_flow.width();
    }
    else if (layer->object())
    {
        // Fallback: Calculate perimeter width from print config
        const PrintObject *obj = layer->object();
        const PrintConfig &print_config = obj->print()->config();

        // Get configured perimeter width from first region if available
        double width = 0.0;
        const PrintObjectRegions *shared_regions = obj->shared_regions();
        if (shared_regions && !shared_regions->all_regions.empty())
        {
            width = shared_regions->all_regions[0]->config().perimeter_extrusion_width.value;
        }

        if (width == 0.0)
        {
            // Auto mode: width = nozzle_diameter
            width = print_config.nozzle_diameter.get_at(0);
        }

        perimeter_width_mm = width;
    }
    else
    {
        // Last resort: This should never happen, but prevents crashes
        perimeter_width_mm = 0.4; // Assume standard nozzle
    }

    search_radius = scale_(perimeter_width_mm * 0.6);

    // Collect from fills (sparse infill, solid infill, top/bottom, etc.)
    for (const LayerRegion *layerm : layer->regions())
    {
        for (const ExtrusionEntity *entity : layerm->fills().entities)
        {
            collect_role_from_entity(entity);
        }
    }

    // Collect from perimeters (iterate through slices -> islands -> perimeters)
    for (const LayerSlice &slice : layer->lslices_ex)
    {
        for (const LayerIsland &island : slice.islands)
        {
            // Get perimeters from this island's layer region
            const LayerRegion *layerm = layer->get_region(island.perimeters.region());
            if (layerm)
            {
                // Iterate through perimeter indices in this island
                for (size_t perimeter_idx : island.perimeters)
                {
                    collect_role_from_entity(layerm->perimeters().entities[perimeter_idx]);
                }
            }
        }
    }

    // Union overlapping regions per role for faster queries
    for (auto &[role, regions] : role_regions)
    {
        if (!regions.empty())
        {
            regions = union_ex(regions);
        }
    }

    // The role_regions[InterlockingPerimeter] contains individual bead polygons with gaps between them.
    // For boundary crossing detection, we need a filled zone that treats gaps as "inside".
    // Approach: offset outward by perimeter spacing to fill gaps, then offset back inward.
    auto it_interlock = role_regions.find(ExtrusionRole::InterlockingPerimeter);
    if (it_interlock != role_regions.end() && !it_interlock->second.empty())
    {
        // Gap fill distance: 3x perimeter width to cover the interlocking zone fully.
        // The interlocking pattern has gapped spacing ~2.4x pw with edge gaps ~1.0-1.1x pw,
        // and beads shift position between layers. At curves, the zone boundaries diverge.
        // 3x pw ensures the morphological close covers all gaps and boundary shifts.
        coord_t gap_fill = scale_(perimeter_width_mm * 3.0);

        // Expand to fill gaps, then shrink back to get zone boundary
        Polygons expanded = offset(to_polygons(it_interlock->second), gap_fill);
        Polygons filled = offset(expanded, -gap_fill);
        interlocking_zone = union_ex(filled);
    }
    else
    {
        interlocking_zone.clear();
    }

    // Build bridge zone for over-bridge speed detection
    // Collect stBottomBridge and stInternalBridge surfaces and expand by 1mm
    // (same expansion as separate_infill_above_bridges uses)
    {
        ExPolygons bridges;
        for (const LayerRegion *layerm : layer->regions())
            for (const Surface &surface : layerm->fill_surfaces())
                if (surface.surface_type == stBottomBridge || surface.surface_type == stInternalBridge)
                    bridges.push_back(surface.expolygon);

        if (!bridges.empty())
            bridge_zone = offset_ex(union_ex(bridges), scale_(1.0));
        else
            bridge_zone.clear();
    }

    // Collect solid infill regions (stInternalSolid) but exclude top solid support
    // We query fill_surfaces directly to access surface types
    ExPolygons all_solid_infill;

    has_sparse_infill = false; // Assume no sparse initially

    // Collect from all layer regions' fill_surfaces
    for (const LayerRegion *layerm : layer->regions())
    {
        for (const Surface &surface : layerm->fill_surfaces())
        {
            if (surface.surface_type == stInternal)
            {
                has_sparse_infill = true;
            }

            // For interlocking perimeters, we need to detect ALL solid infill below.
            // Interlocking only occurs in sparse regions (internal), never on visible surfaces.
            // We reduce flow when printing onto ANY solid infill, regardless of what's above.
            // Also include bridge infill - interlocking on top of bridges should also use 100% flow.
            if (surface.surface_type == stInternalSolid || surface.surface_type == stBridgeAnchor ||
                surface.surface_type == stBottomBridge || surface.surface_type == stInternalBridge)
            {
                all_solid_infill.push_back(surface.expolygon);
            }
        }
    }

    // Union the ExPolygons to create final solid regions
    if (!all_solid_infill.empty())
    {
        all_solid_infill = union_ex(all_solid_infill);
    }

    // Compute overall bounding box if we have any solid infill
    if (!all_solid_infill.empty())
    {
        m_solid_infill_bbox = get_extents(all_solid_infill);

        // Build grid-based spatial index
        // Divide bbox into GRID_SIZE x GRID_SIZE cells
        m_grid_cell_size_x = (m_solid_infill_bbox.max.x() - m_solid_infill_bbox.min.x() + GRID_SIZE - 1) / GRID_SIZE;
        m_grid_cell_size_y = (m_solid_infill_bbox.max.y() - m_solid_infill_bbox.min.y() + GRID_SIZE - 1) / GRID_SIZE;

        // Ensure minimum cell size (avoid degenerate cases)
        if (m_grid_cell_size_x < scale_(1.0))
            m_grid_cell_size_x = scale_(1.0);
        if (m_grid_cell_size_y < scale_(1.0))
            m_grid_cell_size_y = scale_(1.0);

        // Initialize grid (GRID_SIZE * GRID_SIZE cells)
        m_solid_infill_grid.clear();
        m_solid_infill_grid.resize(GRID_SIZE * GRID_SIZE);

        // Mark grid cells that contain solid infill
        for (const ExPolygon &expoly : all_solid_infill)
        {
            BoundingBox poly_bbox = get_extents(expoly);

            // Get grid cell range for this polygon
            int min_x, max_x, min_y, max_y;
            get_grid_cells_for_bbox(poly_bbox, min_x, max_x, min_y, max_y);

            // Mark all cells in range as containing solid
            for (int y = min_y; y <= max_y; ++y)
            {
                for (int x = min_x; x <= max_x; ++x)
                {
                    int idx = y * GRID_SIZE + x;
                    m_solid_infill_grid[idx].has_solid_infill = true;
                }
            }
        }
    }
    else
    {
        // No solid infill - clear grid
        m_solid_infill_bbox = BoundingBox();
        m_solid_infill_grid.clear();
        m_grid_cell_size_x = 0;
        m_grid_cell_size_y = 0;
    }
}

void Layer::RoleIndex::get_grid_cells_for_bbox(const BoundingBox &bbox, int &min_x, int &max_x, int &min_y,
                                               int &max_y) const
{
    if (!m_solid_infill_bbox.defined || m_grid_cell_size_x <= 0 || m_grid_cell_size_y <= 0)
    {
        min_x = max_x = min_y = max_y = 0;
        return;
    }

    // Convert bbox to grid coordinates
    min_x = (bbox.min.x() - m_solid_infill_bbox.min.x()) / m_grid_cell_size_x;
    max_x = (bbox.max.x() - m_solid_infill_bbox.min.x()) / m_grid_cell_size_x;
    min_y = (bbox.min.y() - m_solid_infill_bbox.min.y()) / m_grid_cell_size_y;
    max_y = (bbox.max.y() - m_solid_infill_bbox.min.y()) / m_grid_cell_size_y;

    // Clamp to grid bounds
    min_x = std::max(0, std::min(GRID_SIZE - 1, min_x));
    max_x = std::max(0, std::min(GRID_SIZE - 1, max_x));
    min_y = std::max(0, std::min(GRID_SIZE - 1, min_y));
    max_y = std::max(0, std::min(GRID_SIZE - 1, max_y));
}

bool Layer::RoleIndex::segment_might_overlap_solid(const BoundingBox &segment_bbox) const
{
    // Early exit if no solid infill at all
    if (!m_solid_infill_bbox.defined || m_solid_infill_grid.empty())
    {
        return false;
    }

    // First check: does segment bbox overlap overall solid bbox?
    if (!m_solid_infill_bbox.overlap(segment_bbox))
    {
        return false;
    }

    // Second check: which grid cells does segment overlap?
    int min_x, max_x, min_y, max_y;
    get_grid_cells_for_bbox(segment_bbox, min_x, max_x, min_y, max_y);

    // Check if ANY overlapping grid cell contains solid
    for (int y = min_y; y <= max_y; ++y)
    {
        for (int x = min_x; x <= max_x; ++x)
        {
            int idx = y * GRID_SIZE + x;
            if (m_solid_infill_grid[idx].has_solid_infill)
            {
                return true; // At least one cell has solid
            }
        }
    }

    // No overlapping cells contain solid
    return false;
}

bool Layer::RoleIndex::is_over_solid_infill(const Point &pt) const
{
    // Stage 1: Fast grid filter (coarse 10mm cells for quick rejection)
    // Stage 2: Precise polygon containment test (only when grid says "maybe")
    // This is 100x faster than checking all polygons, while maintaining accuracy

    // Early exit if no solid infill at all
    if (!m_solid_infill_bbox.defined || m_solid_infill_grid.empty())
    {
        return false;
    }

    // Stage 1: Grid-based fast filter
    // Check if point is even in the solid infill bbox
    if (!m_solid_infill_bbox.contains(pt))
    {
        return false;
    }

    // Get grid cell for this point
    if (m_grid_cell_size_x <= 0 || m_grid_cell_size_y <= 0)
    {
        return false;
    }

    int cell_x = (pt.x() - m_solid_infill_bbox.min.x()) / m_grid_cell_size_x;
    int cell_y = (pt.y() - m_solid_infill_bbox.min.y()) / m_grid_cell_size_y;

    // Clamp to grid bounds
    cell_x = std::max(0, std::min(GRID_SIZE - 1, cell_x));
    cell_y = std::max(0, std::min(GRID_SIZE - 1, cell_y));

    int idx = cell_y * GRID_SIZE + cell_x;

    // If grid cell has no solid, point definitely not over solid
    if (!m_solid_infill_grid[idx].has_solid_infill)
    {
        return false;
    }

    // Stage 2: Precise polygon containment test
    // Grid said "maybe" - now check actual solid infill polygons for this cell
    // Only check solid infill types (not all 14 roles)
    static const std::vector<ExtrusionRole> solid_roles = {
        ExtrusionRole::SolidInfill, ExtrusionRole::TopSolidInfill,
        // Note: BridgeInfill excluded - interlocking can over-extrude on bridges
    };

    for (ExtrusionRole role : solid_roles)
    {
        auto it = role_regions.find(role);
        if (it != role_regions.end())
        {
            for (const ExPolygon &poly : it->second)
            {
                // Simple point-in-polygon test (much faster than Clipper2 intersection)
                if (poly.contains(pt))
                {
                    return true;
                }
            }
        }
    }

    return false;
}

void Layer::RoleIndex::collect_role_from_entity(const ExtrusionEntity *entity)
{
    if (!entity)
        return;

    if (const ExtrusionEntityCollection *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity))
    {
        // Recursively process collection members
        for (const ExtrusionEntity *member : collection->entities)
        {
            collect_role_from_entity(member);
        }
    }
    else if (const ExtrusionLoop *loop = dynamic_cast<const ExtrusionLoop *>(entity))
    {
        // Process loop paths
        for (const ExtrusionPath &path : loop->paths)
        {
            add_path_to_role(path);
        }
    }
    else if (const ExtrusionMultiPath *multipath = dynamic_cast<const ExtrusionMultiPath *>(entity))
    {
        // Process multi-path (used for solid infill with Arachne/Athena perimeter generation)
        for (const ExtrusionPath &path : multipath->paths)
        {
            add_path_to_role(path);
        }
    }
    else if (const ExtrusionPath *path = dynamic_cast<const ExtrusionPath *>(entity))
    {
        // Process single path
        add_path_to_role(*path);
    }
}

void Layer::RoleIndex::add_path_to_role(const ExtrusionPath &path)
{
    if (path.polyline.points.size() < 2)
        return;

    ExtrusionRole role = path.role();
    float width = path.width();

    // Create polygon from path by offsetting by half width
    Polygons path_polygons = offset(path.polyline, scale_(width / 2.0));

    for (const Polygon &poly : path_polygons)
    {
        role_regions[role].emplace_back(ExPolygon(poly));
    }
}

ExtrusionRole Layer::RoleIndex::query_role_at_point(const Point &pt) const
{
    // Uses a balanced search radius (0.6x perimeter width) for reliable geometric overlap detection.
    // This is slightly larger than bead half-width to account for polygon approximation errors
    // while remaining small enough to prevent false positives from neighboring beads.
    // search_radius is calculated in build_from_layer() based on actual perimeter width

    // Create a circle around the query point
    Polygon search_circle;
    const int num_points = 16; // 16-sided polygon approximates a circle
    for (int i = 0; i < num_points; ++i)
    {
        double angle = 2.0 * M_PI * i / num_points;
        search_circle.points.push_back(
            Point(pt.x() + coord_t(search_radius * cos(angle)), pt.y() + coord_t(search_radius * sin(angle))));
    }
    ExPolygon search_area(search_circle);

    // Check INFILL types FIRST because for interlocking perimeter flow decisions,
    // we want to detect when printing OVER infill (reduce flow) vs OVER interlocking (maintain flow).
    // If both exist in the search area, infill takes precedence.
    static const std::vector<ExtrusionRole> priority_order = {
        ExtrusionRole::TopSolidInfill, // Check solid infills first
        ExtrusionRole::SolidInfill,
        ExtrusionRole::BridgeInfill,
        ExtrusionRole::InternalInfill,
        ExtrusionRole::InterlockingPerimeter, // Then check perimeters
        ExtrusionRole::ExternalPerimeter,
        ExtrusionRole::Perimeter,
        ExtrusionRole::OverhangPerimeter,
        ExtrusionRole::GapFill,
        ExtrusionRole::Skirt,
        ExtrusionRole::SupportMaterial,
        ExtrusionRole::SupportMaterialInterface,
        ExtrusionRole::WipeTower,
        ExtrusionRole::Ironing,
        ExtrusionRole::Mixed};

    for (ExtrusionRole role : priority_order)
    {
        auto it = role_regions.find(role);
        if (it != role_regions.end())
        {
            for (const ExPolygon &poly : it->second)
            {
                // Check if the search area overlaps with this role's region
                // Convert to ExPolygons for intersection_ex
                ExPolygons search_areas;
                search_areas.push_back(search_area);
                if (!intersection_ex(search_areas, ExPolygons{poly}).empty())
                {
                    return role;
                }
            }
        }
    }

    return ExtrusionRole::None;
}

ExtrusionRole Layer::RoleIndex::query_role_for_polyline(const Polyline &polyline, float width) const
{
    // Create a polygon representing the actual bead area (polyline offset by ±width/2)
    // This is much more accurate than point queries for detecting infill overlap
    if (polyline.points.size() < 2)
    {
        return ExtrusionRole::None;
    }

    Polygons bead_area = offset(polyline, scale_(width / 2.0));
    if (bead_area.empty())
    {
        return ExtrusionRole::None;
    }

    ExPolygons bead_expolygons;
    for (const Polygon &poly : bead_area)
    {
        bead_expolygons.emplace_back(poly);
    }

    // Check each role in priority order
    // InterlockingPerimeter is checked FIRST for proper flow decisions:
    // When an interlocking perimeter overlaps BOTH another interlocking perimeter and infill,
    // we want to detect the interlocking perimeter (maintain over-extrusion) rather than
    // the incidental infill overlap (which would incorrectly reduce flow).
    static const std::vector<ExtrusionRole> priority_order = {
        ExtrusionRole::InterlockingPerimeter, // Check first for interlocking flow logic
        ExtrusionRole::TopSolidInfill,        ExtrusionRole::SolidInfill,       ExtrusionRole::BridgeInfill,
        ExtrusionRole::InternalInfill,        ExtrusionRole::ExternalPerimeter, ExtrusionRole::Perimeter,
        ExtrusionRole::OverhangPerimeter,     ExtrusionRole::GapFill,
    };

    for (ExtrusionRole role : priority_order)
    {
        auto it = role_regions.find(role);
        if (it != role_regions.end())
        {
            // Check if bead area overlaps with this role's regions
            // ANY overlap is significant - even if just 1% of bead is over infill, we should detect it
            for (const ExPolygon &region_poly : it->second)
            {
                if (!intersection_ex(bead_expolygons, ExPolygons{region_poly}).empty())
                {
                    return role;
                }
            }
        }
    }

    return ExtrusionRole::None;
}

// ============================================================================
// Layer Context API Implementation
// ============================================================================

const Layer::RoleIndex &Layer::get_role_index_for_layer(const Layer *layer) const
{
    if (!layer)
    {
        // Return empty index for null layer
        static RoleIndex empty_index;
        return empty_index;
    }

    // Determine which cache to use
    std::unique_ptr<RoleIndex> *cache_ptr = nullptr;

    if (layer == this->lower_layer)
    {
        cache_ptr = &m_role_index_below;
    }
    else if (layer == this->upper_layer)
    {
        cache_ptr = &m_role_index_above;
    }
    else
    {
        // Querying a layer that's not directly adjacent - build temporary index
        static thread_local RoleIndex temp_index;
        temp_index.build_from_layer(layer);
        return temp_index;
    }

    // Build index if not cached
    if (!*cache_ptr)
    {
        *cache_ptr = std::make_unique<RoleIndex>();
        (*cache_ptr)->build_from_layer(layer);
    }

    return **cache_ptr;
}

void Layer::invalidate_role_indexes() const
{
    m_role_index_below.reset();
    m_role_index_above.reset();
}

// ----------------------------------------------------------------------------
// DOWNWARD QUERIES
// ----------------------------------------------------------------------------

ExtrusionRole Layer::role_below(const Point &pt) const
{
    if (!this->lower_layer)
    {
        return ExtrusionRole::None;
    }

    const RoleIndex &index = get_role_index_for_layer(this->lower_layer);
    return index.query_role_at_point(pt);
}

bool Layer::has_role_below(const Point &pt, ExtrusionRole role) const
{
    return role_below(pt) == role;
}

// ----------------------------------------------------------------------------
// UPWARD QUERIES
// ----------------------------------------------------------------------------

ExtrusionRole Layer::role_above(const Point &pt) const
{
    if (!this->upper_layer)
    {
        return ExtrusionRole::None;
    }

    const RoleIndex &index = get_role_index_for_layer(this->upper_layer);
    return index.query_role_at_point(pt);
}

// ----------------------------------------------------------------------------
// SEGMENT ANALYSIS
// ----------------------------------------------------------------------------

std::vector<std::pair<Point, ExtrusionRole>> Layer::analyze_role_transitions_below(const Polyline &segment) const
{
    std::vector<std::pair<Point, ExtrusionRole>> transitions;

    if (!this->lower_layer || segment.points.size() < 2)
    {
        return transitions;
    }

    const RoleIndex &index = get_role_index_for_layer(this->lower_layer);

    // Sample along segment at regular intervals (1mm for performance)
    const double sample_distance = scale_(1.0);
    ExtrusionRole current_role = ExtrusionRole::None;
    bool first_sample = true;

    for (size_t i = 0; i < segment.points.size() - 1; i++)
    {
        const Point &p1 = segment.points[i];
        const Point &p2 = segment.points[i + 1];
        Line line(p1, p2);
        double length = line.length();
        int samples = std::max(2, (int) (length / sample_distance));

        for (int s = 0; s <= samples; s++)
        {
            double t = double(s) / samples;
            // Interpolate point along line: p1 + t * (p2 - p1)
            Point sample_pt(coord_t(p1.x() + t * (p2.x() - p1.x())), coord_t(p1.y() + t * (p2.y() - p1.y())));
            ExtrusionRole role = index.query_role_at_point(sample_pt);

            if (first_sample)
            {
                current_role = role;
                first_sample = false;
            }
            else if (role != current_role)
            {
                // Role changed - record transition
                transitions.push_back({sample_pt, role});
                current_role = role;
            }
        }
    }

    return transitions;
}

bool Layer::has_uniform_role_below(const Polyline &segment, ExtrusionRole &out_role) const
{
    if (!this->lower_layer || segment.points.empty())
    {
        out_role = ExtrusionRole::None;
        return false;
    }

    const RoleIndex &index = get_role_index_for_layer(this->lower_layer);

    // Sample a few points along the segment
    ExtrusionRole first_role = ExtrusionRole::None;
    bool first_sample = true;

    // Check start, middle, and end points (fast check)
    std::vector<Point> check_points;
    check_points.push_back(segment.points.front());
    if (segment.points.size() > 2)
    {
        check_points.push_back(segment.points[segment.points.size() / 2]);
    }
    if (segment.points.size() > 1)
    {
        check_points.push_back(segment.points.back());
    }

    for (const Point &pt : check_points)
    {
        ExtrusionRole role = index.query_role_at_point(pt);

        if (first_sample)
        {
            first_role = role;
            first_sample = false;
        }
        else if (role != first_role)
        {
            // Not uniform
            out_role = ExtrusionRole::None;
            return false;
        }
    }

    out_role = first_role;
    return true;
}

ExtrusionRole Layer::role_below_for_polyline(const Polyline &polyline, float width) const
{
    if (!this->lower_layer)
    {
        return ExtrusionRole::None;
    }

    const RoleIndex &index = get_role_index_for_layer(this->lower_layer);
    return index.query_role_for_polyline(polyline, width);
}

double Layer::segment_fraction_with_role_below(const Polyline &segment, ExtrusionRole target_role) const
{
    if (!this->lower_layer || segment.points.size() < 2)
    {
        return 0.0;
    }

    const RoleIndex &index = get_role_index_for_layer(this->lower_layer);

    // Sample along segment and count matches (1mm sampling for performance)
    const double sample_distance = scale_(1.0);
    double total_length = 0.0;
    double matching_length = 0.0;
    ExtrusionRole prev_role = ExtrusionRole::None;
    Point prev_point = segment.points[0];

    for (size_t i = 0; i < segment.points.size() - 1; i++)
    {
        const Point &p1 = segment.points[i];
        const Point &p2 = segment.points[i + 1];
        Line line(p1, p2);
        double length = line.length();
        int samples = std::max(2, (int) (length / sample_distance));

        for (int s = 0; s <= samples; s++)
        {
            double t = double(s) / samples;
            // Interpolate point along line: p1 + t * (p2 - p1)
            Point sample_pt(coord_t(p1.x() + t * (p2.x() - p1.x())), coord_t(p1.y() + t * (p2.y() - p1.y())));
            ExtrusionRole role = index.query_role_at_point(sample_pt);

            if (s > 0)
            {
                double seg_length = (sample_pt - prev_point).cast<double>().norm();
                total_length += seg_length;

                if (prev_role == target_role)
                {
                    matching_length += seg_length;
                }
            }

            prev_point = sample_pt;
            prev_role = role;
        }
    }

    return (total_length > 0.0) ? (matching_length / total_length) : 0.0;
}

} // namespace Slic3r
