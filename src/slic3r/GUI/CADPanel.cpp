///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#include "CADPanel.hpp"

#include "GUI.hpp"
#include "GUI_App.hpp"
#include "GUI_ObjectList.hpp"
#include "I18N.hpp"
#include "MainFrame.hpp"
#include "ModernTabBar.hpp"
#include "Plater.hpp"
#include "Widgets/ScrollablePanel.hpp"
#include "Widgets/UIColors.hpp"
#include "libslic3r/CADKernel.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/SlicesToTriangleMesh.hpp"
#include "libslic3r/Subdivide.hpp"
#include "libslic3r/Tesselate.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include "nlohmann/json.hpp"

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/dc.h>
#include <wx/dcbuffer.h>
#include <wx/filedlg.h>
#include <wx/filename.h>
#include <wx/image.h>
#include <wx/listbox.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statline.h>
#include <wx/stattext.h>
#include <wx/tglbtn.h>

#ifdef __WXMSW__
#include <wx/msw/private.h>
#include <commctrl.h>
#endif
#ifdef __WXGTK3__
#include <gtk/gtk.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <tuple>

namespace Slic3r
{
namespace GUI
{

namespace
{

constexpr double SNAP_PX = 10.0;
constexpr double MIN_REGION_MM2 = 0.05;

wxColour canvas_bg()
{
    return IsDarkMode() ? wxColour(13, 17, 23) : wxColour(245, 247, 250);
}
wxColour grid_col()
{
    return IsDarkMode() ? wxColour(33, 38, 45) : wxColour(220, 226, 232);
}
wxColour axis_x()
{
    return wxColour(220, 80, 80);
}
wxColour axis_y()
{
    return wxColour(70, 170, 90);
}
wxColour sketch_col()
{
    return IsDarkMode() ? wxColour(201, 209, 217) : wxColour(30, 40, 50);
}
wxColour region_fill()
{
    return IsDarkMode() ? wxColour(56, 120, 180, 70) : wxColour(70, 140, 210, 70);
}
wxColour region_sel()
{
    return IsDarkMode() ? wxColour(240, 160, 50, 110) : wxColour(255, 150, 40, 100);
}
wxColour region_hover()
{
    return IsDarkMode() ? wxColour(120, 190, 255, 90) : wxColour(90, 170, 230, 80);
}

bool circle_through(const Vec2d &a, const Vec2d &b, const Vec2d &c, Vec2d &center, double &radius)
{
    const Vec2d ab = b - a;
    const Vec2d ac = c - a;
    const double d = 2.0 * (ab.x() * ac.y() - ab.y() * ac.x());
    if (std::abs(d) < 1e-12)
        return false;
    const double ab2 = ab.squaredNorm();
    const double ac2 = ac.squaredNorm();
    center = {a.x() + (ac.y() * ab2 - ab.y() * ac2) / d, a.y() + (ab.x() * ac2 - ac.x() * ab2) / d};
    radius = (center - a).norm();
    return radius > 1e-9;
}

std::vector<Vec2d> sample_arc(const Vec2d &start, const Vec2d &through, const Vec2d &end, int n = 48)
{
    Vec2d origin;
    double radius = 0.;
    if (!circle_through(start, through, end, origin, radius))
        return {start, through, end};
    auto ang = [&](const Vec2d &p) { return std::atan2(p.y() - origin.y(), p.x() - origin.x()); };
    auto wrap = [](double x)
    {
        while (x <= -M_PI)
            x += 2.0 * M_PI;
        while (x > M_PI)
            x -= 2.0 * M_PI;
        return x;
    };
    const double a0 = ang(start);
    const double a1 = ang(through);
    const double a2 = ang(end);
    double ccw_span = wrap(a2 - a0);
    if (ccw_span < 0.)
        ccw_span += 2.0 * M_PI;
    double ccw_mid = wrap(a1 - a0);
    if (ccw_mid < 0.)
        ccw_mid += 2.0 * M_PI;
    const bool use_ccw = ccw_mid <= ccw_span + 1e-9;
    const double span = use_ccw ? ccw_span : ccw_span - 2.0 * M_PI;
    std::vector<Vec2d> out;
    out.reserve(size_t(n + 1));
    for (int i = 0; i <= n; ++i)
    {
        const double t = a0 + span * double(i) / double(n);
        out.push_back({origin.x() + radius * std::cos(t), origin.y() + radius * std::sin(t)});
    }
    if (!out.empty())
    {
        out.front() = start;
        out.back() = end;
    }
    return out;
}

Vec2d bezier_point(const Vec2d &p0, const Vec2d &c1, const Vec2d &c2, const Vec2d &p3, double t)
{
    const double u = 1.0 - t;
    return u * u * u * p0 + 3.0 * u * u * t * c1 + 3.0 * u * t * t * c2 + t * t * t * p3;
}

std::vector<Vec2d> sample_bezier(const Vec2d &p0, const Vec2d &c1, const Vec2d &c2, const Vec2d &p3, int n = 32)
{
    std::vector<Vec2d> out;
    out.reserve(size_t(n + 1));
    for (int i = 0; i <= n; ++i)
        out.push_back(bezier_point(p0, c1, c2, p3, double(i) / double(n)));
    return out;
}

std::vector<Vec2d> sample_entity(const CADEntity &e)
{
    if (e.type == CADTool::Arc && e.pts.size() >= 3)
        return sample_arc(e.pts[0], e.pts[1], e.pts[2]);
    if (e.type == CADTool::Bezier && e.pts.size() >= 4)
        return sample_bezier(e.pts[0], e.pts[1], e.pts[2], e.pts[3]);
    if (e.type == CADTool::Circle && e.pts.size() >= 2)
    {
        const double r = (e.pts[1] - e.pts[0]).norm();
        std::vector<Vec2d> out;
        out.reserve(65);
        for (int k = 0; k <= 64; ++k)
        {
            const double a = 2.0 * M_PI * k / 64.0;
            out.push_back(e.pts[0] + Vec2d(r * std::cos(a), r * std::sin(a)));
        }
        return out;
    }
    return e.pts;
}

Vec2d region_centroid_mm(const ExPolygon &ep)
{
    const Point c = ep.contour.centroid();
    return {unscale<double>(c.x()), unscale<double>(c.y())};
}

double region_area_mm2(const ExPolygon &ep)
{
    return std::abs(unscale<double>(unscale<double>(ep.area())));
}

// Separate line segments that meet at their ends still enclose a face. Walk each
// directed edge, always leaving by the next edge counterclockwise, and keep the
// counterclockwise faces. The clockwise walk is the outside of the sketch.
Polygons polygons_from_lines(const std::vector<CADEntity> &entities)
{
    constexpr double weld = 0.05;
    std::vector<Vec2d> verts;
    auto id_of = [&](const Vec2d &p)
    {
        for (size_t i = 0; i < verts.size(); ++i)
            if ((verts[i] - p).norm() < weld)
                return int(i);
        verts.push_back(p);
        return int(verts.size() - 1);
    };
    std::vector<std::pair<int, int>> edges;
    auto add_seg = [&](const Vec2d &a, const Vec2d &b)
    {
        if ((a - b).norm() < weld)
            return;
        int ia = id_of(a);
        int ib = id_of(b);
        if (ia == ib)
            return;
        if (ia > ib)
            std::swap(ia, ib);
        for (const auto &e : edges)
            if (e.first == ia && e.second == ib)
                return;
        edges.emplace_back(ia, ib);
    };
    for (const CADEntity &e : entities)
    {
        if (e.construction)
            continue;
        const bool open_chain = (e.type == CADTool::Line || e.type == CADTool::Polyline) && !e.closed;
        const bool curve = e.type == CADTool::Arc || e.type == CADTool::Bezier;
        if (!open_chain && !curve)
            continue;
        const std::vector<Vec2d> pts = curve ? sample_entity(e) : e.pts;
        for (size_t i = 1; i < pts.size(); ++i)
            add_seg(pts[i - 1], pts[i]);
        if (pts.size() >= 3 && (pts.front() - pts.back()).norm() < weld)
            add_seg(pts.back(), pts.front());
    }

    struct Link
    {
        int to;
        double ang;
    };
    std::vector<std::vector<Link>> adj(verts.size());
    for (const auto &[a, b] : edges)
    {
        adj[a].push_back({b, std::atan2(verts[b].y() - verts[a].y(), verts[b].x() - verts[a].x())});
        adj[b].push_back({a, std::atan2(verts[a].y() - verts[b].y(), verts[a].x() - verts[b].x())});
    }
    for (auto &n : adj)
        std::sort(n.begin(), n.end(), [](const Link &u, const Link &v) { return u.ang < v.ang; });

    auto next_of = [&](int from, int at)
    {
        const auto &n = adj[at];
        int idx = 0;
        for (int i = 0; i < int(n.size()); ++i)
            if (n[i].to == from)
            {
                idx = i;
                break;
            }
        // Next clockwise neighbor keeps the face interior on the left, so a
        // junction (more than two lines meeting) still yields the enclosed region.
        return n[(idx + n.size() - 1) % n.size()].to;
    };

    std::set<std::pair<int, int>> used;
    Polygons out;
    for (const auto &[a, b] : edges)
    {
        for (int dir = 0; dir < 2; ++dir)
        {
            const int start = dir ? b : a;
            const int second = dir ? a : b;
            if (used.count({start, second}) || adj[second].empty())
                continue;
            std::vector<int> cycle;
            int u = start;
            int v = second;
            bool closed = false;
            for (int guard = 0; guard < 10000; ++guard)
            {
                if (!used.insert({u, v}).second)
                    break;
                cycle.push_back(u);
                const int w = next_of(u, v);
                u = v;
                v = w;
                if (u == start && v == second)
                {
                    closed = true;
                    break;
                }
            }
            if (!closed || cycle.size() < 3)
                continue;
            if (std::set<int>(cycle.begin(), cycle.end()).size() != cycle.size())
                continue;
            double area = 0.;
            for (size_t i = 0; i < cycle.size(); ++i)
            {
                const Vec2d &p = verts[cycle[i]];
                const Vec2d &q = verts[cycle[(i + 1) % cycle.size()]];
                area += p.x() * q.y() - q.x() * p.y();
            }
            if (area <= 1e-4)
                continue;
            Polygon poly;
            poly.points.reserve(cycle.size());
            for (int i : cycle)
                poly.points.push_back(Point::new_scale(verts[i].x(), verts[i].y()));
            out.push_back(std::move(poly));
        }
    }
    return out;
}

ExPolygons atomic_regions(const Polygons &closed)
{
    ExPolygons regions;
    for (const Polygon &poly : closed)
    {
        if (poly.size() < 3)
            continue;
        const ExPolygons incoming{ExPolygon(poly)};
        ExPolygons next;
        for (const ExPolygon &r : regions)
        {
            append(next, intersection_ex(ExPolygons{r}, incoming));
            append(next, diff_ex(ExPolygons{r}, incoming));
        }
        append(next, diff_ex(incoming, regions));
        regions.clear();
        for (ExPolygon &ep : next)
        {
            if (std::abs(ep.area()) > scale_(std::sqrt(MIN_REGION_MM2)) * scale_(std::sqrt(MIN_REGION_MM2)))
                regions.push_back(std::move(ep));
        }
    }
    return regions;
}

// Prism in the sketch plane, then mapped into 3D. Local Z is the sweep direction.
indexed_triangle_set extrude_profile(const ExPolygons &profile, const Vec3d &origin, const Vec3d &axis_x,
                                     const Vec3d &axis_y, const Vec3d &sweep, double depth)
{
    indexed_triangle_set local = slices_to_mesh(std::vector<ExPolygons>{profile}, 0.0, depth, depth);
    for (stl_vertex &v : local.vertices)
    {
        const Vec3d p = origin + axis_x * double(v.x()) + axis_y * double(v.y()) + sweep * double(v.z());
        v.x() = float(p.x());
        v.y() = float(p.y());
        v.z() = float(p.z());
    }
    // A left-handed mapping (cut along -normal) turns the prism inside-out.
    // CGAL then subtracts the complement and keeps the tool instead of a hole.
    double signed_vol = 0.;
    for (const stl_triangle_vertex_indices &tri : local.indices)
    {
        if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0)
            continue;
        if (size_t(tri[0]) >= local.vertices.size() || size_t(tri[1]) >= local.vertices.size() ||
            size_t(tri[2]) >= local.vertices.size())
            continue;
        const Vec3d a = local.vertices[size_t(tri[0])].cast<double>();
        const Vec3d b = local.vertices[size_t(tri[1])].cast<double>();
        const Vec3d c = local.vertices[size_t(tri[2])].cast<double>();
        signed_vol += a.dot((b - a).cross(c - a));
    }
    if (signed_vol < 0.)
    {
        for (stl_triangle_vertex_indices &tri : local.indices)
            std::swap(tri[1], tri[2]);
    }
    return local;
}

double mesh_volume(const indexed_triangle_set &mesh)
{
    double vol = 0.;
    for (const stl_triangle_vertex_indices &tri : mesh.indices)
    {
        if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0)
            continue;
        if (size_t(tri[0]) >= mesh.vertices.size() || size_t(tri[1]) >= mesh.vertices.size() ||
            size_t(tri[2]) >= mesh.vertices.size())
            continue;
        const Vec3d a = mesh.vertices[size_t(tri[0])].cast<double>();
        const Vec3d b = mesh.vertices[size_t(tri[1])].cast<double>();
        const Vec3d c = mesh.vertices[size_t(tri[2])].cast<double>();
        vol += a.dot((b - a).cross(c - a));
    }
    return std::abs(vol) / 6.0;
}

bool boolean_apply(TriangleMesh &body, TriangleMesh &tool, bool cut, wxString &error)
{
    auto run = [&]()
    {
        if (cut)
            MeshBoolean::cgal::minus(body, tool);
        else
            MeshBoolean::cgal::plus(body, tool);
    };
    try
    {
        run();
        return true;
    }
    catch (const std::exception &)
    {
    }
    catch (...)
    {
    }
    try
    {
        if (MeshBoolean::cgal::does_self_intersect(body))
            MeshBoolean::self_union(body);
        if (MeshBoolean::cgal::does_self_intersect(tool))
            MeshBoolean::self_union(tool);
        run();
        return true;
    }
    catch (const std::exception &ex)
    {
        error = wxString::FromUTF8(ex.what());
        return false;
    }
    catch (...)
    {
        error = _L("The boolean failed.");
        return false;
    }
}

bool ray_hits_tri(const Vec3d &orig, const Vec3d &dir, const Vec3d &v0, const Vec3d &v1, const Vec3d &v2, double &t)
{
    const Vec3d e1 = v1 - v0;
    const Vec3d e2 = v2 - v0;
    const Vec3d pvec = dir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) < 1e-12)
        return false;
    const double inv = 1.0 / det;
    const Vec3d tvec = orig - v0;
    const double u = tvec.dot(pvec) * inv;
    if (u < 0. || u > 1.)
        return false;
    const Vec3d qvec = tvec.cross(e1);
    const double v = dir.dot(qvec) * inv;
    if (v < 0. || u + v > 1.)
        return false;
    t = e2.dot(qvec) * inv;
    return t > 1e-8;
}

bool point_in_its(const indexed_triangle_set &mesh, const Vec3d &p)
{
    const Vec3d dirs[3] = {Vec3d(1.0, 0.0137, 0.0071), Vec3d(0.0071, 1.0, 0.0137), Vec3d(0.0137, 0.0071, 1.0)};
    int votes = 0;
    for (const Vec3d &dir : dirs)
    {
        int hits = 0;
        for (const stl_triangle_vertex_indices &tri : mesh.indices)
        {
            if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0)
                continue;
            if (size_t(tri[0]) >= mesh.vertices.size() || size_t(tri[1]) >= mesh.vertices.size() ||
                size_t(tri[2]) >= mesh.vertices.size())
                continue;
            double t = 0.;
            if (ray_hits_tri(p, dir, mesh.vertices[size_t(tri[0])].cast<double>(),
                             mesh.vertices[size_t(tri[1])].cast<double>(),
                             mesh.vertices[size_t(tri[2])].cast<double>(), t))
                ++hits;
        }
        if (hits % 2)
            ++votes;
    }
    return votes >= 2;
}

void flip_its(indexed_triangle_set &mesh)
{
    for (stl_triangle_vertex_indices &tri : mesh.indices)
        std::swap(tri[1], tri[2]);
}

void ensure_positive_volume(indexed_triangle_set &mesh)
{
    if (mesh.empty())
        return;
    double signed_vol = 0.;
    for (const stl_triangle_vertex_indices &tri : mesh.indices)
    {
        if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0)
            continue;
        if (size_t(tri[0]) >= mesh.vertices.size() || size_t(tri[1]) >= mesh.vertices.size() ||
            size_t(tri[2]) >= mesh.vertices.size())
            continue;
        const Vec3d a = mesh.vertices[size_t(tri[0])].cast<double>();
        const Vec3d b = mesh.vertices[size_t(tri[1])].cast<double>();
        const Vec3d c = mesh.vertices[size_t(tri[2])].cast<double>();
        signed_vol += a.dot((b - a).cross(c - a));
    }
    if (signed_vol < 0.)
        flip_its(mesh);
}

indexed_triangle_set loft_loop(std::vector<Vec3d> ring0, const Vec3d &delta)
{
    const int n = int(ring0.size());
    indexed_triangle_set mesh;
    if (n < 3)
        return mesh;
    Vec3d area = Vec3d::Zero();
    for (int i = 0; i < n; ++i)
        area += (ring0[size_t(i)] - ring0[0]).cross(ring0[size_t((i + 1) % n)] - ring0[0]);
    if (area.dot(delta) > 0.)
        std::reverse(ring0.begin(), ring0.end());
    mesh.vertices.reserve(size_t(2 * n));
    for (const Vec3d &p : ring0)
        mesh.vertices.push_back(p.cast<float>());
    for (const Vec3d &p : ring0)
        mesh.vertices.push_back((p + delta).cast<float>());
    auto tri = [&](int a, int b, int c)
    {
        stl_triangle_vertex_indices t;
        t[0] = a;
        t[1] = b;
        t[2] = c;
        mesh.indices.push_back(t);
    };
    for (int i = 1; i + 1 < n; ++i)
        tri(0, i + 1, i);
    for (int i = 1; i + 1 < n; ++i)
        tri(n, n + i, n + i + 1);
    for (int i = 0; i < n; ++i)
    {
        const int j = (i + 1) % n;
        tri(i, j, n + j);
        tri(i, n + j, n + i);
    }
    ensure_positive_volume(mesh);
    return mesh;
}

bool orient_blend(const Vec3d &A, const Vec3d &B, const Vec3d &n1, const Vec3d &n2, const indexed_triangle_set &body,
                  Vec3d &dir, Vec3d &nn1, Vec3d &nn2, Vec3d &bis, double &len, double &denom, wxString &error)
{
    const Vec3d t = B - A;
    len = t.norm();
    if (len < 1e-4)
    {
        error = _L("That edge is too short.");
        return false;
    }
    dir = t / len;
    nn1 = n1.normalized();
    nn2 = n2.normalized();
    const Vec3d mid = (A + B) * 0.5;
    bis = nn1 + nn2;
    if (bis.squaredNorm() < 1e-8)
    {
        error = _L("Those faces meet at a fold that cannot be filleted.");
        return false;
    }
    bis.normalize();
    bool inside_out = false;
    bool inside_in = false;
    for (double d : {0.15, 0.08, 0.35})
    {
        inside_out = point_in_its(body, mid + bis * d);
        inside_in = point_in_its(body, mid - bis * d);
        if (inside_in != inside_out)
            break;
    }
    if (inside_out && !inside_in)
    {
        nn1 = -nn1;
        nn2 = -nn2;
        bis = -bis;
    }
    else if (inside_out == inside_in)
    {
        error = inside_in ? _L("Could not tell which side of that edge is solid.") :
                            _L("That edge looks concave. Fillet and chamfer only work on outer edges for now.");
        return false;
    }
    const double n12 = nn1.dot(nn2);
    if (n12 > 0.98)
    {
        error = _L("Those faces are too close to coplanar to fillet.");
        return false;
    }
    denom = 1.0 + n12;
    if (std::abs(denom) < 1e-4)
    {
        error = _L("Those faces meet at a fold that cannot be filleted.");
        return false;
    }
    return true;
}

double mesh_extent(const indexed_triangle_set &mesh)
{
    if (mesh.vertices.empty())
        return 1.;
    Vec3d mn = mesh.vertices.front().cast<double>();
    Vec3d mx = mn;
    for (const stl_vertex &v : mesh.vertices)
    {
        const Vec3d p = v.cast<double>();
        mn = mn.cwiseMin(p);
        mx = mx.cwiseMax(p);
    }
    return std::max(1.0, (mx - mn).norm());
}

double max_blend_radius(const Vec3d &A, const Vec3d &B, const Vec3d &n1, const Vec3d &n2,
                        const indexed_triangle_set &body, wxString &error)
{
    Vec3d dir, nn1, nn2, bis;
    double len = 0.;
    double denom = 1.;
    if (!orient_blend(A, B, n1, n2, body, dir, nn1, nn2, bis, len, denom, error))
        return 0.;
    auto fits = [&](double r)
    {
        if (r <= 0.05)
            return true;
        // Sample the middle of the edge. The center at the vertex sits on the
        // corner sphere and flickers in the inside test.
        const Vec3d C = (A + B) * 0.5 - (r / denom) * (nn1 + nn2);
        return point_in_its(body, C);
    };
    double hi = 0.45 * mesh_extent(body);
    if (!fits(0.06))
        return 0.;
    if (fits(hi))
        return hi * 0.92;
    double lo = 0.06;
    for (int i = 0; i < 18; ++i)
    {
        const double mid = 0.5 * (lo + hi);
        if (fits(mid))
            lo = mid;
        else
            hi = mid;
    }
    return lo * 0.92;
}

bool solve3(const Vec3d &r0, const Vec3d &r1, const Vec3d &r2, const Vec3d &b, Vec3d &x)
{
    const double det = r0.dot(r1.cross(r2));
    if (std::abs(det) < 1e-8)
        return false;
    x = (b.x() * r1.cross(r2) + b.y() * r2.cross(r0) + b.z() * r0.cross(r1)) / det;
    return true;
}

// Material between a convex corner and the fillet sphere tangent to the three faces.
indexed_triangle_set round_corner_tool(const Vec3d &apex, const Vec3d &center, double radius, const Vec3d &n1,
                                       const Vec3d &n2, const Vec3d &n3)
{
    indexed_triangle_set mesh;
    const Vec3d sum = n1 + n2 + n3;
    if (sum.squaredNorm() < 1e-8 || radius < 1e-4)
        return mesh;
    const Vec3d toward = sum.normalized();
    const Vec3d interior = (apex + center + toward * radius) * 0.5;
    constexpr int N = 6;
    std::map<std::pair<int, int>, int> ids;
    auto put = [&](int i, int j)
    {
        const auto key = std::make_pair(i, j);
        const auto it = ids.find(key);
        if (it != ids.end())
            return it->second;
        const double b1 = double(i) / double(N);
        const double b2 = double(j) / double(N);
        const double b3 = 1.0 - b1 - b2;
        Vec3d dir = b1 * n1 + b2 * n2 + b3 * n3;
        if (dir.squaredNorm() < 1e-12)
            dir = toward;
        else
            dir.normalize();
        const int id = int(mesh.vertices.size());
        mesh.vertices.push_back((center + dir * radius).cast<float>());
        ids.emplace(key, id);
        return id;
    };
    std::vector<stl_triangle_vertex_indices> outer;
    std::map<std::pair<int, int>, int> edge_uses;
    auto use_edge = [&](int a, int b)
    {
        if (a > b)
            std::swap(a, b);
        edge_uses[{a, b}]++;
    };
    auto push_outer = [&](int a, int b, int c)
    {
        stl_triangle_vertex_indices t;
        t[0] = a;
        t[1] = b;
        t[2] = c;
        outer.push_back(t);
        use_edge(a, b);
        use_edge(b, c);
        use_edge(c, a);
    };
    for (int i = 0; i < N; ++i)
    {
        for (int j = 0; j < N - i; ++j)
        {
            const int a = put(i, j);
            const int b = put(i + 1, j);
            const int c = put(i, j + 1);
            push_outer(a, b, c);
            if (i + j <= N - 2)
                push_outer(b, put(i + 1, j + 1), c);
        }
    }
    const int apex_id = int(mesh.vertices.size());
    mesh.vertices.push_back(apex.cast<float>());
    auto emit = [&](int ia, int ib, int ic)
    {
        const Vec3d a = mesh.vertices[size_t(ia)].cast<double>();
        const Vec3d b = mesh.vertices[size_t(ib)].cast<double>();
        const Vec3d c = mesh.vertices[size_t(ic)].cast<double>();
        Vec3d n = (b - a).cross(c - a);
        if (n.squaredNorm() < 1e-16)
            return;
        const Vec3d mid = (a + b + c) / 3.0;
        stl_triangle_vertex_indices t;
        t[0] = ia;
        if (n.dot(interior - mid) > 0.)
        {
            t[1] = ic;
            t[2] = ib;
        }
        else
        {
            t[1] = ib;
            t[2] = ic;
        }
        mesh.indices.push_back(t);
    };
    for (const stl_triangle_vertex_indices &t : outer)
        emit(t[0], t[1], t[2]);
    for (const auto &eu : edge_uses)
    {
        if (eu.second != 1)
            continue;
        emit(eu.first.first, eu.first.second, apex_id);
    }
    ensure_positive_volume(mesh);
    return mesh;
}

bool edge_blend_tool(const Vec3d &A, const Vec3d &B, const Vec3d &n1, const Vec3d &n2, double radius, bool chamfer,
                     double reach, const indexed_triangle_set &body, indexed_triangle_set &tool, Vec3d &keep_point,
                     wxString &error)
{
    Vec3d dir, nn1, nn2, bis;
    double len = 0.;
    double denom = 1.;
    if (!orient_blend(A, B, n1, n2, body, dir, nn1, nn2, bis, len, denom, error))
        return false;
    const double cap = max_blend_radius(A, B, n1, n2, body, error);
    if (cap < 0.06)
    {
        if (error.empty())
            error = _L("There is no room to fillet that edge. Use a smaller Depth.");
        return false;
    }
    radius = std::min(radius, cap);
    const Vec3d C = A - (radius / denom) * (nn1 + nn2);
    keep_point = (A + B) * 0.5 - (radius / denom) * (nn1 + nn2);
    if (!point_in_its(body, keep_point))
    {
        error = _L("Depth is too large for this part. Use a smaller radius.");
        return false;
    }
    const Vec3d T1 = C + nn1 * radius;
    const Vec3d T2 = C + nn2 * radius;
    // Side pad clears the faces. Axial reach runs past the vertex so edges that
    // meet can cut the corner instead of stopping 0.2 mm short of it.
    constexpr double side = 0.2;
    const double axial = std::max(side, reach);
    const Vec3d A_out = A + bis * side;
    std::vector<Vec3d> ring;
    ring.push_back(A_out);
    if (chamfer)
    {
        ring.push_back(T1 + nn1 * side);
        ring.push_back(T2 + nn2 * side);
    }
    else
    {
        const Vec3d v1 = T1 - C;
        const Vec3d v2 = T2 - C;
        const Vec3d vA = A - C;
        const Vec3d x = v1.normalized();
        Vec3d y = dir.cross(x);
        if (y.squaredNorm() < 1e-12)
            y = nn2.cross(x);
        y.normalize();
        auto ang_of = [&](const Vec3d &v)
        { return std::atan2(v.dot(y), v.dot(x)); };
        double a12 = ang_of(v2);
        const double aA = ang_of(vA);
        auto same_side = [](double a, double b)
        { return a * b > -1e-9 && std::abs(a) <= std::abs(b) + 1e-6; };
        if (!same_side(aA, a12))
            a12 += (a12 >= 0. ? -2.0 : 2.0) * M_PI;
        constexpr int segs = 28;
        for (int i = 0; i <= segs; ++i)
        {
            const double a = a12 * double(i) / double(segs);
            ring.push_back(C + radius * (std::cos(a) * x + std::sin(a) * y));
        }
    }
    tool = loft_loop(std::move(ring), (B - A) + dir * (2.0 * axial));
    // loft_loop extrudes the ring at A. Shift back so the tool overruns both ends.
    if (!tool.empty())
    {
        const Vec3d back = -dir * axial;
        for (stl_vertex &v : tool.vertices)
        {
            v.x() += float(back.x());
            v.y() += float(back.y());
            v.z() += float(back.z());
        }
    }
    if (tool.empty())
    {
        error = _L("Could not build the fillet tool.");
        return false;
    }
    return true;
}

double sculpt_edge_for(const indexed_triangle_set &mesh)
{
    if (mesh.vertices.empty())
        return 1.0;
    Vec3d mn = mesh.vertices.front().cast<double>();
    Vec3d mx = mn;
    for (const stl_vertex &v : mesh.vertices)
    {
        const Vec3d p = v.cast<double>();
        mn = mn.cwiseMin(p);
        mx = mx.cwiseMax(p);
    }
    return std::clamp((mx - mn).norm() / 26.0, 0.35, 3.5);
}

double brush_falloff(double dist, double radius)
{
    if (radius <= 1e-6 || dist >= radius)
        return 0.;
    const double t = dist / radius;
    const double s = 1. - t * t;
    return s * s;
}

void apply_sculpt_stroke(indexed_triangle_set &mesh, const CADSculptStroke &stroke)
{
    const size_t n = mesh.vertices.size();
    if (n == 0 || stroke.samples.empty() || mesh.indices.empty())
        return;
    const double radius = std::max(0.05, stroke.radius);
    const double strength = std::clamp(stroke.strength, 0.0, 1.0);
    // Carve is Pull aimed into the solid. Shift still flips the direction.
    double sign = stroke.invert ? -1.0 : 1.0;
    if (stroke.tool == CADSculptTool::Carve)
        sign = -sign;
    std::vector<Vec3d> base(n);
    for (size_t i = 0; i < n; ++i)
        base[i] = mesh.vertices[i].cast<double>();

    if (stroke.tool == CADSculptTool::Grab)
    {
        const Vec3d center = stroke.samples.front().point;
        const double pressure = stroke.samples.front().pressure < 0.f ? 1.0 : double(stroke.samples.front().pressure);
        const Vec3d delta = stroke.grab_delta * (strength * pressure);
        for (size_t i = 0; i < n; ++i)
        {
            const double f = brush_falloff((base[i] - center).norm(), radius);
            if (f <= 0.)
                continue;
            const Vec3d moved = base[i] + delta * f;
            mesh.vertices[i] = moved.cast<float>();
        }
        return;
    }

    std::vector<Vec3d> normals(n, Vec3d::Zero());
    if (stroke.tool == CADSculptTool::Inflate)
    {
        for (const stl_triangle_vertex_indices &tri : mesh.indices)
        {
            if (tri[0] < 0 || size_t(tri[0]) >= n || size_t(tri[1]) >= n || size_t(tri[2]) >= n)
                continue;
            const Vec3d fn = (base[size_t(tri[1])] - base[size_t(tri[0])]).cross(base[size_t(tri[2])] - base[size_t(tri[0])]);
            normals[size_t(tri[0])] += fn;
            normals[size_t(tri[1])] += fn;
            normals[size_t(tri[2])] += fn;
        }
        for (Vec3d &normal : normals)
            if (normal.squaredNorm() > 1e-16)
                normal.normalize();
    }

    std::vector<std::vector<int>> neighbors;
    if (stroke.tool == CADSculptTool::Smooth)
    {
        neighbors.assign(n, {});
        for (const stl_triangle_vertex_indices &tri : mesh.indices)
        {
            if (tri[0] < 0 || size_t(tri[0]) >= n || size_t(tri[1]) >= n || size_t(tri[2]) >= n)
                continue;
            const int ids[3] = {int(tri[0]), int(tri[1]), int(tri[2])};
            for (int k = 0; k < 3; ++k)
            {
                neighbors[size_t(ids[k])].push_back(ids[(k + 1) % 3]);
                neighbors[size_t(ids[k])].push_back(ids[(k + 2) % 3]);
            }
        }
        for (std::vector<int> &nb : neighbors)
        {
            std::sort(nb.begin(), nb.end());
            nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
        }
    }

    std::vector<Vec3d> disp(n, Vec3d::Zero());
    std::vector<double> weight(n, 0.);
    for (const CADSculptSample &sample : stroke.samples)
    {
        const double pressure = sample.pressure < 0.f ? 1.0 : double(sample.pressure);
        const Vec3d axis = sample.normal.squaredNorm() > 1e-12 ? sample.normal.normalized() : Vec3d::UnitZ();
        for (size_t i = 0; i < n; ++i)
        {
            const double f = brush_falloff((base[i] - sample.point).norm(), radius);
            if (f <= 0.)
                continue;
            if (stroke.tool == CADSculptTool::Smooth)
            {
                if (neighbors[i].empty())
                    continue;
                Vec3d avg = Vec3d::Zero();
                for (int nb : neighbors[i])
                    avg += base[size_t(nb)];
                avg /= double(neighbors[i].size());
                const double amp = 0.65 * strength * pressure;
                disp[i] += (avg - base[i]) * (f * amp);
                weight[i] += f;
            }
            else if (stroke.tool == CADSculptTool::Flatten)
            {
                const double dist = axis.dot(base[i] - sample.point);
                disp[i] -= axis * (dist * f * strength * pressure);
                weight[i] += f;
            }
            else if (stroke.tool == CADSculptTool::Inflate)
            {
                Vec3d dir = normals[i];
                if (dir.squaredNorm() < 1e-12)
                    dir = axis;
                disp[i] += dir * (radius * 0.16 * strength * pressure * sign * f);
            }
            else
                disp[i] += axis * (radius * 0.16 * strength * pressure * sign * f);
        }
    }

    const double cap = radius * 0.8 * std::max(0.15, strength);
    for (size_t i = 0; i < n; ++i)
    {
        Vec3d moved = base[i];
        if (stroke.tool == CADSculptTool::Smooth || stroke.tool == CADSculptTool::Flatten)
        {
            if (weight[i] > 0.)
                moved += disp[i] / weight[i];
        }
        else
        {
            Vec3d step = disp[i];
            const double len = step.norm();
            if (len > cap)
                step *= cap / len;
            moved += step;
        }
        mesh.vertices[i] = moved.cast<float>();
    }
}

} // namespace

// Orbit view of the solid. Left click selects a planar face. Right-drag orbits.
// In the sculpt workshop, a drag deforms the solid. Touch and a stylus drive the same brush.
class CADSolidView : public wxPanel
{
public:
    explicit CADSolidView(wxWindow *parent);
    ~CADSolidView() override;
    void set_mesh(const indexed_triangle_set &mesh);
    void clear();
    int selected_face() const
    {
        if (m_selected >= 0 && m_picked.count(m_selected))
            return m_selected;
        if (!m_picked.empty())
            return *m_picked.begin();
        return -1;
    }
    const std::set<int> &picked_faces() const { return m_picked; }
    void clear_picks()
    {
        if (m_picked.empty() && m_selected < 0 && m_picked_edges.empty())
            return;
        m_picked.clear();
        m_picked_edges.clear();
        m_selected = -1;
        m_hover = -1;
        m_hover_edge = -1;
        Refresh();
        if (selection_changed)
            selection_changed();
    }
    void set_preview(indexed_triangle_set add, indexed_triangle_set cut);
    bool face_frame(int face, Vec3d &origin, Vec3d &axis_x, Vec3d &axis_y, Vec3d &normal, ExPolygons &outline) const;
    int face_count() const { return int(m_faces.size()); }
    std::vector<std::pair<Vec3d, Vec3d>> picked_edges() const;
    const std::set<int> &picked_edge_ids() const { return m_picked_edges; }
    bool edge_info(int id, Vec3d &a, Vec3d &b, Vec3d &n1, Vec3d &n2) const;
    int find_edge(const Vec3d &a, const Vec3d &b) const;
    void face_planes(std::vector<std::pair<Vec3d, Vec3d>> &origin_normal) const;
    void set_edge_select(bool on) { m_edge_select = on; }
    void set_sketch(CADCanvas *sketch) { m_sketch = sketch; }
    void set_workplane(const Vec3d &origin, const Vec3d &axis_x, const Vec3d &axis_y, const Vec3d &normal);
    void look_at_workplane();
    bool hit_workplane(int sx, int sy, Vec2d &uv) const;
    void set_origin_planes(bool xy, bool xz, bool yz);
    void set_show_workplane(bool on);
    void set_show_wireframe(bool on);
    int pick_origin_plane(int sx, int sy, double *depth = nullptr) const;
    void set_sculpting(bool on);
    void set_sketch_live(bool on);
    void set_draw_sketch(bool on);
    void set_sculpt_brush(CADSculptTool tool, double radius, double strength);
    const indexed_triangle_set &mesh() const { return m_mesh; }
    // Called on the first contact so the panel can subdivide and open a Sculpt step.
    std::function<bool()> sculpt_prepare;
    std::function<void(const CADSculptStroke &)> sculpt_commit;
    void handle_touch_contact(std::intptr_t id, double x, double y, bool ended);
    void set_stylus_proximity(bool in_range);
    std::function<void()> selection_changed;
    std::function<void(int)> origin_plane_picked;

private:
    struct Face
    {
        Vec3d normal{0., 0., 1.};
        Vec3d origin{Vec3d::Zero()};
        Vec3d axis_x{Vec3d::UnitX()};
        Vec3d axis_y{Vec3d::UnitY()};
        std::vector<int> tris;
        std::vector<std::pair<Vec3d, Vec3d>> edges;
        ExPolygons outline;
    };

    void rebuild();
    void measure();
    void update_camera(int width, int height);
    bool project(const Vec3d &p, double &sx, double &sy, double &depth) const;
    int pick_face(int sx, int sy, double *depth = nullptr);
    int pick_edge(int sx, int sy, double *depth = nullptr);
    void on_paint(wxPaintEvent &);
    void on_left_down(wxMouseEvent &e);
    void on_left_up(wxMouseEvent &e);
    void on_right_down(wxMouseEvent &e);
    void on_right_up(wxMouseEvent &);
    void on_middle_down(wxMouseEvent &e);
    void on_middle_up(wxMouseEvent &);
    void on_motion(wxMouseEvent &e);
    void on_wheel(wxMouseEvent &e);
    void on_key(wxKeyEvent &e);
    Vec3d to_world(const Vec2d &uv) const;
    Vec3d origin_to_world(int plane, const Vec2d &uv) const;
    // Grid lines are clipped against the solid's depth buffer so a plane behind the part stays behind it.
    void draw_depth_line(wxDC &dc, const Vec3d &a, const Vec3d &b, const wxColour &col, int width_px,
                         const std::vector<float> *zbuf, int zw, int zh, wxPenStyle style = wxPENSTYLE_SOLID) const;
    void draw_sketch(wxDC &dc, int width, int height, const std::vector<float> *zbuf, int zw, int zh);
    void draw_origin_planes(wxDC &dc, int width, int height, const std::vector<float> *zbuf, int zw, int zh);
    void screen_ray(int sx, int sy, Vec3d &origin, Vec3d &dir) const;
    double plane_span() const;
    bool raycast_mesh(int sx, int sy, Vec3d &hit, Vec3d &normal) const;
    Vec3d hit_on_view_plane(int sx, int sy, const Vec3d &plane_pt) const;
    struct PenSample
    {
        bool stylus{false};
        bool eraser{false};
        float pressure{-1.f};
    };
    PenSample read_pen() const;
    bool swallow_mouse() const;
    void install_touch();
    void remove_touch();
    void sculpt_begin(int x, int y, float pressure, bool invert, bool from_touch);
    void sculpt_move(int x, int y, float pressure);
    void sculpt_end();
    void sculpt_cancel();
    void apply_active_stroke();
    void update_touch_gesture();

    indexed_triangle_set m_mesh;
    indexed_triangle_set m_preview_add;
    indexed_triangle_set m_preview_cut;
    std::vector<Face> m_faces;
    struct SolidEdge
    {
        Vec3d a{Vec3d::Zero()};
        Vec3d b{Vec3d::Zero()};
        int face0{-1};
        int face1{-1};
    };
    std::vector<SolidEdge> m_edges;
    std::vector<int> m_tri_face;
    int m_selected{-1};
    std::set<int> m_picked;
    std::set<int> m_picked_edges;
    int m_hover{-1};
    int m_hover_edge{-1};
    bool m_edge_select{false};

    double m_yaw{0.7};
    double m_view_zoom{1.};
    double m_pitch{0.45};
    double m_dist{80.};
    double m_radius{20.};
    // Zoom is based on the first frame of a part, so a rebuild does not rescale it.
    double m_fit_radius{0.};
    Vec3d m_target{Vec3d::Zero()};
    Vec3d m_eye{Vec3d::Zero()};
    Vec3d m_forward{Vec3d::UnitZ()};
    Vec3d m_right{Vec3d::UnitX()};
    Vec3d m_up{Vec3d::UnitY()};
    int m_vw{1};
    int m_vh{1};
    double m_pixels_per_mm{4.};

    bool m_left_btn{false};
    bool m_right_btn{false};
    bool m_middle_btn{false};
    bool m_moved{false};
    bool m_fast{false};
    wxPoint m_press{0, 0};
    wxPoint m_last{0, 0};

    CADCanvas *m_sketch{nullptr};
    Vec3d m_plane_origin{Vec3d::Zero()};
    Vec3d m_plane_x{Vec3d::UnitX()};
    Vec3d m_plane_y{Vec3d::UnitY()};
    Vec3d m_plane_n{Vec3d::UnitZ()};
    bool m_sketch_click{false};
    bool m_show_xy{true};
    bool m_show_xz{true};
    bool m_show_yz{true};
    bool m_show_workplane{true};
    bool m_show_wireframe{true};
    bool m_draw_sketch{true};

    bool m_sculpting{false};
    bool m_sketch_live{false};
    CADSculptTool m_sculpt_tool{CADSculptTool::Pull};
    double m_sculpt_radius{4.};
    double m_sculpt_strength{0.5};
    bool m_stroke{false};
    bool m_stroke_touch{false};
    bool m_brush_hot{false};
    Vec3d m_brush_hit{Vec3d::Zero()};
    Vec3d m_brush_normal{Vec3d::UnitZ()};
    std::vector<stl_vertex> m_stroke_base;
    CADSculptStroke m_stroke_data;
    Vec3d m_grab_cursor0{Vec3d::Zero()};
    std::map<std::intptr_t, Vec2d> m_touch_pts;
    bool m_touch_gestured{false};
    bool m_touch_installed{false};
    long long m_swallow_until_ms{0};
    bool m_stylus_near{false};
    Vec2d m_touch_centroid{Vec2d::Zero()};
    double m_pinch_dist{0.};
    bool m_pinch_valid{false};
#ifdef __WXGTK3__
    gulong m_gtk_touch{0};
    gulong m_gtk_prox_in{0};
    gulong m_gtk_prox_out{0};
    GtkWidget *m_gtk_widget{nullptr};
#endif
#ifdef __WXMSW__
    bool m_win_touch{false};
#endif
};

CADSolidView::CADSolidView(wxWindow *parent) : wxPanel(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxWANTS_CHARS | wxBORDER_SIMPLE)
{
    SetBackgroundStyle(wxBG_STYLE_PAINT);
    SetBackgroundColour(IsDarkMode() ? wxColour(13, 17, 23) : wxColour(245, 247, 250));
    SetMinSize(wxSize(FromDIP(280), FromDIP(240)));
    Bind(wxEVT_PAINT, &CADSolidView::on_paint, this);
    Bind(wxEVT_LEFT_DOWN, &CADSolidView::on_left_down, this);
    Bind(wxEVT_LEFT_UP, &CADSolidView::on_left_up, this);
    Bind(wxEVT_RIGHT_DOWN, &CADSolidView::on_right_down, this);
    Bind(wxEVT_RIGHT_UP, &CADSolidView::on_right_up, this);
    Bind(wxEVT_MIDDLE_DOWN, &CADSolidView::on_middle_down, this);
    Bind(wxEVT_MIDDLE_UP, &CADSolidView::on_middle_up, this);
    Bind(wxEVT_MOTION, &CADSolidView::on_motion, this);
    Bind(wxEVT_MOUSEWHEEL, &CADSolidView::on_wheel, this);
    Bind(wxEVT_CHAR_HOOK, &CADSolidView::on_key, this);
    Bind(wxEVT_SIZE, [this](wxSizeEvent &e)
         {
             Refresh();
             e.Skip();
         });
    Bind(wxEVT_SHOW, [this](wxShowEvent &e)
         {
             install_touch();
             e.Skip();
         });
}

CADSolidView::~CADSolidView() { remove_touch(); }

#ifdef __WXMSW__
static const UINT_PTR CAD_TOUCH_SUBCLASS_ID = 0x43414453;

static LRESULT CALLBACK cad_touch_subclass(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, UINT_PTR subclass_id,
                                           DWORD_PTR ref_data)
{
    auto *view = reinterpret_cast<CADSolidView *>(ref_data);
    if (msg == WM_TOUCH && view != nullptr)
    {
        const UINT count = LOWORD(wParam);
        HTOUCHINPUT handle = reinterpret_cast<HTOUCHINPUT>(lParam);
        std::vector<TOUCHINPUT> inputs(count);
        if (count > 0 && ::GetTouchInputInfo(handle, count, inputs.data(), sizeof(TOUCHINPUT)))
        {
            for (const TOUCHINPUT &contact : inputs)
            {
                POINT pt;
                pt.x = contact.x / 100;
                pt.y = contact.y / 100;
                ::ScreenToClient(hwnd, &pt);
                const bool ended = (contact.dwFlags & TOUCHEVENTF_UP) != 0;
                view->handle_touch_contact(static_cast<std::intptr_t>(contact.dwID), pt.x, pt.y, ended);
            }
            ::CloseTouchInputHandle(handle);
            return 0;
        }
    }
    if (msg == WM_NCDESTROY)
        ::RemoveWindowSubclass(hwnd, cad_touch_subclass, subclass_id);
    return ::DefSubclassProc(hwnd, msg, wParam, lParam);
}
#endif

#ifdef __WXGTK3__
static bool cad_gdk_from_stylus(const GdkEvent *event)
{
    if (event == nullptr)
        return false;
    GdkDevice *device = gdk_event_get_source_device(event);
    if (device == nullptr)
        device = gdk_event_get_device(event);
    if (device == nullptr)
        return false;
    const GdkInputSource source = gdk_device_get_source(device);
    return source == GDK_SOURCE_PEN || source == GDK_SOURCE_ERASER || source == GDK_SOURCE_CURSOR;
}

static gboolean cad_gtk_touch_cb(GtkWidget *, GdkEvent *event, CADSolidView *view)
{
    if (view == nullptr || event == nullptr)
        return FALSE;
    const GdkEventType type = event->type;
    if (type != GDK_TOUCH_BEGIN && type != GDK_TOUCH_UPDATE && type != GDK_TOUCH_END && type != GDK_TOUCH_CANCEL)
        return FALSE;
    if (cad_gdk_from_stylus(event))
        return FALSE;
    const auto *touch = reinterpret_cast<const GdkEventTouch *>(event);
    if (touch->sequence == nullptr)
        return TRUE;
    const bool ended = type == GDK_TOUCH_END || type == GDK_TOUCH_CANCEL;
    view->handle_touch_contact(reinterpret_cast<std::intptr_t>(touch->sequence), touch->x, touch->y, ended);
    return TRUE;
}

static gboolean cad_gtk_proximity_cb(GtkWidget *, GdkEvent *event, CADSolidView *view)
{
    if (view == nullptr || event == nullptr)
        return FALSE;
    if (event->type == GDK_PROXIMITY_IN)
        view->set_stylus_proximity(true);
    else if (event->type == GDK_PROXIMITY_OUT)
        view->set_stylus_proximity(false);
    return FALSE;
}
#endif

void CADSolidView::install_touch()
{
    if (m_touch_installed)
        return;
#ifdef __WXGTK3__
    GtkWidget *widget = static_cast<GtkWidget *>(GetHandle());
    if (widget == nullptr)
        return;
    const GdkEventMask stylus_mask =
        static_cast<GdkEventMask>(GDK_TOUCH_MASK | GDK_PROXIMITY_IN_MASK | GDK_PROXIMITY_OUT_MASK);
    gtk_widget_add_events(widget, stylus_mask);
    if (GdkWindow *window = gtk_widget_get_window(widget))
    {
        const gint mask = gdk_window_get_events(window);
        gdk_window_set_events(window, static_cast<GdkEventMask>(mask | stylus_mask));
    }
    m_gtk_widget = widget;
    m_gtk_touch = g_signal_connect(widget, "touch-event", G_CALLBACK(cad_gtk_touch_cb), this);
    m_gtk_prox_in = g_signal_connect(widget, "proximity-in-event", G_CALLBACK(cad_gtk_proximity_cb), this);
    m_gtk_prox_out = g_signal_connect(widget, "proximity-out-event", G_CALLBACK(cad_gtk_proximity_cb), this);
    m_touch_installed = true;
#endif
#ifdef __WXMSW__
    HWND hwnd = reinterpret_cast<HWND>(GetHandle());
    if (hwnd == nullptr)
        return;
    if (::SetWindowSubclass(hwnd, cad_touch_subclass, CAD_TOUCH_SUBCLASS_ID, reinterpret_cast<DWORD_PTR>(this)) &&
        ::RegisterTouchWindow(hwnd, 0))
    {
        m_win_touch = true;
        m_touch_installed = true;
    }
    else
        ::RemoveWindowSubclass(hwnd, cad_touch_subclass, CAD_TOUCH_SUBCLASS_ID);
#endif
}

void CADSolidView::remove_touch()
{
#ifdef __WXGTK3__
    if (m_gtk_widget != nullptr)
    {
        GtkWidget *widget = m_gtk_widget;
        if (m_gtk_touch != 0)
            g_signal_handler_disconnect(widget, m_gtk_touch);
        if (m_gtk_prox_in != 0)
            g_signal_handler_disconnect(widget, m_gtk_prox_in);
        if (m_gtk_prox_out != 0)
            g_signal_handler_disconnect(widget, m_gtk_prox_out);
        m_gtk_touch = 0;
        m_gtk_prox_in = 0;
        m_gtk_prox_out = 0;
        m_gtk_widget = nullptr;
    }
#endif
#ifdef __WXMSW__
    if (m_win_touch)
    {
        HWND hwnd = reinterpret_cast<HWND>(GetHandle());
        if (hwnd != nullptr)
        {
            ::UnregisterTouchWindow(hwnd);
            ::RemoveWindowSubclass(hwnd, cad_touch_subclass, CAD_TOUCH_SUBCLASS_ID);
        }
        m_win_touch = false;
    }
#endif
    m_touch_installed = false;
    m_touch_pts.clear();
}

void CADSolidView::set_stylus_proximity(bool in_range) { m_stylus_near = in_range; }

CADSolidView::PenSample CADSolidView::read_pen() const
{
    PenSample pen;
#ifdef __WXGTK3__
    bool plain_mouse = false;
    if (GdkEvent *current = gtk_get_current_event())
    {
        GdkDevice *device = gdk_event_get_source_device(current);
        if (device == nullptr)
            device = gdk_event_get_device(current);
        if (device != nullptr)
        {
            const GdkInputSource source = gdk_device_get_source(device);
            if (source == GDK_SOURCE_PEN || source == GDK_SOURCE_ERASER || source == GDK_SOURCE_CURSOR)
                pen.stylus = true;
            if (source == GDK_SOURCE_ERASER)
                pen.eraser = true;
            if (source == GDK_SOURCE_MOUSE || source == GDK_SOURCE_TOUCHPAD || source == GDK_SOURCE_TRACKPOINT ||
                source == GDK_SOURCE_TOUCHSCREEN)
                plain_mouse = true;
        }
        gdouble axis = 0.0;
        if (gdk_event_get_axis(current, GDK_AXIS_PRESSURE, &axis) == TRUE)
        {
            pen.stylus = true;
            plain_mouse = false;
            if (axis > 1.0)
                axis /= 65535.0;
            pen.pressure = float(std::clamp(axis, 0.0, 1.0));
        }
        gdk_event_free(current);
    }
    if (m_stylus_near && !plain_mouse)
        pen.stylus = true;
#endif
#ifdef __WXMSW__
    const LPARAM extra = ::GetMessageExtraInfo();
    if ((extra & 0xFFFFFF80) == 0xFF515700)
    {
        pen.stylus = true;
        POINTER_PEN_INFO pen_info{};
        if (::GetPointerPenInfo(static_cast<UINT32>(extra & 0x7F), &pen_info))
        {
            pen.pressure = std::clamp(float(pen_info.pressure) / 1024.f, 0.f, 1.f);
            if ((pen_info.penFlags & (PEN_FLAG_ERASER | PEN_FLAG_INVERTED)) != 0)
                pen.eraser = true;
        }
    }
#endif
    return pen;
}

bool CADSolidView::swallow_mouse() const
{
    return !m_touch_pts.empty() || wxGetLocalTimeMillis().GetValue() < m_swallow_until_ms;
}

void CADSolidView::set_sculpting(bool on)
{
    if (!on && m_stroke)
        sculpt_end();
    m_sculpting = on;
    if (!on)
        m_brush_hot = false;
    Refresh();
}

void CADSolidView::set_draw_sketch(bool on)
{
    if (m_draw_sketch == on)
        return;
    m_draw_sketch = on;
    Refresh();
}

void CADSolidView::set_sketch_live(bool on)
{
    m_sketch_live = on;
    Refresh();
}

void CADSolidView::set_sculpt_brush(CADSculptTool tool, double radius, double strength)
{
    m_sculpt_tool = tool;
    m_sculpt_radius = std::clamp(radius, 0.2, 80.0);
    m_sculpt_strength = std::clamp(strength, 0.05, 1.0);
    Refresh();
}

bool CADSolidView::raycast_mesh(int sx, int sy, Vec3d &hit, Vec3d &normal) const
{
    if (m_mesh.indices.empty() || m_pixels_per_mm <= 0.)
        return false;
    Vec3d origin, dir;
    screen_ray(sx, sy, origin, dir);
    double best = 1e30;
    bool found = false;
    for (const stl_triangle_vertex_indices &tri : m_mesh.indices)
    {
        if (tri[0] < 0 || size_t(tri[0]) >= m_mesh.vertices.size() || size_t(tri[1]) >= m_mesh.vertices.size() ||
            size_t(tri[2]) >= m_mesh.vertices.size())
            continue;
        const Vec3d a = m_mesh.vertices[size_t(tri[0])].cast<double>();
        const Vec3d b = m_mesh.vertices[size_t(tri[1])].cast<double>();
        const Vec3d c = m_mesh.vertices[size_t(tri[2])].cast<double>();
        const Vec3d e1 = b - a;
        const Vec3d e2 = c - a;
        const Vec3d pvec = dir.cross(e2);
        const double det = e1.dot(pvec);
        if (std::abs(det) < 1e-12)
            continue;
        const double inv = 1.0 / det;
        const Vec3d tvec = origin - a;
        const double u = tvec.dot(pvec) * inv;
        if (u < 0. || u > 1.)
            continue;
        const Vec3d qvec = tvec.cross(e1);
        const double v = dir.dot(qvec) * inv;
        if (v < 0. || u + v > 1.)
            continue;
        const double t = e2.dot(qvec) * inv;
        if (t < 0.02 || t >= best)
            continue;
        Vec3d n = e1.cross(e2);
        if (n.squaredNorm() < 1e-16)
            continue;
        n.normalize();
        if (n.dot(dir) > 0.)
            n = -n;
        best = t;
        hit = origin + dir * t;
        normal = n;
        found = true;
    }
    return found;
}

Vec3d CADSolidView::hit_on_view_plane(int sx, int sy, const Vec3d &plane_pt) const
{
    Vec3d origin, dir;
    screen_ray(sx, sy, origin, dir);
    const double t = (plane_pt - origin).dot(m_forward);
    return origin + m_forward * t;
}

void CADSolidView::apply_active_stroke()
{
    if (m_stroke_base.size() != m_mesh.vertices.size())
        return;
    m_mesh.vertices = m_stroke_base;
    apply_sculpt_stroke(m_mesh, m_stroke_data);
}

void CADSolidView::sculpt_begin(int x, int y, float pressure, bool invert, bool from_touch)
{
    if (!m_sculpting || m_stroke)
        return;
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    Vec3d hit, normal;
    // Misses stay misses. Preparing a sculpt step subdivides the solid, so only do it on a hit.
    if (!raycast_mesh(x, y, hit, normal))
        return;
    if (sculpt_prepare && !sculpt_prepare())
        return;
    // A modal error during prepare can release the pointer before the stroke starts.
    if (from_touch)
    {
        if (m_touch_pts.empty())
            return;
    }
    else if (!m_left_btn)
        return;
    update_camera(sz.x, sz.y);
    if (!raycast_mesh(x, y, hit, normal))
        return;
    m_stroke = true;
    m_stroke_touch = from_touch;
    m_fast = true;
    m_stroke_base = m_mesh.vertices;
    m_stroke_data = {};
    m_stroke_data.tool = m_sculpt_tool;
    m_stroke_data.radius = m_sculpt_radius;
    m_stroke_data.strength = m_sculpt_strength;
    m_stroke_data.invert = invert && (m_sculpt_tool == CADSculptTool::Pull || m_sculpt_tool == CADSculptTool::Inflate ||
                                      m_sculpt_tool == CADSculptTool::Carve);
    m_brush_hot = true;
    m_brush_hit = hit;
    m_brush_normal = normal;
    CADSculptSample sample;
    sample.point = hit;
    sample.normal = normal;
    sample.pressure = pressure;
    m_stroke_data.samples.push_back(sample);
    m_grab_cursor0 = hit_on_view_plane(x, y, hit);
    apply_active_stroke();
    Refresh();
}

void CADSolidView::sculpt_move(int x, int y, float pressure)
{
    if (!m_stroke)
        return;
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    Vec3d hit, normal;
    if (!raycast_mesh(x, y, hit, normal))
    {
        Refresh();
        return;
    }
    m_brush_hot = true;
    m_brush_hit = hit;
    m_brush_normal = normal;
    if (m_stroke_data.tool == CADSculptTool::Grab)
    {
        m_stroke_data.grab_delta = hit_on_view_plane(x, y, m_stroke_data.samples.front().point) - m_grab_cursor0;
        m_stroke_data.samples.front().pressure = pressure;
    }
    else if (m_stroke_data.samples.empty() ||
             (hit - m_stroke_data.samples.back().point).norm() >= m_stroke_data.radius * 0.1)
    {
        CADSculptSample sample;
        sample.point = hit;
        sample.normal = normal;
        sample.pressure = pressure;
        m_stroke_data.samples.push_back(sample);
    }
    apply_active_stroke();
    Refresh();
}

void CADSolidView::sculpt_cancel()
{
    if (!m_stroke)
        return;
    if (m_stroke_base.size() == m_mesh.vertices.size())
        m_mesh.vertices = m_stroke_base;
    m_stroke = false;
    m_stroke_touch = false;
    m_fast = false;
    set_preview({}, {});
    if (HasCapture())
        ReleaseMouse();
    Refresh();
}

void CADSolidView::sculpt_end()
{
    if (!m_stroke)
        return;
    const CADSculptStroke stroke = m_stroke_data;
    const bool grab_idle = stroke.tool == CADSculptTool::Grab && stroke.grab_delta.norm() < 1e-4;
    m_stroke = false;
    m_stroke_touch = false;
    m_fast = false;
    set_preview({}, {});
    if (HasCapture())
        ReleaseMouse();
    if (grab_idle || stroke.samples.empty())
    {
        if (m_stroke_base.size() == m_mesh.vertices.size())
            m_mesh.vertices = m_stroke_base;
        Refresh();
        return;
    }
    if (sculpt_commit)
        sculpt_commit(stroke);
    else if (m_stroke_base.size() == m_mesh.vertices.size())
        m_mesh.vertices = m_stroke_base;
    Refresh();
}

void CADSolidView::update_touch_gesture()
{
    if (m_touch_pts.size() >= 2)
    {
        if (m_stroke)
            sculpt_cancel();
        m_touch_gestured = true;
        Vec2d centroid = Vec2d::Zero();
        for (const auto &entry : m_touch_pts)
            centroid += entry.second;
        centroid /= double(m_touch_pts.size());
        auto it = m_touch_pts.begin();
        const Vec2d a = it->second;
        ++it;
        const double dist = (it->second - a).norm();
        if (m_pinch_valid)
        {
            const Vec2d delta = centroid - m_touch_centroid;
            m_yaw -= delta.x() * 0.008;
            m_pitch = std::clamp(m_pitch - delta.y() * 0.008, -1.54, 1.54);
            if (m_pinch_dist > 8. && dist > 8.)
                m_view_zoom = std::clamp(m_view_zoom * (dist / m_pinch_dist), 0.05, 40.0);
            m_fast = true;
            Refresh();
        }
        m_touch_centroid = centroid;
        m_pinch_dist = dist;
        m_pinch_valid = true;
        return;
    }
    m_pinch_valid = false;
    if (m_touch_pts.size() == 1 && m_sculpting && !m_touch_gestured)
    {
        const Vec2d p = m_touch_pts.begin()->second;
        if (!m_stroke)
            sculpt_begin(int(std::lround(p.x())), int(std::lround(p.y())), 1.f, false, true);
        else
            sculpt_move(int(std::lround(p.x())), int(std::lround(p.y())), 1.f);
        return;
    }
    if (m_touch_pts.empty())
    {
        m_touch_gestured = false;
        m_swallow_until_ms = wxGetLocalTimeMillis().GetValue() + 280;
        if (m_stroke && m_stroke_touch)
            sculpt_end();
        m_fast = false;
        Refresh();
    }
}

void CADSolidView::handle_touch_contact(std::intptr_t id, double x, double y, bool ended)
{
    if (ended)
        m_touch_pts.erase(id);
    else if (std::isfinite(x) && std::isfinite(y))
        m_touch_pts[id] = Vec2d(x, y);
    update_touch_gesture();
}

void CADSolidView::clear()
{
    m_mesh.clear();
    m_faces.clear();
    m_tri_face.clear();
    m_edges.clear();
    m_preview_add.clear();
    m_preview_cut.clear();
    m_picked.clear();
    m_picked_edges.clear();
    m_selected = -1;
    m_hover = -1;
    m_hover_edge = -1;
    m_radius = 20.;
    m_fit_radius = 0.;
    Refresh();
}

void CADSolidView::measure()
{
    if (m_mesh.vertices.empty())
    {
        m_radius = 20.;
        return;
    }
    Vec3d mn = m_mesh.vertices.front().cast<double>();
    Vec3d mx = mn;
    for (const stl_vertex &v : m_mesh.vertices)
    {
        const Vec3d p = v.cast<double>();
        mn = mn.cwiseMin(p);
        mx = mx.cwiseMax(p);
    }
    m_target = (mn + mx) * 0.5;
    m_radius = std::max(1.0, 0.5 * (mx - mn).norm());
}

void CADSolidView::set_mesh(const indexed_triangle_set &mesh)
{
    const bool was_empty = m_mesh.empty();
    m_mesh.clear();
    std::map<std::tuple<int, int, int>, int> weld;
    auto id_of = [&](const stl_vertex &v)
    {
        const auto key = std::make_tuple(int(std::lround(double(v.x()) / 0.02)), int(std::lround(double(v.y()) / 0.02)),
                                         int(std::lround(double(v.z()) / 0.02)));
        const auto it = weld.find(key);
        if (it != weld.end())
            return it->second;
        const int id = int(m_mesh.vertices.size());
        m_mesh.vertices.push_back(v);
        weld.emplace(key, id);
        return id;
    };
    for (const stl_triangle_vertex_indices &tri : mesh.indices)
    {
        if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0)
            continue;
        if (size_t(tri[0]) >= mesh.vertices.size() || size_t(tri[1]) >= mesh.vertices.size() ||
            size_t(tri[2]) >= mesh.vertices.size())
            continue;
        const int a = id_of(mesh.vertices[size_t(tri[0])]);
        const int b = id_of(mesh.vertices[size_t(tri[1])]);
        const int c = id_of(mesh.vertices[size_t(tri[2])]);
        if (a == b || b == c || a == c)
            continue;
        stl_triangle_vertex_indices face;
        face[0] = a;
        face[1] = b;
        face[2] = c;
        m_mesh.indices.push_back(face);
    }
    m_picked.clear();
    m_picked_edges.clear();
    m_selected = -1;
    m_hover = -1;
    m_hover_edge = -1;
    const Vec3d keep_target = m_target;
    measure();
    rebuild();
    if (was_empty && !m_mesh.empty())
    {
        m_fit_radius = std::max(m_radius, 1.0);
        m_dist = std::max(30.0, m_radius * 2.8);
    }
    else if (!m_mesh.empty())
        m_target = keep_target;
    Refresh();
}

void CADSolidView::rebuild()
{
    m_faces.clear();
    m_tri_face.assign(m_mesh.indices.size(), -1);
    const int ntri = int(m_mesh.indices.size());
    struct TriPlane
    {
        Vec3d n{Vec3d::Zero()};
        double d{0.};
        bool ok{false};
    };
    std::vector<TriPlane> planes(ntri);
    auto vert = [&](int t, int k) -> Vec3d
    { return m_mesh.vertices[size_t(m_mesh.indices[t][k])].cast<double>(); };
    for (int t = 0; t < ntri; ++t)
    {
        const Vec3d a = vert(t, 0);
        const Vec3d b = vert(t, 1);
        const Vec3d c = vert(t, 2);
        Vec3d n = (b - a).cross(c - a);
        const double len = n.norm();
        if (len < 1e-8)
            continue;
        n /= len;
        planes[t].n = n;
        planes[t].d = n.dot(a);
        planes[t].ok = true;
    }
    std::map<std::pair<int, int>, std::vector<int>> edge_tris;
    for (int t = 0; t < ntri; ++t)
    {
        if (!planes[t].ok)
            continue;
        for (int k = 0; k < 3; ++k)
        {
            const int a = int(m_mesh.indices[t][k]);
            const int b = int(m_mesh.indices[t][(k + 1) % 3]);
            edge_tris[{std::min(a, b), std::max(a, b)}].push_back(t);
        }
    }
    for (int seed = 0; seed < ntri; ++seed)
    {
        if (m_tri_face[seed] >= 0 || !planes[seed].ok)
            continue;
        const int fid = int(m_faces.size());
        m_faces.push_back({});
        std::queue<int> grow;
        grow.push(seed);
        m_tri_face[seed] = fid;
        while (!grow.empty())
        {
            const int t = grow.front();
            grow.pop();
            m_faces.back().tris.push_back(t);
            for (int k = 0; k < 3; ++k)
            {
                const int a = int(m_mesh.indices[t][k]);
                const int b = int(m_mesh.indices[t][(k + 1) % 3]);
                for (int other : edge_tris[{std::min(a, b), std::max(a, b)}])
                {
                    if (other == t || m_tri_face[other] >= 0 || !planes[other].ok)
                        continue;
                    // Compare against the seed plane. Subtracting the two plane constants
                    // splits one flat face when the part sits away from the origin.
                    bool on_plane = planes[other].n.dot(planes[seed].n) > 0.998;
                    for (int vk = 0; on_plane && vk < 3; ++vk)
                        if (std::abs(planes[seed].n.dot(vert(other, vk)) - planes[seed].d) > 0.25)
                            on_plane = false;
                    if (on_plane)
                    {
                        m_tri_face[other] = fid;
                        grow.push(other);
                    }
                }
            }
        }
        Face &face = m_faces.back();
        Vec3d nsum = Vec3d::Zero();
        for (int t : face.tris)
        {
            const Vec3d a = vert(t, 0);
            const Vec3d b = vert(t, 1);
            const Vec3d c = vert(t, 2);
            nsum += (b - a).cross(c - a);
        }
        if (nsum.squaredNorm() > 1e-12)
            face.normal = nsum.normalized();
        else
            face.normal = planes[seed].n;
        Vec3d acc = Vec3d::Zero();
        double weight = 0.;
        for (int t : face.tris)
        {
            const Vec3d a = vert(t, 0);
            const Vec3d b = vert(t, 1);
            const Vec3d c = vert(t, 2);
            const double area = 0.5 * (b - a).cross(c - a).norm();
            acc += (a + b + c) / 3.0 * area;
            weight += area;
        }
        face.origin = weight > 0. ? acc / weight : vert(face.tris.front(), 0);
        const Vec3d helper = std::abs(face.normal.z()) < 0.9 ? Vec3d::UnitZ() : Vec3d::UnitX();
        face.axis_x = helper.cross(face.normal).normalized();
        face.axis_y = face.normal.cross(face.axis_x).normalized();

        std::map<std::pair<int, int>, int> count;
        std::vector<std::pair<int, int>> directed;
        for (int t : face.tris)
        {
            for (int k = 0; k < 3; ++k)
            {
                const int a = int(m_mesh.indices[t][k]);
                const int b = int(m_mesh.indices[t][(k + 1) % 3]);
                count[{std::min(a, b), std::max(a, b)}]++;
                directed.emplace_back(a, b);
            }
        }
        std::map<int, std::vector<int>> nexts;
        for (const auto &e : directed)
        {
            if (count[{std::min(e.first, e.second), std::max(e.first, e.second)}] != 1)
                continue;
            nexts[e.first].push_back(e.second);
            face.edges.emplace_back(m_mesh.vertices[size_t(e.first)].cast<double>(),
                                    m_mesh.vertices[size_t(e.second)].cast<double>());
        }
        std::set<std::pair<int, int>> used;
        std::vector<Polygon> contours;
        std::vector<Polygon> holes;
        for (const auto &kv : nexts)
        {
            for (int start_b : kv.second)
            {
                if (used.count({kv.first, start_b}))
                    continue;
                std::vector<int> loop;
                int a = kv.first;
                int b = start_b;
                bool closed = false;
                for (int guard = 0; guard < 100000; ++guard)
                {
                    if (!used.insert({a, b}).second)
                        break;
                    loop.push_back(a);
                    int nxt = -1;
                    const auto it = nexts.find(b);
                    if (it != nexts.end())
                        for (int n : it->second)
                            if (!used.count({b, n}))
                            {
                                nxt = n;
                                break;
                            }
                    if (nxt < 0)
                    {
                        closed = b == kv.first && loop.size() >= 3;
                        break;
                    }
                    a = b;
                    b = nxt;
                }
                if (!closed)
                    continue;
                double area = 0.;
                std::vector<Vec2d> uv;
                uv.reserve(loop.size());
                for (size_t i = 0; i < loop.size(); ++i)
                {
                    const Vec3d p = m_mesh.vertices[size_t(loop[i])].cast<double>();
                    uv.push_back({(p - face.origin).dot(face.axis_x), (p - face.origin).dot(face.axis_y)});
                }
                for (size_t i = 0; i < uv.size(); ++i)
                {
                    const Vec2d &p = uv[i];
                    const Vec2d &q = uv[(i + 1) % uv.size()];
                    area += p.x() * q.y() - q.x() * p.y();
                }
                if (std::abs(area) < 1e-4)
                    continue;
                Polygon poly;
                for (const Vec2d &q : uv)
                {
                    const Point pt = Point::new_scale(q.x(), q.y());
                    if (poly.points.empty() || poly.points.back() != pt)
                        poly.points.push_back(pt);
                }
                if (poly.size() >= 2 && poly.points.front() == poly.points.back())
                    poly.points.pop_back();
                if (poly.size() < 3)
                    continue;
                if (area > 0.)
                    contours.push_back(std::move(poly));
                else
                    holes.push_back(std::move(poly));
            }
        }
        ExPolygons ex;
        for (Polygon &c : contours)
            ex.emplace_back(std::move(c));
        for (Polygon &h : holes)
        {
            bool placed = false;
            for (ExPolygon &e : ex)
                if (!h.points.empty() && e.contour.contains(h.points.front()))
                {
                    e.holes.push_back(std::move(h));
                    placed = true;
                    break;
                }
            if (!placed)
            {
                std::reverse(h.points.begin(), h.points.end());
                ex.emplace_back(std::move(h));
            }
        }
        if (!ex.empty())
            face.outline = union_ex(ex);
    }

    m_edges.clear();
    m_picked_edges.clear();
    m_hover_edge = -1;
    std::map<std::pair<std::tuple<int, int, int>, std::tuple<int, int, int>>, int> weld;
    auto quant = [](const Vec3d &p)
    {
        return std::make_tuple(int(std::llround(p.x() * 50.0)), int(std::llround(p.y() * 50.0)),
                               int(std::llround(p.z() * 50.0)));
    };
    for (int fi = 0; fi < int(m_faces.size()); ++fi)
    {
        for (const auto &e : m_faces[size_t(fi)].edges)
        {
            auto ka = quant(e.first);
            auto kb = quant(e.second);
            if (ka > kb)
                std::swap(ka, kb);
            const auto key = std::make_pair(ka, kb);
            const auto it = weld.find(key);
            if (it == weld.end())
            {
                weld.emplace(key, int(m_edges.size()));
                SolidEdge se;
                se.a = e.first;
                se.b = e.second;
                se.face0 = fi;
                se.face1 = -1;
                m_edges.push_back(se);
            }
            else if (m_edges[size_t(it->second)].face0 != fi && m_edges[size_t(it->second)].face1 < 0)
                m_edges[size_t(it->second)].face1 = fi;
        }
    }
}

bool CADSolidView::face_frame(int face, Vec3d &origin, Vec3d &axis_x, Vec3d &axis_y, Vec3d &normal, ExPolygons &outline) const
{
    if (face < 0 || size_t(face) >= m_faces.size())
        return false;
    const Face &f = m_faces[size_t(face)];
    origin = f.origin;
    axis_x = f.axis_x;
    axis_y = f.axis_y;
    normal = f.normal;
    outline = f.outline;
    return true;
}

std::vector<std::pair<Vec3d, Vec3d>> CADSolidView::picked_edges() const
{
    std::vector<std::pair<Vec3d, Vec3d>> out;
    for (int id : m_picked_edges)
    {
        if (id < 0 || size_t(id) >= m_edges.size())
            continue;
        out.emplace_back(m_edges[size_t(id)].a, m_edges[size_t(id)].b);
    }
    return out;
}

bool CADSolidView::edge_info(int id, Vec3d &a, Vec3d &b, Vec3d &n1, Vec3d &n2) const
{
    if (id < 0 || size_t(id) >= m_edges.size())
        return false;
    const SolidEdge &e = m_edges[size_t(id)];
    if (e.face0 < 0 || e.face1 < 0 || size_t(e.face0) >= m_faces.size() || size_t(e.face1) >= m_faces.size())
        return false;
    a = e.a;
    b = e.b;
    n1 = m_faces[size_t(e.face0)].normal;
    n2 = m_faces[size_t(e.face1)].normal;
    return true;
}

int CADSolidView::find_edge(const Vec3d &a, const Vec3d &b) const
{
    int best = -1;
    double best_d = 0.8;
    const Vec3d ab = b - a;
    const double ab_len = ab.norm();
    const Vec3d dir = ab_len > 1e-9 ? Vec3d(ab / ab_len) : Vec3d::Zero();
    int collinear = -1;
    double best_lat = 0.45;
    for (size_t i = 0; i < m_edges.size(); ++i)
    {
        const SolidEdge &e = m_edges[i];
        if (e.face0 < 0 || e.face1 < 0)
            continue;
        const double ends = std::min((e.a - a).norm() + (e.b - b).norm(), (e.a - b).norm() + (e.b - a).norm());
        if (ends < best_d)
        {
            best_d = ends;
            best = int(i);
        }
        if (ab_len < 1e-6)
            continue;
        const Vec3d e_dir = e.b - e.a;
        const double e_len = e_dir.norm();
        if (e_len < 1e-6 || std::abs(e_dir.normalized().dot(dir)) < 0.985)
            continue;
        const Vec3d mid = (e.a + e.b) * 0.5;
        const double along = (mid - a).dot(dir);
        const double lateral = (mid - a - dir * along).norm();
        // A neighbor fillet shortens this edge but leaves it on the same line.
        if (lateral < best_lat && along > -1.0 && along < ab_len + 1.0)
        {
            best_lat = lateral;
            collinear = int(i);
        }
    }
    return best >= 0 ? best : collinear;
}

void CADSolidView::face_planes(std::vector<std::pair<Vec3d, Vec3d>> &origin_normal) const
{
    origin_normal.clear();
    origin_normal.reserve(m_faces.size());
    for (const Face &face : m_faces)
    {
        if (face.tris.empty() || face.normal.squaredNorm() < 1e-8)
            continue;
        origin_normal.emplace_back(face.origin, face.normal.normalized());
    }
}

int CADSolidView::pick_edge(int sx, int sy, double *depth)
{
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    if (m_pixels_per_mm <= 0. || m_edges.empty())
        return -1;
    const double lim = 10.0;
    double best = lim;
    double best_z = 1e30;
    int best_i = -1;
    const double px = double(sx);
    const double py = double(sy);
    double face_z = 1e30;
    const int front = pick_face(sx, sy, &face_z);
    const double slop = std::max(2.5, 12.0 / std::max(m_pixels_per_mm, 1.0));
    for (int i = 0; i < int(m_edges.size()); ++i)
    {
        double ax, ay, az, bx, by, bz;
        if (m_edges[size_t(i)].face0 < 0 || m_edges[size_t(i)].face1 < 0)
            continue;
        if (!project(m_edges[size_t(i)].a, ax, ay, az) || !project(m_edges[size_t(i)].b, bx, by, bz))
            continue;
        const double vx = bx - ax;
        const double vy = by - ay;
        const double len2 = vx * vx + vy * vy;
        double t = 0.;
        if (len2 > 1e-8)
            t = std::clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0., 1.);
        const double dx = ax + t * vx - px;
        const double dy = ay + t * vy - py;
        const double d = std::sqrt(dx * dx + dy * dy);
        const double z = az + t * (bz - az);
        if (front >= 0 && z > face_z + slop)
            continue;
        if (d < best - 0.5 || (std::abs(d - best) <= 0.5 && z < best_z))
        {
            best = d;
            best_z = z;
            best_i = i;
        }
    }
    if (best_i < 0 || best > lim)
        return -1;
    if (depth)
        *depth = best_z;
    return best_i;
}

void CADSolidView::set_preview(indexed_triangle_set add, indexed_triangle_set cut)
{
    m_preview_add = std::move(add);
    m_preview_cut = std::move(cut);
    Refresh();
}

void CADSolidView::set_workplane(const Vec3d &origin, const Vec3d &axis_x, const Vec3d &axis_y, const Vec3d &normal)
{
    m_plane_origin = origin;
    m_plane_x = axis_x.normalized();
    m_plane_y = axis_y.normalized();
    m_plane_n = normal.normalized();
    Refresh();
}

void CADSolidView::look_at_workplane()
{
    m_target = m_plane_origin;
    const Vec3d n = m_plane_n.squaredNorm() > 1e-12 ? m_plane_n.normalized() : Vec3d::UnitZ();
    m_pitch = std::clamp(std::asin(std::clamp(n.z(), -1.0, 1.0)), -1.54, 1.54);
    if (std::abs(n.x()) < 1e-9 && std::abs(n.y()) < 1e-9)
        m_yaw = 0.;
    else
        m_yaw = std::atan2(n.x(), n.y());
    m_dist = std::max(m_dist, 60.0);
    Refresh();
}

Vec3d CADSolidView::to_world(const Vec2d &uv) const
{
    return m_plane_origin + m_plane_x * uv.x() + m_plane_y * uv.y();
}

void CADSolidView::screen_ray(int sx, int sy, Vec3d &origin, Vec3d &dir) const
{
    const double x = (sx - m_vw * 0.5) / m_pixels_per_mm;
    const double y = -(sy - m_vh * 0.5) / m_pixels_per_mm;
    origin = m_eye + m_right * x + m_up * y;
    dir = m_forward;
}

double CADSolidView::plane_span() const { return std::max(40.0, m_radius * 1.6); }

Vec3d CADSolidView::origin_to_world(int plane, const Vec2d &uv) const
{
    if (plane == 2)
        return Vec3d(uv.x(), 0., uv.y());
    if (plane == 3)
        return Vec3d(0., uv.x(), uv.y());
    return Vec3d(uv.x(), uv.y(), 0.);
}

void CADSolidView::set_origin_planes(bool xy, bool xz, bool yz)
{
    m_show_xy = xy;
    m_show_xz = xz;
    m_show_yz = yz;
    Refresh();
}

void CADSolidView::set_show_wireframe(bool on)
{
    if (m_show_wireframe == on)
        return;
    m_show_wireframe = on;
    Refresh();
}

void CADSolidView::set_show_workplane(bool on)
{
    m_show_workplane = on;
    Refresh();
}

bool CADSolidView::hit_workplane(int sx, int sy, Vec2d &uv) const
{
    if (m_pixels_per_mm <= 0.)
        return false;
    Vec3d origin, dir;
    screen_ray(sx, sy, origin, dir);
    const double den = dir.dot(m_plane_n);
    if (std::abs(den) < 1e-8)
        return false;
    const double t = (m_plane_origin - origin).dot(m_plane_n) / den;
    if (!std::isfinite(t))
        return false;
    const Vec3d hit = origin + dir * t;
    uv = {(hit - m_plane_origin).dot(m_plane_x), (hit - m_plane_origin).dot(m_plane_y)};
    return std::isfinite(uv.x()) && std::isfinite(uv.y());
}

int CADSolidView::pick_origin_plane(int sx, int sy, double *depth) const
{
    if (m_pixels_per_mm <= 0.)
        return 0;
    Vec3d origin, dir;
    screen_ray(sx, sy, origin, dir);
    const double span = plane_span();
    double best = 1e30;
    int best_id = 0;
    auto consider = [&](int id, bool on, const Vec3d &n, const Vec3d &ax, const Vec3d &ay)
    {
        if (!on)
            return;
        const double den = dir.dot(n);
        if (std::abs(den) < 1e-8)
            return;
        const double t = (-origin).dot(n) / den;
        if (!std::isfinite(t) || t < 0.)
            return;
        const Vec3d hit = origin + dir * t;
        const double u = hit.dot(ax);
        const double v = hit.dot(ay);
        if (u < -0.5 || v < -0.5 || u > span || v > span)
            return;
        const double z = (hit - m_eye).dot(m_forward);
        if (z > 0.05 && z < best)
        {
            best = z;
            best_id = id;
        }
    };
    consider(1, m_show_xy, Vec3d::UnitZ(), Vec3d::UnitX(), Vec3d::UnitY());
    consider(2, m_show_xz, -Vec3d::UnitY(), Vec3d::UnitX(), Vec3d::UnitZ());
    consider(3, m_show_yz, Vec3d::UnitX(), Vec3d::UnitY(), Vec3d::UnitZ());
    if (depth && best_id)
        *depth = best;
    return best_id;
}

void CADSolidView::update_camera(int width, int height)
{
    m_vw = std::max(1, width);
    m_vh = std::max(1, height);
    const double fit = m_fit_radius > 0. ? m_fit_radius : m_radius;
    m_pixels_per_mm = std::min(m_vw, m_vh) * 0.42 / std::max(fit, 1.0) * m_view_zoom;
    // Turntable around world Z. Pitch stays short of straight up or down, so a
    // horizontal drag keeps orbiting the same way for the whole gesture.
    const double cp = std::cos(m_pitch);
    const double sp = std::sin(m_pitch);
    const Vec3d offset(cp * std::sin(m_yaw), cp * std::cos(m_yaw), sp);
    m_eye = m_target + offset * m_dist;
    m_forward = (m_target - m_eye).normalized();
    // FreeCAD / Solidcraft: when the view looks down a workplane, world Z is
    // parallel to the camera so the turntable up-vector has to come from the plane.
    Vec3d world_up = Vec3d::UnitZ();
    if (std::abs(m_forward.dot(world_up)) > 0.95)
        world_up = m_plane_y.squaredNorm() > 0.25 ? m_plane_y : Vec3d::UnitY();
    Vec3d right = m_forward.cross(world_up);
    if (right.squaredNorm() < 1e-10)
        right = m_forward.cross(Vec3d::UnitX());
    m_right = right.normalized();
    m_up = m_right.cross(m_forward).normalized();
}

bool CADSolidView::project(const Vec3d &p, double &sx, double &sy, double &depth) const
{
    const Vec3d rel = p - m_eye;
    depth = rel.dot(m_forward);
    if (depth < 0.05 || m_pixels_per_mm <= 0.)
        return false;
    // Orthographic: zoom scales the part. Perspective would warp it as the camera moves.
    sx = m_vw * 0.5 + rel.dot(m_right) * m_pixels_per_mm;
    sy = m_vh * 0.5 - rel.dot(m_up) * m_pixels_per_mm;
    return true;
}

int CADSolidView::pick_face(int sx, int sy, double *depth)
{
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    if (m_pixels_per_mm <= 0. || m_mesh.indices.empty())
        return -1;
    // Same test as the rasterizer: the triangle drawn on top at this pixel.
    const float px = float(sx) + 0.5f;
    const float py = float(sy) + 0.5f;
    float best_z = 1e30f;
    int best_tri = -1;
    for (int t = 0; t < int(m_mesh.indices.size()); ++t)
    {
        double sxp[3], syp[3], sdp[3];
        bool ok = true;
        for (int k = 0; k < 3; ++k)
        {
            const Vec3d p = m_mesh.vertices[size_t(m_mesh.indices[t][k])].cast<double>();
            if (!project(p, sxp[k], syp[k], sdp[k]))
                ok = false;
        }
        if (!ok)
            continue;
        const float x0 = float(sxp[0]), y0 = float(syp[0]), z0 = float(sdp[0]);
        const float x1 = float(sxp[1]), y1 = float(syp[1]), z1 = float(sdp[1]);
        const float x2 = float(sxp[2]), y2 = float(syp[2]), z2 = float(sdp[2]);
        const float area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
        if (std::abs(area) < 0.5f)
            continue;
        const float inv = 1.f / area;
        const float w0 = ((x1 - px) * (y2 - py) - (y1 - py) * (x2 - px)) * inv;
        const float w1 = ((x2 - px) * (y0 - py) - (y2 - py) * (x0 - px)) * inv;
        const float w2 = 1.f - w0 - w1;
        if (w0 < 0.f || w1 < 0.f || w2 < 0.f)
            continue;
        const float z = w0 * z0 + w1 * z1 + w2 * z2;
        if (z < best_z)
        {
            best_z = z;
            best_tri = t;
        }
    }
    if (best_tri < 0 || size_t(best_tri) >= m_tri_face.size())
        return -1;
    if (depth)
        *depth = double(best_z);
    return m_tri_face[size_t(best_tri)];
}

void CADSolidView::on_paint(wxPaintEvent &)
{
    if (!m_touch_installed)
        install_touch();
    wxAutoBufferedPaintDC dc(this);
    const wxSize sz = GetClientSize();
    const bool dark = IsDarkMode();
    const wxColour bg = dark ? wxColour(13, 17, 23) : wxColour(245, 247, 250);
    dc.SetBackground(wxBrush(bg));
    dc.Clear();
    if (sz.x < 2 || sz.y < 2)
        return;
    const int step = m_fast ? 2 : 1;
    const int rw = std::max(1, sz.x / step);
    const int rh = std::max(1, sz.y / step);
    std::vector<float> zbuf;
    update_camera(rw, rh);
    if (m_sketch)
        m_sketch->set_pick_scale(m_pixels_per_mm);
    if (!m_mesh.indices.empty())
    {
    zbuf.assign(size_t(rw * rh), 1e30f);
    std::vector<unsigned char> rgb(size_t(rw * rh * 3));
    const unsigned char br = bg.Red(), bgc = bg.Green(), bb = bg.Blue();
    for (int i = 0; i < rw * rh; ++i)
    {
        rgb[size_t(i * 3)] = br;
        rgb[size_t(i * 3 + 1)] = bgc;
        rgb[size_t(i * 3 + 2)] = bb;
    }
    auto fill_tri = [&](float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2, int cr,
                        int cg, int cb)
    {
        const float area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
        if (std::abs(area) < 0.5f)
            return;
        const float inv = 1.f / area;
        const int minx = std::max(0, int(std::floor(std::min({x0, x1, x2}))));
        const int maxx = std::min(rw - 1, int(std::ceil(std::max({x0, x1, x2}))));
        const int miny = std::max(0, int(std::floor(std::min({y0, y1, y2}))));
        const int maxy = std::min(rh - 1, int(std::ceil(std::max({y0, y1, y2}))));
        for (int y = miny; y <= maxy; ++y)
            for (int x = minx; x <= maxx; ++x)
            {
                const float px = x + 0.5f;
                const float py = y + 0.5f;
                const float w0 = ((x1 - px) * (y2 - py) - (y1 - py) * (x2 - px)) * inv;
                const float w1 = ((x2 - px) * (y0 - py) - (y2 - py) * (x0 - px)) * inv;
                const float w2 = 1.f - w0 - w1;
                if (w0 < 0.f || w1 < 0.f || w2 < 0.f)
                    continue;
                const float z = w0 * z0 + w1 * z1 + w2 * z2;
                const int i = y * rw + x;
                if (z >= zbuf[size_t(i)])
                    continue;
                zbuf[size_t(i)] = z;
                rgb[size_t(i * 3)] = (unsigned char) cr;
                rgb[size_t(i * 3 + 1)] = (unsigned char) cg;
                rgb[size_t(i * 3 + 2)] = (unsigned char) cb;
            }
    };
    for (int t = 0; t < int(m_mesh.indices.size()); ++t)
    {
        double sx[3], sy[3], sd[3];
        bool ok = true;
        for (int k = 0; k < 3; ++k)
        {
            const Vec3d p = m_mesh.vertices[size_t(m_mesh.indices[t][k])].cast<double>();
            if (!project(p, sx[k], sy[k], sd[k]))
                ok = false;
        }
        if (!ok)
            continue;
        const int face = t < int(m_tri_face.size()) ? m_tri_face[size_t(t)] : -1;
        const Vec3d p0 = m_mesh.vertices[size_t(m_mesh.indices[t][0])].cast<double>();
        const Vec3d p1 = m_mesh.vertices[size_t(m_mesh.indices[t][1])].cast<double>();
        const Vec3d p2 = m_mesh.vertices[size_t(m_mesh.indices[t][2])].cast<double>();
        Vec3d n = (p1 - p0).cross(p2 - p0);
        if (n.squaredNorm() < 1e-16)
        {
            if (face >= 0)
                n = m_faces[size_t(face)].normal;
            else
                n = Vec3d::UnitZ();
        }
        else
            n.normalize();
        // Face the camera, then light from the upper right. The floor keeps a
        // face that points away from that light from disappearing into the background.
        if (n.dot(m_forward) > 0.)
            n = -n;
        const Vec3d light = (m_forward * 0.45 + m_up * 0.62 + m_right * 0.45).normalized();
        const float lit = float(std::max(0.0, n.dot(light)));
        const float shade = std::clamp(0.48f + 0.52f * lit, 0.48f, 1.f);
        int cr = int((dark ? 90 : 70) * shade);
        int cg = int((dark ? 140 : 120) * shade);
        int cb = int((dark ? 185 : 170) * shade);
        if (face >= 0 && m_picked.count(face))
        {
            cr = int(230 * shade);
            cg = int(150 * shade);
            cb = int(40 * shade);
        }
        else if (face >= 0 && face == m_hover)
        {
            cr = int(140 * shade);
            cg = int(190 * shade);
            cb = int(230 * shade);
        }
        fill_tri(float(sx[0]), float(sy[0]), float(sd[0]), float(sx[1]), float(sy[1]), float(sd[1]), float(sx[2]),
                 float(sy[2]), float(sd[2]), cr, cg, cb);
    }
    auto fill_mesh = [&](const indexed_triangle_set &mesh, int cr, int cg, int cb)
    {
        for (const stl_triangle_vertex_indices &tri : mesh.indices)
        {
            if (tri[0] < 0 || size_t(tri[0]) >= mesh.vertices.size() || size_t(tri[1]) >= mesh.vertices.size() ||
                size_t(tri[2]) >= mesh.vertices.size())
                continue;
            double sx[3], sy[3], sd[3];
            bool ok = true;
            for (int k = 0; k < 3; ++k)
                if (!project(mesh.vertices[size_t(tri[k])].cast<double>(), sx[k], sy[k], sd[k]))
                    ok = false;
            if (!ok)
                continue;
            fill_tri(float(sx[0]), float(sy[0]), float(sd[0]), float(sx[1]), float(sy[1]), float(sd[1]), float(sx[2]),
                     float(sy[2]), float(sd[2]), cr, cg, cb);
        }
    };
    // Preview goes in first so the solid covers the part of a cut that is inside it.
    fill_mesh(m_preview_add, 40, 190, 80);
    fill_mesh(m_preview_cut, 210, 60, 60);
    if (m_sketch)
    {
        const double lift = 0.08;
        auto fill_region = [&](const ExPolygon &ep, int cr, int cg, int cb)
        {
            const std::vector<Vec2d> tris = triangulate_expolygon_2d(ep);
            for (size_t i = 0; i + 2 < tris.size(); i += 3)
            {
                double sx[3], sy[3], sd[3];
                bool ok = true;
                for (int k = 0; k < 3; ++k)
                    if (!project(to_world(tris[i + size_t(k)]) + m_plane_n * lift, sx[k], sy[k], sd[k]))
                        ok = false;
                if (!ok)
                    continue;
                fill_tri(float(sx[0]), float(sy[0]), float(sd[0]), float(sx[1]), float(sy[1]), float(sd[1]),
                         float(sx[2]), float(sy[2]), float(sd[2]), cr, cg, cb);
            }
        };
        for (size_t i = 0; i < m_sketch->regions().size(); ++i)
        {
            int cr = 70, cg = 140, cb = 210;
            if (m_sketch->selected_regions().count(int(i)))
            {
                cr = 255;
                cg = 150;
                cb = 40;
            }
            else if (int(i) == m_sketch->hover_region())
            {
                cr = 90;
                cg = 170;
                cb = 230;
            }
            else
                continue;
            fill_region(m_sketch->regions()[i], cr, cg, cb);
        }
        for (int id : m_sketch->selected_entities())
        {
            if (id < 0 || size_t(id) >= m_sketch->entities().size())
                continue;
            for (const Polygon &poly : m_sketch->closed_polygons(m_sketch->entities()[size_t(id)]))
                fill_region(ExPolygon(poly), 255, 150, 40);
        }
    }
    wxImage img(rw, rh, false);
    std::memcpy(img.GetData(), rgb.data(), rgb.size());
    if (step != 1)
        img.Rescale(sz.x, sz.y, wxIMAGE_QUALITY_NEAREST);
    dc.DrawBitmap(wxBitmap(img), 0, 0, false);
    }

    auto draw_seg = [&](const Vec3d &a, const Vec3d &b, const wxColour &col, int width)
    {
        update_camera(sz.x, sz.y);
        double ax, ay, ad, bx, by, bd;
        if (!project(a, ax, ay, ad) || !project(b, bx, by, bd))
            return;
        dc.SetPen(wxPen(col, width));
        dc.DrawLine(wxPoint(int(std::lround(ax)), int(std::lround(ay))), wxPoint(int(std::lround(bx)), int(std::lround(by))));
    };
    const std::vector<float> *depth = zbuf.empty() ? nullptr : &zbuf;
    update_camera(sz.x, sz.y);
    const double axis_len = std::max(12.0, m_radius * 0.35);
    draw_depth_line(dc, Vec3d::Zero(), Vec3d(axis_len, 0., 0.), wxColour(220, 80, 80), 2, depth, rw, rh);
    draw_depth_line(dc, Vec3d::Zero(), Vec3d(0., axis_len, 0.), wxColour(70, 170, 90), 2, depth, rw, rh);
    draw_depth_line(dc, Vec3d::Zero(), Vec3d(0., 0., axis_len), wxColour(80, 140, 230), 2, depth, rw, rh);
    for (int id : m_picked)
    {
        if (id < 0 || size_t(id) >= m_faces.size())
            continue;
        const Face &face = m_faces[size_t(id)];
        for (const auto &e : face.edges)
            draw_seg(e.first, e.second, wxColour(255, 220, 120), 2);
        draw_seg(face.origin, face.origin + face.normal * std::max(8.0, m_radius * 0.3), wxColour(255, 210, 60), 3);
    }
    if (m_show_wireframe && !m_edge_select)
    {
        for (size_t i = 0; i < m_edges.size(); ++i)
        {
            const SolidEdge &edge = m_edges[i];
            if (edge.face0 < 0 || edge.face1 < 0)
                continue;
            const Vec3d &n0 = m_faces[size_t(edge.face0)].normal;
            const Vec3d &n1 = m_faces[size_t(edge.face1)].normal;
            if (std::abs(n0.dot(n1)) > 0.97)
                continue;
            if (n0.dot(m_forward) > 0.2 && n1.dot(m_forward) > 0.2)
                continue;
            draw_seg(edge.a, edge.b, dark ? wxColour(186, 198, 210) : wxColour(40, 48, 58), 1);
        }
    }
    if (m_show_wireframe && m_edge_select)
    {
        auto faces_camera = [&](int fi)
        {
            if (fi < 0 || size_t(fi) >= m_faces.size())
                return false;
            return m_faces[size_t(fi)].normal.dot(m_forward) < 0.08;
        };
        for (size_t i = 0; i < m_edges.size(); ++i)
        {
            if (m_edges[i].face1 < 0)
                continue;
            if (!faces_camera(m_edges[i].face0) && !faces_camera(m_edges[i].face1))
                continue;
            if (int(i) == m_hover_edge || m_picked_edges.count(int(i)))
                continue;
            draw_seg(m_edges[i].a, m_edges[i].b, wxColour(160, 175, 195), 1);
        }
    }
    if (m_hover_edge >= 0 && size_t(m_hover_edge) < m_edges.size() && !m_picked_edges.count(m_hover_edge))
        draw_seg(m_edges[size_t(m_hover_edge)].a, m_edges[size_t(m_hover_edge)].b, wxColour(255, 200, 80), 3);
    for (int id : m_picked_edges)
    {
        if (id < 0 || size_t(id) >= m_edges.size())
            continue;
        draw_seg(m_edges[size_t(id)].a, m_edges[size_t(id)].b, wxColour(255, 120, 40), 4);
    }
    auto draw_cage = [&](const indexed_triangle_set &mesh, const wxColour &col)
    {
        for (const stl_triangle_vertex_indices &tri : mesh.indices)
        {
            if (tri[0] < 0 || tri[1] < 0 || tri[2] < 0 || size_t(tri[0]) >= mesh.vertices.size() ||
                size_t(tri[1]) >= mesh.vertices.size() || size_t(tri[2]) >= mesh.vertices.size())
                continue;
            for (int k = 0; k < 3; ++k)
                draw_seg(mesh.vertices[size_t(tri[k])].cast<double>(), mesh.vertices[size_t(tri[(k + 1) % 3])].cast<double>(),
                         col, 1);
        }
    };
    draw_cage(m_preview_add, wxColour(40, 210, 90));
    draw_cage(m_preview_cut, wxColour(230, 70, 70));
    draw_origin_planes(dc, sz.x, sz.y, depth, rw, rh);
    draw_sketch(dc, sz.x, sz.y, depth, rw, rh);
    if (m_sculpting && m_brush_hot && m_sculpt_radius > 0.)
    {
        update_camera(sz.x, sz.y);
        Vec3d side = m_brush_normal.cross(m_up);
        if (side.squaredNorm() < 1e-8)
            side = m_brush_normal.cross(m_right);
        if (side.squaredNorm() > 1e-12)
        {
            side.normalize();
            Vec3d binormal = m_brush_normal.cross(side);
            if (binormal.squaredNorm() > 1e-12)
                binormal.normalize();
            const int segs = 36;
            Vec3d prev = m_brush_hit + side * m_sculpt_radius;
            for (int k = 1; k <= segs; ++k)
            {
                const double a = 2.0 * 3.14159265358979323846 * double(k) / double(segs);
                const Vec3d next = m_brush_hit + (side * std::cos(a) + binormal * std::sin(a)) * m_sculpt_radius;
                draw_seg(prev, next, wxColour(255, 210, 90), 2);
                prev = next;
            }
        }
    }
    dc.SetTextForeground(dark ? wxColour(180, 188, 196) : wxColour(50, 60, 70));
    const wxString help = m_sculpting ? _L("Sculpt is live. Carve pushes the surface inward. Stylus pressure scales the brush. Two fingers orbit, pinch zooms.")
                          : m_sketch_live ? _L("Sketch is live. Draw on the face. Right-drag orbits, middle-drag pans, wheel zooms.")
                                          : _L("Select a face and Start sketch, or Start sculpt. Right-drag orbits, middle-drag pans, wheel zooms.");
    dc.DrawText(help, FromDIP(8), FromDIP(8));
}

void CADSolidView::draw_depth_line(wxDC &dc, const Vec3d &a, const Vec3d &b, const wxColour &col, int width_px,
                                  const std::vector<float> *zbuf, int zw, int zh, wxPenStyle style) const
{
    double ax, ay, ad, bx, by, bd;
    if (!project(a, ax, ay, ad) || !project(b, bx, by, bd))
        return;
    const bool test = zbuf && !zbuf->empty() && zw > 1 && zh > 1 && m_vw > 1 && m_vh > 1;
    const double xscale = test ? double(zw) / double(m_vw) : 1.;
    const double yscale = test ? double(zh) / double(m_vh) : 1.;
    // A line on the front face stays visible. A line farther than the surface is behind the part.
    constexpr double bias = 0.35;
    auto hidden = [&](double x, double y, double z)
    {
        if (!test)
            return false;
        const int ix = int(std::lround(x * xscale));
        const int iy = int(std::lround(y * yscale));
        if (ix < 0 || iy < 0 || ix >= zw || iy >= zh)
            return false;
        return z > double((*zbuf)[size_t(iy * zw + ix)]) + bias;
    };
    const double dx = bx - ax;
    const double dy = by - ay;
    const int steps = std::max(1, int(std::ceil(std::hypot(dx, dy))));
    dc.SetPen(wxPen(col, width_px, style));
    bool prev = false;
    wxPoint run_a;
    wxPoint run_b;
    for (int i = 0; i <= steps; ++i)
    {
        const double t = double(i) / double(steps);
        const double x = ax + dx * t;
        const double y = ay + dy * t;
        const bool vis = !hidden(x, y, ad + (bd - ad) * t);
        const wxPoint p(int(std::lround(x)), int(std::lround(y)));
        if (vis)
        {
            if (!prev)
                run_a = p;
            run_b = p;
        }
        else if (prev && run_a != run_b)
            dc.DrawLine(run_a, run_b);
        prev = vis;
    }
    if (prev && run_a != run_b)
        dc.DrawLine(run_a, run_b);
}

void CADSolidView::draw_origin_planes(wxDC &dc, int width, int height, const std::vector<float> *zbuf, int zw, int zh)
{
    update_camera(width, height);
    auto draw_seg = [&](const Vec3d &a, const Vec3d &b, const wxColour &col, int width_px)
    { draw_depth_line(dc, a, b, col, width_px, zbuf, zw, zh); };
    const double span = plane_span();
    const double step = std::max(5.0, span / 8.0);
    auto grid = [&](int plane, const wxColour &col)
    {
        for (double g = 0.; g <= span + 0.01; g += step)
        {
            draw_seg(origin_to_world(plane, {0., g}), origin_to_world(plane, {span, g}), col, 1);
            draw_seg(origin_to_world(plane, {g, 0.}), origin_to_world(plane, {g, span}), col, 1);
        }
        draw_seg(origin_to_world(plane, {0., 0.}), origin_to_world(plane, {span, 0.}), col, 2);
        draw_seg(origin_to_world(plane, {0., 0.}), origin_to_world(plane, {0., span}), col, 2);
        draw_seg(origin_to_world(plane, {span, 0.}), origin_to_world(plane, {span, span}), col, 1);
        draw_seg(origin_to_world(plane, {0., span}), origin_to_world(plane, {span, span}), col, 1);
    };
    if (m_show_xy)
        grid(1, wxColour(70, 130, 220));
    if (m_show_xz)
        grid(2, wxColour(70, 180, 110));
    if (m_show_yz)
        grid(3, wxColour(210, 90, 90));
}

void CADSolidView::draw_sketch(wxDC &dc, int width, int height, const std::vector<float> *zbuf, int zw, int zh)
{
    update_camera(width, height);
    auto draw_seg = [&](const Vec3d &a, const Vec3d &b, const wxColour &col, int width_px,
                        wxPenStyle style = wxPENSTYLE_SOLID)
    {
        double ax, ay, ad, bx, by, bd;
        if (!project(a, ax, ay, ad) || !project(b, bx, by, bd))
            return;
        dc.SetPen(wxPen(col, width_px, style));
        dc.DrawLine(wxPoint(int(std::lround(ax)), int(std::lround(ay))),
                    wxPoint(int(std::lround(bx)), int(std::lround(by))));
    };
    auto draw_grid_seg = [&](const Vec3d &a, const Vec3d &b, const wxColour &col, int width_px)
    { draw_depth_line(dc, a, b, col, width_px, zbuf, zw, zh); };
    const double grid = m_sketch ? std::max(0.01, m_sketch->grid()) : 1.0;
    const double span = plane_span();
    const wxColour axis_col = IsDarkMode() ? wxColour(90, 160, 220) : wxColour(40, 90, 160);
    if (m_show_workplane)
    {
        const int n = int(std::ceil(span / grid));
        const wxColour gcol = IsDarkMode() ? wxColour(48, 54, 61) : wxColour(200, 208, 216);
        for (int i = -n; i <= n; ++i)
        {
            const double g = i * grid;
            draw_grid_seg(to_world({-span, g}), to_world({span, g}), gcol, 1);
            draw_grid_seg(to_world({g, -span}), to_world({g, span}), gcol, 1);
        }
        draw_grid_seg(to_world({-span, 0.}), to_world({span, 0.}), wxColour(220, 80, 80), 2);
        draw_grid_seg(to_world({0., -span}), to_world({0., span}), wxColour(70, 170, 90), 2);
        draw_grid_seg(m_plane_origin, m_plane_origin + m_plane_n * std::max(8.0, m_radius * 0.25), axis_col, 2);
    }

    if (!m_sketch || !m_draw_sketch)
        return;
    auto stroke_poly = [&](const Polygon &poly, const wxColour &col, int width_px)
    {
        if (poly.size() < 2)
            return;
        for (size_t i = 0; i < poly.size(); ++i)
        {
            const Point &a = poly.points[i];
            const Point &b = poly.points[(i + 1) % poly.size()];
            draw_seg(to_world({unscale<double>(a.x()), unscale<double>(a.y())}),
                     to_world({unscale<double>(b.x()), unscale<double>(b.y())}), col, width_px);
        }
    };
    for (const ExPolygon &ep : m_sketch->reference())
    {
        stroke_poly(ep.contour, wxColour(70, 170, 170), 1);
        for (const Polygon &h : ep.holes)
            stroke_poly(h, wxColour(70, 170, 170), 1);
    }
    for (size_t i = 0; i < m_sketch->regions().size(); ++i)
    {
        wxColour col = wxColour(70, 140, 210);
        if (m_sketch->selected_regions().count(int(i)))
            col = wxColour(255, 150, 40);
        else if (int(i) == m_sketch->hover_region())
            col = wxColour(90, 170, 230);
        stroke_poly(m_sketch->regions()[i].contour, col, 2);
        for (const Polygon &h : m_sketch->regions()[i].holes)
            stroke_poly(h, col, 1);
    }
    auto draw_entity = [&](const CADEntity &e, const wxColour &col, int width_px)
    {
        const wxColour ink = e.construction ? wxColour(70, 190, 190) : col;
        const wxPenStyle style = e.construction ? wxPENSTYLE_SHORT_DASH : wxPENSTYLE_SOLID;
        auto line = [&](const Vec2d &a, const Vec2d &b)
        { draw_seg(to_world(a), to_world(b), ink, width_px, style); };
        if (e.type == CADTool::Circle && e.pts.size() >= 2)
        {
            const double r = (e.pts[1] - e.pts[0]).norm();
            if (r < 1e-6)
                return;
            Vec2d prev = e.pts[0] + Vec2d(r, 0.);
            const int segs = 64;
            for (int k = 1; k <= segs; ++k)
            {
                const double a = 2. * 3.14159265358979323846 * k / segs;
                Vec2d next = e.pts[0] + Vec2d(r * std::cos(a), r * std::sin(a));
                line(prev, next);
                prev = next;
            }
            return;
        }
        if ((e.type == CADTool::Arc || e.type == CADTool::Bezier) && e.pts.size() >= (e.type == CADTool::Arc ? 3 : 4))
        {
            const std::vector<Vec2d> samples = sample_entity(e);
            for (size_t i = 1; i < samples.size(); ++i)
                line(samples[i - 1], samples[i]);
            if (e.type == CADTool::Bezier)
            {
                line(e.pts[0], e.pts[1]);
                line(e.pts[2], e.pts[3]);
            }
            return;
        }
        if (e.type == CADTool::Rect && e.pts.size() >= 2)
        {
            const Vec2d a = e.pts[0];
            const Vec2d c = e.pts[1];
            const Vec2d b{c.x(), a.y()};
            const Vec2d d{a.x(), c.y()};
            line(a, b);
            line(b, c);
            line(c, d);
            line(d, a);
            return;
        }
        for (size_t i = 1; i < e.pts.size(); ++i)
            line(e.pts[i - 1], e.pts[i]);
        if (e.closed && e.pts.size() >= 3)
            line(e.pts.back(), e.pts.front());
    };
    for (size_t i = 0; i < m_sketch->entities().size(); ++i)
        draw_entity(m_sketch->entities()[i],
                    m_sketch->selected_entities().count(int(i)) ? wxColour(255, 170, 50) : wxColour(230, 236, 241), 2);
    if (m_sketch->drawing())
    {
        CADEntity cur = m_sketch->current();
        if (cur.type == CADTool::Arc)
        {
            while (cur.pts.size() < 3)
                cur.pts.push_back(m_sketch->cursor());
        }
        else if (cur.type == CADTool::Bezier)
        {
            while (cur.pts.size() < 4)
                cur.pts.push_back(m_sketch->cursor());
        }
        draw_entity(cur, wxColour(80, 180, 255), 2);
        if ((cur.type == CADTool::Polyline || cur.type == CADTool::Line) && !cur.pts.empty())
            draw_seg(to_world(cur.pts.back()), to_world(m_sketch->cursor()), wxColour(80, 180, 255), 2,
                     wxPENSTYLE_SHORT_DASH);
    }
}

void CADSolidView::on_left_down(wxMouseEvent &e)
{
    SetFocus();
    if (swallow_mouse())
        return;
    if (m_sculpting)
    {
        m_left_btn = true;
        m_moved = false;
        m_press = e.GetPosition();
        m_last = m_press;
        const PenSample pen = read_pen();
        const float pressure = pen.pressure >= 0.f ? pen.pressure : 1.f;
        if (pen.stylus && pen.pressure >= 0.f && pen.pressure < 0.02f)
            return;
        sculpt_begin(e.GetPosition().x, e.GetPosition().y, pressure, e.ShiftDown() || pen.eraser, false);
        if (m_stroke && !HasCapture())
            CaptureMouse();
        return;
    }
    m_left_btn = true;
    m_moved = false;
    m_sketch_click = false;
    m_press = e.GetPosition();
    m_last = m_press;
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    if (m_sketch)
        m_sketch->set_pick_scale(m_pixels_per_mm);
    Vec2d uv;
    const bool on_plane = hit_workplane(e.GetPosition().x, e.GetPosition().y, uv);
    const bool drawing_tool = m_sketch && m_sketch->tool() != CADTool::Select;
    const bool sketch_hit = on_plane && m_sketch &&
                            (m_sketch->drawing() || m_sketch->pick_region(uv) >= 0 ||
                             m_sketch->pick_closed_entity(uv) >= 0 || m_sketch->pick_entity(uv) >= 0);
    if (m_sketch_live && m_sketch && on_plane && (drawing_tool || sketch_hit || m_sketch->drawing()))
    {
        m_sketch->click_at(uv, e.ShiftDown(), e.AltDown());
        m_sketch_click = true;
        Refresh();
    }
}

void CADSolidView::on_left_up(wxMouseEvent &e)
{
    if (m_sculpting || m_stroke)
    {
        m_left_btn = false;
        if (!swallow_mouse() || m_stroke)
            sculpt_end();
        return;
    }
    m_left_btn = false;
    if (m_sketch && m_sketch->dragging())
    {
        m_sketch->end_drag();
        m_sketch_click = false;
        Refresh();
        return;
    }
    if (!m_moved && !m_sketch_click)
    {
        double face_z = 1e30;
        double plane_z = 1e30;
        const int face = pick_face(e.GetPosition().x, e.GetPosition().y, &face_z);
        const int plane = pick_origin_plane(e.GetPosition().x, e.GetPosition().y, &plane_z);
        const int edge = m_edge_select ? pick_edge(e.GetPosition().x, e.GetPosition().y) : -1;
        const bool use_edge = edge >= 0;
        const bool use_plane = !use_edge && plane > 0 && (face < 0 || plane_z + 0.2 < face_z);
        if (use_plane && origin_plane_picked)
        {
            m_picked.clear();
            m_picked_edges.clear();
            m_selected = -1;
            origin_plane_picked(plane);
        }
        else if (e.ShiftDown())
        {
            if (use_edge)
            {
                if (m_picked_edges.count(edge))
                    m_picked_edges.erase(edge);
                else
                    m_picked_edges.insert(edge);
            }
            else if (face >= 0)
            {
                if (m_picked.count(face))
                    m_picked.erase(face);
                else
                    m_picked.insert(face);
                m_selected = face;
            }
            if (selection_changed)
                selection_changed();
        }
        else if (use_edge)
        {
            m_picked.clear();
            m_selected = -1;
            m_picked_edges.clear();
            m_picked_edges.insert(edge);
            if (selection_changed)
                selection_changed();
        }
        else
        {
            m_picked_edges.clear();
            m_picked.clear();
            m_selected = face;
            if (face >= 0)
                m_picked.insert(face);
            if (selection_changed)
                selection_changed();
        }
    }
    m_fast = false;
    m_sketch_click = false;
    Refresh();
}

void CADSolidView::on_right_down(wxMouseEvent &e)
{
    m_right_btn = true;
    m_fast = true;
    m_last = e.GetPosition();
    CaptureMouse();
}

void CADSolidView::on_right_up(wxMouseEvent &)
{
    m_right_btn = false;
    m_fast = false;
    if (HasCapture())
        ReleaseMouse();
    Refresh();
}

void CADSolidView::on_middle_down(wxMouseEvent &e)
{
    m_middle_btn = true;
    m_fast = true;
    m_last = e.GetPosition();
    CaptureMouse();
}

void CADSolidView::on_middle_up(wxMouseEvent &)
{
    m_middle_btn = false;
    m_fast = false;
    if (HasCapture())
        ReleaseMouse();
    Refresh();
}

void CADSolidView::on_motion(wxMouseEvent &e)
{
    const wxPoint d = e.GetPosition() - m_last;
    m_last = e.GetPosition();
    if (swallow_mouse() && !m_right_btn && !m_middle_btn)
        return;
    if (m_sculpting && !m_right_btn && !m_middle_btn)
    {
        const PenSample pen = read_pen();
        const float pressure = pen.pressure >= 0.f ? pen.pressure : 1.f;
        if (m_stroke && pen.stylus && pen.pressure >= 0.f && pen.pressure < 0.02f)
        {
            sculpt_end();
            return;
        }
        if (m_stroke)
        {
            if ((e.GetPosition() - m_press).x * (e.GetPosition() - m_press).x +
                    (e.GetPosition() - m_press).y * (e.GetPosition() - m_press).y >
                16)
                m_moved = true;
            sculpt_move(e.GetPosition().x, e.GetPosition().y, pressure);
            return;
        }
        const wxSize sz = GetClientSize();
        update_camera(sz.x, sz.y);
        m_brush_hot = raycast_mesh(e.GetPosition().x, e.GetPosition().y, m_brush_hit, m_brush_normal);
        Refresh();
        return;
    }
    if (m_right_btn)
    {
        m_yaw -= d.x * 0.008;
        m_pitch = std::clamp(m_pitch - d.y * 0.008, -1.54, 1.54);
        Refresh();
        return;
    }
    if (m_middle_btn)
    {
        const wxSize sz = GetClientSize();
        update_camera(sz.x, sz.y);
        if (m_pixels_per_mm > 0.)
        {
            m_target -= m_right * (d.x / m_pixels_per_mm);
            m_target += m_up * (d.y / m_pixels_per_mm);
        }
        Refresh();
        return;
    }
    if (m_left_btn)
    {
        if ((e.GetPosition() - m_press).x * (e.GetPosition() - m_press).x +
                (e.GetPosition() - m_press).y * (e.GetPosition() - m_press).y >
            16)
            m_moved = true;
        if (m_sketch_click)
        {
            const wxSize sz = GetClientSize();
            update_camera(sz.x, sz.y);
            Vec2d uv;
            if (hit_workplane(e.GetPosition().x, e.GetPosition().y, uv) && m_sketch)
                m_sketch->move_at(uv, e.AltDown());
            Refresh();
        }
        return;
    }
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    Vec2d uv;
    if (m_sketch && hit_workplane(e.GetPosition().x, e.GetPosition().y, uv))
        m_sketch->move_at(uv, e.AltDown());
    const int hover = pick_face(e.GetPosition().x, e.GetPosition().y);
    if (hover != m_hover)
        m_hover = hover;
    const int hedge = m_edge_select ? pick_edge(e.GetPosition().x, e.GetPosition().y) : -1;
    if (hedge != m_hover_edge)
        m_hover_edge = hedge;
    Refresh();
}

void CADSolidView::on_key(wxKeyEvent &e)
{
    if (m_sketch)
    {
        m_sketch->handle_key(e);
        Refresh();
        return;
    }
    e.Skip();
}

void CADSolidView::on_wheel(wxMouseEvent &e)
{
    const double factor = e.GetWheelRotation() > 0 ? 1.12 : 1.0 / 1.12;
    m_view_zoom = std::clamp(m_view_zoom * factor, 0.05, 40.0);
    Refresh();
}

CADCanvas::CADCanvas(wxWindow *parent)
    : wxPanel(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxWANTS_CHARS | wxBORDER_NONE)
{
    SetBackgroundStyle(wxBG_STYLE_PAINT);
    SetBackgroundColour(canvas_bg());
    SetMinSize(wxSize(400, 300));
    Bind(wxEVT_PAINT, &CADCanvas::on_paint, this);
    Bind(wxEVT_LEFT_DOWN, &CADCanvas::on_left_down, this);
    Bind(wxEVT_LEFT_UP, &CADCanvas::on_left_up, this);
    Bind(wxEVT_MOTION, &CADCanvas::on_motion, this);
    Bind(wxEVT_MOUSEWHEEL, &CADCanvas::on_wheel, this);
    Bind(wxEVT_CHAR_HOOK, &CADCanvas::on_key, this);
    Bind(wxEVT_SIZE, &CADCanvas::on_size, this);
    Bind(wxEVT_MIDDLE_DOWN,
         [this](wxMouseEvent &e)
         {
             m_panning = true;
             m_pan_last = e.GetPosition();
             CaptureMouse();
         });
    Bind(wxEVT_MIDDLE_UP,
         [this](wxMouseEvent &)
         {
             m_panning = false;
             if (HasCapture())
                 ReleaseMouse();
         });
    Bind(wxEVT_LEAVE_WINDOW,
         [this](wxMouseEvent &)
         {
             m_hover_region = -1;
             Refresh();
         });
}

void CADCanvas::notify()
{
    if (changed)
        changed();
}

void CADCanvas::commit_edit()
{
    notify();
    if (committed)
        committed();
}

void CADCanvas::set_tool(CADTool tool)
{
    cancel_current();
    m_tool = tool;
    Refresh();
    notify();
}

void CADCanvas::clear_sketch()
{
    push_undo();
    m_entities.clear();
    m_selected_regions.clear();
    m_selected_entities.clear();
    cancel_current();
    rebuild_regions();
    Refresh();
    commit_edit();
}

void CADCanvas::set_reference(const ExPolygons &outline)
{
    m_reference = outline;
    Refresh();
}

void CADCanvas::set_grid(double mm)
{
    m_grid = std::clamp(mm, 0.01, 10.0);
    Refresh();
}

void CADCanvas::set_pick_scale(double px_per_mm)
{
    if (px_per_mm > 0.2)
        m_zoom = std::clamp(px_per_mm, 0.4, 80.0);
}

void CADCanvas::set_construction_mode(bool on) { m_construct_new = on; }

void CADCanvas::toggle_construction_selected()
{
    if (m_selected_entities.empty())
        return;
    push_undo();
    for (int i : m_selected_entities)
        if (i >= 0 && size_t(i) < m_entities.size())
            m_entities[size_t(i)].construction = !m_entities[size_t(i)].construction;
    rebuild_regions();
    Refresh();
    commit_edit();
}

void CADCanvas::solve(CADEntity &entity) const
{
    if (entity.pts.size() < 2)
        return;
    if (entity.type == CADTool::Circle)
    {
        if (!entity.lock_length || entity.length <= 1e-6)
            return;
        Vec2d dir = entity.pts[1] - entity.pts[0];
        if (dir.norm() < 1e-9)
            dir = Vec2d(1., 0.);
        else
            dir.normalize();
        entity.pts[1] = entity.pts[0] + dir * entity.length;
        return;
    }
    if (entity.type != CADTool::Line && entity.type != CADTool::Polyline)
        return;
    Vec2d &a = entity.pts[entity.pts.size() - 2];
    Vec2d &b = entity.pts.back();
    if (entity.horizontal)
        b.y() = a.y();
    else if (entity.vertical)
        b.x() = a.x();
    if (entity.lock_length && entity.length > 1e-6)
    {
        Vec2d dir = b - a;
        if (dir.norm() < 1e-9)
            dir = entity.vertical ? Vec2d(0., 1.) : Vec2d(1., 0.);
        else
            dir.normalize();
        b = a + dir * entity.length;
    }
}

bool CADCanvas::constrain_selected(bool horizontal, bool vertical, bool set_length, double length)
{
    if (m_selected_entities.empty())
        return false;
    bool any = false;
    for (int i : m_selected_entities)
    {
        if (i < 0 || size_t(i) >= m_entities.size())
            continue;
        const CADTool type = m_entities[size_t(i)].type;
        if (type == CADTool::Line || type == CADTool::Polyline || (set_length && type == CADTool::Circle))
            any = true;
    }
    if (!any)
        return false;
    push_undo();
    for (int i : m_selected_entities)
    {
        if (i < 0 || size_t(i) >= m_entities.size())
            continue;
        CADEntity &entity = m_entities[size_t(i)];
        if (entity.type != CADTool::Line && entity.type != CADTool::Polyline && entity.type != CADTool::Circle)
            continue;
        if (horizontal)
        {
            entity.horizontal = true;
            entity.vertical = false;
        }
        else if (vertical)
        {
            entity.vertical = true;
            entity.horizontal = false;
        }
        if (set_length)
        {
            entity.lock_length = true;
            entity.length = length;
        }
        solve(entity);
    }
    rebuild_regions();
    Refresh();
    commit_edit();
    return true;
}

void CADCanvas::activate_sketch(const wxString &key)
{
    if (key == m_doc_key)
        return;
    cancel_current();
    m_docs[m_doc_key] = SketchDoc{m_entities, m_undo};
    m_doc_key = key;
    m_selected_entities.clear();
    m_selected_regions.clear();
    const auto it = m_docs.find(key);
    if (it == m_docs.end())
    {
        m_entities.clear();
        m_undo.clear();
    }
    else
    {
        m_entities = it->second.entities;
        m_undo = it->second.undo;
    }
    rebuild_regions();
    Refresh();
    notify();
}

void CADCanvas::reset_sketches()
{
    cancel_current();
    m_docs.clear();
    m_doc_key = "bed";
    m_entities.clear();
    m_undo.clear();
    m_selected_entities.clear();
    m_selected_regions.clear();
    m_reference.clear();
    rebuild_regions();
    Refresh();
    notify();
}

double CADCanvas::display_grid() const
{
    double step = std::max(m_grid, 0.01);
    while (step * m_zoom < 8.0 && step < 1000.0)
        step *= 2.0;
    return step;
}

void CADCanvas::delete_selection()
{
    if (m_selected_entities.empty())
        return;
    push_undo();
    std::vector<CADEntity> kept;
    for (size_t i = 0; i < m_entities.size(); ++i)
        if (m_selected_entities.count(int(i)) == 0)
            kept.push_back(m_entities[i]);
    m_entities = std::move(kept);
    m_selected_entities.clear();
    m_selected_regions.clear();
    rebuild_regions();
    Refresh();
    commit_edit();
}

void CADCanvas::undo()
{
    if (m_undo.empty())
        return;
    m_entities = std::move(m_undo.back());
    m_undo.pop_back();
    m_selected_entities.clear();
    m_selected_regions.clear();
    cancel_current();
    rebuild_regions();
    Refresh();
    commit_edit();
}

void CADCanvas::load_document(const std::vector<CADEntity> &entities, const std::vector<std::vector<CADEntity>> &undo)
{
    m_drawing = false;
    m_current = CADEntity{};
    m_entities = entities;
    m_undo = undo;
    m_selected_entities.clear();
    m_selected_regions.clear();
    rebuild_regions();
    Refresh();
    notify();
}

void CADCanvas::store_document(std::vector<CADEntity> &entities, std::vector<std::vector<CADEntity>> &undo) const
{
    entities = m_entities;
    undo = m_undo;
}

wxString CADCanvas::status_text() const
{
    wxString tool;
    switch (m_tool)
    {
    case CADTool::Select:
        tool = _L("Select");
        break;
    case CADTool::Line:
        tool = _L("Line");
        break;
    case CADTool::Rect:
        tool = _L("Rectangle");
        break;
    case CADTool::Circle:
        tool = _L("Circle");
        break;
    case CADTool::Polyline:
        tool = _L("Polyline");
        break;
    case CADTool::Arc:
        tool = _L("Arc");
        break;
    case CADTool::Bezier:
        tool = _L("Bezier");
        break;
    }
    wxString hint;
    if (m_drawing && (m_tool == CADTool::Line || m_tool == CADTool::Polyline))
        hint = _L("click the next corner, click the start point to close, Enter to close, Esc to cancel");
    else if (m_drawing && m_tool == CADTool::Arc)
        hint = _L("click start, a point on the arc, then the end");
    else if (m_drawing && m_tool == CADTool::Bezier)
        hint = _L("click start, first handle, second handle, then end. Drag handles to edit.");
    else if (m_drawing)
        hint = _L("click to finish, Esc to cancel");
    else if (m_tool == CADTool::Select)
        hint = _L("click inside a face to extrude/cut it, drag points to edit");
    else if (m_tool == CADTool::Line || m_tool == CADTool::Polyline)
        hint = _L("click corners; the shape closes when you click the first point");
    else if (m_tool == CADTool::Arc)
        hint = _L("three clicks: start, through, end");
    else if (m_tool == CADTool::Bezier)
        hint = _L("four clicks: start, handle, handle, end. Drag handles afterward.");
    else
        hint = _L("click to start");
    return wxString::Format("%s   X %.3f  Y %.3f mm   %s", tool, m_cursor.x(), m_cursor.y(), hint);
}

Vec2d CADCanvas::to_mm(const wxPoint &pt) const
{
    const wxSize sz = GetClientSize();
    const double ox = sz.x * 0.5 + m_pan.x;
    const double oy = sz.y * 0.5 + m_pan.y;
    return {(pt.x - ox) / m_zoom, (oy - pt.y) / m_zoom};
}

wxPoint CADCanvas::to_screen(const Vec2d &mm) const
{
    const wxSize sz = GetClientSize();
    const double ox = sz.x * 0.5 + m_pan.x;
    const double oy = sz.y * 0.5 + m_pan.y;
    return {int(std::lround(ox + mm.x() * m_zoom)), int(std::lround(oy - mm.y() * m_zoom))};
}

Vec2d CADCanvas::snap(const Vec2d &mm, bool disable) const
{
    if (disable)
        return mm;
    const double grid = std::max(m_grid, 0.01);
    Vec2d best = {std::round(mm.x() / grid) * grid, std::round(mm.y() / grid) * grid};
    double best_d = (best - mm).squaredNorm();
    const double limit = (SNAP_PX / m_zoom) * (SNAP_PX / m_zoom);
    auto consider = [&](const Vec2d &p)
    {
        const double d = (p - mm).squaredNorm();
        if (d < best_d && d <= limit)
        {
            best_d = d;
            best = p;
        }
    };
    for (const CADEntity &e : m_entities)
        for (const Vec2d &p : e.pts)
            consider(p);
    if (m_drawing)
        for (const Vec2d &p : m_current.pts)
            consider(p);
    return best;
}

Polygons CADCanvas::entity_polygons(const CADEntity &e) const
{
    Polygons out;
    if (e.construction)
        return out;
    if (e.type == CADTool::Rect && e.pts.size() >= 2)
    {
        const double x0 = std::min(e.pts[0].x(), e.pts[1].x());
        const double y0 = std::min(e.pts[0].y(), e.pts[1].y());
        const double x1 = std::max(e.pts[0].x(), e.pts[1].x());
        const double y1 = std::max(e.pts[0].y(), e.pts[1].y());
        if (x1 - x0 < 1e-6 || y1 - y0 < 1e-6)
            return out;
        Polygon poly;
        poly.points = {Point::new_scale(x0, y0), Point::new_scale(x1, y0), Point::new_scale(x1, y1),
                       Point::new_scale(x0, y1)};
        poly.make_counter_clockwise();
        out.push_back(std::move(poly));
    }
    else if (e.type == CADTool::Circle && e.pts.size() >= 2)
    {
        const double r = (e.pts[1] - e.pts[0]).norm();
        if (r < 1e-6)
            return out;
        Polygon poly = make_circle_num_segments(scale_(r), 64);
        poly.translate(Point::new_scale(e.pts[0].x(), e.pts[0].y()));
        poly.make_counter_clockwise();
        out.push_back(std::move(poly));
    }
    else if ((e.type == CADTool::Polyline || e.type == CADTool::Line) && e.closed && e.pts.size() >= 3)
    {
        Polygon poly;
        poly.points.reserve(e.pts.size());
        for (const Vec2d &p : e.pts)
            poly.points.push_back(Point::new_scale(p.x(), p.y()));
        if (poly.points.front() == poly.points.back() && poly.points.size() > 1)
            poly.points.pop_back();
        if (poly.size() >= 3)
        {
            poly.make_counter_clockwise();
            out.push_back(std::move(poly));
        }
    }
    else if ((e.type == CADTool::Arc || e.type == CADTool::Bezier) && !e.construction)
    {
        const std::vector<Vec2d> samples = sample_entity(e);
        if (samples.size() >= 3 && (samples.front() - samples.back()).norm() < 0.05)
        {
            Polygon poly;
            for (const Vec2d &p : samples)
                poly.points.push_back(Point::new_scale(p.x(), p.y()));
            if (poly.points.size() > 1 && poly.points.front() == poly.points.back())
                poly.points.pop_back();
            if (poly.size() >= 3)
            {
                poly.make_counter_clockwise();
                out.push_back(std::move(poly));
            }
        }
    }
    return out;
}

ExPolygons CADCanvas::regions_from(const std::vector<CADEntity> &entities) const
{
    Polygons closed;
    for (const CADEntity &e : entities)
        append(closed, entity_polygons(e));
    append(closed, polygons_from_lines(entities));
    return atomic_regions(closed);
}

void CADCanvas::rebuild_regions() { m_regions = regions_from(m_entities); }

int CADCanvas::pick_closed_entity(const Vec2d &mm) const
{
    const Point p = Point::new_scale(mm.x(), mm.y());
    int best = -1;
    double best_area = std::numeric_limits<double>::max();
    auto consider = [&](int idx, double area, bool hit)
    {
        if (!hit || area < MIN_REGION_MM2 || area >= best_area)
            return;
        best_area = area;
        best = idx;
    };
    for (size_t i = 0; i < m_entities.size(); ++i)
    {
        const CADEntity &e = m_entities[i];
        if (e.construction)
            continue;
        if (e.type == CADTool::Circle && e.pts.size() >= 2)
        {
            const double r = (e.pts[1] - e.pts[0]).norm();
            consider(int(i), M_PI * r * r, (mm - e.pts[0]).norm() <= r + 1e-6);
        }
        else if (e.type == CADTool::Rect && e.pts.size() >= 2)
        {
            const double x0 = std::min(e.pts[0].x(), e.pts[1].x());
            const double y0 = std::min(e.pts[0].y(), e.pts[1].y());
            const double x1 = std::max(e.pts[0].x(), e.pts[1].x());
            const double y1 = std::max(e.pts[0].y(), e.pts[1].y());
            consider(int(i), (x1 - x0) * (y1 - y0),
                     mm.x() >= x0 && mm.x() <= x1 && mm.y() >= y0 && mm.y() <= y1);
        }
        else if ((e.type == CADTool::Polyline || e.type == CADTool::Line) && e.closed && e.pts.size() >= 3)
        {
            const Polygons loops = entity_polygons(e);
            if (!loops.empty() && contains(loops.front(), p))
                consider(int(i), std::abs(unscale<double>(unscale<double>(loops.front().area()))), true);
        }
    }
    return best;
}

int CADCanvas::pick_region(const Vec2d &mm) const
{
    const Point p = Point::new_scale(mm.x(), mm.y());
    int best = -1;
    double best_area = std::numeric_limits<double>::max();
    for (size_t i = 0; i < m_regions.size(); ++i)
    {
        if (!m_regions[i].contains(p))
            continue;
        const double a = std::abs(m_regions[i].area());
        if (a < best_area)
        {
            best_area = a;
            best = int(i);
        }
    }
    if (best >= 0)
        return best;

    // Interior click on a circle/rect whose Clipper face didn't contain the point.
    const int filled = pick_closed_entity(mm);
    if (filled < 0)
        return -1;
    const Polygons cover = entity_polygons(m_entities[size_t(filled)]);
    if (cover.empty())
        return -1;
    for (size_t i = 0; i < m_regions.size(); ++i)
    {
        const Point c = m_regions[i].contour.centroid();
        if (!contains(cover, c))
            continue;
        const double a = std::abs(m_regions[i].area());
        if (a < best_area)
        {
            best_area = a;
            best = int(i);
        }
    }
    return best;
}

ExPolygons CADCanvas::feature_profile() const
{
    if (!m_selected_regions.empty())
    {
        ExPolygons out;
        for (int id : m_selected_regions)
            if (id >= 0 && size_t(id) < m_regions.size())
                out.push_back(m_regions[size_t(id)]);
        return out;
    }
    if (!m_selected_entities.empty())
    {
        Polygons closed;
        for (int id : m_selected_entities)
            if (id >= 0 && size_t(id) < m_entities.size())
                append(closed, entity_polygons(m_entities[size_t(id)]));
        return atomic_regions(closed);
    }
    return m_regions;
}

std::vector<CADProfileKey> CADCanvas::feature_profile_keys() const
{
    std::vector<CADProfileKey> keys;
    const ExPolygons profile = feature_profile();
    keys.reserve(profile.size());
    for (const ExPolygon &ep : profile)
        keys.push_back({region_centroid_mm(ep), region_area_mm2(ep)});
    return keys;
}

ExPolygons CADCanvas::match_profile(const ExPolygons &regions, const std::vector<CADProfileKey> &keys)
{
    ExPolygons out;
    std::vector<char> used(regions.size(), 0);
    for (const CADProfileKey &key : keys)
    {
        int best = -1;
        double best_d = 1e9;
        for (size_t i = 0; i < regions.size(); ++i)
        {
            if (used[i])
                continue;
            const double d = (region_centroid_mm(regions[i]) - key.centroid).norm();
            if (d < best_d)
            {
                best_d = d;
                best = int(i);
            }
        }
        if (best < 0)
            continue;
        const double tol = std::max(3.0, 0.4 * std::sqrt(std::max(key.area, 1.0)));
        if (best_d > tol)
            continue;
        used[size_t(best)] = 1;
        out.push_back(regions[size_t(best)]);
    }
    return out;
}

int CADCanvas::pick_entity(const Vec2d &mm) const
{
    const double lim = (SNAP_PX / m_zoom) * (SNAP_PX / m_zoom);
    int best = -1;
    double best_d = lim;
    auto consider_seg = [&](int idx, const Vec2d &a, const Vec2d &b)
    {
        const Vec2d ab = b - a;
        const double len2 = ab.squaredNorm();
        if (len2 < 1e-12)
            return;
        double t = (mm - a).dot(ab) / len2;
        t = std::clamp(t, 0., 1.);
        const double d = (a + t * ab - mm).squaredNorm();
        if (d < best_d)
        {
            best_d = d;
            best = idx;
        }
    };
    for (size_t i = 0; i < m_entities.size(); ++i)
    {
        const CADEntity &e = m_entities[i];
        if (e.type == CADTool::Circle && e.pts.size() >= 2)
        {
            const double r = (e.pts[1] - e.pts[0]).norm();
            const double d = std::abs((mm - e.pts[0]).norm() - r);
            if (d * d < best_d)
            {
                best_d = d * d;
                best = int(i);
            }
            continue;
        }
        for (size_t k = 1; k < e.pts.size(); ++k)
            consider_seg(int(i), e.pts[k - 1], e.pts[k]);
        if (e.type == CADTool::Rect && e.pts.size() >= 2)
        {
            const Vec2d a = e.pts[0];
            const Vec2d c = e.pts[1];
            const Vec2d b{c.x(), a.y()};
            const Vec2d d{a.x(), c.y()};
            consider_seg(int(i), a, b);
            consider_seg(int(i), b, c);
            consider_seg(int(i), c, d);
            consider_seg(int(i), d, a);
        }
        if (e.closed && e.pts.size() >= 3)
            consider_seg(int(i), e.pts.back(), e.pts.front());
        if (e.type == CADTool::Arc || e.type == CADTool::Bezier)
        {
            const std::vector<Vec2d> samples = sample_entity(e);
            for (size_t k = 1; k < samples.size(); ++k)
                consider_seg(int(i), samples[k - 1], samples[k]);
            if (e.type == CADTool::Bezier && e.pts.size() >= 4)
            {
                consider_seg(int(i), e.pts[0], e.pts[1]);
                consider_seg(int(i), e.pts[2], e.pts[3]);
            }
        }
    }
    return best;
}

int CADCanvas::pick_vertex(const Vec2d &mm, int &vertex) const
{
    const double lim = (SNAP_PX / m_zoom) * (SNAP_PX / m_zoom);
    int best = -1;
    double best_d = lim;
    vertex = -1;
    for (size_t i = 0; i < m_entities.size(); ++i)
    {
        const CADEntity &e = m_entities[i];
        for (size_t k = 0; k < e.pts.size(); ++k)
        {
            const double d = (e.pts[k] - mm).squaredNorm();
            if (d < best_d)
            {
                best_d = d;
                best = int(i);
                vertex = int(k);
            }
        }
    }
    return best;
}

void CADCanvas::push_undo()
{
    m_undo.push_back(m_entities);
    if (m_undo.size() > 64)
        m_undo.erase(m_undo.begin());
}

void CADCanvas::finish_current()
{
    if (!m_drawing)
        return;
    bool ok = false;
    if (m_current.type == CADTool::Line && m_current.pts.size() >= 2)
        ok = (m_current.pts[0] - m_current.pts[1]).squaredNorm() > 1e-8;
    else if (m_current.type == CADTool::Rect && m_current.pts.size() >= 2)
        ok = std::abs(m_current.pts[0].x() - m_current.pts[1].x()) > 1e-6 &&
             std::abs(m_current.pts[0].y() - m_current.pts[1].y()) > 1e-6;
    else if (m_current.type == CADTool::Circle && m_current.pts.size() >= 2)
        ok = (m_current.pts[0] - m_current.pts[1]).squaredNorm() > 1e-8;
    else if (m_current.type == CADTool::Arc && m_current.pts.size() >= 3)
    {
        Vec2d origin;
        double radius = 0.;
        ok = circle_through(m_current.pts[0], m_current.pts[1], m_current.pts[2], origin, radius);
    }
    else if (m_current.type == CADTool::Bezier && m_current.pts.size() >= 4)
        ok = true;
    else if ((m_current.type == CADTool::Polyline || m_current.type == CADTool::Line) && m_current.closed &&
             m_current.pts.size() >= 3)
        ok = true;
    else if (m_current.type == CADTool::Line && !m_current.closed && m_current.pts.size() == 2)
        ok = (m_current.pts[0] - m_current.pts[1]).squaredNorm() > 1e-8;
    if (ok)
    {
        m_current.construction = m_construct_new;
        push_undo();
        m_entities.push_back(m_current);
        rebuild_regions();
    }
    m_drawing = false;
    m_current = CADEntity{};
    Refresh();
    if (ok)
        commit_edit();
    else
        notify();
}

void CADCanvas::cancel_current()
{
    m_drawing = false;
    m_current = CADEntity{};
    m_dragging = false;
    m_drag_entity = -1;
    m_drag_vertex = -1;
    Refresh();
    notify();
}

std::vector<wxPoint> CADCanvas::region_screen_points(const Polygon &poly) const
{
    std::vector<wxPoint> pts;
    pts.reserve(poly.size());
    for (const Point &p : poly.points)
        pts.push_back(to_screen(Vec2d(unscale<double>(p.x()), unscale<double>(p.y()))));
    return pts;
}

void CADCanvas::on_paint(wxPaintEvent &)
{
    wxAutoBufferedPaintDC dc(this);
    const wxSize sz = GetClientSize();
    dc.SetBackground(wxBrush(canvas_bg()));
    dc.Clear();

    const Vec2d mn = to_mm({0, sz.y});
    const Vec2d mx = to_mm({sz.x, 0});
    const double step = display_grid();
    const int x0 = int(std::floor(mn.x() / step));
    const int x1 = int(std::ceil(mx.x() / step));
    const int y0 = int(std::floor(mn.y() / step));
    const int y1 = int(std::ceil(mx.y() / step));
    dc.SetPen(wxPen(grid_col(), 1));
    for (int x = x0; x <= x1; ++x)
    {
        const wxPoint a = to_screen({x * step, mn.y()});
        const wxPoint b = to_screen({x * step, mx.y()});
        dc.DrawLine(a, b);
    }
    for (int y = y0; y <= y1; ++y)
    {
        const wxPoint a = to_screen({mn.x(), y * step});
        const wxPoint b = to_screen({mx.x(), y * step});
        dc.DrawLine(a, b);
    }
    dc.SetPen(wxPen(axis_x(), 2));
    dc.DrawLine(to_screen({mn.x(), 0.}), to_screen({mx.x(), 0.}));
    dc.SetPen(wxPen(axis_y(), 2));
    dc.DrawLine(to_screen({0., mn.y()}), to_screen({0., mx.y()}));

    dc.SetPen(wxPen(wxColour(70, 170, 170), 1));
    dc.SetBrush(*wxTRANSPARENT_BRUSH);
    auto stroke_poly = [&](const Polygon &poly)
    {
        auto pts = region_screen_points(poly);
        if (pts.size() < 2)
            return;
        pts.push_back(pts.front());
        dc.DrawLines(int(pts.size()), pts.data());
    };
    for (const ExPolygon &ep : m_reference)
    {
        stroke_poly(ep.contour);
        for (const Polygon &h : ep.holes)
            stroke_poly(h);
    }

    auto fill_region = [&](const ExPolygon &ep, const wxColour &col)
    {
        wxBrush brush(col);
        dc.SetBrush(brush);
        dc.SetPen(*wxTRANSPARENT_PEN);
        const auto pts = region_screen_points(ep.contour);
        if (pts.size() >= 3)
            dc.DrawPolygon(int(pts.size()), pts.data());
        dc.SetBrush(wxBrush(canvas_bg()));
        for (const Polygon &h : ep.holes)
        {
            const auto hp = region_screen_points(h);
            if (hp.size() >= 3)
                dc.DrawPolygon(int(hp.size()), hp.data());
        }
    };
    for (size_t i = 0; i < m_regions.size(); ++i)
    {
        wxColour col = region_fill();
        if (m_selected_regions.count(int(i)))
            col = region_sel();
        else if (int(i) == m_hover_region)
            col = region_hover();
        fill_region(m_regions[i], col);
    }

    auto draw_entity = [&](const CADEntity &e, const wxColour &col, int width)
    {
        const wxColour ink = e.construction && col != wxColour(255, 170, 50) ? wxColour(70, 190, 190) : col;
        dc.SetPen(wxPen(ink, width, e.construction ? wxPENSTYLE_SHORT_DASH : wxPENSTYLE_SOLID));
        dc.SetBrush(*wxTRANSPARENT_BRUSH);
        if (e.type == CADTool::Circle && e.pts.size() >= 2)
        {
            const wxPoint c = to_screen(e.pts[0]);
            const double r = (e.pts[1] - e.pts[0]).norm() * m_zoom;
            dc.DrawCircle(c, std::max(1, int(std::lround(r))));
            return;
        }
        if (e.type == CADTool::Arc || e.type == CADTool::Bezier)
        {
            CADEntity draw = e;
            if (m_drawing && &e == &m_current)
            {
                if (draw.type == CADTool::Arc && draw.pts.size() == 1)
                    draw.pts.push_back(m_cursor);
                else if (draw.type == CADTool::Arc && draw.pts.size() == 2)
                    draw.pts.push_back(m_cursor);
                else if (draw.type == CADTool::Bezier && draw.pts.size() < 4)
                    while (draw.pts.size() < 4)
                        draw.pts.push_back(m_cursor);
            }
            if ((draw.type == CADTool::Arc && draw.pts.size() >= 3) ||
                (draw.type == CADTool::Bezier && draw.pts.size() >= 4))
            {
                const std::vector<Vec2d> samples = sample_entity(draw);
                for (size_t i = 1; i < samples.size(); ++i)
                    dc.DrawLine(to_screen(samples[i - 1]), to_screen(samples[i]));
                if (draw.type == CADTool::Bezier && draw.pts.size() >= 4)
                {
                    dc.SetPen(wxPen(ink, 1, wxPENSTYLE_SHORT_DASH));
                    dc.DrawLine(to_screen(draw.pts[0]), to_screen(draw.pts[1]));
                    dc.DrawLine(to_screen(draw.pts[2]), to_screen(draw.pts[3]));
                    dc.SetPen(wxPen(ink, width, e.construction ? wxPENSTYLE_SHORT_DASH : wxPENSTYLE_SOLID));
                }
            }
            else if (draw.pts.size() >= 2)
                dc.DrawLine(to_screen(draw.pts[0]), to_screen(draw.pts.back()));
            for (const Vec2d &p : draw.pts)
            {
                const wxPoint s = to_screen(p);
                dc.SetBrush(wxBrush(ink));
                dc.DrawCircle(s, 3);
            }
            return;
        }
        if (e.type == CADTool::Rect && e.pts.size() >= 2)
        {
            const wxPoint a = to_screen(e.pts[0]);
            const wxPoint b = to_screen(e.pts[1]);
            dc.DrawRectangle(wxRect(wxPoint(std::min(a.x, b.x), std::min(a.y, b.y)),
                                    wxPoint(std::max(a.x, b.x), std::max(a.y, b.y))));
            return;
        }
        for (size_t i = 1; i < e.pts.size(); ++i)
            dc.DrawLine(to_screen(e.pts[i - 1]), to_screen(e.pts[i]));
        if (e.closed && e.pts.size() >= 3)
            dc.DrawLine(to_screen(e.pts.back()), to_screen(e.pts.front()));
        for (const Vec2d &p : e.pts)
        {
            const wxPoint s = to_screen(p);
            dc.SetBrush(wxBrush(ink));
            dc.DrawCircle(s, 3);
        }
    };

    for (size_t i = 0; i < m_entities.size(); ++i)
        draw_entity(m_entities[i], m_selected_entities.count(int(i)) ? wxColour(255, 170, 50) : sketch_col(), 2);
    if (m_drawing)
        draw_entity(m_current, wxColour(80, 180, 255), 2);
    if (m_drawing && (m_current.type == CADTool::Polyline || m_current.type == CADTool::Line) && !m_current.pts.empty())
    {
        dc.SetPen(wxPen(wxColour(80, 180, 255), 2, wxPENSTYLE_SHORT_DASH));
        dc.DrawLine(to_screen(m_current.pts.back()), to_screen(m_cursor));
    }
}

void CADCanvas::click_at(const Vec2d &raw, bool shift, bool alt)
{
    const Vec2d mm = snap(raw, alt);
    m_cursor = mm;

    if (m_tool == CADTool::Select)
    {
        int vertex = -1;
        const int vert_ent = pick_vertex(raw, vertex);
        if (vert_ent >= 0 && vertex >= 0)
        {
            if (!shift)
            {
                m_selected_regions.clear();
                m_selected_entities.clear();
            }
            m_selected_entities.insert(vert_ent);
            push_undo();
            m_dragging = true;
            m_drag_entity = vert_ent;
            m_drag_vertex = vertex;
            Refresh();
            notify();
            return;
        }
        // Use the raw click so grid snap cannot pull an interior face click onto a curve.
        const int region = pick_region(raw);
        const int filled = region < 0 ? pick_closed_entity(raw) : -1;
        const int ent = (region < 0 && filled < 0) ? pick_entity(raw) : -1;
        if (!shift)
        {
            m_selected_regions.clear();
            m_selected_entities.clear();
        }
        if (region >= 0)
        {
            if (m_selected_regions.count(region))
                m_selected_regions.erase(region);
            else
                m_selected_regions.insert(region);
        }
        else if (filled >= 0)
        {
            if (m_selected_entities.count(filled))
                m_selected_entities.erase(filled);
            else
                m_selected_entities.insert(filled);
        }
        else if (ent >= 0)
        {
            if (m_selected_entities.count(ent))
                m_selected_entities.erase(ent);
            else
                m_selected_entities.insert(ent);
        }
        Refresh();
        notify();
        return;
    }

    const bool chain = m_tool == CADTool::Polyline || m_tool == CADTool::Line;
    const bool multi = m_tool == CADTool::Arc || m_tool == CADTool::Bezier;
    if (!m_drawing)
    {
        m_drawing = true;
        m_current = CADEntity{};
        m_current.type = m_tool;
        m_current.construction = m_construct_new;
        m_current.pts.push_back(mm);
        if (!chain && !multi)
            m_current.pts.push_back(mm);
        Refresh();
        notify();
        return;
    }

    if (chain)
    {
        if (!m_current.pts.empty() && (mm - m_current.pts.back()).squaredNorm() < 1e-8)
            return;
        const bool near_start = m_current.pts.size() >= 3 &&
                                ((raw - m_current.pts.front()).norm() * m_zoom < SNAP_PX ||
                                 (mm - m_current.pts.front()).norm() < 0.05);
        if (near_start)
        {
            m_current.closed = true;
            finish_current();
            return;
        }
        m_current.pts.push_back(mm);
        Refresh();
        notify();
        return;
    }

    if (multi)
    {
        m_current.pts.push_back(mm);
        const int need = m_tool == CADTool::Arc ? 3 : 4;
        if (int(m_current.pts.size()) >= need)
            finish_current();
        else
        {
            Refresh();
            notify();
        }
        return;
    }

    m_current.pts.back() = mm;
    finish_current();
}

void CADCanvas::end_drag()
{
    if (!m_dragging)
        return;
    m_dragging = false;
    m_drag_entity = -1;
    m_drag_vertex = -1;
    rebuild_regions();
    Refresh();
    commit_edit();
}

void CADCanvas::move_at(const Vec2d &raw, bool alt)
{
    m_cursor = snap(raw, alt);
    if (m_dragging && m_drag_entity >= 0 && size_t(m_drag_entity) < m_entities.size() &&
        m_drag_vertex >= 0 && size_t(m_drag_vertex) < m_entities[size_t(m_drag_entity)].pts.size())
    {
        m_entities[size_t(m_drag_entity)].pts[size_t(m_drag_vertex)] = m_cursor;
        Refresh();
        notify();
        return;
    }
    if (m_drawing && !m_current.pts.empty())
    {
        if (m_tool == CADTool::Polyline || m_tool == CADTool::Line)
        {
        }
        else if (m_tool == CADTool::Arc || m_tool == CADTool::Bezier)
        {
        }
        else if (m_current.pts.size() >= 2)
            m_current.pts.back() = m_cursor;
        else
            m_current.pts.push_back(m_cursor);
    }
    const int hover = pick_region(raw);
    if (hover != m_hover_region)
        m_hover_region = hover;
    Refresh();
    notify();
}

void CADCanvas::handle_key(wxKeyEvent &e) { on_key(e); }

void CADCanvas::on_left_down(wxMouseEvent &e)
{
    SetFocus();
    if (e.MiddleIsDown())
        return;
    click_at(to_mm(e.GetPosition()), e.ShiftDown(), e.AltDown());
}

void CADCanvas::on_left_up(wxMouseEvent &) {}

void CADCanvas::on_motion(wxMouseEvent &e)
{
    if (m_panning)
    {
        const wxPoint d = e.GetPosition() - m_pan_last;
        m_pan += d;
        m_pan_last = e.GetPosition();
        Refresh();
        notify();
        return;
    }
    move_at(to_mm(e.GetPosition()), e.AltDown());
}

void CADCanvas::on_wheel(wxMouseEvent &e)
{
    const wxPoint mouse = e.GetPosition();
    const Vec2d before = to_mm(mouse);
    const double factor = e.GetWheelRotation() > 0 ? 1.15 : 1. / 1.15;
    m_zoom = std::clamp(m_zoom * factor, 0.4, 80.0);
    const Vec2d after = to_mm(mouse);
    const wxSize sz = GetClientSize();
    m_pan.x += int(std::lround((after.x() - before.x()) * m_zoom));
    m_pan.y -= int(std::lround((after.y() - before.y()) * m_zoom));
    (void) sz;
    Refresh();
}

void CADCanvas::on_key(wxKeyEvent &e)
{
    if (e.GetKeyCode() == WXK_ESCAPE)
    {
        cancel_current();
        return;
    }
    if (e.GetKeyCode() == WXK_RETURN || e.GetKeyCode() == WXK_NUMPAD_ENTER)
    {
        if (m_drawing && (m_tool == CADTool::Polyline || m_tool == CADTool::Line))
        {
            if (m_current.pts.size() >= 3)
            {
                m_current.closed = true;
                finish_current();
            }
            else if (m_tool == CADTool::Line && m_current.pts.size() == 2)
                finish_current();
        }
        return;
    }
    if (e.GetKeyCode() == WXK_DELETE || e.GetKeyCode() == WXK_BACK)
    {
        delete_selection();
        return;
    }
    if (e.ControlDown() && (e.GetKeyCode() == 'Z' || e.GetKeyCode() == 'z'))
    {
        undo();
        return;
    }
    e.Skip();
}

void CADCanvas::on_size(wxSizeEvent &) { Refresh(); }

CADPanel::CADPanel(wxWindow *parent) : wxPanel(parent, wxID_ANY)
{
    SetBackgroundColour(UIColors::PanelBackground());

    m_canvas = new CADCanvas(this);
    m_canvas->Hide();
    m_canvas->changed = [this]()
    {
        update_status();
        update_preview();
        if (m_view)
            m_view->Refresh();
    };
    m_canvas->committed = [this]() { on_sketch_commit(); };
    m_view = new CADSolidView(this);
    m_view->set_sketch(m_canvas);
    m_view->selection_changed = [this]()
    {
        update_status();
        update_preview();
    };
    m_view->origin_plane_picked = [this](int plane) { sketch_on_origin(plane); };
    m_view->sculpt_prepare = [this]() { return prepare_sculpt(); };
    m_view->sculpt_commit = [this](const CADSculptStroke &stroke) { commit_sculpt(stroke); };

    auto *root = new wxBoxSizer(wxVERTICAL);
    auto *wb = new wxBoxSizer(wxHORIZONTAL);
    auto make_wb = [&](wxToggleButton *&btn, CADWorkbench which, const wxString &label)
    {
        btn = new wxToggleButton(this, wxID_ANY, label, wxDefaultPosition, wxSize(FromDIP(88), FromDIP(28)));
        style_tool_button(btn, which == CADWorkbench::Sketch);
        btn->SetValue(which == CADWorkbench::Sketch);
        btn->Bind(wxEVT_TOGGLEBUTTON, [this, which](wxCommandEvent &) { set_workbench(which); });
        wb->Add(btn, 0, wxLEFT | wxTOP | wxBOTTOM, FromDIP(6));
    };
    make_wb(m_wb_sketch, CADWorkbench::Sketch, _L("Sketch"));
    make_wb(m_wb_part, CADWorkbench::Part, _L("Part"));
    make_wb(m_wb_sculpt, CADWorkbench::Sculpt, _L("Sculpt"));
    auto *wb_hint = new wxStaticText(this, wxID_ANY, _L("  Workstation"));
    wb_hint->SetForegroundColour(UIColors::PanelForeground());
    wb->Add(wb_hint, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, FromDIP(8));
    root->Add(wb, 0, wxEXPAND);

    auto *body = new wxBoxSizer(wxHORIZONTAL);
    m_left_scroll = new ScrollablePanel(this);
    m_left_scroll->SetMinSize(wxSize(FromDIP(124), FromDIP(80)));
    m_left_scroll->SetBackgroundColour(UIColors::PanelBackground());
    wxWindow *left = m_left_scroll->GetContentPanel();
    left->SetBackgroundColour(UIColors::PanelBackground());
    auto *tools = new wxBoxSizer(wxVERTICAL);
    auto tag = [&](wxWindow *w, bool sketch, bool part, bool sculpt = false)
    {
        if (sketch)
            m_ui_sketch.push_back(w);
        if (part)
            m_ui_part.push_back(w);
        if (sculpt)
            m_ui_sculpt.push_back(w);
    };
    tools->AddSpacer(8);
    auto add_tool = [&](CADTool t, const wxString &label)
    {
        auto *btn = new wxToggleButton(left, wxID_ANY, label, wxDefaultPosition, wxSize(FromDIP(92), FromDIP(32)));
        style_tool_button(btn, t == CADTool::Select);
        btn->SetValue(t == CADTool::Select);
        btn->Bind(wxEVT_TOGGLEBUTTON, [this, t](wxCommandEvent &) { on_tool(t); });
        tools->Add(btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
        m_tools.emplace_back(t, btn);
        tag(btn, true, t == CADTool::Select);
    };
    add_tool(CADTool::Select, _L("Select"));
    add_tool(CADTool::Line, _L("Line"));
    add_tool(CADTool::Rect, _L("Rectangle"));
    add_tool(CADTool::Circle, _L("Circle"));
    add_tool(CADTool::Arc, _L("Arc"));
    add_tool(CADTool::Bezier, _L("Bezier"));
    add_tool(CADTool::Polyline, _L("Polyline"));

    auto *del = new wxButton(left, wxID_ANY, _L("Delete"));
    del->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->delete_selection(); });
    tools->Add(del, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(del, true, false);
    auto *undo = new wxButton(left, wxID_ANY, _L("Undo"));
    undo->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->undo(); });
    tools->Add(undo, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(undo, true, false);
    auto *clear = new wxButton(left, wxID_ANY, _L("Clear"));
    clear->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->clear_sketch(); });
    tools->Add(clear, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(clear, true, false);
    auto *grid_lbl = new wxStaticText(left, wxID_ANY, _L("Grid mm"));
    grid_lbl->SetForegroundColour(UIColors::PanelForeground());
    tools->Add(grid_lbl, 0, wxLEFT | wxRIGHT, FromDIP(6));
    tag(grid_lbl, true, false);
    auto *grid = new wxSpinCtrlDouble(left, wxID_ANY, "1.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.01,
                                      10.0, 1.0, 0.01);
    grid->SetDigits(2);
    grid->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &evt)
               {
                   if (m_canvas)
                       m_canvas->set_grid(static_cast<wxSpinCtrlDouble *>(evt.GetEventObject())->GetValue());
                   if (m_view)
                       m_view->Refresh();
               });
    tools->Add(grid, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(grid, true, false);
    auto *construct = new wxToggleButton(left, wxID_ANY, _L("Construct"));
    construct->Bind(wxEVT_TOGGLEBUTTON, [this, construct](wxCommandEvent &)
                    {
                        if (m_canvas)
                            m_canvas->set_construction_mode(construct->GetValue());
                    });
    tools->Add(construct, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(construct, true, false);
    auto *as_construct = new wxButton(left, wxID_ANY, _L("As construction"));
    as_construct->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
                       {
                           if (m_canvas)
                               m_canvas->toggle_construction_selected();
                       });
    tools->Add(as_construct, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(as_construct, true, false);
    auto *horiz = new wxButton(left, wxID_ANY, _L("Horizontal"));
    horiz->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
                {
                    if (m_canvas && !m_canvas->constrain_selected(true, false, false, 0))
                        show_error(this, _L("Select a line first."));
                });
    tools->Add(horiz, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(horiz, true, false);
    auto *vert = new wxButton(left, wxID_ANY, _L("Vertical"));
    vert->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
               {
                   if (m_canvas && !m_canvas->constrain_selected(false, true, false, 0))
                       show_error(this, _L("Select a line first."));
               });
    tools->Add(vert, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(vert, true, false);
    auto *len = new wxSpinCtrlDouble(left, wxID_ANY, "10.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.01,
                                     10000.0, 10.0, 0.1);
    len->SetDigits(3);
    tools->Add(len, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(len, true, false);
    auto *set_len = new wxButton(left, wxID_ANY, _L("Set length"));
    set_len->Bind(wxEVT_BUTTON, [this, len](wxCommandEvent &)
                  {
                      if (m_canvas && !m_canvas->constrain_selected(false, false, true, len->GetValue()))
                          show_error(this, _L("Select a line or circle first."));
                  });
    tools->Add(set_len, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(set_len, true, false);
    auto add_sculpt = [&](CADSculptTool t, const wxString &label)
    {
        auto *btn = new wxToggleButton(left, wxID_ANY, label, wxDefaultPosition, wxSize(FromDIP(92), FromDIP(32)));
        const bool on = t == CADSculptTool::Pull;
        style_tool_button(btn, on);
        btn->SetValue(on);
        btn->Bind(wxEVT_TOGGLEBUTTON, [this, t](wxCommandEvent &) { set_sculpt_tool(t); });
        if (t == CADSculptTool::Carve)
            btn->SetToolTip(_L("Push the surface inward, the opposite of Pull. Hold Shift to pull it back out."));
        tools->Add(btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
        m_sculpt_btns.emplace_back(t, btn);
        tag(btn, false, false, true);
    };
    add_sculpt(CADSculptTool::Pull, _L("Pull"));
    add_sculpt(CADSculptTool::Smooth, _L("Smooth"));
    add_sculpt(CADSculptTool::Inflate, _L("Inflate"));
    add_sculpt(CADSculptTool::Grab, _L("Grab"));
    add_sculpt(CADSculptTool::Flatten, _L("Flatten"));
    add_sculpt(CADSculptTool::Carve, _L("Carve"));
    auto *rad_lbl = new wxStaticText(left, wxID_ANY, _L("Radius mm"));
    rad_lbl->SetForegroundColour(UIColors::PanelForeground());
    tools->Add(rad_lbl, 0, wxLEFT | wxRIGHT, FromDIP(6));
    tag(rad_lbl, false, false, true);
    m_sculpt_radius = new wxSpinCtrlDouble(left, wxID_ANY, "4.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.2,
                                           80.0, 4.0, 0.2);
    m_sculpt_radius->SetDigits(2);
    m_sculpt_radius->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { sync_sculpt_brush(); });
    tools->Add(m_sculpt_radius, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(m_sculpt_radius, false, false, true);
    auto *str_lbl = new wxStaticText(left, wxID_ANY, _L("Strength"));
    str_lbl->SetForegroundColour(UIColors::PanelForeground());
    tools->Add(str_lbl, 0, wxLEFT | wxRIGHT, FromDIP(6));
    tag(str_lbl, false, false, true);
    m_sculpt_strength = new wxSpinCtrlDouble(left, wxID_ANY, "0.55", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS,
                                             0.05, 1.0, 0.55, 0.05);
    m_sculpt_strength->SetDigits(2);
    m_sculpt_strength->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { sync_sculpt_brush(); });
    tools->Add(m_sculpt_strength, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(m_sculpt_strength, false, false, true);
    auto *undo_stroke = new wxButton(left, wxID_ANY, _L("Undo stroke"));
    undo_stroke->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { undo_sculpt_stroke(); });
    tools->Add(undo_stroke, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(undo_stroke, false, false, true);
    auto *planes_lbl = new wxStaticText(left, wxID_ANY, _L("Origin planes"));
    planes_lbl->SetForegroundColour(UIColors::PanelForeground());
    tools->Add(planes_lbl, 0, wxLEFT | wxRIGHT | wxTOP, FromDIP(6));
    tag(planes_lbl, true, true, true);
    auto add_plane = [&](wxToggleButton *&btn, const wxString &label, bool on)
    {
        btn = new wxToggleButton(left, wxID_ANY, label, wxDefaultPosition, wxSize(FromDIP(92), FromDIP(28)));
        btn->SetValue(on);
        style_tool_button(btn, on);
        btn->Bind(wxEVT_TOGGLEBUTTON, [this, btn](wxCommandEvent &)
                  {
                      style_tool_button(btn, btn->GetValue());
                      sync_origin_planes();
                  });
        tools->Add(btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
        tag(btn, true, true, true);
    };
    add_plane(m_plane_xy, _L("XY"), true);
    add_plane(m_plane_xz, _L("XZ"), true);
    add_plane(m_plane_yz, _L("YZ"), true);
    add_plane(m_plane_work, _L("Workplane"), true);
    auto *wire = new wxToggleButton(left, wxID_ANY, _L("Wireframe"), wxDefaultPosition, wxSize(FromDIP(92), FromDIP(28)));
    wire->SetValue(true);
    style_tool_button(wire, true);
    wire->SetToolTip(_L("Draw edges on the solid. Turn this off while sculpting to see the surface."));
    wire->Bind(wxEVT_TOGGLEBUTTON, [this, wire](wxCommandEvent &)
               {
                   style_tool_button(wire, wire->GetValue());
                   if (m_view)
                       m_view->set_show_wireframe(wire->GetValue());
               });
    tools->Add(wire, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tag(wire, true, true, true);
    m_left_scroll->SetContentSizer(tools);

    m_right_scroll = new ScrollablePanel(this);
    m_right_scroll->SetMinSize(wxSize(FromDIP(220), FromDIP(80)));
    m_right_scroll->SetBackgroundColour(UIColors::PanelBackground());
    wxWindow *right_host = m_right_scroll->GetContentPanel();
    right_host->SetBackgroundColour(UIColors::PanelBackground());
    auto *right = new wxBoxSizer(wxVERTICAL);
    auto *title = new wxStaticText(right_host, wxID_ANY, _L("Solid"));
    wxFont f = title->GetFont();
    f.MakeBold();
    title->SetFont(f);
    title->SetForegroundColour(UIColors::PanelForeground());
    right->Add(title, 0, wxALL, FromDIP(8));
    tag(title, false, true, true);
    auto *sculpt_hint = new wxStaticText(
        right_host, wxID_ANY,
        _L("Start sculpt, then drag. Carve pushes in, the opposite of Pull. Shift or the eraser reverses Pull, Inflate, and Carve. Finish sculpt ends the step."));
    sculpt_hint->SetForegroundColour(UIColors::PanelForeground());
    sculpt_hint->Wrap(FromDIP(200));
    right->Add(sculpt_hint, 0, wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(sculpt_hint, false, false, true);
    auto *start_sketch_btn = new wxButton(right_host, wxID_ANY, _L("Start sketch"));
    start_sketch_btn->SetToolTip(_L("Select a face on the part first. With no part yet, an origin plane is enough."));
    start_sketch_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { start_sketch(); });
    right->Add(start_sketch_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(start_sketch_btn, true, true, false);
    auto *finish_sketch_btn = new wxButton(right_host, wxID_ANY, _L("Finish sketch"));
    finish_sketch_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { finish_sketch(); });
    right->Add(finish_sketch_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(finish_sketch_btn, true, false, false);
    auto *start_sculpt_btn = new wxButton(right_host, wxID_ANY, _L("Start sculpt"));
    start_sculpt_btn->SetToolTip(_L("Begin a Sculpt step on the current solid. Carve pushes the surface inward."));
    start_sculpt_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { start_sculpt(); });
    right->Add(start_sculpt_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(start_sculpt_btn, false, true, true);
    auto *finish_sculpt_btn = new wxButton(right_host, wxID_ANY, _L("Finish sculpt"));
    finish_sculpt_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { finish_sculpt(); });
    right->Add(finish_sculpt_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(finish_sculpt_btn, false, false, true);
    auto *hint = new wxStaticText(
        right_host, wxID_ANY,
        _L("Sketch on the workplane in the 3D view. Click a part face to sketch on it. Click an origin plane to sketch there. Click a sketch in History to edit it; the part rebuilds."));
    hint->Wrap(FromDIP(196));
    hint->SetForegroundColour(UIColors::PanelForeground());
    right->Add(hint, 0, wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(hint, true, true);
    m_from_lbl = new wxStaticText(right_host, wxID_ANY, _L("From Z (mm)"));
    m_from_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(m_from_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    tag(m_from_lbl, false, true);
    m_from_z = new wxSpinCtrlDouble(right_host, wxID_ANY, "0.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.0,
                                    10000.0, 0.0, 0.5);
    m_from_z->SetDigits(2);
    m_from_z->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { update_preview(); });
    right->Add(m_from_z, 0, wxEXPAND | wxALL, FromDIP(8));
    tag(m_from_z, false, true);
    auto *depth_lbl = new wxStaticText(right_host, wxID_ANY, _L("Depth / radius (mm)"));
    depth_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(depth_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    tag(depth_lbl, false, true);
    m_depth = new wxSpinCtrlDouble(right_host, wxID_ANY, "10.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.1,
                                   1000.0, 10.0, 0.5);
    m_depth->SetDigits(2);
    m_depth->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { update_preview(); });
    right->Add(m_depth, 0, wxEXPAND | wxALL, FromDIP(8));
    tag(m_depth, false, true);
    auto *on_face = new wxButton(right_host, wxID_ANY, _L("Sketch on face"));
    on_face->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { sketch_on_face(); });
    right->Add(on_face, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(on_face, true, true);
    auto *on_bed = new wxButton(right_host, wxID_ANY, _L("Sketch on bed"));
    on_bed->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
                 {
                     if (m_view && m_view->face_count() > 0)
                     {
                         show_error(this, _L("Select a face, then Start sketch."));
                         return;
                     }
                     arm_bed_plane();
                     look_at_sketch();
                 });
    right->Add(on_bed, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(on_bed, true, true);
    auto *look = new wxButton(right_host, wxID_ANY, _L("Look At Sketch"));
    look->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { look_at_sketch(); });
    right->Add(look, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(look, true, false);
    m_extrude = new wxButton(right_host, wxID_ANY, _L("Extrude"));
    m_extrude->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { extrude(); });
    right->Add(m_extrude, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(m_extrude, false, true);
    auto *preview_lbl = new wxStaticText(right_host, wxID_ANY, _L("Preview"));
    preview_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(preview_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    tag(preview_lbl, false, true);
    auto *preview = new wxChoice(right_host, wxID_ANY);
    preview->Append(_L("Extrude"));
    preview->Append(_L("Cut"));
    preview->Append(_L("Off"));
    preview->SetSelection(0);
    preview->Bind(wxEVT_CHOICE, [this](wxCommandEvent &evt)
                  {
                      const int which = evt.GetInt();
                      m_preview_mode = which == 1 ? CADPreview::Cut : which == 2 ? CADPreview::Off : CADPreview::Extrude;
                      m_preview_sig = 0;
                      update_preview();
                  });
    right->Add(preview, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(preview, false, true);
    auto *cut = new wxButton(right_host, wxID_ANY, _L("Cut"));
    cut->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { apply_feature(true); });
    right->Add(cut, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(cut, false, true);
    auto *fillet = new wxButton(right_host, wxID_ANY, _L("Fillet edges"));
    fillet->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { apply_blend(false); });
    right->Add(fillet, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(fillet, false, true);
    auto *chamfer = new wxButton(right_host, wxID_ANY, _L("Chamfer edges"));
    chamfer->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { apply_blend(true); });
    right->Add(chamfer, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(chamfer, false, true);
    auto *fresh = new wxButton(right_host, wxID_ANY, _L("New part"));
    fresh->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { reset_part(); });
    right->Add(fresh, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(fresh, false, true, true);
    auto *save_btn = new wxButton(right_host, wxID_ANY, _L("Save CAD…"));
    save_btn->SetToolTip(_L("Save sketches and the feature history as a .pcad file. The 3MF project still stores the mesh used for slicing."));
    save_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { save_cad(); });
    right->Add(save_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(save_btn, true, true, true);
    auto *open_btn = new wxButton(right_host, wxID_ANY, _L("Open CAD…"));
    open_btn->SetToolTip(_L("Open a .pcad file and rebuild the solid from its sketches and history."));
    open_btn->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { open_cad(); });
    right->Add(open_btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(open_btn, true, true, true);
    auto *hist_lbl = new wxStaticText(right_host, wxID_ANY, _L("History"));
    hist_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(hist_lbl, 0, wxLEFT | wxRIGHT | wxTOP, FromDIP(8));
    tag(hist_lbl, false, true, true);
    m_history = new wxListBox(right_host, wxID_ANY);
    m_history->SetMinSize(wxSize(FromDIP(180), FromDIP(160)));
    m_history->Bind(wxEVT_LISTBOX, [this](wxCommandEvent &) { on_history_pick(); });
    right->Add(m_history, 0, wxEXPAND | wxALL, FromDIP(8));
    tag(m_history, false, true, true);
    m_hide_feat = new wxButton(right_host, wxID_ANY, _L("Hide feature"));
    m_hide_feat->SetToolTip(_L("Hide the selected history step. A hidden sketch stays out of the view. A hidden solid step is left out of the part until you show it again."));
    m_hide_feat->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { toggle_feature_hidden(); });
    right->Add(m_hide_feat, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(m_hide_feat, false, true, true);
    auto *update_depth = new wxButton(right_host, wxID_ANY, _L("Update depth"));
    update_depth->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { update_feature_depth(); });
    right->Add(update_depth, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(update_depth, false, true);
    auto *del_feat = new wxButton(right_host, wxID_ANY, _L("Delete feature"));
    del_feat->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { delete_feature(); });
    right->Add(del_feat, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    tag(del_feat, false, true, true);
    m_right_scroll->SetContentSizer(right);

    body->Add(m_left_scroll, 0, wxEXPAND);
    body->Add(m_view, 1, wxEXPAND);
    body->Add(m_right_scroll, 0, wxEXPAND);
    root->Add(body, 1, wxEXPAND);
    m_status = new wxStaticText(this, wxID_ANY, "");
    m_status->SetForegroundColour(UIColors::PanelForeground());
    root->Add(m_status, 0, wxEXPAND | wxALL, FromDIP(6));
    SetSizer(root);
    arm_bed_plane();
    set_workbench(CADWorkbench::Part);
    update_status();
}

void CADPanel::style_tool_button(wxToggleButton *btn, bool selected)
{
    btn->SetBackgroundColour(selected ? UIColors::TabBackgroundSelected() : UIColors::TabBackgroundNormal());
    btn->SetForegroundColour(selected ? UIColors::TabTextSelected() : UIColors::TabTextNormal());
}

void CADPanel::set_workbench(CADWorkbench wb)
{
    if (wb != m_workbench)
    {
        if (m_workbench == CADWorkbench::Sketch && m_sketch_live)
        {
            save_active_sketch();
            m_sketch_live = false;
            if (m_view)
                m_view->set_sketch_live(false);
        }
        if (m_workbench == CADWorkbench::Sculpt && m_sculpt_live)
        {
            m_sculpt_live = false;
            if (m_view)
                m_view->set_sculpting(false);
        }
    }
    m_workbench = wb;
    apply_workbench();
}

void CADPanel::apply_workbench()
{
    const bool sketch = m_workbench == CADWorkbench::Sketch;
    const bool part = m_workbench == CADWorkbench::Part;
    const bool sculpt = m_workbench == CADWorkbench::Sculpt;
    auto mark = [&](wxToggleButton *btn, bool on)
    {
        if (!btn)
            return;
        btn->SetValue(on);
        style_tool_button(btn, on);
    };
    mark(m_wb_sketch, sketch);
    mark(m_wb_part, part);
    mark(m_wb_sculpt, sculpt);
    for (wxWindow *w : m_ui_sketch)
        if (w)
            w->Show(false);
    for (wxWindow *w : m_ui_part)
        if (w)
            w->Show(false);
    for (wxWindow *w : m_ui_sculpt)
        if (w)
            w->Show(false);
    const std::vector<wxWindow *> &active = sketch ? m_ui_sketch : sculpt ? m_ui_sculpt : m_ui_part;
    for (wxWindow *w : active)
        if (w)
            w->Show(true);
    if (m_view)
    {
        m_view->set_edge_select(part);
        m_view->set_sculpting(sculpt && m_sculpt_live);
        m_view->set_sketch_live(sketch && m_sketch_live);
    }
    sync_sculpt_brush();
    if (m_left_scroll)
    {
        m_left_scroll->GetContentPanel()->Layout();
        m_left_scroll->UpdateScrollbar();
    }
    if (m_right_scroll)
    {
        m_right_scroll->GetContentPanel()->Layout();
        m_right_scroll->UpdateScrollbar();
    }
    Layout();
    sync_sketch_draw();
}

void CADPanel::sync_origin_planes()
{
    if (!m_view)
        return;
    m_view->set_origin_planes(m_plane_xy && m_plane_xy->GetValue(), m_plane_xz && m_plane_xz->GetValue(),
                              m_plane_yz && m_plane_yz->GetValue());
    m_view->set_show_workplane(!m_plane_work || m_plane_work->GetValue());
}

void CADPanel::set_sculpt_tool(CADSculptTool tool)
{
    m_sculpt_tool = tool;
    for (auto &[which, btn] : m_sculpt_btns)
    {
        const bool on = which == tool;
        if (btn)
        {
            btn->SetValue(on);
            style_tool_button(btn, on);
        }
    }
    sync_sculpt_brush();
}

void CADPanel::sync_sculpt_brush()
{
    if (!m_view)
        return;
    const double radius = m_sculpt_radius ? m_sculpt_radius->GetValue() : 4.0;
    const double strength = m_sculpt_strength ? m_sculpt_strength->GetValue() : 0.55;
    m_view->set_sculpt_brush(m_sculpt_tool, radius, strength);
}

bool CADPanel::prepare_sculpt()
{
    if (m_tip >= 0 && size_t(m_tip) < m_features.size() && m_features[size_t(m_tip)].kind == CADFeatureKind::Sculpt)
        return true;
    indexed_triangle_set shown;
    wxString error;
    if (!replay(m_tip, shown, error) || shown.empty())
    {
        show_error(this, _L("Extrude a part before sculpting it."));
        return false;
    }
    CADFeature feature;
    feature.kind = CADFeatureKind::Sculpt;
    feature.name = _L("Sculpt");
    feature.sculpt_edge = sculpt_edge_for(shown);
    const int saved_tip = m_tip;
    const int at = std::clamp(m_tip + 1, 0, int(m_features.size()));
    m_features.insert(m_features.begin() + at, std::move(feature));
    m_tip = at;
    if (!rebuild_part(&error))
    {
        m_features.erase(m_features.begin() + at);
        m_tip = saved_tip;
        show_error(this, error);
        refresh_history();
        return false;
    }
    refresh_history();
    return true;
}

void CADPanel::commit_sculpt(const CADSculptStroke &stroke)
{
    if (stroke.samples.empty())
        return;
    if (m_tip < 0 || size_t(m_tip) >= m_features.size() || m_features[size_t(m_tip)].kind != CADFeatureKind::Sculpt)
    {
        if (!prepare_sculpt())
            return;
    }
    if (m_tip < 0 || size_t(m_tip) >= m_features.size() || m_features[size_t(m_tip)].kind != CADFeatureKind::Sculpt)
        return;
    m_features[size_t(m_tip)].strokes.push_back(stroke);
    wxString error;
    if (!rebuild_part(&error))
    {
        m_features[size_t(m_tip)].strokes.pop_back();
        show_error(this, error);
        indexed_triangle_set shown;
        wxString ignore;
        if (m_view && replay(m_tip, shown, ignore))
            m_view->set_mesh(shown);
    }
    refresh_history();
    update_status();
}

void CADPanel::undo_sculpt_stroke()
{
    if (m_tip < 0 || size_t(m_tip) >= m_features.size() || m_features[size_t(m_tip)].kind != CADFeatureKind::Sculpt ||
        m_features[size_t(m_tip)].strokes.empty())
    {
        show_error(this, _L("The current history step has no sculpt stroke to undo."));
        return;
    }
    m_features[size_t(m_tip)].strokes.pop_back();
    wxString error;
    if (!rebuild_part(&error))
        show_error(this, error);
    refresh_history();
    update_status();
}

void CADPanel::arm_bed_plane()
{
    m_on_face = false;
    m_plane_armed = true;
    m_plane_origin = Vec3d::Zero();
    m_plane_x = Vec3d::UnitX();
    m_plane_y = Vec3d::UnitY();
    m_plane_n = Vec3d::UnitZ();
    if (m_canvas)
        m_canvas->set_reference({});
    if (m_from_lbl)
        m_from_lbl->SetLabel(_L("From Z (mm)"));
    sync_workplane();
}

void CADPanel::start_sketch()
{
    const int faces = m_view ? m_view->face_count() : 0;
    const int face = m_view ? m_view->selected_face() : -1;
    if (face >= 0)
    {
        sketch_on_face();
        if (m_workbench == CADWorkbench::Sketch && m_active_sketch > 0)
        {
            m_sketch_live = true;
            if (m_view)
                m_view->set_sketch_live(true);
            sync_sketch_draw();
            update_status();
        }
        return;
    }
    if (m_tip >= 0 && size_t(m_tip) < m_features.size() && m_features[size_t(m_tip)].kind == CADFeatureKind::Sketch)
    {
        m_sketch_live = true;
        open_sketch(m_features[size_t(m_tip)].sketch_id);
        set_workbench(CADWorkbench::Sketch);
        look_at_sketch();
        update_status();
        return;
    }
    if (faces > 0)
    {
        show_error(this, _L("Select a face, then Start sketch."));
        return;
    }
    if (!m_plane_armed)
        arm_bed_plane();
    m_sketch_live = true;
    set_workbench(CADWorkbench::Sketch);
    ensure_sketch();
    look_at_sketch();
    update_status();
}

void CADPanel::finish_sketch()
{
    save_active_sketch();
    m_sketch_live = false;
    if (m_view)
        m_view->set_sketch_live(false);
    if (m_workbench == CADWorkbench::Sketch)
        set_workbench(CADWorkbench::Part);
    sync_sketch_draw();
    update_status();
}

void CADPanel::start_sculpt()
{
    if (!prepare_sculpt())
        return;
    m_sculpt_live = true;
    set_workbench(CADWorkbench::Sculpt);
    update_status();
}

void CADPanel::finish_sculpt()
{
    m_sculpt_live = false;
    if (m_view)
        m_view->set_sculpting(false);
    if (m_workbench == CADWorkbench::Sculpt)
        set_workbench(CADWorkbench::Part);
    update_status();
}

void CADPanel::sketch_on_origin(int plane)
{
    if (m_sketch_live)
        return;
    if (plane == 2)
    {
        m_on_face = false;
        m_plane_origin = Vec3d::Zero();
        m_plane_x = Vec3d::UnitX();
        m_plane_y = Vec3d::UnitZ();
        m_plane_n = -Vec3d::UnitY();
        m_plane_armed = true;
        if (m_canvas)
            m_canvas->set_reference({});
        sync_workplane();
    }
    else if (plane == 3)
    {
        m_on_face = false;
        m_plane_origin = Vec3d::Zero();
        m_plane_x = Vec3d::UnitY();
        m_plane_y = Vec3d::UnitZ();
        m_plane_n = Vec3d::UnitX();
        m_plane_armed = true;
        if (m_canvas)
            m_canvas->set_reference({});
        sync_workplane();
    }
    else
        arm_bed_plane();
    look_at_sketch();
    update_status();
}

void CADPanel::on_tool(CADTool tool)
{
    set_tool(tool);
}

void CADPanel::set_tool(CADTool tool)
{
    m_canvas->set_tool(tool);
    if (m_view)
        m_view->Refresh();
    for (auto &[t, btn] : m_tools)
    {
        const bool on = t == tool;
        btn->SetValue(on);
        style_tool_button(btn, on);
        btn->Refresh();
    }
    update_status();
}

void CADPanel::update_status()
{
    if (!m_status || !m_canvas)
        return;
    wxString text = m_canvas->status_text();
    text += wxString::Format(_L("   Sketch: %s"), sketch_label());
    if (m_workbench == CADWorkbench::Sketch && m_sketch_live)
        text += m_on_face ? _L("   Drawing on the selected face. Finish sketch when you are done.")
                          : _L("   Drawing. Finish sketch when you are done.");
    else if (m_workbench == CADWorkbench::Sketch)
        text += m_view && m_view->face_count() > 0 ? _L("   Select a face, then Start sketch.")
                                                   : _L("   Click an origin plane, then Start sketch.");
    else if (m_workbench == CADWorkbench::Sculpt && m_sculpt_live)
        text += _L("   Drag to sculpt. Carve pushes the surface inward. Finish sculpt ends the step.");
    else if (m_workbench == CADWorkbench::Sculpt)
        text += _L("   Start sculpt to begin. Carve pushes the surface inward.");
    else if (m_view && !m_view->picked_edge_ids().empty())
        text += wxString::Format(_L("   %zu edge(s) selected. Shift-click to add."), m_view->picked_edge_ids().size());
    else if (m_workbench == CADWorkbench::Part)
        text += _L("   Select a face and Start sketch, or Start sculpt. Click an edge to fillet or chamfer.");
    else if (m_view && m_view->picked_faces().size() > 1)
        text += wxString::Format(_L("   %zu faces selected."), m_view->picked_faces().size());
    else if (m_view && m_view->selected_face() >= 0)
        text += _L("   Face selected.");
    m_status->SetLabel(text);
}

wxString CADPanel::sketch_label() const
{
    if (const CADSketch *sketch = find_sketch(m_active_sketch))
        return sketch->name;
    return _L("Sketch");
}

CADSketch *CADPanel::find_sketch(int id)
{
    for (CADSketch &sketch : m_sketches)
        if (sketch.id == id)
            return &sketch;
    return nullptr;
}

const CADSketch *CADPanel::find_sketch(int id) const
{
    for (const CADSketch &sketch : m_sketches)
        if (sketch.id == id)
            return &sketch;
    return nullptr;
}

void CADPanel::save_active_sketch()
{
    if (!m_canvas || m_active_sketch <= 0)
        return;
    if (CADSketch *sketch = find_sketch(m_active_sketch))
        m_canvas->store_document(sketch->entities, sketch->undo);
}

void CADPanel::open_sketch(int id)
{
    CADSketch *sketch = find_sketch(id);
    if (!sketch || !m_canvas)
        return;
    if (id == m_active_sketch)
        return;
    save_active_sketch();
    m_active_sketch = id;
    m_plane_origin = sketch->origin;
    m_plane_x = sketch->axis_x;
    m_plane_y = sketch->axis_y;
    m_plane_n = sketch->normal;
    m_on_face = sketch->on_face;
    if (m_from_lbl)
        m_from_lbl->SetLabel(m_on_face ? _L("Offset along face (mm)") : _L("From Z (mm)"));
    m_canvas->load_document(sketch->entities, sketch->undo);
    m_canvas->set_reference(sketch->reference);
    sync_workplane();
}

int CADPanel::find_sketch_on_plane() const
{
    int best = 0;
    double best_d = 1e9;
    for (const CADSketch &sketch : m_sketches)
    {
        if (sketch.normal.dot(m_plane_n) < 0.999)
            continue;
        if (std::abs((sketch.origin - m_plane_origin).dot(m_plane_n)) > 0.3)
            continue;
        const double d = (sketch.origin - m_plane_origin).norm();
        if (d < best_d)
        {
            best_d = d;
            best = sketch.id;
        }
    }
    return best_d > 15.0 ? 0 : best;
}

int CADPanel::make_sketch(const wxString &name)
{
    CADSketch sketch;
    sketch.id = ++m_next_sketch;
    if (!name.empty())
        sketch.name = name;
    else if (m_next_sketch == 1)
        sketch.name = "Sketch";
    else
        sketch.name = wxString::Format("Sketch%03d", m_next_sketch - 1);
    sketch.origin = m_plane_origin;
    sketch.axis_x = m_plane_x;
    sketch.axis_y = m_plane_y;
    sketch.normal = m_plane_n;
    sketch.on_face = m_on_face;
    if (m_canvas)
        sketch.reference = m_canvas->reference();
    m_sketches.push_back(std::move(sketch));
    CADFeature node;
    node.kind = CADFeatureKind::Sketch;
    node.sketch_id = m_sketches.back().id;
    node.name = m_sketches.back().name;
    const int at = std::clamp(m_tip + 1, 0, int(m_features.size()));
    m_features.insert(m_features.begin() + at, std::move(node));
    m_tip = at;
    return m_sketches.back().id;
}

int CADPanel::ensure_sketch()
{
    save_active_sketch();
    int id = find_sketch_on_plane();
    if (id <= 0)
        id = make_sketch("");
    open_sketch(id);
    refresh_history();
    return id;
}

void CADPanel::sync_workplane()
{
    if (m_view)
        m_view->set_workplane(m_plane_origin, m_plane_x, m_plane_y, m_plane_n);
}

void CADPanel::look_at_sketch()
{
    sync_workplane();
    if (m_view)
        m_view->look_at_workplane();
}

void CADPanel::sketch_on_bed()
{
    m_on_face = false;
    m_plane_origin = Vec3d::Zero();
    m_plane_x = Vec3d::UnitX();
    m_plane_y = Vec3d::UnitY();
    m_plane_n = Vec3d::UnitZ();
    if (m_canvas)
        m_canvas->set_reference({});
    ensure_sketch();
    look_at_sketch();
    update_status();
}

void CADPanel::sketch_on_face()
{
    if (!m_view || m_view->selected_face() < 0)
    {
        show_error(this, _L("Select a face in the 3D view first."));
        return;
    }
    Vec3d origin, axis_x, axis_y, normal;
    ExPolygons outline;
    if (!m_view->face_frame(m_view->selected_face(), origin, axis_x, axis_y, normal, outline))
    {
        show_error(this, _L("Select a face in the 3D view first."));
        return;
    }
    m_on_face = true;
    m_plane_origin = origin;
    m_plane_x = axis_x;
    m_plane_y = axis_y;
    m_plane_n = normal;
    if (m_from_z)
        m_from_z->SetValue(0.0);
    if (m_canvas)
        m_canvas->set_reference(outline);
    if (m_view)
        m_view->clear_picks();
    ensure_sketch();
    if (CADSketch *sketch = find_sketch(m_active_sketch))
    {
        sketch->on_face = true;
        sketch->origin = m_plane_origin;
        sketch->axis_x = m_plane_x;
        sketch->axis_y = m_plane_y;
        sketch->normal = m_plane_n;
        sketch->reference = outline;
    }
    look_at_sketch();
    set_workbench(CADWorkbench::Sketch);
    update_status();
}

void CADPanel::reset_part()
{
    m_has_part = false;
    m_part.clear();
    m_anchor = Vec3d::Zero();
    if (m_from_z)
        m_from_z->SetValue(0.0);
    m_features.clear();
    m_sketches.clear();
    m_active_sketch = 0;
    m_tip = -1;
    m_next_sketch = 0;
    m_preview_sig = 0;
    if (m_view)
        m_view->clear();
    m_sketch_live = false;
    m_sculpt_live = false;
    arm_bed_plane();
    set_workbench(CADWorkbench::Part);
    update_preview();
}

void CADPanel::on_sketch_commit()
{
    save_active_sketch();
    bool used = false;
    for (const CADFeature &feature : m_features)
    {
        if (feature.kind != CADFeatureKind::Sketch && feature.sketch_id == m_active_sketch)
            used = true;
    }
    if (used)
    {
        wxString error;
        if (!rebuild_part(&error))
            show_error(this, error);
    }
    refresh_history();
    m_preview_sig = 0;
    update_preview();
    update_status();
}

void CADPanel::on_history_pick()
{
    if (m_history_guard || !m_history)
        return;
    const int index = m_history->GetSelection();
    if (index < 0 || size_t(index) >= m_features.size())
        return;
    const CADFeature &feature = m_features[size_t(index)];
    // Refreshing the list re-selects the tip. A second click on that same row
    // while its sketch is already open does not roll the model again.
    if (index == m_tip && feature.sketch_id == m_active_sketch)
    {
        if (feature.kind == CADFeatureKind::Sketch)
            set_workbench(CADWorkbench::Sketch);
        look_at_sketch();
        return;
    }
    save_active_sketch();
    m_tip = index;
    if (feature.kind != CADFeatureKind::Sketch)
    {
        if (m_depth)
            m_depth->SetValue(feature.depth);
        if (m_from_z)
            m_from_z->SetValue(feature.z0);
    }
    if (feature.kind == CADFeatureKind::Sketch)
    {
        if (m_view)
            m_view->clear_picks();
        set_workbench(CADWorkbench::Sketch);
    }
    else if (feature.kind == CADFeatureKind::Sculpt)
        set_workbench(CADWorkbench::Sculpt);
    open_sketch(feature.sketch_id);
    look_at_sketch();
    wxString error;
    if (!rebuild_part(&error))
        show_error(this, error);
    refresh_history();
    m_preview_sig = 0;
    update_preview();
    update_status();
}

void CADPanel::extrude() { apply_feature(false); }

ModelObject *CADPanel::find_part() const
{
    if (!m_has_part)
        return nullptr;
    Plater *plater = wxGetApp().plater();
    if (!plater)
        return nullptr;
    for (ModelObject *obj : plater->model().objects)
        if (obj && obj->id() == m_part_id)
            return obj;
    return nullptr;
}

void CADPanel::publish_part()
{
    Plater *plater = wxGetApp().plater();
    ObjectList *list = wxGetApp().obj_list();
    if (!plater || !list || m_part.empty())
    {
        show_error(this, _L("Could not add the solid to the platter."));
        return;
    }
    TriangleMesh mesh(m_part);
    if (!m_has_part || find_part() == nullptr)
    {
        m_anchor = mesh.bounding_box().center();
        list->load_mesh_object(mesh, _u8L("Sketch"));
        if (!plater->model().objects.empty())
        {
            m_part_id = plater->model().objects.back()->id();
            m_has_part = true;
        }
    }
    else if (ModelObject *obj = find_part())
    {
        mesh.translate((-m_anchor).cast<float>());
        ModelVolume *vol = nullptr;
        for (ModelVolume *v : obj->volumes)
            if (v && v->is_model_part())
            {
                vol = v;
                break;
            }
        if (!vol)
        {
            show_error(this, _L("Could not update the solid on the platter."));
            return;
        }
        vol->set_mesh(std::move(mesh));
        vol->calculate_convex_hull();
        vol->set_new_unique_id();
        obj->invalidate_bounding_box();
        plater->changed_object(*obj);
    }
}

indexed_triangle_set feature_prism(const CADSketch &sketch, const CADFeature &feature, const ExPolygons &profile, bool overlap)
{
    const bool cut = feature.kind == CADFeatureKind::Cut;
    const Vec3d n = sketch.normal.squaredNorm() > 1e-12 ? sketch.normal.normalized() : Vec3d::UnitZ();
    const double extra = (cut || overlap) ? 0.05 : 0.0;
    const double depth = std::max(0.05, feature.depth);
    // Sweep along the plane normal so the prism stays a right-handed solid.
    // A cut occupies Depth below the face, plus a hair through the face for the boolean.
    const Vec3d start = cut ? Vec3d(sketch.origin + n * (feature.z0 - depth))
                            : Vec3d(sketch.origin + n * feature.z0 - n * extra);
    return extrude_profile(profile, start, sketch.axis_x, sketch.axis_y, n, depth + extra);
}

wxString CADPanel::history_row(size_t index) const
{
    const CADFeature &feature = m_features[index];
    const CADSketch *sketch = find_sketch(feature.sketch_id);
    const wxString name = sketch ? sketch->name : feature.name;
    wxString row = int(index) == m_tip ? "> " : int(index) > m_tip ? "· " : "  ";
    if (feature.hidden)
        row += "hidden  ";
    if (feature.kind == CADFeatureKind::Sculpt)
    {
        row += wxString::Format(_L("    Sculpt  %zu"), feature.strokes.size());
        return row;
    }
    if (feature.kind == CADFeatureKind::Sketch)
        row += name;
    else
    {
        wxString op = _L("Extrude");
        if (feature.kind == CADFeatureKind::Cut)
            op = _L("Cut");
        else if (feature.kind == CADFeatureKind::Fillet)
            op = _L("Fillet");
        else if (feature.kind == CADFeatureKind::Chamfer)
            op = _L("Chamfer");
        row += "    " + op + wxString::Format("  %.2f mm  ", feature.depth) + name;
    }
    return row;
}

void CADPanel::refresh_history()
{
    if (!m_history)
        return;
    const int sel = m_tip >= 0 && m_tip < int(m_features.size()) ? m_tip : wxNOT_FOUND;
    m_history_guard = true;
    m_history->Freeze();
    m_history->Clear();
    for (size_t i = 0; i < m_features.size(); ++i)
        m_history->Append(history_row(i));
    if (sel != wxNOT_FOUND)
        m_history->SetSelection(sel);
    m_history->Thaw();
    m_history_guard = false;
    sync_hide_button();
    sync_sketch_draw();
}

void CADPanel::sync_hide_button()
{
    if (!m_hide_feat || !m_history)
        return;
    const int sel = m_history->GetSelection();
    const bool hidden = sel >= 0 && size_t(sel) < m_features.size() && m_features[size_t(sel)].hidden;
    m_hide_feat->SetLabel(hidden ? _L("Show feature") : _L("Hide feature"));
}

void CADPanel::sync_sketch_draw()
{
    if (!m_view)
        return;
    bool draw = true;
    if (!m_sketch_live)
    {
        for (const CADFeature &feature : m_features)
        {
            if (feature.kind == CADFeatureKind::Sketch && feature.sketch_id == m_active_sketch)
            {
                draw = !feature.hidden;
                break;
            }
        }
    }
    m_view->set_draw_sketch(draw);
}

void CADPanel::toggle_feature_hidden()
{
    if (!m_history)
        return;
    const int index = m_history->GetSelection();
    if (index < 0 || size_t(index) >= m_features.size())
    {
        show_error(this, _L("Select a history feature first."));
        return;
    }
    CADFeature &feature = m_features[size_t(index)];
    feature.hidden = !feature.hidden;
    if (feature.kind != CADFeatureKind::Sketch)
    {
        wxString err;
        if (!rebuild_part(&err))
        {
            feature.hidden = !feature.hidden;
            show_error(this, err);
            return;
        }
    }
    refresh_history();
    update_status();
}

void CADPanel::forget_platter_object()
{
    if (!m_has_part)
        return;
    Plater *plater = wxGetApp().plater();
    ObjectList *list = wxGetApp().obj_list();
    if (plater && list)
    {
        auto &objects = plater->model().objects;
        for (int i = int(objects.size()) - 1; i >= 0; --i)
            if (objects[size_t(i)] && objects[size_t(i)]->id() == m_part_id)
            {
                list->del_object(i);
                break;
            }
    }
    m_has_part = false;
}

bool CADPanel::replay(int tip, indexed_triangle_set &out, wxString &error)
{
    out.clear();
    if (tip < 0 || !m_canvas)
        return true;
    const int last = std::min(tip, int(m_features.size()) - 1);
    for (int i = 0; i <= last; ++i)
    {
        const CADFeature &feature = m_features[size_t(i)];
        if (feature.kind == CADFeatureKind::Sketch || feature.hidden)
            continue;
        if (feature.kind == CADFeatureKind::Sculpt)
        {
            if (out.empty())
            {
                error = _L("Extrude a part before sculpting it.");
                return false;
            }
            if (feature.sculpt_edge > 0.05)
            {
                const float edge = float(std::clamp(feature.sculpt_edge, 0.2, 8.0));
                indexed_triangle_set dense = its_subdivide(out, edge);
                if (!dense.indices.empty())
                    out = std::move(dense);
            }
            for (const CADSculptStroke &stroke : feature.strokes)
                apply_sculpt_stroke(out, stroke);
            continue;
        }
        if (feature.kind == CADFeatureKind::Fillet || feature.kind == CADFeatureKind::Chamfer)
        {
            if (out.empty())
            {
                error = _L("Extrude a part before adding a fillet or chamfer.");
                return false;
            }
            if (feature.edges.empty())
            {
                error = _L("That fillet has no edges.");
                return false;
            }
            if (!m_view)
            {
                error = _L("The 3D view is missing.");
                return false;
            }
            const bool chamfer = feature.kind == CADFeatureKind::Chamfer;
            const double radius = std::max(0.05, feature.depth);
            // Resolve every edge on the part before cutting. Cutting one edge
            // shortens the next, and the old per-edge lookup then missed the corner.
            m_view->set_mesh(out);
            std::vector<std::pair<Vec3d, Vec3d>> planes;
            m_view->face_planes(planes);
            struct Resolved
            {
                Vec3d a{Vec3d::Zero()};
                Vec3d b{Vec3d::Zero()};
                Vec3d n1{Vec3d::Zero()};
                Vec3d n2{Vec3d::Zero()};
                double reach{0.};
            };
            std::vector<Resolved> resolved;
            resolved.reserve(feature.edges.size());
            for (const auto &seg : feature.edges)
            {
                const int eid = m_view->find_edge(seg.first, seg.second);
                Vec3d a, b, n1, n2;
                if (eid < 0 || !m_view->edge_info(eid, a, b, n1, n2))
                {
                    error = wxString::Format(_L("Feature %d: an edge is no longer on the part."), i + 1);
                    return false;
                }
                const Vec3d span = b - a;
                const double span_len = span.norm();
                if (span_len > 1e-6)
                {
                    const Vec3d d = span / span_len;
                    double t0 = 0.;
                    double t1 = span_len;
                    for (const Vec3d &p : {seg.first, seg.second})
                    {
                        const double t = (p - a).dot(d);
                        if ((p - a - d * t).norm() > 0.8)
                            continue;
                        t0 = std::min(t0, t);
                        t1 = std::max(t1, t);
                    }
                    const Vec3d origin = a;
                    a = origin + d * t0;
                    b = origin + d * t1;
                }
                Vec3d edge_dir, nn1, nn2, bis;
                double edge_len = 0.;
                double denom = 1.;
                if (!orient_blend(a, b, n1, n2, out, edge_dir, nn1, nn2, bis, edge_len, denom, error))
                    return false;
                Resolved item;
                item.a = a;
                item.b = b;
                item.n1 = nn1;
                item.n2 = nn2;
                item.reach = radius;
                resolved.push_back(item);
            }
            auto quant = [](const Vec3d &p)
            {
                return std::make_tuple(long(std::lround(p.x() * 20.0)), long(std::lround(p.y() * 20.0)),
                                       long(std::lround(p.z() * 20.0)));
            };
            struct CornerAcc
            {
                Vec3d pos{Vec3d::Zero()};
                int hits{0};
                std::vector<Vec3d> normals;
            };
            std::map<std::tuple<long, long, long>, CornerAcc> corners;
            auto add_normal = [](std::vector<Vec3d> &ns, const Vec3d &n)
            {
                for (const Vec3d &have : ns)
                    if (have.dot(n) > 0.96)
                        return;
                ns.push_back(n);
            };
            for (const Resolved &e : resolved)
            {
                for (const Vec3d &p : {e.a, e.b})
                {
                    CornerAcc &corner = corners[quant(p)];
                    corner.pos += p;
                    corner.hits++;
                    add_normal(corner.normals, e.n1);
                    add_normal(corner.normals, e.n2);
                }
            }
            struct RoundCorner
            {
                Vec3d apex{Vec3d::Zero()};
                Vec3d n1{Vec3d::Zero()};
                Vec3d n2{Vec3d::Zero()};
                Vec3d n3{Vec3d::Zero()};
            };
            std::vector<RoundCorner> rounds;
            std::set<std::tuple<long, long, long>> patched;
            for (auto &kv : corners)
            {
                CornerAcc &corner = kv.second;
                if (corner.hits < 2 || corner.normals.size() < 3)
                    continue;
                corner.pos /= double(std::max(corner.hits, 1));
                double best = 0.;
                int bi = 0;
                int bj = 1;
                int bk = 2;
                const int nn = int(corner.normals.size());
                for (int i0 = 0; i0 < nn; ++i0)
                    for (int i1 = i0 + 1; i1 < nn; ++i1)
                        for (int i2 = i1 + 1; i2 < nn; ++i2)
                        {
                            const double vol = std::abs(corner.normals[size_t(i0)].dot(
                                corner.normals[size_t(i1)].cross(corner.normals[size_t(i2)])));
                            if (vol > best)
                            {
                                best = vol;
                                bi = i0;
                                bj = i1;
                                bk = i2;
                            }
                        }
                if (best < 0.15)
                    continue;
                patched.insert(kv.first);
                if (!chamfer)
                    rounds.push_back({corner.pos, corner.normals[size_t(bi)], corner.normals[size_t(bj)],
                                      corner.normals[size_t(bk)]});
            }
            // A later fillet meets edges that were already rounded. Those ends no longer
            // sit on the third face, so extend the cut back to that corner.
            for (Resolved &e : resolved)
            {
                const double edge_len = (e.b - e.a).norm();
                if (edge_len < 1e-6)
                    continue;
                const Vec3d dir = (e.b - e.a) / edge_len;
                const Vec3d ends[2] = {e.a, e.b};
                const Vec3d outs[2] = {-dir, dir};
                for (int end = 0; end < 2; ++end)
                {
                    if (patched.count(quant(ends[end])))
                        continue;
                    const Vec3d &P = ends[end];
                    const Vec3d &dir_out = outs[end];
                    double best_score = -1e9;
                    Vec3d plane_origin = Vec3d::Zero();
                    Vec3d plane_n = Vec3d::Zero();
                    bool found = false;
                    for (const auto &plane : planes)
                    {
                        Vec3d n = plane.second;
                        if (n.dot(dir_out) < 0.)
                            n = -n;
                        const double align = n.dot(dir_out);
                        if (align < 0.5)
                            continue;
                        if (std::abs(n.dot(e.n1)) > 0.82 || std::abs(n.dot(e.n2)) > 0.82)
                            continue;
                        const double signed_dist = (P - plane.first).dot(n);
                        if (signed_dist > 0.35)
                            continue;
                        const double gap = -signed_dist;
                        if (gap < 0.2 || gap > std::max(radius * 6.0, 4.0))
                            continue;
                        const double score = align - 0.015 * gap;
                        if (score <= best_score)
                            continue;
                        best_score = score;
                        plane_origin = plane.first;
                        plane_n = n;
                        found = true;
                    }
                    if (!found)
                        continue;
                    Vec3d center;
                    Vec3d apex;
                    const Vec3d at_center(e.n1.dot(P) - radius, e.n2.dot(P) - radius, plane_n.dot(plane_origin) - radius);
                    const Vec3d at_apex(e.n1.dot(P), e.n2.dot(P), plane_n.dot(plane_origin));
                    if (!solve3(e.n1, e.n2, plane_n, at_center, center) || !solve3(e.n1, e.n2, plane_n, at_apex, apex))
                        continue;
                    if ((apex - P).norm() > std::max(radius * 8.0, 10.0))
                        continue;
                    if ((apex - center).norm() < radius * 1.05)
                        continue;
                    if (!point_in_its(out, center))
                        continue;
                    const double along = (apex - P).dot(dir_out);
                    if (along > 0.)
                        e.reach = std::max(e.reach, along + 0.35);
                    patched.insert(quant(ends[end]));
                    if (!chamfer)
                        rounds.push_back({apex, e.n1, e.n2, plane_n});
                }
            }
            const double before = mesh_volume(out);
            const indexed_triangle_set base = out;
            std::vector<Vec3d> keeps;
            auto cut_tool = [&](indexed_triangle_set tool, const Vec3d *keep, wxString &bool_err) -> bool
            {
                const indexed_triangle_set saved = out;
                TriangleMesh body(std::move(out));
                TriangleMesh cut(tool);
                auto once = [&]()
                {
                    if (!boolean_apply(body, cut, true, bool_err))
                        return false;
                    if (body.empty())
                    {
                        bool_err = _L("That fillet removed the whole part. Use a smaller Depth.");
                        return false;
                    }
                    return true;
                };
                if (!once())
                    return false;
                if (keep && !point_in_its(body.its, *keep))
                {
                    body = TriangleMesh(saved);
                    flip_its(cut.its);
                    bool_err.clear();
                    if (!once() || !point_in_its(body.its, *keep))
                    {
                        bool_err = _L("The fillet inverted and cut a hole. Use a smaller Depth.");
                        return false;
                    }
                }
                out = std::move(body.its);
                return true;
            };
            for (const Resolved &e : resolved)
            {
                indexed_triangle_set tool;
                Vec3d keep = Vec3d::Zero();
                if (!edge_blend_tool(e.a, e.b, e.n1, e.n2, radius, chamfer, e.reach, base, tool, keep, error))
                    return false;
                wxString bool_err;
                if (!cut_tool(std::move(tool), &keep, bool_err))
                {
                    error = wxString::Format(_L("Feature %d failed.\n%s"), i + 1, bool_err);
                    return false;
                }
                keeps.push_back(keep);
            }
            if (!chamfer)
            {
                const indexed_triangle_set edges_only = out;
                bool corners_ok = true;
                for (const RoundCorner &round : rounds)
                {
                    Vec3d center;
                    const Vec3d ones(1., 1., 1.);
                    if (!solve3(round.n1, round.n2, round.n3, ones, center))
                        continue;
                    center = round.apex - radius * center;
                    if ((round.apex - center).norm() < radius * 1.05)
                        continue;
                    // The edge cuts leave this center on the new fillet surface, so test
                    // the solid from before those cuts.
                    if (!point_in_its(base, center))
                        continue;
                    indexed_triangle_set tool = round_corner_tool(round.apex, center, radius, round.n1, round.n2, round.n3);
                    if (tool.empty())
                        continue;
                    wxString bool_err;
                    if (!cut_tool(std::move(tool), nullptr, bool_err))
                    {
                        corners_ok = false;
                        break;
                    }
                }
                if (!corners_ok)
                    out = edges_only;
                else
                {
                    for (const Vec3d &keep : keeps)
                        if (!point_in_its(out, keep))
                        {
                            out = edges_only;
                            break;
                        }
                }
            }
            if (before - mesh_volume(out) < 0.05)
            {
                error = _L("The fillet did not cut the edge. Try a larger Depth, or pick a convex edge.");
                return false;
            }
            continue;
        }
        const CADSketch *sketch = find_sketch(feature.sketch_id);
        if (!sketch)
        {
            error = wxString::Format(_L("Feature %d has no sketch."), i + 1);
            return false;
        }
        const ExPolygons current = m_canvas->regions_from(sketch->entities);
        ExPolygons profile;
        if (!feature.profile_keys.empty())
        {
            profile = CADCanvas::match_profile(current, feature.profile_keys);
            if (profile.empty())
                profile = feature.profile.empty() ? current : feature.profile;
        }
        else if (!feature.profile.empty())
            profile = feature.profile;
        else
            profile = current;
        if (profile.empty())
        {
            error = sketch->name + _L(" has no closed shape.");
            return false;
        }
        if (feature.kind == CADFeatureKind::Cut && out.empty())
        {
            error = _L("Extrude a part before cutting it.");
            return false;
        }
        indexed_triangle_set prism = feature_prism(*sketch, feature, profile, !out.empty());
        if (prism.empty())
        {
            error = wxString::Format(_L("Feature %d did not build a solid."), i + 1);
            return false;
        }
        if (out.empty())
        {
            out = std::move(prism);
            continue;
        }
        const double before = mesh_volume(out);
        TriangleMesh body(std::move(out));
        TriangleMesh tool(std::move(prism));
        wxString bool_err;
        if (!boolean_apply(body, tool, feature.kind == CADFeatureKind::Cut, bool_err))
        {
            error = wxString::Format(_L("Feature %d failed.\n%s"), i + 1, bool_err);
            return false;
        }
        if (body.empty())
        {
            error = _L("That feature removed the whole part.");
            return false;
        }
        if (feature.kind == CADFeatureKind::Cut && before - mesh_volume(body.its) < 0.05)
        {
            error = _L("The cut does not enter the part. It starts on the face or sketch and cuts back into the solid by Depth.");
            return false;
        }
        out = std::move(body.its);
    }
    return true;
}

bool CADPanel::rebuild_part(wxString *error)
{
    auto fail = [&](const wxString &msg)
    {
        if (error)
            *error = msg;
        return false;
    };
    save_active_sketch();
    const int full_tip = m_features.empty() ? -1 : int(m_features.size()) - 1;
    const int shown_tip = m_features.empty() ? -1 : std::min(m_tip, full_tip);
    indexed_triangle_set shown;
    indexed_triangle_set full;
    wxString err;
    if (!replay(shown_tip, shown, err))
        return fail(err);
    if (shown_tip == full_tip)
        full = shown;
    else if (!replay(full_tip, full, err))
        return fail(err);
    if (full.empty())
    {
        forget_platter_object();
        m_part.clear();
        m_anchor = Vec3d::Zero();
        if (m_view)
            m_view->clear();
        return true;
    }
    Plater *plater = wxGetApp().plater();
    if (plater)
        plater->take_snapshot(_L("Rebuild CAD part"));
    m_part = full;
    publish_part();
    if (m_view)
        m_view->set_mesh(shown.empty() ? indexed_triangle_set{} : shown);
    return true;
}

void CADPanel::update_preview()
{
    if (!m_view || !m_canvas || !m_depth)
        return;
    uint64_t sig = 1469598103934665603ull;
    auto mix = [&](uint64_t v)
    {
        sig ^= v;
        sig *= 1099511628211ull;
    };
    mix(uint64_t(std::llround(m_depth->GetValue() * 1000.0)));
    mix(uint64_t(std::llround((m_from_z ? m_from_z->GetValue() : 0.0) * 1000.0)));
    mix(m_on_face ? 1u : 0u);
    mix(uint64_t(m_preview_mode));
    mix(m_has_part && !m_part.empty() ? 1u : 0u);
    mix(uint64_t(std::llround(m_plane_origin.x() * 100.0)));
    mix(uint64_t(std::llround(m_plane_origin.y() * 100.0)));
    mix(uint64_t(std::llround(m_plane_origin.z() * 100.0)));
    for (int id : m_view->picked_faces())
        mix(uint64_t(id + 1));
    mix(m_canvas->regions().size());
    for (const ExPolygon &region : m_canvas->regions())
        mix(uint64_t(std::llround(region.area())));
    for (int id : m_canvas->selected_regions())
        mix(uint64_t(id + 3));
    for (int id : m_canvas->selected_entities())
        mix(uint64_t(id + 9));
    if (sig == m_preview_sig)
        return;
    m_preview_sig = sig;
    indexed_triangle_set add;
    indexed_triangle_set cut;
    const bool want_cut = m_preview_mode == CADPreview::Cut && m_has_part && !m_part.empty();
    const bool want_add = m_preview_mode == CADPreview::Extrude;
    if ((want_add || want_cut) && m_depth->GetValue() > 0.05)
    {
        auto ghost = [&](const ExPolygons &profile, const Vec3d &origin, const Vec3d &axis_x, const Vec3d &axis_y,
                         const Vec3d &normal, double z0)
        {
            if (profile.empty())
                return;
            CADSketch sketch;
            sketch.origin = origin;
            sketch.axis_x = axis_x;
            sketch.axis_y = axis_y;
            sketch.normal = normal;
            CADFeature feature;
            feature.kind = want_cut ? CADFeatureKind::Cut : CADFeatureKind::Extrude;
            feature.depth = m_depth->GetValue();
            feature.z0 = z0;
            indexed_triangle_set prism = feature_prism(sketch, feature, profile, false);
            if (want_cut)
                its_merge(cut, prism);
            else
                its_merge(add, prism);
        };
        if (m_canvas->has_closed_regions())
            ghost(m_canvas->feature_profile(), m_plane_origin, m_plane_x, m_plane_y, m_plane_n,
                  m_from_z ? m_from_z->GetValue() : 0.0);
        else if (m_view)
        {
            for (int id : m_view->picked_faces())
            {
                Vec3d origin, axis_x, axis_y, normal;
                ExPolygons outline;
                if (m_view->face_frame(id, origin, axis_x, axis_y, normal, outline))
                    ghost(outline, origin, axis_x, axis_y, normal, 0.0);
            }
        }
    }
    m_view->set_preview(std::move(add), std::move(cut));
}

void CADPanel::delete_feature()
{
    if (!m_history)
        return;
    const int index = m_history->GetSelection();
    if (index < 0 || size_t(index) >= m_features.size())
    {
        show_error(this, _L("Select a feature in the history."));
        return;
    }
    const CADFeature feature = m_features[size_t(index)];
    if (feature.kind == CADFeatureKind::Sketch)
    {
        for (const CADFeature &other : m_features)
            if (other.kind != CADFeatureKind::Sketch && other.sketch_id == feature.sketch_id)
            {
                show_error(this, _L("Delete the extrude or cut that uses this sketch first."));
                return;
            }
    }
    const std::vector<CADFeature> saved_features = m_features;
    const std::vector<CADSketch> saved_sketches = m_sketches;
    const int saved_tip = m_tip;
    const int saved_active = m_active_sketch;
    m_features.erase(m_features.begin() + index);
    if (feature.kind == CADFeatureKind::Sketch)
        m_sketches.erase(std::remove_if(m_sketches.begin(), m_sketches.end(),
                                        [&](const CADSketch &sketch) { return sketch.id == feature.sketch_id; }),
                         m_sketches.end());
    if (m_tip >= int(m_features.size()))
        m_tip = int(m_features.size()) - 1;
    if (feature.kind == CADFeatureKind::Sketch && m_active_sketch == feature.sketch_id)
        m_active_sketch = 0;
    wxString error;
    if (!rebuild_part(&error))
    {
        m_features = saved_features;
        m_sketches = saved_sketches;
        m_tip = saved_tip;
        m_active_sketch = 0;
        open_sketch(saved_active);
        show_error(this, error);
        refresh_history();
        return;
    }
    if (m_active_sketch == 0)
        arm_bed_plane();
    refresh_history();
    m_preview_sig = 0;
    update_preview();
    update_status();
}

void CADPanel::update_feature_depth()
{
    if (!m_history)
        return;
    const int index = m_history->GetSelection();
    if (index < 0 || size_t(index) >= m_features.size())
    {
        show_error(this, _L("Select a feature in the history."));
        return;
    }
    CADFeature &feature = m_features[size_t(index)];
    if (feature.kind == CADFeatureKind::Sketch || feature.kind == CADFeatureKind::Sculpt)
    {
        show_error(this, feature.kind == CADFeatureKind::Sculpt ? _L("A sculpt step is changed by sculpting, not by depth.")
                                                                : _L("Select an extrude or cut to change its depth."));
        return;
    }
    const double depth = m_depth ? m_depth->GetValue() : 0.0;
    if (depth <= 0.05)
    {
        show_error(this, _L("Depth must be greater than 0."));
        return;
    }
    const double previous = feature.depth;
    const double previous_z = feature.z0;
    feature.depth = depth;
    feature.z0 = m_from_z ? m_from_z->GetValue() : feature.z0;
    wxString error;
    if (!rebuild_part(&error))
    {
        feature.depth = previous;
        feature.z0 = previous_z;
        show_error(this, error);
        return;
    }
    refresh_history();
    m_preview_sig = 0;
    update_preview();
}

void CADPanel::apply_feature(bool cut)
{
    save_active_sketch();
    const double depth = m_depth ? m_depth->GetValue() : 10.0;
    if (depth <= 0.05)
    {
        show_error(this, _L("Depth must be greater than 0."));
        return;
    }
    const double z0 = m_from_z ? m_from_z->GetValue() : 0.0;
    const bool sketch_ready = m_canvas && m_canvas->has_closed_regions();
    const bool use_faces = !sketch_ready && m_view && !m_view->picked_faces().empty();
    if (cut && m_part.empty())
    {
        show_error(this, _L("Extrude a part before cutting it."));
        return;
    }

    const std::vector<CADFeature> saved_features = m_features;
    const std::vector<CADSketch> saved_sketches = m_sketches;
    const int saved_tip = m_tip;
    const int saved_next = m_next_sketch;
    const int saved_active = m_active_sketch;
    const Vec3d saved_origin = m_plane_origin;
    const Vec3d saved_x = m_plane_x;
    const Vec3d saved_y = m_plane_y;
    const Vec3d saved_n = m_plane_n;
    const bool saved_on_face = m_on_face;
    auto restore = [&]()
    {
        m_features = saved_features;
        m_sketches = saved_sketches;
        m_tip = saved_tip;
        m_next_sketch = saved_next;
        m_plane_origin = saved_origin;
        m_plane_x = saved_x;
        m_plane_y = saved_y;
        m_plane_n = saved_n;
        m_on_face = saved_on_face;
        m_active_sketch = 0;
        open_sketch(saved_active);
    };

    struct Job
    {
        int sketch_id{0};
        double z0{0.};
    };
    std::vector<Job> jobs;
    if (use_faces)
    {
        for (int id : m_view->picked_faces())
        {
            Vec3d origin, axis_x, axis_y, normal;
            ExPolygons outline;
            if (!m_view->face_frame(id, origin, axis_x, axis_y, normal, outline) || outline.empty())
                continue;
            std::vector<CADEntity> loops;
            auto add_loop = [&](const Polygon &poly)
            {
                CADEntity entity;
                entity.type = CADTool::Polyline;
                entity.closed = true;
                for (const Point &p : poly.points)
                    entity.pts.push_back(unscale(p.x(), p.y()));
                if (entity.pts.size() >= 3)
                    loops.push_back(std::move(entity));
            };
            for (const ExPolygon &ex : outline)
            {
                add_loop(ex.contour);
                for (const Polygon &hole : ex.holes)
                    add_loop(hole);
            }
            if (loops.empty())
                continue;
            m_plane_origin = origin;
            m_plane_x = axis_x;
            m_plane_y = axis_y;
            m_plane_n = normal;
            const int sid = make_sketch("");
            if (CADSketch *sketch = find_sketch(sid))
                sketch->entities = std::move(loops);
            jobs.push_back({sid, 0.0});
        }
        if (jobs.empty())
        {
            restore();
            show_error(this, _L("Those faces have no closed outline. Sketch on a face and draw the profile there."));
            return;
        }
    }
    else
    {
        const CADSketch *sketch = find_sketch(m_active_sketch);
        if (!sketch || !m_canvas || m_canvas->regions_from(sketch->entities).empty())
        {
            show_error(this, _L("Close a sketch, or shift-click the faces to extrude or cut."));
            return;
        }
        const bool subset =
            !m_canvas->selected_regions().empty() || !m_canvas->selected_entities().empty();
        if (subset && m_canvas->feature_profile().empty())
        {
            show_error(this, _L("Click inside a closed face (the circle or the square) before Extrude or Cut."));
            return;
        }
        jobs.push_back({m_active_sketch, z0});
    }

    int last_id = m_active_sketch;
    for (const Job &job : jobs)
    {
        CADFeature feature;
        feature.kind = cut ? CADFeatureKind::Cut : CADFeatureKind::Extrude;
        feature.sketch_id = job.sketch_id;
        feature.depth = depth;
        feature.z0 = job.z0;
        if (const CADSketch *sketch = find_sketch(job.sketch_id))
            feature.name = (cut ? wxString(_L("Cut")) : wxString(_L("Extrude"))) + " " + sketch->name;
        if (!use_faces && m_canvas)
        {
            const bool subset =
                !m_canvas->selected_regions().empty() || !m_canvas->selected_entities().empty();
            if (subset)
            {
                feature.profile = m_canvas->feature_profile();
                feature.profile_keys = m_canvas->feature_profile_keys();
            }
        }
        const int at = std::clamp(m_tip + 1, 0, int(m_features.size()));
        m_features.insert(m_features.begin() + at, std::move(feature));
        m_tip = at;
        last_id = job.sketch_id;
    }
    wxString error;
    if (!rebuild_part(&error))
    {
        restore();
        show_error(this, error);
        refresh_history();
        m_preview_sig = 0;
        update_preview();
        return;
    }
    open_sketch(last_id);
    refresh_history();
    if (!cut && m_from_z && last_id > 0)
    {
        if (const CADSketch *sketch = find_sketch(last_id))
            if (sketch->normal.dot(Vec3d::UnitZ()) > 0.999)
            {
                float top = 0.f;
                for (const auto &v : m_part.vertices)
                    top = std::max(top, v.z());
                m_from_z->SetValue(double(top));
            }
    }
    m_preview_sig = 0;
    update_preview();
    update_status();
}

void CADPanel::apply_blend(bool chamfer)
{
    if (m_part.empty() || !m_view)
    {
        show_error(this, _L("Extrude a part before adding a fillet or chamfer."));
        return;
    }
    if (m_view->picked_edge_ids().empty())
    {
        show_error(this, _L("In the Part workstation, click an edge (shift-click to add more), then Fillet or Chamfer. Depth is the radius or distance."));
        return;
    }
    Vec3d a, b, n1, n2;
    for (int id : m_view->picked_edge_ids())
    {
        if (!m_view->edge_info(id, a, b, n1, n2))
        {
            show_error(this, _L("Pick a sharp edge where two faces meet. Hover until the edge highlights."));
            return;
        }
    }
    const double want = m_depth ? m_depth->GetValue() : 1.0;
    if (want <= 0.05)
    {
        show_error(this, _L("Depth must be greater than 0. It is the fillet radius or chamfer distance."));
        return;
    }
    double cap = 1e9;
    wxString cap_err;
    for (int id : m_view->picked_edge_ids())
    {
        if (!m_view->edge_info(id, a, b, n1, n2))
            continue;
        const double edge_cap = max_blend_radius(a, b, n1, n2, m_part, cap_err);
        if (edge_cap < 0.06)
        {
            show_error(this, cap_err.empty() ? _L("There is no room to blend that edge. Try a smaller Depth.") : cap_err);
            return;
        }
        cap = std::min(cap, edge_cap);
    }
    const double radius = std::min(want, cap);
    if (m_depth && radius + 0.02 < want)
        m_depth->SetValue(radius);
    const std::vector<CADFeature> saved_features = m_features;
    const int saved_tip = m_tip;
    CADFeature feature;
    feature.kind = chamfer ? CADFeatureKind::Chamfer : CADFeatureKind::Fillet;
    feature.depth = radius;
    feature.edges = m_view->picked_edges();
    feature.name = chamfer ? wxString(_L("Chamfer")) : wxString(_L("Fillet"));
    const int at = std::clamp(m_tip + 1, 0, int(m_features.size()));
    m_features.insert(m_features.begin() + at, std::move(feature));
    m_tip = at;
    wxString error;
    if (!rebuild_part(&error))
    {
        m_features = saved_features;
        m_tip = saved_tip;
        show_error(this, error);
        refresh_history();
        return;
    }
    refresh_history();
    m_preview_sig = 0;
    update_preview();
    update_status();
    if (radius + 0.02 < want)
        show_info(this,
                  wxString::Format(_L("Depth was reduced to %.2f mm so the blend fits the part."), radius),
                  _L("Blend"));
}

namespace
{

using json = nlohmann::json;

const char *tool_name(CADTool tool)
{
    switch (tool)
    {
    case CADTool::Select: return "select";
    case CADTool::Line: return "line";
    case CADTool::Rect: return "rect";
    case CADTool::Circle: return "circle";
    case CADTool::Polyline: return "polyline";
    case CADTool::Arc: return "arc";
    case CADTool::Bezier: return "bezier";
    }
    return "line";
}

CADTool tool_from(const std::string &name)
{
    if (name == "select")
        return CADTool::Select;
    if (name == "rect")
        return CADTool::Rect;
    if (name == "circle")
        return CADTool::Circle;
    if (name == "polyline")
        return CADTool::Polyline;
    if (name == "arc")
        return CADTool::Arc;
    if (name == "bezier")
        return CADTool::Bezier;
    return CADTool::Line;
}

const char *kind_name(CADFeatureKind kind)
{
    switch (kind)
    {
    case CADFeatureKind::Sketch: return "sketch";
    case CADFeatureKind::Extrude: return "extrude";
    case CADFeatureKind::Cut: return "cut";
    case CADFeatureKind::Fillet: return "fillet";
    case CADFeatureKind::Chamfer: return "chamfer";
    case CADFeatureKind::Sculpt: return "sculpt";
    }
    return "sketch";
}

CADFeatureKind kind_from(const std::string &name)
{
    if (name == "extrude")
        return CADFeatureKind::Extrude;
    if (name == "cut")
        return CADFeatureKind::Cut;
    if (name == "fillet")
        return CADFeatureKind::Fillet;
    if (name == "chamfer")
        return CADFeatureKind::Chamfer;
    if (name == "sculpt")
        return CADFeatureKind::Sculpt;
    return CADFeatureKind::Sketch;
}

const char *sculpt_tool_name(CADSculptTool tool)
{
    switch (tool)
    {
    case CADSculptTool::Pull: return "pull";
    case CADSculptTool::Smooth: return "smooth";
    case CADSculptTool::Inflate: return "inflate";
    case CADSculptTool::Grab: return "grab";
    case CADSculptTool::Flatten: return "flatten";
    case CADSculptTool::Carve: return "carve";
    }
    return "pull";
}

CADSculptTool sculpt_tool_from(const std::string &name)
{
    if (name == "smooth")
        return CADSculptTool::Smooth;
    if (name == "inflate")
        return CADSculptTool::Inflate;
    if (name == "grab")
        return CADSculptTool::Grab;
    if (name == "flatten")
        return CADSculptTool::Flatten;
    if (name == "carve")
        return CADSculptTool::Carve;
    return CADSculptTool::Pull;
}

json vec2_json(const Vec2d &p) { return json::array({p.x(), p.y()}); }
json vec3_json(const Vec3d &p) { return json::array({p.x(), p.y(), p.z()}); }

bool read_vec2(const json &j, Vec2d &out)
{
    if (!j.is_array() || j.size() < 2 || !j[0].is_number() || !j[1].is_number())
        return false;
    out = Vec2d(j[0].get<double>(), j[1].get<double>());
    return true;
}

bool read_vec3(const json &j, Vec3d &out)
{
    if (!j.is_array() || j.size() < 3 || !j[0].is_number() || !j[1].is_number() || !j[2].is_number())
        return false;
    out = Vec3d(j[0].get<double>(), j[1].get<double>(), j[2].get<double>());
    return true;
}

void read_vec3_key(const json &obj, const char *key, Vec3d &dst)
{
    if (!obj.contains(key))
        return;
    Vec3d v;
    if (read_vec3(obj[key], v))
        dst = v;
}

json poly_json(const Polygon &poly)
{
    json pts = json::array();
    for (const Point &pt : poly.points)
    {
        const Vec2d mm = unscale(pt);
        pts.push_back(json::array({mm.x(), mm.y()}));
    }
    return pts;
}

Polygon poly_from(const json &pts)
{
    Polygon poly;
    if (!pts.is_array())
        return poly;
    for (const json &p : pts)
    {
        Vec2d mm;
        if (read_vec2(p, mm))
            poly.points.push_back(Point::new_scale(mm.x(), mm.y()));
    }
    return poly;
}

json expolys_json(const ExPolygons &exs)
{
    json arr = json::array();
    for (const ExPolygon &ex : exs)
    {
        json holes = json::array();
        for (const Polygon &hole : ex.holes)
            holes.push_back(poly_json(hole));
        arr.push_back({{"contour", poly_json(ex.contour)}, {"holes", std::move(holes)}});
    }
    return arr;
}

ExPolygons expolys_from(const json &arr)
{
    ExPolygons out;
    if (!arr.is_array())
        return out;
    for (const json &item : arr)
    {
        if (!item.is_object())
            continue;
        ExPolygon ex;
        if (item.contains("contour"))
            ex.contour = poly_from(item["contour"]);
        if (item.contains("holes") && item["holes"].is_array())
            for (const json &hole : item["holes"])
                ex.holes.push_back(poly_from(hole));
        if (!ex.contour.points.empty())
            out.push_back(std::move(ex));
    }
    return out;
}

json entity_json(const CADEntity &entity)
{
    json pts = json::array();
    for (const Vec2d &p : entity.pts)
        pts.push_back(vec2_json(p));
    return {{"type", tool_name(entity.type)},
            {"pts", std::move(pts)},
            {"closed", entity.closed},
            {"construction", entity.construction},
            {"horizontal", entity.horizontal},
            {"vertical", entity.vertical},
            {"lock_length", entity.lock_length},
            {"length", entity.length}};
}

CADEntity entity_from(const json &j)
{
    CADEntity entity;
    if (!j.is_object())
        return entity;
    if (j.contains("type") && j["type"].is_string())
        entity.type = tool_from(j["type"].get<std::string>());
    if (j.contains("pts") && j["pts"].is_array())
    {
        for (const json &p : j["pts"])
        {
            Vec2d mm;
            if (read_vec2(p, mm))
                entity.pts.push_back(mm);
        }
    }
    auto flag = [&](const char *key, bool &dst)
    {
        if (j.contains(key) && j[key].is_boolean())
            dst = j[key].get<bool>();
    };
    flag("closed", entity.closed);
    flag("construction", entity.construction);
    flag("horizontal", entity.horizontal);
    flag("vertical", entity.vertical);
    flag("lock_length", entity.lock_length);
    if (j.contains("length") && j["length"].is_number())
        entity.length = j["length"].get<double>();
    return entity;
}

json entities_json(const std::vector<CADEntity> &entities)
{
    json arr = json::array();
    for (const CADEntity &entity : entities)
        arr.push_back(entity_json(entity));
    return arr;
}

std::vector<CADEntity> entities_from(const json &arr)
{
    std::vector<CADEntity> out;
    if (!arr.is_array())
        return out;
    out.reserve(arr.size());
    for (const json &item : arr)
        out.push_back(entity_from(item));
    return out;
}

json sketch_json(const CADSketch &sketch)
{
    json undo = json::array();
    for (const std::vector<CADEntity> &step : sketch.undo)
        undo.push_back(entities_json(step));
    return {{"id", sketch.id},
            {"name", into_u8(sketch.name)},
            {"origin", vec3_json(sketch.origin)},
            {"axis_x", vec3_json(sketch.axis_x)},
            {"axis_y", vec3_json(sketch.axis_y)},
            {"normal", vec3_json(sketch.normal)},
            {"on_face", sketch.on_face},
            {"reference", expolys_json(sketch.reference)},
            {"entities", entities_json(sketch.entities)},
            {"undo", std::move(undo)}};
}

json feature_json(const CADFeature &feature)
{
    json keys = json::array();
    for (const CADProfileKey &key : feature.profile_keys)
        keys.push_back({{"centroid", vec2_json(key.centroid)}, {"area", key.area}});
    json edges = json::array();
    for (const std::pair<Vec3d, Vec3d> &edge : feature.edges)
        edges.push_back({{"a", vec3_json(edge.first)}, {"b", vec3_json(edge.second)}});
    json strokes = json::array();
    for (const CADSculptStroke &stroke : feature.strokes)
    {
        json samples = json::array();
        for (const CADSculptSample &sample : stroke.samples)
            samples.push_back({{"p", vec3_json(sample.point)},
                               {"n", vec3_json(sample.normal)},
                               {"pressure", sample.pressure}});
        strokes.push_back({{"tool", sculpt_tool_name(stroke.tool)},
                           {"radius", stroke.radius},
                           {"strength", stroke.strength},
                           {"invert", stroke.invert},
                           {"grab", vec3_json(stroke.grab_delta)},
                           {"samples", std::move(samples)}});
    }
    return {{"kind", kind_name(feature.kind)},
            {"sketch_id", feature.sketch_id},
            {"depth", feature.depth},
            {"z0", feature.z0},
            {"name", into_u8(feature.name)},
            {"profile", expolys_json(feature.profile)},
            {"profile_keys", std::move(keys)},
            {"edges", std::move(edges)},
            {"sculpt_edge", feature.sculpt_edge},
            {"hidden", feature.hidden},
            {"strokes", std::move(strokes)}};
}

struct CADFile
{
    std::vector<CADSketch> sketches;
    std::vector<CADFeature> features;
    int active{0};
    int tip{-1};
    int next_sketch{0};
    bool on_face{false};
    Vec3d origin{Vec3d::Zero()};
    Vec3d axis_x{Vec3d::UnitX()};
    Vec3d axis_y{Vec3d::UnitY()};
    Vec3d normal{Vec3d::UnitZ()};
    double depth{10.};
    double z0{0.};
    bool has_depth{false};
    bool has_z0{false};
    CADPreview preview{CADPreview::Extrude};
    bool has_preview{false};
    CADWorkbench workbench{CADWorkbench::Part};
    bool has_workbench{false};
};

wxString read_cad_json(const json &doc, CADFile &file)
{
    if (!doc.is_object() || !doc.contains("format") || !doc["format"].is_string() ||
        doc["format"].get<std::string>() != "pheinox-cad")
        return _L("That file is not a Pheinox CAD history.");
    if (!doc.contains("version") || !doc["version"].is_number() || int(std::lround(doc["version"].get<double>())) != 1)
        return _L("That CAD file uses a version this build cannot open.");

    std::set<int> ids;
    if (doc.contains("sketches") && doc["sketches"].is_array())
    {
        for (const json &item : doc["sketches"])
        {
            if (!item.is_object() || !item.contains("id") || !item["id"].is_number())
                return _L("A sketch in that file has no id.");
            CADSketch sketch;
            sketch.id = int(std::lround(item["id"].get<double>()));
            if (sketch.id <= 0 || !ids.insert(sketch.id).second)
                return _L("That file has a duplicate or invalid sketch id.");
            if (item.contains("name") && item["name"].is_string())
                sketch.name = from_u8(item["name"].get<std::string>());
            read_vec3_key(item, "origin", sketch.origin);
            read_vec3_key(item, "axis_x", sketch.axis_x);
            read_vec3_key(item, "axis_y", sketch.axis_y);
            read_vec3_key(item, "normal", sketch.normal);
            if (item.contains("on_face") && item["on_face"].is_boolean())
                sketch.on_face = item["on_face"].get<bool>();
            if (item.contains("reference"))
                sketch.reference = expolys_from(item["reference"]);
            if (item.contains("entities"))
                sketch.entities = entities_from(item["entities"]);
            if (item.contains("undo") && item["undo"].is_array())
                for (const json &step : item["undo"])
                    sketch.undo.push_back(entities_from(step));
            file.next_sketch = std::max(file.next_sketch, sketch.id);
            file.sketches.push_back(std::move(sketch));
        }
    }

    if (doc.contains("features") && doc["features"].is_array())
    {
        for (const json &item : doc["features"])
        {
            if (!item.is_object())
                continue;
            CADFeature feature;
            if (item.contains("kind") && item["kind"].is_string())
                feature.kind = kind_from(item["kind"].get<std::string>());
            if (item.contains("sketch_id") && item["sketch_id"].is_number())
                feature.sketch_id = int(std::lround(item["sketch_id"].get<double>()));
            if (item.contains("depth") && item["depth"].is_number())
                feature.depth = item["depth"].get<double>();
            if (item.contains("z0") && item["z0"].is_number())
                feature.z0 = item["z0"].get<double>();
            if (item.contains("name") && item["name"].is_string())
                feature.name = from_u8(item["name"].get<std::string>());
            if (item.contains("profile"))
                feature.profile = expolys_from(item["profile"]);
            if (item.contains("profile_keys") && item["profile_keys"].is_array())
            {
                for (const json &key : item["profile_keys"])
                {
                    if (!key.is_object())
                        continue;
                    CADProfileKey row;
                    if (key.contains("centroid"))
                        read_vec2(key["centroid"], row.centroid);
                    if (key.contains("area") && key["area"].is_number())
                        row.area = key["area"].get<double>();
                    feature.profile_keys.push_back(row);
                }
            }
            if (item.contains("edges") && item["edges"].is_array())
            {
                for (const json &edge : item["edges"])
                {
                    if (!edge.is_object())
                        continue;
                    Vec3d a, b;
                    if (edge.contains("a") && edge.contains("b") && read_vec3(edge["a"], a) && read_vec3(edge["b"], b))
                        feature.edges.emplace_back(a, b);
                }
            }
            if (item.contains("sculpt_edge") && item["sculpt_edge"].is_number())
                feature.sculpt_edge = item["sculpt_edge"].get<double>();
            if (item.contains("hidden") && item["hidden"].is_boolean())
                feature.hidden = item["hidden"].get<bool>();
            if (item.contains("strokes") && item["strokes"].is_array())
            {
                for (const json &stroke_j : item["strokes"])
                {
                    if (!stroke_j.is_object())
                        continue;
                    CADSculptStroke stroke;
                    if (stroke_j.contains("tool") && stroke_j["tool"].is_string())
                        stroke.tool = sculpt_tool_from(stroke_j["tool"].get<std::string>());
                    if (stroke_j.contains("radius") && stroke_j["radius"].is_number())
                        stroke.radius = stroke_j["radius"].get<double>();
                    if (stroke_j.contains("strength") && stroke_j["strength"].is_number())
                        stroke.strength = stroke_j["strength"].get<double>();
                    if (stroke_j.contains("invert") && stroke_j["invert"].is_boolean())
                        stroke.invert = stroke_j["invert"].get<bool>();
                    if (stroke_j.contains("grab"))
                        read_vec3(stroke_j["grab"], stroke.grab_delta);
                    if (stroke_j.contains("samples") && stroke_j["samples"].is_array())
                    {
                        for (const json &sample_j : stroke_j["samples"])
                        {
                            if (!sample_j.is_object())
                                continue;
                            CADSculptSample sample;
                            read_vec3_key(sample_j, "p", sample.point);
                            read_vec3_key(sample_j, "n", sample.normal);
                            if (sample_j.contains("pressure") && sample_j["pressure"].is_number())
                                sample.pressure = float(sample_j["pressure"].get<double>());
                            stroke.samples.push_back(sample);
                        }
                    }
                    if (!stroke.samples.empty())
                        feature.strokes.push_back(std::move(stroke));
                }
            }
            file.features.push_back(std::move(feature));
        }
    }

    if (file.features.empty())
    {
        for (const CADSketch &sketch : file.sketches)
        {
            CADFeature node;
            node.kind = CADFeatureKind::Sketch;
            node.sketch_id = sketch.id;
            node.name = sketch.name;
            file.features.push_back(std::move(node));
        }
    }

    file.tip = file.features.empty() ? -1 : int(file.features.size()) - 1;
    if (doc.contains("tip") && doc["tip"].is_number())
        file.tip = std::clamp(int(std::lround(doc["tip"].get<double>())), -1,
                              file.features.empty() ? -1 : int(file.features.size()) - 1);
    if (doc.contains("active_sketch") && doc["active_sketch"].is_number())
        file.active = int(std::lround(doc["active_sketch"].get<double>()));
    if (file.active > 0 && ids.find(file.active) == ids.end())
        file.active = 0;
    if (doc.contains("next_sketch") && doc["next_sketch"].is_number())
        file.next_sketch = std::max(file.next_sketch, int(std::lround(doc["next_sketch"].get<double>())));

    if (doc.contains("plane") && doc["plane"].is_object())
    {
        const json &plane = doc["plane"];
        read_vec3_key(plane, "origin", file.origin);
        read_vec3_key(plane, "x", file.axis_x);
        read_vec3_key(plane, "y", file.axis_y);
        read_vec3_key(plane, "n", file.normal);
        if (plane.contains("on_face") && plane["on_face"].is_boolean())
            file.on_face = plane["on_face"].get<bool>();
    }
    if (doc.contains("depth") && doc["depth"].is_number())
    {
        file.depth = doc["depth"].get<double>();
        file.has_depth = true;
    }
    if (doc.contains("z0") && doc["z0"].is_number())
    {
        file.z0 = doc["z0"].get<double>();
        file.has_z0 = true;
    }
    if (doc.contains("preview") && doc["preview"].is_string())
    {
        const std::string preview = doc["preview"].get<std::string>();
        file.preview = preview == "cut" ? CADPreview::Cut : preview == "off" ? CADPreview::Off : CADPreview::Extrude;
        file.has_preview = true;
    }
    if (doc.contains("workbench") && doc["workbench"].is_string())
    {
        const std::string workbench = doc["workbench"].get<std::string>();
        if (workbench == "sketch")
            file.workbench = CADWorkbench::Sketch;
        else if (workbench == "sculpt")
            file.workbench = CADWorkbench::Sculpt;
        else
            file.workbench = CADWorkbench::Part;
        file.has_workbench = true;
    }
    return {};
}

} // namespace

void CADPanel::save_cad()
{
    save_active_sketch();
    wxFileName current(m_cad_path);
    const wxString dir = m_cad_path.empty() ? wxString() : current.GetPath();
    const wxString name = m_cad_path.empty() ? wxString("part.pcad") : current.GetFullName();
    wxFileDialog dlg(this, _L("Save CAD history"), dir, name, _L("Pheinox CAD") + " (*.pcad)|*.pcad",
                     wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dlg.ShowModal() != wxID_OK)
        return;
    wxFileName chosen(dlg.GetPath());
    if (chosen.GetExt().CmpNoCase("pcad") != 0)
        chosen.SetExt("pcad");
    const wxString path = chosen.GetFullPath();

    json sketches = json::array();
    for (const CADSketch &sketch : m_sketches)
        sketches.push_back(sketch_json(sketch));
    json features = json::array();
    for (const CADFeature &feature : m_features)
        features.push_back(feature_json(feature));
    const char *preview = "extrude";
    if (m_preview_mode == CADPreview::Cut)
        preview = "cut";
    else if (m_preview_mode == CADPreview::Off)
        preview = "off";
    json doc = {{"format", "pheinox-cad"},
                {"version", 1},
                {"next_sketch", m_next_sketch},
                {"active_sketch", m_active_sketch},
                {"tip", m_tip},
                {"workbench", m_workbench == CADWorkbench::Sketch ? "sketch"
                               : m_workbench == CADWorkbench::Sculpt ? "sculpt"
                                                                     : "part"},
                {"preview", preview},
                {"depth", m_depth ? m_depth->GetValue() : 10.0},
                {"z0", m_from_z ? m_from_z->GetValue() : 0.0},
                {"plane",
                 {{"origin", vec3_json(m_plane_origin)},
                  {"x", vec3_json(m_plane_x)},
                  {"y", vec3_json(m_plane_y)},
                  {"n", vec3_json(m_plane_n)},
                  {"on_face", m_on_face}}},
                {"sketches", std::move(sketches)},
                {"features", std::move(features)}};

    std::ofstream out(into_u8(path), std::ios::binary);
    if (!out)
    {
        show_error(this, _L("Could not write that CAD file."));
        return;
    }
    out << doc.dump(2) << '\n';
    if (!out)
    {
        show_error(this, _L("Could not write that CAD file."));
        return;
    }
    m_cad_path = path;
    update_status();
    if (m_status)
        m_status->SetLabel(m_status->GetLabel() + "   " + wxString::Format(_L("Saved %s"), chosen.GetFullName()));
}

void CADPanel::open_cad()
{
    wxFileName current(m_cad_path);
    const wxString dir = m_cad_path.empty() ? wxString() : current.GetPath();
    wxFileDialog dlg(this, _L("Open CAD history"), dir, "", _L("Pheinox CAD") + " (*.pcad)|*.pcad",
                     wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dlg.ShowModal() != wxID_OK)
        return;
    const wxString path = dlg.GetPath();
    std::ifstream in(into_u8(path));
    if (!in)
    {
        show_error(this, _L("Could not read that CAD file."));
        return;
    }
    json doc;
    try
    {
        doc = json::parse(in);
    }
    catch (const std::exception &ex)
    {
        show_error(this, wxString(_L("Could not read that CAD file.")) + "\n" + from_u8(ex.what()));
        return;
    }
    CADFile file;
    if (const wxString error = read_cad_json(doc, file); !error.empty())
    {
        show_error(this, error);
        return;
    }

    // Drop the canvas link before swapping, so the old sketch is not written into the loaded one.
    m_active_sketch = 0;
    m_sketches = std::move(file.sketches);
    m_features = std::move(file.features);
    m_tip = file.tip;
    m_next_sketch = file.next_sketch;
    m_preview_sig = 0;
    m_cad_path = path;
    forget_platter_object();
    m_part.clear();
    m_anchor = Vec3d::Zero();
    if (m_view)
        m_view->clear();

    if (file.has_depth && m_depth)
        m_depth->SetValue(file.depth);
    if (file.has_z0 && m_from_z)
        m_from_z->SetValue(file.z0);
    if (file.has_preview)
        m_preview_mode = file.preview;

    int active = file.active;
    if (find_sketch(active) == nullptr && m_tip >= 0 && size_t(m_tip) < m_features.size())
        active = m_features[size_t(m_tip)].sketch_id;
    if (find_sketch(active) == nullptr)
    {
        active = 0;
        for (const CADSketch &sketch : m_sketches)
            active = sketch.id;
    }
    if (active > 0)
        open_sketch(active);
    else
        arm_bed_plane();

    if (file.has_workbench)
        set_workbench(file.workbench);
    look_at_sketch();

    wxString error;
    if (!rebuild_part(&error))
        show_error(this, error);
    refresh_history();
    m_preview_sig = 0;
    update_preview();
    update_status();
}

} // namespace GUI
} // namespace Slic3r
