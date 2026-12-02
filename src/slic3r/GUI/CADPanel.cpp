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
#include "Widgets/UIColors.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/SlicesToTriangleMesh.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/dcbuffer.h>
#include <wx/image.h>
#include <wx/listbox.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statline.h>
#include <wx/stattext.h>
#include <wx/tglbtn.h>

#include <algorithm>
#include <cmath>
#include <cstring>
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
        const bool open_chain = !e.construction && (e.type == CADTool::Line || e.type == CADTool::Polyline) && !e.closed;
        if (!open_chain)
            continue;
        for (size_t i = 1; i < e.pts.size(); ++i)
            add_seg(e.pts[i - 1], e.pts[i]);
        if (e.pts.size() >= 3 && (e.pts.front() - e.pts.back()).norm() < weld)
            add_seg(e.pts.back(), e.pts.front());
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

} // namespace

// Orbit view of the solid. Left click selects a planar face. Right-drag orbits.
class CADSolidView : public wxPanel
{
public:
    explicit CADSolidView(wxWindow *parent);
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
        if (m_picked.empty() && m_selected < 0)
            return;
        m_picked.clear();
        m_selected = -1;
        m_hover = -1;
        Refresh();
        if (selection_changed)
            selection_changed();
    }
    void set_preview(indexed_triangle_set add, indexed_triangle_set cut);
    bool face_frame(int face, Vec3d &origin, Vec3d &axis_x, Vec3d &axis_y, Vec3d &normal, ExPolygons &outline) const;
    std::function<void()> selection_changed;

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
    int pick_face(int sx, int sy);
    void on_paint(wxPaintEvent &);
    void on_left_down(wxMouseEvent &e);
    void on_left_up(wxMouseEvent &e);
    void on_right_down(wxMouseEvent &e);
    void on_right_up(wxMouseEvent &);
    void on_middle_down(wxMouseEvent &e);
    void on_middle_up(wxMouseEvent &);
    void on_motion(wxMouseEvent &e);
    void on_wheel(wxMouseEvent &e);

    indexed_triangle_set m_mesh;
    indexed_triangle_set m_preview_add;
    indexed_triangle_set m_preview_cut;
    std::vector<Face> m_faces;
    std::vector<int> m_tri_face;
    int m_selected{-1};
    std::set<int> m_picked;
    int m_hover{-1};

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
    Bind(wxEVT_SIZE, [this](wxSizeEvent &e)
         {
             Refresh();
             e.Skip();
         });
}

void CADSolidView::clear()
{
    m_mesh.clear();
    m_faces.clear();
    m_tri_face.clear();
    m_preview_add.clear();
    m_preview_cut.clear();
    m_picked.clear();
    m_selected = -1;
    m_hover = -1;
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
    m_selected = -1;
    m_hover = -1;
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
                    if (planes[other].n.dot(planes[seed].n) > 0.999 &&
                        std::abs(planes[other].d - planes[seed].d) < 0.05)
                    {
                        m_tri_face[other] = fid;
                        grow.push(other);
                    }
                }
            }
        }
        Face &face = m_faces.back();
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

void CADSolidView::set_preview(indexed_triangle_set add, indexed_triangle_set cut)
{
    m_preview_add = std::move(add);
    m_preview_cut = std::move(cut);
    Refresh();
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
    m_right = m_forward.cross(Vec3d::UnitZ()).normalized();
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

int CADSolidView::pick_face(int sx, int sy)
{
    const wxSize sz = GetClientSize();
    update_camera(sz.x, sz.y);
    if (m_pixels_per_mm <= 0. || m_mesh.indices.empty())
        return -1;
    const double x = (sx - m_vw * 0.5) / m_pixels_per_mm;
    const double y = -(sy - m_vh * 0.5) / m_pixels_per_mm;
    const Vec3d dir = m_forward;
    const Vec3d origin = m_target + m_right * x + m_up * y - m_forward * (m_dist + m_radius);
    double best = 1e30;
    int best_tri = -1;
    for (int t = 0; t < int(m_mesh.indices.size()); ++t)
    {
        const Vec3d v0 = m_mesh.vertices[size_t(m_mesh.indices[t][0])].cast<double>();
        const Vec3d v1 = m_mesh.vertices[size_t(m_mesh.indices[t][1])].cast<double>();
        const Vec3d v2 = m_mesh.vertices[size_t(m_mesh.indices[t][2])].cast<double>();
        const Vec3d e1 = v1 - v0;
        const Vec3d e2 = v2 - v0;
        const Vec3d pvec = dir.cross(e2);
        const double det = e1.dot(pvec);
        if (std::abs(det) < 1e-10)
            continue;
        const double inv = 1.0 / det;
        const Vec3d s = origin - v0;
        const double u = s.dot(pvec) * inv;
        if (u < 0. || u > 1.)
            continue;
        const Vec3d q = s.cross(e1);
        const double v = dir.dot(q) * inv;
        if (v < 0. || u + v > 1.)
            continue;
        const double dist = e2.dot(q) * inv;
        if (dist > 1e-4 && dist < best)
        {
            best = dist;
            best_tri = t;
        }
    }
    if (best_tri < 0 || size_t(best_tri) >= m_tri_face.size())
        return -1;
    return m_tri_face[size_t(best_tri)];
}

void CADSolidView::on_paint(wxPaintEvent &)
{
    wxAutoBufferedPaintDC dc(this);
    const wxSize sz = GetClientSize();
    const bool dark = IsDarkMode();
    const wxColour bg = dark ? wxColour(13, 17, 23) : wxColour(245, 247, 250);
    dc.SetBackground(wxBrush(bg));
    dc.Clear();
    if (sz.x < 2 || sz.y < 2)
        return;
    if (m_mesh.indices.empty())
    {
        dc.SetTextForeground(dark ? wxColour(160, 170, 180) : wxColour(80, 90, 100));
        dc.DrawText(_L("Extrude a sketch to see the part here"), FromDIP(12), FromDIP(12));
        return;
    }
    const int step = m_fast ? 2 : 1;
    const int rw = std::max(1, sz.x / step);
    const int rh = std::max(1, sz.y / step);
    update_camera(rw, rh);
    std::vector<float> zbuf(size_t(rw * rh), 1e30f);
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
        Vec3d n = Vec3d::UnitZ();
        if (face >= 0)
            n = m_faces[size_t(face)].normal;
        const float shade = float(std::clamp(0.35 + 0.65 * std::abs(n.dot(m_forward)), 0.35, 1.0));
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
    wxImage img(rw, rh, false);
    std::memcpy(img.GetData(), rgb.data(), rgb.size());
    if (step != 1)
        img.Rescale(sz.x, sz.y, wxIMAGE_QUALITY_NEAREST);
    dc.DrawBitmap(wxBitmap(img), 0, 0, false);

    auto draw_seg = [&](const Vec3d &a, const Vec3d &b, const wxColour &col, int width)
    {
        update_camera(sz.x, sz.y);
        double ax, ay, ad, bx, by, bd;
        if (!project(a, ax, ay, ad) || !project(b, bx, by, bd))
            return;
        dc.SetPen(wxPen(col, width));
        dc.DrawLine(wxPoint(int(std::lround(ax)), int(std::lround(ay))), wxPoint(int(std::lround(bx)), int(std::lround(by))));
    };
    const double axis_len = std::max(12.0, m_radius * 0.35);
    draw_seg(Vec3d::Zero(), Vec3d(axis_len, 0., 0.), wxColour(220, 80, 80), 2);
    draw_seg(Vec3d::Zero(), Vec3d(0., axis_len, 0.), wxColour(70, 170, 90), 2);
    draw_seg(Vec3d::Zero(), Vec3d(0., 0., axis_len), wxColour(80, 140, 230), 2);
    for (int id : m_picked)
    {
        if (id < 0 || size_t(id) >= m_faces.size())
            continue;
        const Face &face = m_faces[size_t(id)];
        for (const auto &e : face.edges)
            draw_seg(e.first, e.second, wxColour(255, 220, 120), 2);
        draw_seg(face.origin, face.origin + face.normal * std::max(8.0, m_radius * 0.3), wxColour(255, 210, 60), 3);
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
    dc.SetTextForeground(dark ? wxColour(180, 188, 196) : wxColour(50, 60, 70));
    dc.DrawText(m_picked.empty() ? _L("Left-click a face. Shift-click adds faces. Wheel zooms.")
                                 : _L("Green preview extrudes. Red preview cuts. Shift-click adds faces."),
                FromDIP(8), FromDIP(8));
}

void CADSolidView::on_left_down(wxMouseEvent &e)
{
    m_left_btn = true;
    m_moved = false;
    m_press = e.GetPosition();
    m_last = m_press;
}

void CADSolidView::on_left_up(wxMouseEvent &e)
{
    m_left_btn = false;
    if (!m_moved)
    {
        const int face = pick_face(e.GetPosition().x, e.GetPosition().y);
        if (e.ShiftDown())
        {
            if (face >= 0)
            {
                if (m_picked.count(face))
                    m_picked.erase(face);
                else
                    m_picked.insert(face);
                m_selected = face;
            }
        }
        else
        {
            m_picked.clear();
            m_selected = face;
            if (face >= 0)
                m_picked.insert(face);
        }
        if (selection_changed)
            selection_changed();
    }
    m_fast = false;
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
    if (m_right_btn)
    {
        m_yaw -= d.x * 0.008;
        m_pitch = std::clamp(m_pitch - d.y * 0.008, -1.35, 1.35);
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
        return;
    }
    const int hover = pick_face(e.GetPosition().x, e.GetPosition().y);
    if (hover != m_hover)
    {
        m_hover = hover;
        Refresh();
    }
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
    }
    wxString hint;
    if (m_drawing && (m_tool == CADTool::Line || m_tool == CADTool::Polyline))
        hint = _L("click the next corner, click the start point to close, Enter to close, Esc to cancel");
    else if (m_drawing)
        hint = _L("click to finish, Esc to cancel");
    else if (m_tool == CADTool::Select)
        hint = _L("click a line to select it, Delete removes it");
    else if (m_tool == CADTool::Line || m_tool == CADTool::Polyline)
        hint = _L("click corners; the shape closes when you click the first point");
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
        out.push_back(std::move(poly));
    }
    else if (e.type == CADTool::Circle && e.pts.size() >= 2)
    {
        const double r = (e.pts[1] - e.pts[0]).norm();
        if (r < 1e-6)
            return out;
        Polygon poly = make_circle_num_segments(scale_(r), 64);
        poly.translate(Point::new_scale(e.pts[0].x(), e.pts[0].y()));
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
            out.push_back(std::move(poly));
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
    return best;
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

void CADCanvas::on_left_down(wxMouseEvent &e)
{
    SetFocus();
    if (e.MiddleIsDown())
        return;
    const Vec2d raw = to_mm(e.GetPosition());
    const Vec2d mm = snap(raw, e.AltDown());
    m_cursor = mm;

    if (m_tool == CADTool::Select)
    {
        const int ent = pick_entity(mm);
        const int region = ent < 0 ? pick_region(mm) : -1;
        if (!e.ShiftDown())
        {
            m_selected_regions.clear();
            m_selected_entities.clear();
        }
        if (ent >= 0)
        {
            if (m_selected_entities.count(ent))
                m_selected_entities.erase(ent);
            else
                m_selected_entities.insert(ent);
        }
        else if (region >= 0)
        {
            if (m_selected_regions.count(region))
                m_selected_regions.erase(region);
            else
                m_selected_regions.insert(region);
        }
        Refresh();
        notify();
        return;
    }

    const bool chain = m_tool == CADTool::Polyline || m_tool == CADTool::Line;
    if (!m_drawing)
    {
        m_drawing = true;
        m_current = CADEntity{};
        m_current.type = m_tool;
        m_current.construction = m_construct_new;
        m_current.pts.push_back(mm);
        if (!chain)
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

    m_current.pts.back() = mm;
    finish_current();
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
    m_cursor = snap(to_mm(e.GetPosition()), e.AltDown());
    if (m_drawing && !m_current.pts.empty())
    {
        if (m_tool == CADTool::Polyline || m_tool == CADTool::Line)
        {
            // rubber-band is the cursor; keep last committed point
        }
        else if (m_current.pts.size() >= 2)
            m_current.pts.back() = m_cursor;
        else
            m_current.pts.push_back(m_cursor);
    }
    const int hover = pick_region(m_cursor);
    if (hover != m_hover_region)
        m_hover_region = hover;
    Refresh();
    notify();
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
    auto *root = new wxBoxSizer(wxHORIZONTAL);

    auto *tools = new wxBoxSizer(wxVERTICAL);
    tools->AddSpacer(8);
    auto add_tool = [&](CADTool t, const wxString &label)
    {
        auto *btn = new wxToggleButton(this, wxID_ANY, label, wxDefaultPosition, wxSize(FromDIP(92), FromDIP(32)));
        style_tool_button(btn, t == CADTool::Select);
        btn->SetValue(t == CADTool::Select);
        btn->Bind(wxEVT_TOGGLEBUTTON, [this, t](wxCommandEvent &) { on_tool(t); });
        tools->Add(btn, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
        m_tools.emplace_back(t, btn);
    };
    add_tool(CADTool::Select, _L("Select"));
    add_tool(CADTool::Line, _L("Line"));
    add_tool(CADTool::Rect, _L("Rectangle"));
    add_tool(CADTool::Circle, _L("Circle"));
    add_tool(CADTool::Polyline, _L("Polyline"));

    auto *del = new wxButton(this, wxID_ANY, _L("Delete"));
    del->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->delete_selection(); });
    tools->Add(del, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *undo = new wxButton(this, wxID_ANY, _L("Undo"));
    undo->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->undo(); });
    tools->Add(undo, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *clear = new wxButton(this, wxID_ANY, _L("Clear"));
    clear->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_canvas->clear_sketch(); });
    tools->Add(clear, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *grid_lbl = new wxStaticText(this, wxID_ANY, _L("Grid mm"));
    grid_lbl->SetForegroundColour(UIColors::PanelForeground());
    tools->Add(grid_lbl, 0, wxLEFT | wxRIGHT, FromDIP(6));
    auto *grid = new wxSpinCtrlDouble(this, wxID_ANY, "1.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.01,
                                      10.0, 1.0, 0.01);
    grid->SetDigits(2);
    grid->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &evt)
               {
                   if (m_canvas)
                       m_canvas->set_grid(static_cast<wxSpinCtrlDouble *>(evt.GetEventObject())->GetValue());
               });
    tools->Add(grid, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *construct = new wxToggleButton(this, wxID_ANY, _L("Construct"));
    construct->Bind(wxEVT_TOGGLEBUTTON, [this, construct](wxCommandEvent &)
                    {
                        if (m_canvas)
                            m_canvas->set_construction_mode(construct->GetValue());
                    });
    tools->Add(construct, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *as_construct = new wxButton(this, wxID_ANY, _L("As construction"));
    as_construct->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
                       {
                           if (m_canvas)
                               m_canvas->toggle_construction_selected();
                       });
    tools->Add(as_construct, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *horiz = new wxButton(this, wxID_ANY, _L("Horizontal"));
    horiz->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
                {
                    if (m_canvas && !m_canvas->constrain_selected(true, false, false, 0))
                        show_error(this, _L("Select a line first."));
                });
    tools->Add(horiz, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *vert = new wxButton(this, wxID_ANY, _L("Vertical"));
    vert->Bind(wxEVT_BUTTON, [this](wxCommandEvent &)
               {
                   if (m_canvas && !m_canvas->constrain_selected(false, true, false, 0))
                       show_error(this, _L("Select a line first."));
               });
    tools->Add(vert, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *len = new wxSpinCtrlDouble(this, wxID_ANY, "10.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.01,
                                     10000.0, 10.0, 0.1);
    len->SetDigits(3);
    tools->Add(len, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    auto *set_len = new wxButton(this, wxID_ANY, _L("Set length"));
    set_len->Bind(wxEVT_BUTTON, [this, len](wxCommandEvent &)
                  {
                      if (m_canvas && !m_canvas->constrain_selected(false, false, true, len->GetValue()))
                          show_error(this, _L("Select a line or circle first."));
                  });
    tools->Add(set_len, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(6));
    tools->AddStretchSpacer(1);

    m_canvas = new CADCanvas(this);
    m_canvas->changed = [this]()
    {
        update_status();
        update_preview();
    };
    m_canvas->committed = [this]() { on_sketch_commit(); };
    m_view = new CADSolidView(this);
    m_view->selection_changed = [this]()
    {
        update_status();
        update_preview();
    };

    auto *right = new wxBoxSizer(wxVERTICAL);
    auto *title = new wxStaticText(this, wxID_ANY, _L("Solid"));
    wxFont f = title->GetFont();
    f.MakeBold();
    title->SetFont(f);
    title->SetForegroundColour(UIColors::PanelForeground());
    right->Add(title, 0, wxALL, FromDIP(8));
    auto *hint = new wxStaticText(
        this, wxID_ANY,
        _L("Shift-click faces to extrude or cut only those. Green is the extrude preview, red is the cut. History rebuilds the part. Wheel zooms without stretching it."));
    hint->Wrap(FromDIP(200));
    hint->SetForegroundColour(UIColors::PanelForeground());
    right->Add(hint, 0, wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    m_from_lbl = new wxStaticText(this, wxID_ANY, _L("From Z (mm)"));
    m_from_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(m_from_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    m_from_z = new wxSpinCtrlDouble(this, wxID_ANY, "0.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.0,
                                    10000.0, 0.0, 0.5);
    m_from_z->SetDigits(2);
    m_from_z->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { update_preview(); });
    right->Add(m_from_z, 0, wxEXPAND | wxALL, FromDIP(8));
    auto *depth_lbl = new wxStaticText(this, wxID_ANY, _L("Depth (mm)"));
    depth_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(depth_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    m_depth = new wxSpinCtrlDouble(this, wxID_ANY, "10.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.1,
                                   1000.0, 10.0, 0.5);
    m_depth->SetDigits(2);
    m_depth->Bind(wxEVT_SPINCTRLDOUBLE, [this](wxCommandEvent &) { update_preview(); });
    right->Add(m_depth, 0, wxEXPAND | wxALL, FromDIP(8));
    auto *on_face = new wxButton(this, wxID_ANY, _L("Sketch on face"));
    on_face->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { sketch_on_face(); });
    right->Add(on_face, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *on_bed = new wxButton(this, wxID_ANY, _L("Sketch on bed"));
    on_bed->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { sketch_on_bed(); });
    right->Add(on_bed, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    m_extrude = new wxButton(this, wxID_ANY, _L("Extrude"));
    m_extrude->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { extrude(); });
    right->Add(m_extrude, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *preview_lbl = new wxStaticText(this, wxID_ANY, _L("Preview"));
    preview_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(preview_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    auto *preview = new wxChoice(this, wxID_ANY);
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
    auto *cut = new wxButton(this, wxID_ANY, _L("Cut"));
    cut->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { apply_feature(true); });
    right->Add(cut, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *fresh = new wxButton(this, wxID_ANY, _L("New part"));
    fresh->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { reset_part(); });
    right->Add(fresh, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *hist_lbl = new wxStaticText(this, wxID_ANY, _L("History"));
    hist_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(hist_lbl, 0, wxLEFT | wxRIGHT | wxTOP, FromDIP(8));
    m_history = new wxListBox(this, wxID_ANY);
    m_history->SetMinSize(wxSize(FromDIP(180), FromDIP(220)));
    m_history->Bind(wxEVT_LISTBOX, [this](wxCommandEvent &) { on_history_pick(); });
    right->Add(m_history, 1, wxEXPAND | wxALL, FromDIP(8));
    auto *update_depth = new wxButton(this, wxID_ANY, _L("Update depth"));
    update_depth->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { update_feature_depth(); });
    right->Add(update_depth, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *del_feat = new wxButton(this, wxID_ANY, _L("Delete feature"));
    del_feat->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { delete_feature(); });
    right->Add(del_feat, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));

    auto *views = new wxBoxSizer(wxHORIZONTAL);
    views->Add(m_canvas, 1, wxEXPAND);
    views->Add(m_view, 1, wxEXPAND);
    auto *center = new wxBoxSizer(wxVERTICAL);
    center->Add(views, 1, wxEXPAND);
    m_status = new wxStaticText(this, wxID_ANY, "");
    m_status->SetForegroundColour(UIColors::PanelForeground());
    center->Add(m_status, 0, wxEXPAND | wxALL, FromDIP(6));

    root->Add(tools, 0, wxEXPAND);
    root->Add(new wxStaticLine(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxLI_VERTICAL), 0, wxEXPAND);
    root->Add(center, 1, wxEXPAND);
    root->Add(new wxStaticLine(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxLI_VERTICAL), 0, wxEXPAND);
    root->Add(right, 0, wxEXPAND);
    SetSizer(root);
    sketch_on_bed();
}

void CADPanel::style_tool_button(wxToggleButton *btn, bool selected)
{
    btn->SetBackgroundColour(selected ? UIColors::TabBackgroundSelected() : UIColors::TabBackgroundNormal());
    btn->SetForegroundColour(selected ? UIColors::TabTextSelected() : UIColors::TabTextNormal());
}

void CADPanel::on_tool(CADTool tool)
{
    set_tool(tool);
}

void CADPanel::set_tool(CADTool tool)
{
    m_canvas->set_tool(tool);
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
    if (m_on_face)
        text += _L("   Drawing on the selected face.");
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
    m_on_face = sketch->normal.dot(Vec3d::UnitZ()) < 0.999 || sketch->origin.norm() > 0.05;
    if (m_from_lbl)
        m_from_lbl->SetLabel(m_on_face ? _L("Offset along face (mm)") : _L("From Z (mm)"));
    m_canvas->load_document(sketch->entities, sketch->undo);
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

void CADPanel::sketch_on_bed()
{
    m_plane_origin = Vec3d::Zero();
    m_plane_x = Vec3d::UnitX();
    m_plane_y = Vec3d::UnitY();
    m_plane_n = Vec3d::UnitZ();
    if (m_canvas)
        m_canvas->set_reference({});
    ensure_sketch();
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
    sketch_on_bed();
    update_preview();
}

void CADPanel::on_sketch_commit()
{
    save_active_sketch();
    bool used = false;
    const int last = std::min(m_tip, int(m_features.size()) - 1);
    for (int i = 0; i <= last; ++i)
    {
        const CADFeature &feature = m_features[size_t(i)];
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
        return;
    save_active_sketch();
    m_tip = index;
    if (feature.kind != CADFeatureKind::Sketch)
    {
        if (m_depth)
            m_depth->SetValue(feature.depth);
        if (m_from_z)
            m_from_z->SetValue(feature.z0);
    }
    open_sketch(feature.sketch_id);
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
    const Vec3d sweep = cut ? -sketch.normal : sketch.normal;
    const double extra = overlap ? 0.05 : 0.0;
    const Vec3d start = sketch.origin + sketch.normal * feature.z0 - sweep * extra;
    return extrude_profile(profile, start, sketch.axis_x, sketch.axis_y, sweep, std::max(0.05, feature.depth + extra));
}

wxString CADPanel::history_row(size_t index) const
{
    const CADFeature &feature = m_features[index];
    const CADSketch *sketch = find_sketch(feature.sketch_id);
    const wxString name = sketch ? sketch->name : feature.name;
    wxString row = int(index) == m_tip ? "> " : int(index) > m_tip ? "· " : "  ";
    if (feature.kind == CADFeatureKind::Sketch)
        row += name;
    else
    {
        const wxString op = feature.kind == CADFeatureKind::Cut ? wxString(_L("Cut")) : wxString(_L("Extrude"));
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
        if (feature.kind == CADFeatureKind::Sketch)
            continue;
        const CADSketch *sketch = find_sketch(feature.sketch_id);
        if (!sketch)
        {
            error = wxString::Format(_L("Feature %d has no sketch."), i + 1);
            return false;
        }
        const ExPolygons profile = m_canvas->regions_from(sketch->entities);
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
            ghost(m_canvas->regions(), m_plane_origin, m_plane_x, m_plane_y, m_plane_n,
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
        sketch_on_bed();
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
    if (feature.kind == CADFeatureKind::Sketch)
    {
        show_error(this, _L("Select an extrude or cut to change its depth."));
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

} // namespace GUI
} // namespace Slic3r
