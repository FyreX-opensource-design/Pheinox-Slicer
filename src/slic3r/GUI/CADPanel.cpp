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
#include "libslic3r/Polygon.hpp"
#include "libslic3r/SlicesToTriangleMesh.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <wx/button.h>
#include <wx/dcbuffer.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statline.h>
#include <wx/stattext.h>
#include <wx/tglbtn.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace Slic3r
{
namespace GUI
{

namespace
{

constexpr double GRID_MM = 1.0;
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

} // namespace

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
    notify();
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
    notify();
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
    notify();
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
    return wxString::Format("%s   X %.2f  Y %.2f mm   %s", tool, m_cursor.x(), m_cursor.y(),
                            m_drawing ? _L("click to finish, Esc to cancel")
                                      : (m_tool == CADTool::Select ? _L("click a region to select it for extrude")
                                                                   : _L("click to start")));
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
    Vec2d best = {std::round(mm.x() / GRID_MM) * GRID_MM, std::round(mm.y() / GRID_MM) * GRID_MM};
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
    else if (e.type == CADTool::Polyline && e.closed && e.pts.size() >= 3)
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

void CADCanvas::rebuild_regions()
{
    Polygons closed;
    for (const CADEntity &e : m_entities)
        append(closed, entity_polygons(e));
    m_regions = atomic_regions(closed);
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
    else if (m_current.type == CADTool::Polyline && m_current.closed && m_current.pts.size() >= 3)
        ok = true;
    if (ok)
    {
        push_undo();
        m_entities.push_back(m_current);
        rebuild_regions();
    }
    m_drawing = false;
    m_current = CADEntity{};
    Refresh();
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
    const int x0 = int(std::floor(mn.x() / GRID_MM));
    const int x1 = int(std::ceil(mx.x() / GRID_MM));
    const int y0 = int(std::floor(mn.y() / GRID_MM));
    const int y1 = int(std::ceil(mx.y() / GRID_MM));
    dc.SetPen(wxPen(grid_col(), 1));
    for (int x = x0; x <= x1; ++x)
    {
        const wxPoint a = to_screen({x * GRID_MM, mn.y()});
        const wxPoint b = to_screen({x * GRID_MM, mx.y()});
        dc.DrawLine(a, b);
    }
    for (int y = y0; y <= y1; ++y)
    {
        const wxPoint a = to_screen({mn.x(), y * GRID_MM});
        const wxPoint b = to_screen({mx.x(), y * GRID_MM});
        dc.DrawLine(a, b);
    }
    dc.SetPen(wxPen(axis_x(), 2));
    dc.DrawLine(to_screen({mn.x(), 0.}), to_screen({mx.x(), 0.}));
    dc.SetPen(wxPen(axis_y(), 2));
    dc.DrawLine(to_screen({0., mn.y()}), to_screen({0., mx.y()}));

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
        dc.SetPen(wxPen(col, width));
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
            dc.SetBrush(wxBrush(col));
            dc.DrawCircle(s, 3);
        }
    };

    for (size_t i = 0; i < m_entities.size(); ++i)
        draw_entity(m_entities[i], m_selected_entities.count(int(i)) ? wxColour(255, 170, 50) : sketch_col(), 2);
    if (m_drawing)
        draw_entity(m_current, wxColour(80, 180, 255), 2);
    if (m_drawing && m_current.type == CADTool::Polyline && !m_current.pts.empty())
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
    const Vec2d mm = snap(to_mm(e.GetPosition()), e.AltDown());
    m_cursor = mm;

    if (m_tool == CADTool::Select)
    {
        const int region = pick_region(mm);
        if (!e.ShiftDown())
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
        else
        {
            const int ent = pick_entity(mm);
            if (ent >= 0)
            {
                if (m_selected_entities.count(ent))
                    m_selected_entities.erase(ent);
                else
                    m_selected_entities.insert(ent);
            }
        }
        Refresh();
        notify();
        return;
    }

    if (!m_drawing)
    {
        m_drawing = true;
        m_current = CADEntity{};
        m_current.type = m_tool;
        m_current.pts.push_back(mm);
        if (m_tool != CADTool::Polyline)
            m_current.pts.push_back(mm);
        Refresh();
        notify();
        return;
    }

    if (m_tool == CADTool::Polyline)
    {
        if (m_current.pts.size() >= 3 && (mm - m_current.pts.front()).norm() * m_zoom < SNAP_PX)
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
        if (m_tool == CADTool::Polyline)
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
        if (m_drawing && m_tool == CADTool::Polyline && m_current.pts.size() >= 3)
        {
            m_current.closed = true;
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
    tools->AddStretchSpacer(1);

    m_canvas = new CADCanvas(this);
    m_canvas->changed = [this]() { update_status(); };

    auto *right = new wxBoxSizer(wxVERTICAL);
    auto *title = new wxStaticText(this, wxID_ANY, _L("Extrude"));
    wxFont f = title->GetFont();
    f.MakeBold();
    title->SetFont(f);
    title->SetForegroundColour(UIColors::PanelForeground());
    right->Add(title, 0, wxALL, FromDIP(8));
    auto *hint = new wxStaticText(
        this, wxID_ANY,
        _L("Draw closed shapes, then click a region (Shift-click for more). Extrude selected faces, or all closed regions if none are selected."));
    hint->Wrap(FromDIP(200));
    hint->SetForegroundColour(UIColors::PanelForeground());
    right->Add(hint, 0, wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    auto *depth_lbl = new wxStaticText(this, wxID_ANY, _L("Depth (mm)"));
    depth_lbl->SetForegroundColour(UIColors::PanelForeground());
    right->Add(depth_lbl, 0, wxLEFT | wxRIGHT, FromDIP(8));
    m_depth = new wxSpinCtrlDouble(this, wxID_ANY, "10.00", wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, 0.1,
                                   1000.0, 10.0, 0.5);
    m_depth->SetDigits(2);
    right->Add(m_depth, 0, wxEXPAND | wxALL, FromDIP(8));
    m_extrude = new wxButton(this, wxID_ANY, _L("Extrude to platter"));
    m_extrude->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { extrude(); });
    right->Add(m_extrude, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, FromDIP(8));
    right->AddStretchSpacer(1);

    auto *center = new wxBoxSizer(wxVERTICAL);
    center->Add(m_canvas, 1, wxEXPAND);
    m_status = new wxStaticText(this, wxID_ANY, "");
    m_status->SetForegroundColour(UIColors::PanelForeground());
    center->Add(m_status, 0, wxEXPAND | wxALL, FromDIP(6));

    root->Add(tools, 0, wxEXPAND);
    root->Add(new wxStaticLine(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxLI_VERTICAL), 0, wxEXPAND);
    root->Add(center, 1, wxEXPAND);
    root->Add(new wxStaticLine(this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxLI_VERTICAL), 0, wxEXPAND);
    root->Add(right, 0, wxEXPAND);
    SetSizer(root);
    update_status();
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
    if (m_status && m_canvas)
        m_status->SetLabel(m_canvas->status_text());
}

void CADPanel::extrude()
{
    if (!m_canvas->has_closed_regions())
    {
        show_error(this, _L("Draw a closed rectangle, circle, or polyline first."));
        return;
    }
    ExPolygons to_ex;
    const auto &sel = m_canvas->selected_regions();
    if (sel.empty())
        to_ex = m_canvas->regions();
    else
        for (int i : sel)
            if (i >= 0 && size_t(i) < m_canvas->regions().size())
                to_ex.push_back(m_canvas->regions()[size_t(i)]);
    to_ex = union_ex(to_ex);
    if (to_ex.empty())
    {
        show_error(this, _L("Select one or more closed sketch regions to extrude."));
        return;
    }
    const double depth = m_depth->GetValue();
    if (depth <= 0.05)
    {
        show_error(this, _L("Extrude depth must be greater than 0."));
        return;
    }
    indexed_triangle_set its = slices_to_mesh(std::vector<ExPolygons>{to_ex}, 0.0, depth, depth);
    if (its.empty())
    {
        show_error(this, _L("Could not build a solid from those regions."));
        return;
    }
    TriangleMesh mesh(its);
    Plater *plater = wxGetApp().plater();
    if (plater)
        plater->take_snapshot(_L("Extrude sketch"));
    ObjectList *list = wxGetApp().obj_list();
    if (!list)
    {
        show_error(this, _L("Could not add the extruded solid to the platter."));
        return;
    }
    list->load_mesh_object(mesh, _u8L("Sketch"));
    if (wxGetApp().mainframe && wxGetApp().mainframe->m_modern_tabbar)
        wxGetApp().mainframe->m_modern_tabbar->SelectTab(ModernTabBar::TAB_PREPARE);
}

} // namespace GUI
} // namespace Slic3r
