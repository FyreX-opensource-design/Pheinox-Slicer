///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#ifndef slic3r_CADPanel_hpp_
#define slic3r_CADPanel_hpp_

#include <wx/panel.h>
#include <wx/string.h>

#include <functional>
#include <set>
#include <vector>

#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Point.hpp"

class wxToggleButton;
class wxSpinCtrlDouble;
class wxStaticText;
class wxButton;

namespace Slic3r
{
namespace GUI
{

enum class CADTool
{
    Select,
    Line,
    Rect,
    Circle,
    Polyline
};

struct CADEntity
{
    CADTool type{CADTool::Line};
    std::vector<Vec2d> pts;
    bool closed{false};
};

class CADCanvas : public wxPanel
{
public:
    explicit CADCanvas(wxWindow *parent);

    void set_tool(CADTool tool);
    CADTool tool() const { return m_tool; }
    void clear_sketch();
    void delete_selection();
    void undo();
    const ExPolygons &regions() const { return m_regions; }
    const std::set<int> &selected_regions() const { return m_selected_regions; }
    bool has_closed_regions() const { return !m_regions.empty(); }
    wxString status_text() const;
    std::function<void()> changed;

private:
    void on_paint(wxPaintEvent &);
    void on_left_down(wxMouseEvent &);
    void on_left_up(wxMouseEvent &);
    void on_motion(wxMouseEvent &);
    void on_wheel(wxMouseEvent &);
    void on_key(wxKeyEvent &);
    void on_size(wxSizeEvent &);

    Vec2d to_mm(const wxPoint &pt) const;
    wxPoint to_screen(const Vec2d &mm) const;
    Vec2d snap(const Vec2d &mm, bool disable) const;
    void rebuild_regions();
    int pick_region(const Vec2d &mm) const;
    int pick_entity(const Vec2d &mm) const;
    void push_undo();
    void finish_current();
    void cancel_current();
    void notify();
    Polygons entity_polygons(const CADEntity &e) const;
    std::vector<wxPoint> region_screen_points(const Polygon &poly) const;

    CADTool m_tool{CADTool::Select};
    std::vector<CADEntity> m_entities;
    std::vector<std::vector<CADEntity>> m_undo;
    ExPolygons m_regions;
    std::set<int> m_selected_regions;
    std::set<int> m_selected_entities;
    int m_hover_region{-1};

    bool m_drawing{false};
    CADEntity m_current;
    Vec2d m_cursor{0., 0.};

    double m_zoom{6.}; // px per mm
    wxPoint m_pan{0, 0};
    bool m_panning{false};
    wxPoint m_pan_last{0, 0};
};

class CADPanel : public wxPanel
{
public:
    explicit CADPanel(wxWindow *parent);

    void set_tool(CADTool tool);
    void extrude();

private:
    void update_status();
    void style_tool_button(wxToggleButton *btn, bool selected);
    void on_tool(CADTool tool);

    CADCanvas *m_canvas{nullptr};
    std::vector<std::pair<CADTool, wxToggleButton *>> m_tools;
    wxSpinCtrlDouble *m_depth{nullptr};
    wxStaticText *m_status{nullptr};
    wxButton *m_extrude{nullptr};
};

} // namespace GUI
} // namespace Slic3r

#endif
