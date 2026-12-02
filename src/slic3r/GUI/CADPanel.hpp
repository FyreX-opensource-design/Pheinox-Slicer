///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#ifndef slic3r_CADPanel_hpp_
#define slic3r_CADPanel_hpp_

#include <wx/panel.h>
#include <wx/string.h>

#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <vector>

#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ObjectID.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"

class wxToggleButton;
class wxSpinCtrlDouble;
class wxStaticText;
class wxButton;
class wxListBox;

namespace Slic3r
{
namespace GUI
{
class CADSolidView;
}
}

namespace Slic3r
{
class ModelObject;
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
    // Construction geometry is drawn and snapped, and is not part of an extrude or cut.
    bool construction{false};
    bool horizontal{false};
    bool vertical{false};
    bool lock_length{false};
    double length{0.};
};

enum class CADPreview
{
    Extrude,
    Cut,
    Off
};

// A sketch is a tree node. Extrude and cut features point at one and read its
// lines again on every rebuild, so editing the sketch updates the solid.
struct CADSketch
{
    int id{0};
    wxString name;
    Vec3d origin{Vec3d::Zero()};
    Vec3d axis_x{Vec3d::UnitX()};
    Vec3d axis_y{Vec3d::UnitY()};
    Vec3d normal{Vec3d::UnitZ()};
    std::vector<CADEntity> entities;
    std::vector<std::vector<CADEntity>> undo;
};

enum class CADFeatureKind
{
    Sketch,
    Extrude,
    Cut
};

struct CADFeature
{
    CADFeatureKind kind{CADFeatureKind::Sketch};
    int sketch_id{0};
    double depth{10.};
    double z0{0.};
    wxString name;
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
    void set_reference(const ExPolygons &outline);
    void set_grid(double mm);
    void set_construction_mode(bool on);
    void toggle_construction_selected();
    bool constrain_selected(bool horizontal, bool vertical, bool set_length, double length);
    void activate_sketch(const wxString &key);
    void reset_sketches();
    // Regions from a stored sketch, including chained lines and skipping construction.
    ExPolygons regions_from(const std::vector<CADEntity> &entities) const;
    void load_document(const std::vector<CADEntity> &entities, const std::vector<std::vector<CADEntity>> &undo);
    void store_document(std::vector<CADEntity> &entities, std::vector<std::vector<CADEntity>> &undo) const;
    wxString status_text() const;
    // Mouse motion and cursor updates. Does not rebuild the solid.
    std::function<void()> changed;
    // A line was finished, deleted, undone, or constrained.
    std::function<void()> committed;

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
    void commit_edit();
    void solve(CADEntity &entity) const;
    double display_grid() const;
    Polygons entity_polygons(const CADEntity &e) const;
    std::vector<wxPoint> region_screen_points(const Polygon &poly) const;

    struct SketchDoc
    {
        std::vector<CADEntity> entities;
        std::vector<std::vector<CADEntity>> undo;
    };

    CADTool m_tool{CADTool::Select};
    std::vector<CADEntity> m_entities;
    std::vector<std::vector<CADEntity>> m_undo;
    std::map<wxString, SketchDoc> m_docs;
    wxString m_doc_key{"bed"};
    double m_grid{1.};
    bool m_construct_new{false};
    ExPolygons m_regions;
    ExPolygons m_reference;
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
    void apply_feature(bool cut);
    void publish_part();
    void sketch_on_face();
    void sketch_on_bed();
    void reset_part();
    void update_preview();
    void refresh_history();
    void delete_feature();
    void update_feature_depth();
    bool rebuild_part(wxString *error);
    bool replay(int tip, indexed_triangle_set &out, wxString &error);
    void forget_platter_object();
    wxString sketch_label() const;
    wxString history_row(size_t index) const;
    ModelObject *find_part() const;
    CADSketch *find_sketch(int id);
    const CADSketch *find_sketch(int id) const;
    void save_active_sketch();
    void open_sketch(int id);
    int find_sketch_on_plane() const;
    int make_sketch(const wxString &name);
    int ensure_sketch();
    void on_sketch_commit();
    void on_history_pick();

    CADCanvas *m_canvas{nullptr};
    CADSolidView *m_view{nullptr};
    std::vector<std::pair<CADTool, wxToggleButton *>> m_tools;
    wxSpinCtrlDouble *m_from_z{nullptr};
    wxStaticText *m_from_lbl{nullptr};
    wxSpinCtrlDouble *m_depth{nullptr};
    wxStaticText *m_status{nullptr};
    wxButton *m_extrude{nullptr};
    wxListBox *m_history{nullptr};
    std::vector<CADSketch> m_sketches;
    std::vector<CADFeature> m_features;
    int m_active_sketch{0};
    // Last feature included in the 3D view. Later rows stay in the list.
    int m_tip{-1};
    int m_next_sketch{0};
    bool m_history_guard{false};
    uint64_t m_preview_sig{0};
    CADPreview m_preview_mode{CADPreview::Extrude};
    // Active sketch plane. The bed plane is world XY. A selected face replaces it.
    bool m_on_face{false};
    Vec3d m_plane_origin{Vec3d::Zero()};
    Vec3d m_plane_x{Vec3d::UnitX()};
    Vec3d m_plane_y{Vec3d::UnitY()};
    Vec3d m_plane_n{Vec3d::UnitZ()};
    // Sketch-space solid. Features union or cut this, then the same platter object is updated.
    indexed_triangle_set m_part;
    ObjectID m_part_id;
    bool m_has_part{false};
    Vec3d m_anchor{Vec3d::Zero()};
};

} // namespace GUI
} // namespace Slic3r

#endif
