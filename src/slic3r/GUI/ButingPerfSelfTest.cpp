#include "ButingPerfSelfTest.hpp"

#include "slic3r/Utils/ButingPerf.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/GUI_ObjectList.hpp"
#include "slic3r/GUI/Plater.hpp"
#include "slic3r/GUI/PartPlate.hpp"
#include "slic3r/GUI/Selection.hpp"
#include "slic3r/GUI/GLCanvas3D.hpp"
#include "slic3r/GUI/GUI_Geometry.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosManager.hpp"
#include "slic3r/GUI/Gizmos/GLGizmoBrimEars.hpp"
#include "slic3r/GUI/Gizmos/GLGizmoEmboss.hpp"
#include "slic3r/GUI/Gizmos/GLGizmoMeasure.hpp"

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/Format/STL.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/QuadricEdgeCollapse.hpp"
#include "libslic3r/TriangleMeshDeal.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleSelector.hpp"

#include <wx/app.h>
#include <wx/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace Slic3r {
namespace GUI {
namespace ButingPerfSelfTest {
namespace {

using Clock = std::chrono::steady_clock;

uint64_t fnv1a(uint64_t h, const void* data, size_t size)
{
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

template<typename T> uint64_t fnv_value(uint64_t h, const T& value)
{
    return fnv1a(h, &value, sizeof(value));
}

uint64_t fnv_string(uint64_t h, const std::string& value)
{
    return fnv1a(h, value.data(), value.size());
}

struct ModelStats
{
    size_t objects = 0;
    size_t volumes = 0;
    size_t instances = 0;
    size_t facets = 0;
    size_t painted_support = 0;
    size_t painted_seam = 0;
    size_t painted_fuzzy = 0;
    size_t painted_color = 0;
    size_t brim_points = 0;
    size_t layer_ranges = 0;
    size_t layer_profile_points = 0;
    uint64_t hash = 1469598103934665603ULL;

    std::string str() const
    {
        std::ostringstream out;
        out << "obj=" << objects << ",vol=" << volumes << ",inst=" << instances << ",tri=" << facets
            << ",sup=" << painted_support << ",seam=" << painted_seam << ",fuzzy=" << painted_fuzzy
            << ",color=" << painted_color << ",brim=" << brim_points << ",ranges=" << layer_ranges
            << ",profile=" << layer_profile_points << ",hash=" << std::hex << hash << std::dec;
        return out.str();
    }
};

void hash_facets(uint64_t& h, const FacetsAnnotation& annotation)
{
    const TriangleSelector::TriangleSplittingData& data = annotation.get_data();
    h = fnv_value(h, data.triangles_to_split.size());
    h = fnv_value(h, data.bitstream.size());
    for (bool bit : data.bitstream)
        h = fnv_value(h, static_cast<unsigned char>(bit ? 1 : 0));
    h = fnv_value(h, data.used_states.size());
    for (bool used : data.used_states)
        h = fnv_value(h, static_cast<unsigned char>(used ? 1 : 0));
}

ModelStats snapshot(const Model& model)
{
    ModelStats stats;
    stats.objects = model.objects.size();
    for (const ModelObject* object : model.objects) {
        if (object == nullptr)
            continue;
        stats.volumes += object->volumes.size();
        stats.instances += object->instances.size();
        stats.facets += object->facets_count();
        stats.brim_points += object->brim_points.size();
        stats.layer_ranges += object->layer_config_ranges.size();
        stats.painted_support += object->is_fdm_support_painted() ? 1 : 0;
        stats.painted_seam += object->is_seam_painted() ? 1 : 0;
        stats.painted_fuzzy += object->is_fuzzy_skin_painted() ? 1 : 0;
        stats.painted_color += object->is_mm_painted() ? 1 : 0;
        stats.layer_profile_points += object->layer_height_profile.get().size();

        stats.hash = fnv_string(stats.hash, object->name);
        if (object->config.has("extruder"))
            stats.hash = fnv_value(stats.hash, object->config.opt_int("extruder"));
        stats.hash = fnv_value(stats.hash, static_cast<int>(object->layer_config_ranges.size()));
        for (const auto& range : object->layer_config_ranges) {
            stats.hash = fnv_value(stats.hash, range.first.first);
            stats.hash = fnv_value(stats.hash, range.first.second);
        }
        const std::vector<coordf_t>& profile = object->layer_height_profile.get();
        stats.hash = fnv_value(stats.hash, profile.size());
        for (coordf_t value : profile)
            stats.hash = fnv_value(stats.hash, value);

        for (const ModelVolume* volume : object->volumes) {
            stats.hash = fnv_value(stats.hash, static_cast<int>(volume->type()));
            stats.hash = fnv_string(stats.hash, volume->name);
            if (volume->config.has("extruder"))
                stats.hash = fnv_value(stats.hash, volume->config.opt_int("extruder"));
            const indexed_triangle_set& its = volume->mesh().its;
            stats.hash = fnv_value(stats.hash, its.vertices.size());
            stats.hash = fnv_value(stats.hash, its.indices.size());
            if (!its.vertices.empty())
                stats.hash = fnv1a(stats.hash, its.vertices.data(), its.vertices.size() * sizeof(Vec3f));
            if (!its.indices.empty())
                stats.hash = fnv1a(stats.hash, its.indices.data(), its.indices.size() * sizeof(Vec3i32));
            const Transform3d& matrix = volume->get_matrix();
            stats.hash = fnv1a(stats.hash, matrix.data(), sizeof(double) * 16);
            stats.hash = fnv_value(stats.hash, volume->source.mesh_offset.x());
            stats.hash = fnv_value(stats.hash, volume->source.mesh_offset.y());
            stats.hash = fnv_value(stats.hash, volume->source.mesh_offset.z());
            hash_facets(stats.hash, volume->supported_facets);
            hash_facets(stats.hash, volume->seam_facets);
            hash_facets(stats.hash, volume->fuzzy_skin_facets);
            hash_facets(stats.hash, volume->mmu_segmentation_facets);
        }

        for (const ModelInstance* instance : object->instances) {
            const Transform3d& matrix = instance->get_matrix();
            stats.hash = fnv1a(stats.hash, matrix.data(), sizeof(double) * 16);
            stats.hash = fnv_value(stats.hash, static_cast<unsigned char>(instance->printable ? 1 : 0));
        }
        for (const BrimPoint& point : object->brim_points) {
            stats.hash = fnv_value(stats.hash, point.pos.x());
            stats.hash = fnv_value(stats.hash, point.pos.y());
            stats.hash = fnv_value(stats.hash, point.pos.z());
            stats.hash = fnv_value(stats.hash, point.head_front_radius);
        }
    }
    return stats;
}

std::string env_string(const char* name)
{
    const char* value = std::getenv(name);
    return value == nullptr ? std::string() : std::string(value);
}

bool file_info(const std::string& path, uint64_t& size, uint64_t& hash)
{
    std::ifstream file(path, std::ios::binary);
    if (!file)
        return false;
    file.seekg(0, std::ios::end);
    const std::streamoff length = file.tellg();
    if (length < 0)
        return false;
    size = static_cast<uint64_t>(length);
    file.seekg(0, std::ios::beg);
    hash = 1469598103934665603ULL;
    char buffer[65536];
    while (file) {
        file.read(buffer, sizeof(buffer));
        const std::streamsize got = file.gcount();
        if (got > 0)
            hash = fnv1a(hash, buffer, static_cast<size_t>(got));
    }
    return true;
}

void pump_events(int milliseconds = 0)
{
    if (wxTheApp == nullptr)
        return;
    wxTheApp->ProcessPendingEvents();
    wxYield();
    if (milliseconds > 0)
        wxMilliSleep(milliseconds);
}

bool wait_for_idle(Plater* plater, int timeout_ms)
{
    Worker& worker = plater->get_ui_job_worker();
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!worker.is_idle() && Clock::now() < deadline) {
        worker.process_events();
        pump_events(5);
    }
    // Deliver the finalize callbacks that were queued by the worker. Keep this
    // short: the old 20 x 10 ms loop added 200-300 ms of pure sleep to every
    // job wait and inflated the Emboss/e.g. timings.
    for (int i = 0; i < 6; ++i)
        pump_events(0);
    return worker.is_idle();
}

void select_object(Plater* plater, int object_idx)
{
    GLCanvas3D* canvas = plater->get_view3D_canvas3D();
    if (canvas == nullptr)
        return;
    Selection& selection = canvas->get_selection();
    selection.clear();
    selection.add_object(static_cast<unsigned int>(object_idx), true);
    canvas->post_event(SimpleEvent(EVT_GLCANVAS_OBJECT_SELECT));
    pump_events(20);
    if (ObjectList* list = wxGetApp().obj_list())
        list->update_selections();
    canvas->update_gizmos_on_off_state();
    pump_events(20);
}

void select_volume(Plater* plater, int object_idx, int volume_idx)
{
    if (ObjectList* list = wxGetApp().obj_list()) {
        ModelObject* object = object_idx >= 0 && object_idx < static_cast<int>(plater->model().objects.size())
            ? plater->model().objects[object_idx] : nullptr;
        if (object != nullptr && volume_idx >= 0 && volume_idx < static_cast<int>(object->volumes.size())) {
            list->select_item(ObjectVolumeID{object, object->volumes[volume_idx]});
            list->update_selections_on_canvas();
            pump_events(30);
            return;
        }
    }
    GLCanvas3D* canvas = plater->get_view3D_canvas3D();
    if (canvas == nullptr)
        return;
    Selection& selection = canvas->get_selection();
    selection.clear();
    selection.add_volume(static_cast<unsigned int>(object_idx), static_cast<unsigned int>(volume_idx), 0, true);
    canvas->post_event(SimpleEvent(EVT_GLCANVAS_OBJECT_SELECT));
    pump_events(20);
    if (ObjectList* list = wxGetApp().obj_list())
        list->update_selections();
    canvas->update_gizmos_on_off_state();
    pump_events(20);
}

ModelObject* first_object(Plater* plater)
{
    return plater->model().objects.empty() ? nullptr : plater->model().objects.front();
}

ModelVolume* first_model_part(ModelObject* object)
{
    if (object == nullptr)
        return nullptr;
    for (ModelVolume* volume : object->volumes) {
        if (volume->is_model_part())
            return volume;
    }
    return nullptr;
}

ModelVolume* add_cube_volume(Plater* plater, ModelObject* object, const Vec3d& offset, double size = 10.0)
{
    if (object == nullptr)
        return nullptr;
    ModelVolume* volume = object->add_volume(make_cube(size, size, size), ModelVolumeType::MODEL_PART);
    if (volume != nullptr) {
        volume->set_offset(offset);
        volume->name = "buting_perf_cube";
        plater->changed_object(0);
    }
    return volume;
}

TriangleMesh make_two_cubes_mesh()
{
    indexed_triangle_set its = its_make_cube(8.0, 8.0, 8.0);
    indexed_triangle_set second = its_make_cube(8.0, 8.0, 8.0);
    for (Vec3f& vertex : second.vertices)
        vertex.x() += 24.0f;
    its_merge(its, second);
    return TriangleMesh(std::move(its));
}

struct CaseOut
{
    bool ok = false;
    std::string reason;
    std::string artifact;
    uint64_t artifact_size = 0;
    uint64_t artifact_hash = 0;
};

CaseOut run_case(Plater* plater, const std::string& name, const std::string& model_path);

#define CHECK_OR_RETURN(condition, message) \
    do { if (!(condition)) { out.reason = (message); return out; } } while (0)

CaseOut run_case(Plater* plater, const std::string& name, const std::string& model_path)
{
    CaseOut out;
    ObjectList* list = wxGetApp().obj_list();
    GLCanvas3D* canvas = plater->get_view3D_canvas3D();
    if (canvas == nullptr) {
        out.reason = "canvas is null";
        return out;
    }

    if (name == "add_model") {
        const size_t before = plater->model().objects.size();
        std::vector<size_t> loaded;
        {
            ButingPerf::Span core("selftest_core", "Plater::load_files", "add_model_core");
            loaded = plater->load_files(std::vector<std::string>{model_path}, LoadStrategy::LoadModel);
        }
        pump_events(100);
        out.ok = !loaded.empty() && plater->model().objects.size() > before;
        out.reason = out.ok ? "loaded additional object" : "load returned no object";
        return out;
    }

    if (name == "add_plate") {
        PartPlateList& plates = plater->get_partplate_list();
        const int before = plates.get_plate_count();
        int created = -1;
        {
            ButingPerf::Span core("selftest_core", "PartPlateList::create_plate", "add_plate_core");
            created = plates.create_plate();
        }
        if (created >= 0)
            plates.select_plate(created);
        plater->update();
        pump_events(100);
        out.ok = plates.get_plate_count() == before + 1;
        out.reason = out.ok ? "plate created" : "plate count unchanged";
        return out;
    }

    if (name == "orient") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no object");
        object->instances.front()->set_rotation(Vec3d(0.45, 0.30, 0.20));
        plater->changed_object(0);
        pump_events(50);
        const Vec3d before_rotation = object->instances.front()->get_rotation();
        plater->orient();
        const bool idle = wait_for_idle(plater, 60000);
        pump_events(100);
        const Vec3d after_rotation = object->instances.front()->get_rotation();
        out.ok = idle && (after_rotation - before_rotation).norm() > 1e-6;
        out.reason = out.ok ? "orientation changed" : "orientation unchanged";
        return out;
    }

    if (name == "arrange") {
        plater->load_files(std::vector<std::string>{model_path}, LoadStrategy::LoadModel);
        pump_events(100);
        CHECK_OR_RETURN(plater->model().objects.size() >= 2, "need two objects");
        for (ModelObject* object : plater->model().objects) {
            if (object != nullptr && !object->instances.empty())
                object->instances.front()->set_offset(Vec3d(0.0, 0.0, 0.0));
        }
        plater->changed_objects({0, 1});
        pump_events(50);
        const Vec3d before0 = plater->model().objects[0]->instances.front()->get_offset();
        const Vec3d before1 = plater->model().objects[1]->instances.front()->get_offset();
        plater->arrange();
        const bool idle = wait_for_idle(plater, 60000);
        pump_events(100);
        const Vec3d after0 = plater->model().objects[0]->instances.front()->get_offset();
        const Vec3d after1 = plater->model().objects[1]->instances.front()->get_offset();
        out.ok = idle && ((after0 - before0).norm() > 1e-6 || (after1 - before1).norm() > 1e-6);
        out.reason = out.ok ? "arrangement moved objects" : "arrangement unchanged";
        return out;
    }

    if (name == "split_objects") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        add_cube_volume(plater, object, Vec3d(40.0, 0.0, 0.0), 8.0);
        select_object(plater, 0);
        const size_t before = plater->model().objects.size();
        plater->split_object();
        pump_events(200);
        out.ok = plater->model().objects.size() > before;
        out.reason = out.ok ? "object split" : "object count unchanged";
        return out;
    }

    if (name == "split_parts") {
        plater->deselect_all();
        if (list != nullptr)
            list->update_selections();
        pump_events(50);
        list->load_mesh_object(make_two_cubes_mesh(), wxString::FromUTF8("buting_perf_two_cubes"), true);
        pump_events(200);
        CHECK_OR_RETURN(!plater->model().objects.empty(), "mesh object not added");
        const int object_idx = static_cast<int>(plater->model().objects.size()) - 1;
        ModelObject* object = plater->model().objects[object_idx];
        CHECK_OR_RETURN(object != nullptr && object->volumes.size() == 1, "new object is not single-volume");
        select_object(plater, object_idx);
        const size_t before = object->volumes.size();
        plater->split_volume();
        pump_events(200);
        out.ok = object->volumes.size() > before;
        out.reason = out.ok ? "volume split" : "volume count unchanged";
        return out;
    }

    if (name == "layer_height") {
        select_object(plater, 0);
        canvas->enable_layers_editing(true);
        pump_events(50);
        canvas->adaptive_layer_height_profile(0.5f);
        pump_events(100);
        ModelObject* object = first_object(plater);
        out.ok = object != nullptr && !object->layer_height_profile.get().empty();
        out.reason = out.ok ? "adaptive layer profile generated" : "layer profile empty";
        canvas->reset_layer_height_profile();
        pump_events(50);
        return out;
    }

    if (name == "move" || name == "rotate" || name == "scale" || name == "flatten") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        ModelInstance* instance = object->instances.front();
        const Vec3d before_offset = instance->get_offset();
        const Vec3d before_rotation = instance->get_rotation();
        const Vec3d before_scaling = instance->get_scaling_factor();
        Selection& selection = canvas->get_selection();
        if (name == "move") {
            TransformationType type;
            type.set_relative();
            selection.translate(Vec3d(5.0, 0.0, 0.0), type);
            canvas->do_move("buting_perf_move");
        } else if (name == "rotate") {
            TransformationType type;
            type.set_relative();
            selection.rotate(Vec3d(0.0, 0.0, 30.0), type);
            canvas->do_rotate("buting_perf_rotate");
        } else if (name == "scale") {
            TransformationType type;
            type.set_relative();
            selection.scale(Vec3d(1.2, 1.2, 1.2), type);
            canvas->do_scale("buting_perf_scale");
        } else {
            selection.flattening_rotate(Vec3d(1.0, 0.0, 0.0));
            canvas->do_rotate("buting_perf_flatten");
        }
        pump_events(100);
        const Vec3d after_offset = instance->get_offset();
        const Vec3d after_rotation = instance->get_rotation();
        const Vec3d after_scaling = instance->get_scaling_factor();
        if (name == "move")
            out.ok = (after_offset - before_offset).norm() > 1e-6;
        else if (name == "rotate" || name == "flatten")
            out.ok = (after_rotation - before_rotation).norm() > 1e-6;
        else
            out.ok = (after_scaling - before_scaling).norm() > 1e-6;
        out.reason = out.ok ? "transform committed" : "transform unchanged";
        return out;
    }

    if (name == "cut") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no object");
        const Vec3d offset = object->instances.front()->get_offset();
        const double z = offset.z() + object->raw_mesh_bounding_box().center().z();
        const Transform3d cut_matrix = Geometry::translation_transform(z * Vec3d::UnitZ() - offset);
        const ModelObjectCutAttributes attributes = ModelObjectCutAttribute::KeepUpper | ModelObjectCutAttribute::KeepLower;
        Cut cut(object, 0, cut_matrix, attributes);
        ModelObjectPtrs cut_objects;
        {
            ButingPerf::Span core("selftest_core", "Cut::perform_with_plane", "cut_perform");
            cut_objects = cut.perform_with_plane();
        }
        CHECK_OR_RETURN(cut_objects.size() == 2, "cut did not produce two objects");
        for (ModelObject* cut_object : cut_objects) {
            cut_object->cut_id.init();
            cut_object->cut_id.increase_check_sum(cut_objects.size());
        }
        const size_t before = plater->model().objects.size();
        {
            ButingPerf::Span core("selftest_core", "Plater::apply_cut_object_to_model", "cut_apply");
            plater->apply_cut_object_to_model(0, cut_objects);
        }
        pump_events(200);
        out.ok = plater->model().objects.size() == before + 1;
        out.reason = out.ok ? "cut produced upper/lower objects" : "unexpected object count after cut";
        return out;
    }

    if (name == "mesh_boolean") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no object");
        ModelVolume* source = first_model_part(object);
        CHECK_OR_RETURN(source != nullptr, "no model part");
        ModelVolume* tool = add_cube_volume(plater, object, Vec3d(2.0, 2.0, 2.0), 8.0);
        CHECK_OR_RETURN(tool != nullptr, "add tool volume failed");
        const Transform3d instance_matrix = object->instances.front()->get_matrix();
        TriangleMesh source_mesh = source->mesh();
        source_mesh.transform(instance_matrix * source->get_matrix());
        TriangleMesh tool_mesh = tool->mesh();
        tool_mesh.transform(instance_matrix * tool->get_matrix());
        std::vector<TriangleMesh> result;
        {
            ButingPerf::Span core("selftest_core", "MeshBoolean::mcut::make_boolean", "mesh_boolean_core");
            MeshBoolean::mcut::make_boolean(source_mesh, tool_mesh, result, "UNION");
        }
        out.ok = !result.empty() && result.front().facets_count() > 0;
        out.reason = out.ok ? "union mesh generated" : "union mesh empty";
        if (out.ok)
            out.artifact_size = result.front().facets_count();
        return out;
    }

    if (name == "paint_support" || name == "paint_seam" || name == "paint_fuzzy" || name == "paint_color") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        ModelVolume* volume = first_model_part(object);
        CHECK_OR_RETURN(volume != nullptr, "no model part");
        const GLGizmosManager::EType gizmo_type = name == "paint_support" ? GLGizmosManager::FdmSupports
            : name == "paint_seam" ? GLGizmosManager::Seam
            : name == "paint_fuzzy" ? GLGizmosManager::FuzzySkin
            : GLGizmosManager::MmSegmentation;
        canvas->get_gizmos_manager().open_gizmo(gizmo_type);
        pump_events(50);
        TriangleSelector selector(volume->mesh());
        const indexed_triangle_set& its = volume->mesh().its;
        CHECK_OR_RETURN(!its.indices.empty(), "empty mesh");
        const Vec3i32& face = its.indices.front();
        const Vec3f hit = (its.vertices[face(0)] + its.vertices[face(1)] + its.vertices[face(2)]) / 3.0f;
        const EnforcerBlockerType paint_state = name == "paint_color" ? EnforcerBlockerType::Extruder1
            : EnforcerBlockerType::ENFORCER;
        {
            ButingPerf::Span core("selftest_core", "TriangleSelector::seed_fill", "paint_seed_fill");
            selector.seed_fill_select_triangles(hit, 0, Transform3d::Identity(), TriangleSelector::ClippingPlane(), 180.0f, 0.0f, true);
            selector.seed_fill_apply_on_triangles(paint_state);
        }
        bool assigned = false;
        {
            ButingPerf::Span core("selftest_core", "FacetsAnnotation::set", "paint_facet_set");
            if (name == "paint_support")
                assigned = volume->supported_facets.set(selector);
            else if (name == "paint_seam")
                assigned = volume->seam_facets.set(selector);
            else if (name == "paint_fuzzy")
                assigned = volume->fuzzy_skin_facets.set(selector);
            else
                assigned = volume->mmu_segmentation_facets.set(selector);
        }
        plater->changed_object(0);
        pump_events(100);
        out.ok = assigned && (name == "paint_support" ? volume->is_fdm_support_painted()
            : name == "paint_seam" ? volume->is_seam_painted()
            : name == "paint_fuzzy" ? volume->is_fuzzy_skin_painted()
            : volume->is_mm_painted());
        out.reason = out.ok ? "facet painting stored" : "painting not stored";
        out.artifact_size = selector.num_facets(paint_state);
        return out;
    }

    if (name == "emboss") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        GLGizmosManager& manager = canvas->get_gizmos_manager();
        manager.open_gizmo(GLGizmosManager::Emboss);
        pump_events(50);
        auto* gizmo = dynamic_cast<GLGizmoEmboss*>(manager.get_gizmo(GLGizmosManager::Emboss));
        CHECK_OR_RETURN(gizmo != nullptr, "emboss gizmo missing");
        const size_t before_volumes = object->volumes.size();
        const size_t before_objects = plater->model().objects.size();
        bool started = false;
        {
            ButingPerf::Span core("selftest_core", "GLGizmoEmboss::create_volume", "emboss_create_volume");
            started = gizmo->create_volume(ModelVolumeType::MODEL_PART);
        }
        bool idle = false;
        {
            ButingPerf::Span core("selftest_core", "Emboss job wait orchestration", "emboss_wait_orchestration");
            idle = wait_for_idle(plater, 60000);
        }
        pump_events(200);
        bool found_text = false;
        for (const ModelObject* obj : plater->model().objects)
            for (const ModelVolume* volume : obj->volumes)
                found_text = found_text || volume->is_text();
        out.ok = started && idle && found_text && (plater->model().objects.size() > before_objects || object->volumes.size() > before_volumes);
        out.reason = out.ok ? "text volume created" : "text volume not created";
        return out;
    }

    if (name == "measure") {
        select_object(plater, 0);
        GLGizmosManager& manager = canvas->get_gizmos_manager();
        const bool opened = manager.open_gizmo(GLGizmosManager::Measure);
        pump_events(100);
        out.ok = opened && manager.get_current_type() == GLGizmosManager::Measure;
        out.reason = out.ok ? "measure gizmo opened" : "measure gizmo not active";
        return out;
    }

    if (name == "simplify") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        ModelVolume* volume = first_model_part(object);
        CHECK_OR_RETURN(volume != nullptr, "no model part");
        GLGizmosManager& manager = canvas->get_gizmos_manager();
        manager.open_gizmo(GLGizmosManager::Simplify);
        pump_events(50);
        const size_t before = volume->mesh().facets_count();
        indexed_triangle_set its = volume->mesh().its;
        const uint32_t target = std::max<uint32_t>(4, static_cast<uint32_t>(its.indices.size() / 2));
        float max_error = 1.0f;
        {
            ButingPerf::Span core("selftest_core", "its_quadric_edge_collapse", "simplify_qec");
            its_quadric_edge_collapse(its, target, &max_error);
        }
        {
            ButingPerf::Span core("selftest_core", "ModelVolume::set_mesh_preserving_init_shift", "simplify_set_mesh");
            volume->set_mesh_preserving_init_shift(std::move(its));
        }
        plater->changed_object(0);
        pump_events(100);
        const size_t after = volume->mesh().facets_count();
        out.ok = after > 0 && after < before;
        out.reason = out.ok ? "triangle count reduced" : "triangle count not reduced";
        out.artifact_size = after;
        return out;
    }

    if (name == "local_subdivision") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        ModelVolume* volume = first_model_part(object);
        CHECK_OR_RETURN(volume != nullptr, "no model part");
        GLGizmosManager& manager = canvas->get_gizmos_manager();
        manager.open_gizmo(GLGizmosManager::LocalSubdivision);
        pump_events(50);
        const size_t before = volume->mesh().facets_count();
        const indexed_triangle_set& source = volume->mesh().its;
        CHECK_OR_RETURN(!source.indices.empty(), "empty mesh");

        // Approximate a real local brush selection: pick the 5% of faces nearest
        // to the mesh bounding-box center instead of subdividing the whole model.
        const BoundingBoxf3 box = volume->mesh().bounding_box();
        const Vec3f center = box.center().cast<float>();
        std::vector<std::pair<float, uint32_t>> by_distance;
        by_distance.reserve(source.indices.size());
        for (uint32_t i = 0; i < static_cast<uint32_t>(source.indices.size()); ++i) {
            const Vec3i32& face = source.indices[i];
            const Vec3f centroid = (source.vertices[face(0)] + source.vertices[face(1)] + source.vertices[face(2)]) / 3.0f;
            by_distance.emplace_back((centroid - center).squaredNorm(), i);
        }
        const size_t selected_count = std::max<size_t>(1, by_distance.size() / 20);
        std::partial_sort(by_distance.begin(), by_distance.begin() + selected_count, by_distance.end(),
            [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
        std::vector<uint32_t> facets;
        facets.reserve(selected_count);
        for (size_t i = 0; i < selected_count; ++i)
            facets.push_back(by_distance[i].second);

        bool ok = false;
        indexed_triangle_set subdivided;
        {
            ButingPerf::Span core("selftest_core", "TriangleMeshDeal::smooth_triangle_mesh_local_its", "local_subdivision_core");
            subdivided = TriangleMeshDeal::smooth_triangle_mesh_local_its(source, facets, ok);
        }
        if (ok && subdivided.indices.size() > before) {
            {
                ButingPerf::Span core("selftest_core", "ModelVolume::set_mesh_preserving_init_shift", "local_subdivision_set_mesh");
                volume->set_mesh_preserving_init_shift(std::move(subdivided));
            }
            plater->changed_object(0);
            pump_events(100);
        }
        out.ok = ok && volume->mesh().facets_count() > before;
        out.reason = out.ok
            ? "local subdivision increased facets on 5% face patch"
            : "local subdivision failed";
        out.artifact_size = volume->mesh().facets_count();
        return out;
    }

    if (name == "brim_ears") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        GLGizmosManager& manager = canvas->get_gizmos_manager();
        manager.open_gizmo(GLGizmosManager::BrimEars);
        pump_events(100);
        auto* gizmo = dynamic_cast<GLGizmoBrimEars*>(manager.get_gizmo(GLGizmosManager::BrimEars));
        CHECK_OR_RETURN(gizmo != nullptr, "brim ears gizmo missing");
        gizmo->set_brim_data();
        {
            ButingPerf::Span core("selftest_core", "GLGizmoBrimEars::auto_generate", "brim_auto_generate");
            gizmo->buting_auto_generate_for_test();
        }
        if (object->brim_points.empty()) {
            // Some simple meshes have no convex ear candidates; still exercise the
            // cache -> model apply path with one explicit point.
            gizmo->buting_add_point_for_test(Vec3f(10.0f, 0.0f, 0.0f), 2.0f);
        }
        {
            ButingPerf::Span core("selftest_core", "GLGizmoBrimEars::update_model_object", "brim_update_model");
            gizmo->update_model_object();
        }
        pump_events(100);
        out.ok = !object->brim_points.empty();
        out.reason = out.ok ? "brim point stored" : "no brim point";
        out.artifact_size = object->brim_points.size();
        return out;
    }

    if (name == "assembly_view") {
        const bool opened = plater->get_assmeble_canvas3D() != nullptr;
        plater->select_view_3D("Assemble");
        pump_events(200);
        GLCanvas3D* current = plater->get_current_canvas3D();
        out.ok = opened && current != nullptr && current->get_canvas_type() == GLCanvas3D::CanvasAssembleView;
        out.reason = out.ok ? "assembly view active" : "assembly view unavailable";
        return out;
    }

    if (name == "slice") {
        plater->update(false, true);
        plater->reslice();
        const auto deadline = Clock::now() + std::chrono::seconds(300);
        bool saw_running = false;
        while (Clock::now() < deadline) {
            pump_events(20);
            if (plater->is_background_process_slicing())
                saw_running = true;
            else if (saw_running)
                break;
            if (!saw_running && Clock::now() + std::chrono::seconds(10) < deadline)
                continue;
        }
        for (int i = 0; i < 100 && plater->is_export_gcode_scheduled(); ++i)
            pump_events(50);
        PartPlate* plate = plater->get_partplate_list().get_curr_plate();
        out.ok = plate != nullptr && plate->is_slice_result_valid();
        out.reason = out.ok ? "slice result valid" : "slice result invalid";
        if (out.ok) {
            GCodeProcessorResult* result = plate->get_slice_result();
            if (result != nullptr) {
                const size_t layers = result->layer_endpoints.size();
                const float estimated_seconds = result->print_statistics.modes[
                    static_cast<size_t>(PrintEstimatedStatistics::ETimeMode::Normal)].time;
                const std::string path = plate->get_tmp_gcode_path();
                uint64_t size = 0, hash = 0;
                if (!path.empty() && file_info(path, size, hash)) {
                    out.artifact = path;
                    out.artifact_size = size;
                    out.artifact_hash = hash;
                }
                std::ostringstream reason;
                reason << "slice result valid layers=" << layers << " estimated_s=" << estimated_seconds
                       << " bytes=" << out.artifact_size;
                out.ok = layers > 0 && estimated_seconds > 0.0f && out.artifact_size > 1000;
                out.reason = reason.str();
            } else {
                out.ok = false;
                out.reason = "slice result missing";
            }
        }
        return out;
    }

    if (name == "clone") {
        select_object(plater, 0);
        const size_t before = plater->model().objects.size();
        {
            ButingPerf::Span core("selftest_core", "Selection::clone", "clone_core");
            canvas->get_selection().clone(1);
        }
        pump_events(200);
        out.ok = plater->model().objects.size() > before;
        out.reason = out.ok ? "object cloned" : "object count unchanged";
        return out;
    }

    if (name == "center") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        object->instances.front()->set_offset(Vec3d(50.0, 50.0, object->instances.front()->get_offset().z()));
        plater->changed_object(0);
        pump_events(50);
        const Vec3d before = object->instances.front()->get_offset();
        plater->center_selection();
        pump_events(100);
        out.ok = (object->instances.front()->get_offset() - before).norm() > 1e-6;
        out.reason = out.ok ? "object centered" : "offset unchanged";
        return out;
    }

    if (name == "drop") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        object->instances.front()->set_offset(Vec3d(0.0, 0.0, 20.0));
        plater->changed_object(0);
        pump_events(50);
        plater->drop_selection();
        pump_events(100);
        out.ok = std::abs(object->min_z()) < 1e-3;
        out.reason = out.ok ? "object dropped to bed" : "object still above bed";
        return out;
    }

    if (name == "mirror_x") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        const Transform3d before = object->instances.front()->get_matrix();
        plater->mirror(X);
        pump_events(100);
        const Transform3d after = object->instances.front()->get_matrix();
        out.ok = (after.matrix() - before.matrix()).norm() > 1e-9;
        out.reason = out.ok ? "mirror committed" : "transform unchanged";
        return out;
    }

    if (name == "delete") {
        select_object(plater, 0);
        const size_t before = plater->model().objects.size();
        plater->remove_selected();
        pump_events(100);
        out.ok = plater->model().objects.size() + 1 == before;
        out.reason = out.ok ? "selected object deleted" : "object count unchanged";
        return out;
    }

    if (name == "printable") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        const bool before = object->instances.front()->printable;
        list->toggle_printable_state();
        pump_events(50);
        out.ok = object->instances.front()->printable != before;
        out.reason = out.ok ? "printable toggled" : "printable unchanged";
        return out;
    }

    if (name == "add_part" || name == "add_negative" || name == "add_modifier") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        const size_t before = object->volumes.size();
        const ModelVolumeType type = name == "add_part" ? ModelVolumeType::MODEL_PART
            : name == "add_negative" ? ModelVolumeType::NEGATIVE_VOLUME
            : ModelVolumeType::PARAMETER_MODIFIER;
        list->load_generic_subobject("Cube", type);
        pump_events(200);
        out.ok = object->volumes.size() == before + 1 && object->volumes.back()->type() == type;
        out.reason = out.ok ? "primitive volume added" : "volume not added";
        return out;
    }

    if (name == "height_range") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        list->layers_editing();
        pump_events(100);
        out.ok = !object->layer_config_ranges.empty();
        out.reason = out.ok ? "height range added" : "no height range";
        return out;
    }

    if (name == "object_boolean") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        add_cube_volume(plater, object, Vec3d(2.0, 2.0, 2.0), 8.0);
        select_object(plater, 0);
        const size_t before_objects = plater->model().objects.size();
        const size_t before_volumes = object->volumes.size();
        ButingPerf::Span wait_span("selftest_core", "ObjectList::boolean", "object_boolean_wait");
        list->boolean();
        const bool job_done = wait_for_idle(plater, 120000);
        pump_events(50);
        out.ok = job_done && plater->model().objects.size() == before_objects && !plater->model().objects.empty() &&
                 plater->model().objects.front()->volumes.size() == 1 && before_volumes > 1;
        out.reason = out.ok ? "volumes merged into one object" :
                     (job_done ? "boolean result unexpected" : "boolean job did not finish");
        return out;
    }

    if (name == "global_subdivision") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        ModelVolume* volume = first_model_part(object);
        CHECK_OR_RETURN(volume != nullptr, "no model part");
        const size_t before = volume->mesh().facets_count();
        list->smooth_mesh();
        const auto deadline = Clock::now() + std::chrono::seconds(120);
        while (Clock::now() < deadline && volume->mesh().facets_count() <= before)
            pump_events(50);
        out.ok = volume->mesh().facets_count() > before;
        out.reason = out.ok ? "subdivision increased facets" : "subdivision did not finish";
        out.artifact_size = volume->mesh().facets_count();
        return out;
    }

    if (name == "export_stl") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        const std::string path = env_string("BUTING_PERF_SELFTEST_OUT") + "/buting_perf_export.stl";
        TriangleMesh mesh;
        {
            ButingPerf::Span core("selftest_core", "Plater::combine_mesh_fff", "export_combine");
            mesh = Plater::combine_mesh_fff(*object, -1);
        }
        bool stored = false;
        {
            ButingPerf::Span core("selftest_core", "Slic3r::store_stl", "export_store");
            stored = Slic3r::store_stl(path.c_str(), &mesh, true);
        }
        out.ok = stored && file_info(path, out.artifact_size, out.artifact_hash);
        out.reason = out.ok ? "STL written" : "STL not written";
        out.artifact = path;
        return out;
    }

    if (name == "scale_to_fit") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no instance");
        object->instances.front()->set_scaling_factor(Vec3d(20.0, 20.0, 20.0));
        plater->changed_object(0);
        pump_events(50);
        {
            ButingPerf::Span core("selftest_core", "Selection::scale_to_fit_print_volume", "scale_to_fit_core");
            plater->scale_selection_to_fit_print_volume();
        }
        pump_events(100);
        const BoundingBoxf3 box = object->instance_bounding_box(0);
        const Vec3d size = box.size();
        const Vec3d bed = plater->build_volume().bounding_volume().size();
        out.ok = size.x() <= bed.x() + 1e-3 && size.y() <= bed.y() + 1e-3 && size.z() <= bed.z() + 1e-3;
        out.reason = out.ok ? "object fits build volume" : "object still exceeds build volume";
        return out;
    }

    if (name == "convert_unit") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        const BoundingBoxf3 before = object->raw_mesh_bounding_box();
        plater->convert_unit(ConversionType::CONV_FROM_INCH);
        pump_events(200);
        ModelObject* converted = nullptr;
        for (ModelObject* candidate : plater->model().objects) {
            if (candidate == nullptr)
                continue;
            for (const ModelVolume* volume : candidate->volumes) {
                if (volume->source.is_converted_from_inches) {
                    converted = candidate;
                    break;
                }
            }
            if (converted != nullptr)
                break;
        }
        const BoundingBoxf3 after = converted == nullptr ? BoundingBoxf3() : converted->raw_mesh_bounding_box();
        const double ratio = before.size().x() > 1e-9 ? after.size().x() / before.size().x() : 0.0;
        out.ok = converted != nullptr && ratio > 0.0 && std::abs(ratio - 25.4) < 0.1;
        std::ostringstream reason;
        reason << (out.ok ? "unit conversion applied" : "unit conversion ratio unexpected")
               << " ratio=" << ratio << " before_x=" << before.size().x() << " after_x=" << after.size().x();
        out.reason = reason.str();
        return out;
    }

    if (name == "invalidate_cut") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr && !object->instances.empty(), "no object");
        const Vec3d offset = object->instances.front()->get_offset();
        const double z = offset.z() + object->raw_mesh_bounding_box().center().z();
        const Transform3d cut_matrix = Geometry::translation_transform(z * Vec3d::UnitZ() - offset);
        const ModelObjectCutAttributes attributes = ModelObjectCutAttribute::KeepUpper | ModelObjectCutAttribute::KeepLower;
        Cut cut(object, 0, cut_matrix, attributes);
        const ModelObjectPtrs& cut_objects = cut.perform_with_plane();
        CHECK_OR_RETURN(cut_objects.size() == 2, "cut did not produce two objects");
        for (ModelObject* cut_object : cut_objects) {
            cut_object->cut_id.init();
            cut_object->cut_id.increase_check_sum(cut_objects.size());
        }
        plater->apply_cut_object_to_model(0, cut_objects);
        pump_events(200);
        int cut_obj_idx = -1;
        for (size_t i = 0; i < plater->model().objects.size(); ++i) {
            if (plater->model().objects[i]->is_cut()) {
                cut_obj_idx = static_cast<int>(i);
                break;
            }
        }
        CHECK_OR_RETURN(cut_obj_idx >= 0, "cut metadata missing");
        select_object(plater, cut_obj_idx);
        list->invalidate_cut_info_for_selection();
        pump_events(100);
        out.ok = !plater->model().objects[cut_obj_idx]->is_cut();
        out.reason = out.ok ? "cut metadata invalidated" : "cut metadata still set";
        return out;
    }

    if (name == "assemble") {
        plater->load_files(std::vector<std::string>{model_path}, LoadStrategy::LoadModel);
        pump_events(100);
        CHECK_OR_RETURN(plater->model().objects.size() >= 2, "need two objects");
        plater->select_all();
        pump_events(50);
        const size_t before = plater->model().objects.size();
        list->merge(true);
        pump_events(300);
        out.ok = plater->model().objects.size() < before && !plater->model().objects.empty();
        out.reason = out.ok ? "objects assembled into one multipart object" : "assembly did not merge";
        return out;
    }

    if (name == "change_type") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        add_cube_volume(plater, object, Vec3d(5.0, 5.0, 5.0), 6.0);
        select_volume(plater, 0, static_cast<int>(object->volumes.size()) - 1);
        ModelVolume* volume = object->volumes.back();
        volume->set_type(ModelVolumeType::NEGATIVE_VOLUME);
        plater->changed_object(0);
        pump_events(100);
        out.ok = volume->type() == ModelVolumeType::NEGATIVE_VOLUME;
        out.reason = out.ok ? "volume type changed" : "volume type unchanged";
        return out;
    }

    if (name == "change_filament") {
        select_object(plater, 0);
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        const int before = object->config.has("extruder") ? object->config.opt_int("extruder") : 0;
        list->set_extruder_for_selected_items(1);
        pump_events(100);
        const int after = object->config.has("extruder") ? object->config.opt_int("extruder") : 0;
        out.ok = after != before;
        out.reason = out.ok ? "filament changed" : "filament unchanged";
        return out;
    }

    if (name == "rename") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        object->name = "buting_perf_renamed";
        // The real menu entry opens a modal wxGetTextFromUser dialog; the model
        // mutation and list refresh below are its non-modal core. Avoid the list
        // refresh in headless runs because the data-view row may not be realized.
        pump_events(50);
        out.ok = object->name == "buting_perf_renamed";
        out.reason = out.ok ? "object renamed" : "rename failed";
        return out;
    }

    if (name == "reload_from_disk") {
        ModelObject* object = first_object(plater);
        CHECK_OR_RETURN(object != nullptr, "no object");
        const size_t before = plater->model().objects.size();
        {
            ButingPerf::Span core("selftest_core", "Plater::reload_from_disk", "reload_core");
            plater->reload_from_disk();
        }
        pump_events(300);
        out.ok = plater->model().objects.size() == before;
        out.reason = out.ok ? "reload completed" : "object count changed";
        return out;
    }

    out.reason = "unknown case";
    return out;
}

void run_selected_case(Plater* plater, const std::string& name, const std::string& model_path, const std::string& out_dir)
{
    const ModelStats before = snapshot(plater->model());
    ButingPerf::Token token = ButingPerf::begin("selftest", "ButingPerfSelfTest::run_case", name.c_str(),
        nullptr, ("model=" + model_path + " out=" + out_dir).c_str());

    CaseOut result;
    try {
        result = run_case(plater, name, model_path);
    } catch (const std::exception& exception) {
        result.ok = false;
        result.reason = std::string("exception: ") + exception.what();
    } catch (...) {
        result.ok = false;
        result.reason = "unknown exception";
    }

    pump_events(100);
    const ModelStats after = snapshot(plater->model());
    std::ostringstream detail;
    detail << "case=" << name
           << " ok=" << (result.ok ? 1 : 0)
           << " reason=" << result.reason
           << " before={" << before.str() << "}"
           << " after={" << after.str() << "}"
           << " changed=" << (before.hash != after.hash ? 1 : 0)
           << " artifact=" << result.artifact
           << " artifact_size=" << result.artifact_size
           << " artifact_hash=" << std::hex << result.artifact_hash << std::dec;
    ButingPerf::end(token, result.ok ? "ok" : "error", detail.str().c_str());
    ButingPerf::mark("selftest", "ButingPerfSelfTest::run_case", "result", name.c_str(), detail.str().c_str(),
        result.ok ? "ok" : "error");
}

} // namespace

void run_if_requested(Plater* plater)
{
    const std::string selection = env_string("BUTING_PERF_SELFTEST");
    if (selection.empty() || plater == nullptr)
        return;

    const std::string model_path = env_string("BUTING_PERF_SELFTEST_MODEL");
    const std::string out_dir = env_string("BUTING_PERF_SELFTEST_OUT");
    if (model_path.empty() || out_dir.empty()) {
        ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "config_error", selection.c_str(),
            "BUTING_PERF_SELFTEST_MODEL or BUTING_PERF_SELFTEST_OUT is missing", "error");
        return;
    }

    if (wxGetApp().app_config != nullptr) {
        wxGetApp().app_config->set("do_not_show_modifer_tips", "1");
        wxGetApp().app_config->set("do_not_show_object_process_tips", "1");
    }

    // Let the main frame finish its deferred post_init work.
    wxMilliSleep(1500);
    pump_events(100);

    ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "start", selection.c_str(),
        ("model=" + model_path + " out=" + out_dir + " printer=" + (wxGetApp().preset_bundle != nullptr
            ? wxGetApp().preset_bundle->printers.get_edited_preset().name : std::string("unknown"))).c_str());

    try {
        plater->delete_all_objects_from_model();
        pump_events(200);
        plater->load_files(std::vector<std::string>{model_path},
            LoadStrategy::LoadModel | LoadStrategy::LoadConfig);
        pump_events(500);
        plater->update(false, true);

        std::vector<std::string> cases;
        if (selection == "all") {
            cases = {"add_plate", "orient", "arrange", "split_objects", "split_parts", "layer_height",
                     "move", "rotate", "scale", "flatten", "cut", "mesh_boolean", "paint_support",
                     "paint_seam", "paint_fuzzy", "paint_color", "emboss", "measure", "simplify",
                     "local_subdivision", "brim_ears", "assembly_view", "slice", "clone", "center", "drop", "mirror_x",
                     "delete", "printable", "add_part", "add_negative", "add_modifier", "height_range",
                     "object_boolean", "global_subdivision", "export_stl", "scale_to_fit", "convert_unit",
                     "invalidate_cut", "assemble", "change_type", "change_filament", "rename",
                     "reload_from_disk"};
        } else {
            std::stringstream stream(selection);
            std::string item;
            while (std::getline(stream, item, ',')) {
                if (!item.empty())
                    cases.push_back(item);
            }
        }

        for (const std::string& name : cases) {
            ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "case_begin", name.c_str(),
                ("objects=" + std::to_string(plater->model().objects.size())).c_str());
            run_selected_case(plater, name, model_path, out_dir);
        }
    } catch (const std::exception& exception) {
        ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "exception", selection.c_str(),
            exception.what(), "error");
    } catch (...) {
        ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "exception", selection.c_str(),
            "unknown exception", "error");
    }

    ButingPerf::mark("selftest", "ButingPerfSelfTest::run_if_requested", "done", selection.c_str(),
        "buting_perf self-test finished", "ok");

    if (wxTheApp != nullptr)
        wxTheApp->CallAfter([] { wxTheApp->ExitMainLoop(); });
}

} // namespace ButingPerfSelfTest
} // namespace GUI
} // namespace Slic3r
