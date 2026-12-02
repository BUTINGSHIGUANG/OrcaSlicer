# buting_perf 直接调用自测报告（默认 U1）

- 用例：45/45 PASS
- 输入：OrcaCube_U1_default.3mf（默认 Snapmaker U1 0.4 喷嘴，未使用 A250）
- 每个 case 独立进程；直接调用入口函数，随后校验模型计数/网格/变换/涂装/产物。

## 1. 逐项结果

| case | 结果 | 功能总耗时 ms | 核心函数耗时 ms | 校验结果 |
|---|---|---:|---|---|
| add_model | PASS | 1657.35 | Plater::load_files=1367.01 | loaded additional object |
| add_plate | PASS | 256.99 | PartPlateList::create_plate=14.31 | plate created |
| orient | PASS | 669.08 | Plater::orient=0.27; OrientJob::process=27.98; OrientJob::finalize=1.00 | orientation changed |
| arrange | PASS | 2579.26 | Plater::arrange=0.49; ArrangeJob::process=15.73; ArrangeJob::finalize=118.11 | arrangement moved objects |
| split_objects | PASS | 1476.77 | ModelObject::split=27.07; Plater::priv::split_object=241.04 | object split |
| split_parts | PASS | 2130.10 | ModelVolume::split=0.35; ObjectList::split=2.44; Plater::priv::split_volume=2.61 | volume split |
| layer_height | PASS | 711.98 | LayersEditing::adaptive_layer_height_profile=5.56 | adaptive layer profile generated |
| move | PASS | 589.94 | GLCanvas3D::do_move=0.91 | transform committed |
| rotate | PASS | 582.48 | GLCanvas3D::do_rotate=0.58 | transform committed |
| scale | PASS | 568.24 | GLCanvas3D::do_scale=0.94 | transform committed |
| flatten | PASS | 649.00 | GLCanvas3D::do_rotate=0.64 | transform committed |
| cut | PASS | 852.89 | Cut::perform_with_plane=7.77; Plater::apply_cut_object_to_model=206.40 | cut produced upper/lower objects |
| mesh_boolean | PASS | 320.74 | MeshBoolean::mcut::make_boolean=73.73 | union mesh generated |
| paint_support | PASS | 665.14 | GLGizmosManager::open_gizmo=10.26; TriangleSelector::seed_fill=1.09; FacetsAnnotation::set=0.83 | facet painting stored |
| paint_seam | PASS | 633.79 | GLGizmosManager::open_gizmo=9.10; TriangleSelector::seed_fill=1.56; FacetsAnnotation::set=0.82 | facet painting stored |
| paint_fuzzy | PASS | 667.01 | GLGizmosManager::open_gizmo=9.39; TriangleSelector::seed_fill=0.81; FacetsAnnotation::set=0.86 | facet painting stored |
| paint_color | PASS | 684.68 | GLGizmosManager::open_gizmo=0.10; TriangleSelector::seed_fill=1.18; FacetsAnnotation::set=0.77 | facet painting stored |
| emboss | PASS | 1831.45 | GLGizmosManager::open_gizmo=0.21; GLGizmosManager::open_gizmo=0.64; GLGizmoEmboss::create_volume=22.45; GLGizmosManager::open_gizmo=108.13; GLGizmoEmboss create volume job=1052.79 | text volume created |
| measure | PASS | 568.84 | GLGizmosManager::open_gizmo=9.92 | measure gizmo opened |
| simplify | PASS | 663.74 | GLGizmosManager::open_gizmo=0.12; its_quadric_edge_collapse=19.86; ModelVolume::set_mesh_preserving_init_shift=0.51 | triangle count reduced |
| local_subdivision | PASS | 842.65 | GLGizmosManager::open_gizmo=8.89; TriangleMeshDeal::smooth_triangle_mesh_local=119.76; ModelVolume::set_mesh_preserving_init_shift=146.95 | local subdivision increased facets |
| brim_ears | PASS | 773.51 | GLGizmosManager::open_gizmo=14.05; GLGizmoBrimEars::auto_generate=0.48; GLGizmoBrimEars::update_model_object=0.04 | brim point stored |
| assembly_view | PASS | 925.84 | - | assembly view active |
| slice | PASS | 1347.09 | BackgroundSlicingProcess::process_fff=301.38; BackgroundSlicingProcess::process_fff=862.68; BackgroundSlicingProcess::process_fff=1164.71; Plater::priv::on_slicing_began=1177.30 | slice result valid layers=150 estimated_s=1946.43 bytes=3173583 |
| clone | PASS | 1224.39 | Selection::clone=306.83 | object cloned |
| center | PASS | 695.19 | GLCanvas3D::do_move=0.40; GLCanvas3D::do_center=1.46 | object centered |
| drop | PASS | 639.32 | GLCanvas3D::do_move=0.32; GLCanvas3D::do_drop=0.46 | object dropped to bed |
| mirror_x | PASS | 555.69 | GLCanvas3D::do_mirror=0.49 | mirror committed |
| delete | PASS | 943.52 | - | selected object deleted |
| printable | PASS | 522.43 | - | printable toggled |
| add_part | PASS | 1260.21 | ModelObject::add_volume=1.07 | primitive volume added |
| add_negative | PASS | 1224.16 | ModelObject::add_volume=0.26 | primitive volume added |
| add_modifier | PASS | 1242.12 | ModelObject::add_volume=0.31 | primitive volume added |
| height_range | PASS | 759.75 | - | height range added |
| object_boolean | PASS | 1712.83 | ObjectList::boolean=603.13 | volumes merged into one object |
| global_subdivision | PASS | 851.32 | ObjectList::smooth_mesh=0.26; TriangleMeshDeal::smooth_triangle_mesh=73.11 | subdivision increased facets |
| export_stl | PASS | 226.64 | Plater::combine_mesh_fff=102.07; Slic3r::store_stl=2.25 | STL written |
| scale_to_fit | PASS | 662.92 | GLCanvas3D::do_scale=0.68; GLCanvas3D::do_move=0.08; Selection::scale_to_fit_print_volume=1.53 | object fits build volume |
| convert_unit | PASS | 1333.51 | ModelObject::convert_units=1.88 | unit conversion applied ratio=25.4 before_x=30 after_x=762 |
| invalidate_cut | PASS | 1392.37 | - | cut metadata invalidated |
| assemble | PASS | 3592.76 | - | objects assembled into one multipart object |
| change_type | PASS | 612.26 | - | volume type changed |
| change_filament | PASS | 728.97 | - | filament changed |
| rename | PASS | 181.19 | - | object renamed |
| reload_from_disk | PASS | 684.21 | Plater::reload_from_disk=115.25 | reload completed |

## 2. 核心函数聚合

| step | func | n | min ms | P50 ms | max ms |
|---|---|---:|---:|---:|---:|
| add_model_core | Plater::load_files | 1 | 1367.008 | 1367.008 | 1367.008 |
| slice_ui_flow | Plater::priv::on_slicing_began | 1 | 1177.297 | 1177.297 | 1177.297 |
| process_fff | BackgroundSlicingProcess::process_fff | 1 | 1164.707 | 1164.707 | 1164.707 |
| emboss_wait_job | GLGizmoEmboss create volume job | 1 | 1052.785 | 1052.785 | 1052.785 |
| export_gcode | BackgroundSlicingProcess::process_fff | 1 | 862.683 | 862.683 | 862.683 |
| mesh_boolean | ObjectList::boolean | 1 | 603.131 | 603.131 | 603.131 |
| clone_core | Selection::clone | 1 | 306.827 | 306.827 | 306.827 |
| print_process | BackgroundSlicingProcess::process_fff | 1 | 301.376 | 301.376 | 301.376 |
| split_to_objects | Plater::priv::split_object | 1 | 241.045 | 241.045 | 241.045 |
| cut_apply | Plater::apply_cut_object_to_model | 1 | 206.403 | 206.403 | 206.403 |
| local_subdivision_set_mesh | ModelVolume::set_mesh_preserving_init_shift | 1 | 146.949 | 146.949 | 146.949 |
| local_subdivision_core | TriangleMeshDeal::smooth_triangle_mesh_local | 1 | 119.757 | 119.757 | 119.757 |
| arrange_finalize | ArrangeJob::finalize | 1 | 118.105 | 118.105 | 118.105 |
| reload_core | Plater::reload_from_disk | 1 | 115.248 | 115.248 | 115.248 |
| open_gizmo | GLGizmosManager::open_gizmo | 11 | 0.097 | 9.100 | 108.127 |
| export_combine | Plater::combine_mesh_fff | 1 | 102.074 | 102.074 | 102.074 |
| mesh_boolean_core | MeshBoolean::mcut::make_boolean | 1 | 73.733 | 73.733 | 73.733 |
| global_subdivision_core | TriangleMeshDeal::smooth_triangle_mesh | 1 | 73.105 | 73.105 | 73.105 |
| orient_job | OrientJob::process | 1 | 27.975 | 27.975 | 27.975 |
| split_objects_core | ModelObject::split | 1 | 27.066 | 27.066 | 27.066 |
| emboss_create_volume | GLGizmoEmboss::create_volume | 1 | 22.447 | 22.447 | 22.447 |
| simplify_qec | its_quadric_edge_collapse | 1 | 19.861 | 19.861 | 19.861 |
| arrange_job | ArrangeJob::process | 1 | 15.735 | 15.735 | 15.735 |
| add_plate_core | PartPlateList::create_plate | 1 | 14.315 | 14.315 | 14.315 |
| cut_perform | Cut::perform_with_plane | 1 | 7.768 | 7.768 | 7.768 |
| vhl_adaptive_core | LayersEditing::adaptive_layer_height_profile | 1 | 5.557 | 5.557 | 5.557 |
| split_to_parts | Plater::priv::split_volume | 1 | 2.610 | 2.610 | 2.610 |
| split_to_parts | ObjectList::split | 1 | 2.441 | 2.441 | 2.441 |
| export_store | Slic3r::store_stl | 1 | 2.246 | 2.246 | 2.246 |
| convert_units_core | ModelObject::convert_units | 1 | 1.880 | 1.880 | 1.880 |
| paint_seed_fill | TriangleSelector::seed_fill | 4 | 0.815 | 1.135 | 1.564 |
| scale_to_fit_core | Selection::scale_to_fit_print_volume | 1 | 1.529 | 1.529 | 1.529 |
| center_commit | GLCanvas3D::do_center | 1 | 1.455 | 1.455 | 1.455 |
| add_volume_core | ModelObject::add_volume | 3 | 0.263 | 0.314 | 1.075 |
| orient_finalize | OrientJob::finalize | 1 | 0.997 | 0.997 | 0.997 |
| transform_commit | GLCanvas3D::do_scale | 2 | 0.681 | 0.809 | 0.938 |
| transform_commit | GLCanvas3D::do_move | 4 | 0.076 | 0.358 | 0.905 |
| paint_facet_set | FacetsAnnotation::set | 4 | 0.773 | 0.826 | 0.860 |
| transform_commit | GLCanvas3D::do_rotate | 2 | 0.577 | 0.608 | 0.639 |
| simplify_set_mesh | ModelVolume::set_mesh_preserving_init_shift | 1 | 0.506 | 0.506 | 0.506 |
| mirror_commit | GLCanvas3D::do_mirror | 1 | 0.490 | 0.490 | 0.490 |
| arrange_dispatch | Plater::arrange | 1 | 0.486 | 0.486 | 0.486 |
| brim_auto_generate | GLGizmoBrimEars::auto_generate | 1 | 0.479 | 0.479 | 0.479 |
| drop_commit | GLCanvas3D::do_drop | 1 | 0.458 | 0.458 | 0.458 |
| split_parts_core | ModelVolume::split | 1 | 0.347 | 0.347 | 0.347 |
| orient_dispatch | Plater::orient | 1 | 0.270 | 0.270 | 0.270 |
| global_subdivision | ObjectList::smooth_mesh | 1 | 0.256 | 0.256 | 0.256 |
| brim_update_model | GLGizmoBrimEars::update_model_object | 1 | 0.039 | 0.039 | 0.039 |

## 3. 产物校验

| case | 产物 | 大小 | FNV64 | before | after |
|---|---|---:|---|---|---|
| slice | `C:\Users\ADMINI~1\AppData\Local\Temp/snapmaker_orca_model/Tue_Dec_01/12_47_12#56508#53/Metadata\.56508.0.gcode` | 3173583 | fe86b65375f28ddb | obj=2,vol=2,inst=2,tri=44606,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=9c20c882a1a64067 | obj=2,vol=2,inst=2,tri=44606,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=9c20c882a1a64067 |
| export_stl | `D:\workspace\code\OrcaSlicer_clipper2\draft_21f09bf4_folder\perf_e2e\selftest\final\export_stl/buting_perf_export.stl` | 1337784 | baed3b38dac03f11 | obj=2,vol=2,inst=2,tri=44606,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=9c20c882a1a64067 | obj=2,vol=2,inst=2,tri=44606,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=9c20c882a1a64067 |

## 4. 失败项
- 无。
