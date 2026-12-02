# buting_perf 直接调用自测报告（默认 U1）

- 用例：10/10 PASS
- 输入：OrcaCube_U1_default.3mf（默认 Snapmaker U1 0.4 喷嘴，未使用 A250）
- 每个 case 独立进程；直接调用入口函数，随后校验模型计数/网格/变换/涂装/产物。

## 1. 逐项结果

| case | 结果 | 功能总耗时 ms | 核心函数耗时 ms | 校验结果 |
|---|---|---:|---|---|
| orient | PASS | 1249.29 | Plater::orient=0.50; OrientJob::process=615.38; OrientJob::finalize=2.27 | orientation changed |
| arrange | PASS | 3210.72 | Plater::arrange=0.46; ArrangeJob::process=17.96; ArrangeJob::finalize=134.28 | arrangement moved objects |
| cut | PASS | 1181.91 | Cut::perform_with_plane=208.19; Plater::apply_cut_object_to_model=388.48 | cut produced upper/lower objects |
| mesh_boolean | PASS | 3423.62 | MeshBoolean::mcut::make_boolean=3151.31 | union mesh generated |
| simplify | PASS | 892.58 | GLGizmosManager::open_gizmo=0.13; its_quadric_edge_collapse=227.20; ModelVolume::set_mesh_preserving_init_shift=6.08 | triangle count reduced |
| local_subdivision | PASS | 2185.29 | GLGizmosManager::open_gizmo=88.20; TriangleMeshDeal::smooth_triangle_mesh_local=1108.39; ModelVolume::set_mesh_preserving_init_shift=432.42 | local subdivision increased facets |
| global_subdivision | PASS | 2408.43 | ObjectList::smooth_mesh=1.88; TriangleMeshDeal::smooth_triangle_mesh=525.49 | subdivision increased facets |
| paint_support | PASS | 788.90 | GLGizmosManager::open_gizmo=92.46; TriangleSelector::seed_fill=19.99; FacetsAnnotation::set=8.76 | facet painting stored |
| brim_ears | PASS | 804.78 | GLGizmosManager::open_gizmo=114.43; GLGizmoBrimEars::auto_generate=3.03; GLGizmoBrimEars::update_model_object=0.01 | brim point stored |
| slice | PASS | 1361.97 | BackgroundSlicingProcess::process_fff=445.56; BackgroundSlicingProcess::process_fff=737.27; BackgroundSlicingProcess::process_fff=1183.43; Plater::priv::on_slicing_began=1198.83 | slice result valid layers=240 estimated_s=2460.22 bytes=3343117 |

## 2. 核心函数聚合

| step | func | n | min ms | P50 ms | max ms |
|---|---|---:|---:|---:|---:|
| mesh_boolean_core | MeshBoolean::mcut::make_boolean | 1 | 3151.311 | 3151.311 | 3151.311 |
| slice_ui_flow | Plater::priv::on_slicing_began | 1 | 1198.830 | 1198.830 | 1198.830 |
| process_fff | BackgroundSlicingProcess::process_fff | 1 | 1183.428 | 1183.428 | 1183.428 |
| local_subdivision_core | TriangleMeshDeal::smooth_triangle_mesh_local | 1 | 1108.390 | 1108.390 | 1108.390 |
| export_gcode | BackgroundSlicingProcess::process_fff | 1 | 737.273 | 737.273 | 737.273 |
| orient_job | OrientJob::process | 1 | 615.375 | 615.375 | 615.375 |
| global_subdivision_core | TriangleMeshDeal::smooth_triangle_mesh | 1 | 525.493 | 525.493 | 525.493 |
| print_process | BackgroundSlicingProcess::process_fff | 1 | 445.564 | 445.564 | 445.564 |
| local_subdivision_set_mesh | ModelVolume::set_mesh_preserving_init_shift | 1 | 432.424 | 432.424 | 432.424 |
| cut_apply | Plater::apply_cut_object_to_model | 1 | 388.484 | 388.484 | 388.484 |
| simplify_qec | its_quadric_edge_collapse | 1 | 227.204 | 227.204 | 227.204 |
| cut_perform | Cut::perform_with_plane | 1 | 208.193 | 208.193 | 208.193 |
| arrange_finalize | ArrangeJob::finalize | 1 | 134.282 | 134.282 | 134.282 |
| open_gizmo | GLGizmosManager::open_gizmo | 4 | 0.126 | 90.329 | 114.430 |
| paint_seed_fill | TriangleSelector::seed_fill | 1 | 19.992 | 19.992 | 19.992 |
| arrange_job | ArrangeJob::process | 1 | 17.962 | 17.962 | 17.962 |
| paint_facet_set | FacetsAnnotation::set | 1 | 8.762 | 8.762 | 8.762 |
| simplify_set_mesh | ModelVolume::set_mesh_preserving_init_shift | 1 | 6.079 | 6.079 | 6.079 |
| brim_auto_generate | GLGizmoBrimEars::auto_generate | 1 | 3.028 | 3.028 | 3.028 |
| orient_finalize | OrientJob::finalize | 1 | 2.267 | 2.267 | 2.267 |
| global_subdivision | ObjectList::smooth_mesh | 1 | 1.882 | 1.882 | 1.882 |
| orient_dispatch | Plater::orient | 1 | 0.497 | 0.497 | 0.497 |
| arrange_dispatch | Plater::arrange | 1 | 0.464 | 0.464 | 0.464 |
| brim_update_model | GLGizmoBrimEars::update_model_object | 1 | 0.015 | 0.015 | 0.015 |

## 3. 产物校验

| case | 产物 | 大小 | FNV64 | before | after |
|---|---|---:|---|---|---|
| slice | `C:\Users\ADMINI~1\AppData\Local\Temp/snapmaker_orca_model/Tue_Dec_01/12_58_32#99476#53/Metadata\.99476.0.gcode` | 3343117 | 3bcc4cc4c5afb470 | obj=1,vol=1,inst=1,tri=225154,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=f3b311725dcded7c | obj=1,vol=1,inst=1,tri=225154,sup=0,seam=0,fuzzy=0,color=0,brim=0,ranges=0,profile=0,hash=f3b311725dcded7c |

## 4. 失败项
- 无。
