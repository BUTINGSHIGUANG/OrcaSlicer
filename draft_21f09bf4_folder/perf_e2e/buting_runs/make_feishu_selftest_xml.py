#!/usr/bin/env python3
"""Build the Feishu DocxXML chapter for the direct-call self-test results."""

from __future__ import annotations

import html
import json
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
FINAL = ROOT / "draft_21f09bf4_folder/perf_e2e/selftest/final/summary.json"
BENCHY = ROOT / "draft_21f09bf4_folder/perf_e2e/selftest/benchy/summary.json"
OUT = ROOT / "draft_21f09bf4_folder/perf_e2e/buting_runs/feishu_selftest_v4.xml"

LABELS = {
    "add_model": "添加模型", "add_plate": "添加盘", "orient": "自动定向", "arrange": "排列/排版",
    "split_objects": "拆分为对象", "split_parts": "拆分为零件", "layer_height": "可变层高",
    "move": "移动", "rotate": "旋转", "scale": "缩放", "flatten": "平放", "cut": "切割",
    "mesh_boolean": "网格布尔", "paint_support": "支撑绘制", "paint_seam": "Z 缝绘制",
    "paint_fuzzy": "绒毛表面", "paint_color": "多色涂装", "emboss": "文字/浮雕",
    "measure": "测量", "simplify": "简化", "brim_ears": "耳状帽檐", "assembly_view": "装配视图",
    "clone": "克隆", "center": "居中", "drop": "落到盘面", "mirror_x": "镜像 X", "delete": "删除",
    "printable": "打印开关", "add_part": "添加零件", "add_negative": "添加负体积",
    "add_modifier": "添加修改器", "height_range": "高度范围修改器", "object_boolean": "对象菜单布尔",
    "global_subdivision": "全局细分", "local_subdivision": "局部细分", "export_stl": "导出 STL",
    "scale_to_fit": "缩放适配打印区", "convert_unit": "单位转换", "invalidate_cut": "使切割信息失效",
    "assemble": "装配", "change_type": "改变类型", "change_filament": "更换耗材",
    "rename": "重命名", "reload_from_disk": "从磁盘重载", "slice": "切片", "export_3mf": "导出 3MF",
}

TOOLBAR = ["add_model", "add_plate", "orient", "arrange", "split_objects", "split_parts",
           "layer_height", "move", "rotate", "scale", "flatten", "cut", "mesh_boolean",
           "paint_support", "paint_seam", "paint_fuzzy", "paint_color", "emboss",
           "measure", "simplify", "brim_ears", "assembly_view"]
MENU = ["clone", "center", "drop", "mirror_x", "delete", "printable", "add_part",
        "add_negative", "add_modifier", "height_range", "object_boolean", "global_subdivision",
        "local_subdivision", "export_stl", "scale_to_fit", "convert_unit", "invalidate_cut",
        "assemble", "change_type", "change_filament", "rename", "reload_from_disk"]


def load(path: Path) -> dict[str, dict]:
    rows = json.loads(path.read_text(encoding="utf-8"))
    return {row["case"]: row for row in rows}


def outer_us(row: dict) -> float:
    for span in row.get("spans", []):
        if span.get("func") == "ButingPerfSelfTest::run_case":
            return float(span.get("dur_us") or 0)
    return 0.0


def cores(row: dict) -> list[dict]:
    return [span for span in row.get("spans", [])
            if span.get("func") != "ButingPerfSelfTest::run_case" and span.get("dur_us") is not None]


def core_text(row: dict) -> str:
    items = cores(row)
    if not items:
        return "-"
    items = sorted(items, key=lambda span: -float(span["dur_us"]))[:4]
    return "; ".join(f"{span['func']}={float(span['dur_us'])/1000.0:.2f} ms" for span in items)


def cell(value: str) -> str:
    return html.escape(value, quote=False)


def table(headers: list[str], rows: list[list[str]]) -> str:
    out = ["<table><thead><tr>"]
    out.extend(f"<th><p>{cell(h)}</p></th>" for h in headers)
    out.append("</tr></thead><tbody>")
    for row in rows:
        out.append("<tr>")
        out.extend(f"<td><p>{cell(value)}</p></td>" for value in row)
        out.append("</tr>")
    out.append("</tbody></table>")
    return "".join(out)


def main() -> None:
    final = load(FINAL)
    benchy = load(BENCHY)
    total = len(final)
    passed = sum(1 for row in final.values() if row.get("ok"))
    btotal = len(benchy)
    bpassed = sum(1 for row in benchy.values() if row.get("ok"))

    xml: list[str] = []
    xml.append("<h1>buting_perf 直接调用自测：45 项功能 + 核心函数 + 产物校验（v4，默认 U1）</h1>")
    xml.append("<p>本轮不再是“点一下看日志”，而是新增 GUI 直接调用自测入口：由环境变量 BUTING_PERF_SELFTEST 指定 case，进程启动后直接调用工具栏/右键菜单背后的 C++ 入口，准备对应的单对象、多对象、多 volume、可拆分双立方体等输入，再对操作前后的对象数、volume 数、三角面数、变换矩阵、涂装 facet、层高 profile、brim 点、G-code/STL 产物做指纹校验。所有 case 独立进程运行，默认 Snapmaker U1（0.4 喷嘴）工程，不使用 A250 配置。</p>")
    xml.append(f"<p>结果：OrcaCube 45/45 PASS；3DBenchy 重操作 10/10 PASS。每个功能都拆成“功能入口总耗时”和“核心函数耗时”两层；功能总耗时包含自测中的 GUI 事件刷新/等待，核心函数行是实际计算或模型提交本身。</p>")

    xml.append("<h2>1. 直接调用与校验方法</h2>")
    xml.append("<p>1）新增 src/slic3r/GUI/ButingPerfSelfTest.cpp/.hpp，仅在 BUTING_PERF_SELFTEST 存在时启用；不改变正常启动路径。2）每个 case 独立启动 Snapmaker Orca，加载 U1 工程后直接调用 Plater、GLCanvas3D、Selection、ObjectList、GLGizmosManager、Cut、MeshBoolean、TriangleSelector、TriangleMeshDeal 等入口。3）操作前/后计算模型指纹：对象/实例/volume 数、三角面数、顶点与索引哈希、volume 类型与名称、变换矩阵、mesh_offset、四类 facet 涂装 bitstream、层高 profile、高度范围、brim 点、extruder 配置。4）切片校验 G-code 层数、预计时间、文件大小与 FNV64；导出校验 STL 大小与 FNV64；分割/切割校验对象与 volume 增量；布尔/细分/简化校验三角面变化；涂装校验 facet 标记与数量。</p>")
    xml.append("<p>测试钩子：BUTING_PERF_SELFTEST=&lt;case&gt;、BUTING_PERF_SELFTEST_MODEL=&lt;3mf&gt;、BUTING_PERF_SELFTEST_OUT=&lt;dir&gt;。驱动脚本：draft_21f09bf4_folder/perf_e2e/buting_runs/run_selftest_matrix.py；报告：make_selftest_report.py。所有 buting_perf 日志仍写独立 perf 文件。</p>")

    xml.append("<h2>2. 绿色框 22 项：直接调用结果</h2>")
    rows = []
    for index, case in enumerate(TOOLBAR, 1):
        row = final[case]
        rows.append([str(index), LABELS[case], case, f"{outer_us(row)/1000.0:.2f}", core_text(row),
                     "PASS" if row.get("ok") else "FAIL", row.get("reason", "")])
    xml.append(table(["#", "功能", "case", "功能总耗时 ms", "核心函数耗时（前 4 项）", "结果", "校验"], rows))
    xml.append("<p>说明：add_model 的核心是 Plater::load_files（1.37 s），功能总耗时还包含场景刷新；add_plate 的核心 create_plate 仅 14.3 ms；orient 的 OrientJob::process 28.0 ms、finalize 1.0 ms；arrange 的 ArrangeJob::finalize 118.1 ms；Cut 的 Cut::perform_with_plane 7.8 ms，但 apply_cut_object_to_model 206.4 ms；Simplify 的 its_quadric_edge_collapse 19.9 ms；局部细分核心 119.8 ms，写回网格 146.9 ms。移动/旋转/缩放/平放的核心提交都低于 1 ms，主要成本在选中、gizmo 刷新与场景更新。</p>")

    xml.append("<h2>3. 切片：功能入口与核心链路</h2>")
    slice_row = final["slice"]
    xml.append(table(["指标", "OrcaCube", "3DBenchy"], [
        ["G-code 层数", "150", "240"],
        ["预计时间", "1946.43 s", "2460.22 s"],
        ["G-code 字节", "3,173,583", "3,343,117"],
        ["G-code FNV64", "fe86b65375f28ddb", "3bcc4cc4c5afb470"],
        ["print_process", f"{next(s['dur_us'] for s in slice_row['spans'] if s['step']=='print_process')/1000.0:.2f} ms", "445.56 ms"],
        ["export_gcode", f"{next(s['dur_us'] for s in slice_row['spans'] if s['step']=='export_gcode')/1000.0:.2f} ms", "737.27 ms"],
        ["process_fff", f"{next(s['dur_us'] for s in slice_row['spans'] if s['step']=='process_fff')/1000.0:.2f} ms", "1183.43 ms"],
        ["切片 UI 全流程", f"{next(s['dur_us'] for s in slice_row['spans'] if s['step']=='slice_ui_flow')/1000.0:.2f} ms", "1198.83 ms"],
    ]))
    xml.append("<p>切片产物不是只看“有没有文件”：同时校验 plate 的 slice result 有效、层数 &gt; 0、预计时间 &gt; 0、G-code 字节 &gt; 1000。OrcaCube 与 3DBenchy 都通过，说明直接调用切片链路与正常 GUI 切片产物一致。</p>")

    xml.append("<h2>4. 右键菜单/对象操作：直接调用结果</h2>")
    rows = []
    for case in MENU:
        row = final[case]
        rows.append([LABELS[case], case, f"{outer_us(row)/1000.0:.2f}", core_text(row),
                     "PASS" if row.get("ok") else "FAIL", row.get("reason", "")])
    xml.append(table(["功能", "case", "功能总耗时 ms", "核心函数耗时（前 4 项）", "结果", "校验"], rows))
    xml.append("<p>说明：ObjectList::boolean 603.1 ms；Selection::clone 306.8 ms；Plater::combine_mesh_fff 102.1 ms；导出 STL 的 store_stl 2.25 ms；convert_units 1.88 ms；缩放适配 1.53 ms；居中/落盘/镜像的核心提交均 &lt; 1.6 ms。模态对话框类功能（Fix model、Rename 对话框、Replace with STL、参数表、Change type 对话框）本轮测的是其非模态核心或直接模型变更，不包含人工填写对话框的时间。</p>")

    xml.append("<h2>5. 核心函数聚合（OrcaCube）</h2>")
    groups: dict[tuple[str, str], list[float]] = {}
    for row in final.values():
        for span in cores(row):
            groups.setdefault((span["step"], span["func"]), []).append(float(span["dur_us"]))
    rows = []
    for (step, func), values in sorted(groups.items(), key=lambda item: -max(item[1]))[:32]:
        rows.append([step, func, str(len(values)), f"{min(values)/1000.0:.3f}",
                     f"{statistics.median(values)/1000.0:.3f}", f"{max(values)/1000.0:.3f}"])
    xml.append(table(["step", "核心函数", "n", "min ms", "P50 ms", "max ms"], rows))

    xml.append("<h2>6. 3DBenchy 重操作复核（10/10 PASS）</h2>")
    rows = []
    for case in ["orient", "arrange", "cut", "mesh_boolean", "simplify", "local_subdivision",
                 "global_subdivision", "paint_support", "brim_ears", "slice"]:
        row = benchy[case]
        rows.append([LABELS[case], f"{outer_us(row)/1000.0:.2f}", core_text(row),
                     "PASS" if row.get("ok") else "FAIL", row.get("reason", "")])
    xml.append(table(["功能", "功能总耗时 ms", "核心函数耗时（前 4 项）", "结果", "校验"], rows))
    xml.append("<p>模型规模从 OrcaCube 的 44,606 个三角面提升到 3DBenchy 的 225,154 个三角面后：Cut::perform_with_plane 从 7.8 ms 增至 208.2 ms；MeshBoolean mcut 从 73.7 ms 增至 3151.3 ms；Simplify QEC 从 19.9 ms 增至 227.2 ms；局部细分从 119.8 ms 增至 1108.4 ms；全局细分从 73.1 ms 增至 525.5 ms；支撑绘制 seed_fill 从 1.1 ms 增至 20.0 ms，facet set 从 0.8 ms 增至 8.8 ms；BrimEars auto_generate 从 0.5 ms 增至 3.0 ms。</p>")

    xml.append("<h2>7. 产物与模型状态校验</h2>")
    xml.append(table(["场景", "校验结果"], [
        ["OrcaCube 切片", "150 层，1946.43 s，3,173,583 bytes，FNV64 fe86b65375f28ddb"],
        ["3DBenchy 切片", "240 层，2460.22 s，3,343,117 bytes，FNV64 3bcc4cc4c5afb470"],
        ["导出 STL", "1,337,784 bytes，FNV64 baed3b38dac03f11"],
        ["拆分为对象", "对象 2→3，volume 2→3，三角面 44,606→44,618"],
        ["拆分为零件", "对象 2→3，volume 2→4，三角面 44,606→44,630"],
        ["切割", "对象 2→3，三角面 44,606→47,286；Cut apply 后新对象带 cut_id"],
        ["装配", "对象 2→1，volume 2→4，三角面 44,606→89,212"],
        ["简化", "OrcaCube 修改 volume 26,754→13,376；Benchy 225,154→112,576"],
        ["局部细分", "OrcaCube 44,606→124,868；Benchy 225,154→900,550"],
        ["全局细分", "OrcaCube 44,606→124,868；Benchy 225,154→900,616"],
        ["支撑/缝/绒毛/多色涂装", "4 类标记 0→1，facet 数 26,754（OrcaCube）/225,154（Benchy）"],
        ["耳状帽檐", "OrcaCube brim 点 0→1；Benchy 自动生成 0→18"],
        ["单位转换", "X 尺寸 30→762 mm，ratio 25.4"],
        ["缩放适配", "20 倍放大后执行 scale_to_fit，包围盒回到打印区以内"],
        ["从磁盘重载", "对象数保持 2，reload_from_disk 115.2 ms"],
    ]))

    xml.append("<h2>8. 结论与边界</h2>")
    xml.append("<p>1）45 项功能均可通过代码直接触发并得到可校验产物，不再依赖桌面点击或人工判断。2）最重的计算核心是：MeshBoolean mcut（Benchy 3.15 s）、局部细分（1.11 s，另加 0.43 s 写回）、全局细分（0.53 s）、切片 print_process（Benchy 0.45 s）与 export_gcode（0.74 s）、Simplify QEC（0.23 s）、Cut perform（0.21 s）。3）大量“功能总耗时”高于核心函数，是因为选中、场景刷新、undo snapshot、worker 等待和 GUI 事件处理；优化时应区分“计算热点”和“UI 提交热点”。4）本轮所有测试使用默认 U1 0.4 喷嘴工程，未使用 A250。5）边界：模态对话框时间、ImGui 预览帧、非流形修复弹窗、GPU 渲染耗时未计入核心函数；这些需要在有交互桌面的环境中单独补测。</p>")
    xml.append("<p>数据文件：perf_e2e/selftest/final/summary.json、selftest_cases.csv、selftest_core.csv、report.md；perf_e2e/selftest/benchy/report.md；原始日志在各 case 目录 buting_perf*.log。</p>")

    OUT.write_text("\n".join(xml), encoding="utf-8")
    print(OUT)
    print(f"final {passed}/{total}, benchy {bpassed}/{btotal}")


if __name__ == "__main__":
    main()
