#!/usr/bin/env python3
# ============================================================================
# 文件：tools/docs_audit.py —— 文档一致性审计
#
# 检查：
#   1. 旧文件名 / 旧节点名 / 旧说法是否还出现在用户文档里；
#   2. Markdown 本地链接指向的文件是否存在；
#   3. 文档表格里不应出现“精确行数”（极易过期）；
#   4. 关键文档是否仍覆盖日志工具 / 真机录制 / sim_check / CI；
#   5. 依赖声明是否与各包 package.xml 一致（见 DEPENDENCY_CLAIMS）；
#   6. 源码/配置注释里引用的 docs/... 是否真实存在（见 audit_source_doc_references）；
#   7. .gitignore 里以 /src/ 开头的规则是否指向仍然存在的路径（见 audit_gitignore_src_rules）。
#
# 用法：python3 tools/docs_audit.py
# ============================================================================
import glob
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

DOC_FILES = [
    os.path.join(ROOT, "README.md"),
    os.path.join(ROOT, "tools", "README.md"),
    os.path.join(ROOT, "src", "planner", "plan_manage", "config", "robots", "README.md"),
]
DOC_FILES += glob.glob(os.path.join(ROOT, "docs", "*.md"))
DOC_FILES += glob.glob(os.path.join(ROOT, "src", "simulator", "Utils", "*", "README.md"))

BANNED = [
    (re.compile(r"(?<![\w/])(?:planner|controllers|simulator)\.yaml"), "旧配置文件"),
    (re.compile(r"_ROBOT_MODELS"), "已删除的机型表"),
    (re.compile(r"\bgo2_kinematic_sim\b"), "旧节点名"),
    (re.compile(r"\bgo2_gait_publisher\b"), "旧节点名"),
    (re.compile(r"\ba2_rviz\.launch\b"), "已删除的 launch"),
    (re.compile(r"\bgo2_rviz\.launch\b"), "已删除的 launch"),
    (re.compile(r"\bgo2_sim\.launch\b"), "已删除的 launch"),
    (re.compile(r"由 Go2 派生|无官方 URDF|没有发布 Go2-W|腿长沿用 Go2"), "Go2-W 旧说法"),
    (re.compile(r"sensor2body\s*固定|lidar_pitch\s*固定"), "传感器安装旧说法"),
]

WHITELIST_LINE = ("已移除", "原 planner.yaml", "原 controllers.yaml", "原 simulator.yaml")

# ---------------------------------------------------------------------------
# 依赖声明 ↔ package.xml 一致性
#
#   背景：README 曾写"本分支不再需要 PCL / OpenCV / OpenGL / GLFW / GLEW /
#   Gazebo 依赖"，而当时 plan_env 仍声明 libpcl-all-dev / libopencv-dev /
#   cv_bridge —— 照文档装依赖会直接踩坑。文档与构建文件是两处独立真相，
#   只靠人记必然漂移，所以在这里把两者绑在一起检查：
#     · 文档说"不依赖 / 不需要 / 已移除 X" → 任何 package.xml 都不得声明 X；
#     · 文档说"仍依赖 / 仍使用 X"         → 必须真有包声明它。
#   新增/移除依赖时，这一条会立刻把过期文案顶出来。
# ---------------------------------------------------------------------------
DEPENDENCY_CLAIMS = [
    ("PCL",
     re.compile(r"(?:不依赖|不需要|已移除)[^\n]*\bPCL\b"),
     {"libpcl-all-dev", "pcl_conversions", "pcl_common", "pcl-dev"}, False),
    ("OpenCV",
     re.compile(r"(?:不依赖|不需要|已移除)[^\n]*\bOpenCV\b"),
     {"libopencv-dev", "cv_bridge", "opencv"}, False),
    ("Gazebo",
     re.compile(r"(?:不依赖|不需要|已移除)[^\n]*\bGazebo\b"),
     {"gazebo_ros", "gazebo_ros_pkgs", "gazebo"}, False),
    ("GLFW",
     re.compile(r"(?:不依赖|不需要|已移除)[^\n]*\bGLFW\b"),
     {"libglfw3-dev", "glfw"}, False),
    ("PCL",
     re.compile(r"仍(?:依赖|使用)[^\n]*\bPCL\b"),
     {"libpcl-all-dev", "pcl_conversions", "pcl_common", "pcl-dev"}, True),
    ("OpenCV",
     re.compile(r"仍(?:依赖|使用)[^\n]*\bOpenCV\b"),
     {"libopencv-dev", "cv_bridge", "opencv"}, True),
]


def iter_lines():
    for path in DOC_FILES:
        if not os.path.isfile(path):
            continue
        with open(path, "r", encoding="utf-8") as handle:
            for line_no, line in enumerate(handle, 1):
                yield path, line_no, line.rstrip("\n")


def audit_banned_text():
    errors = []
    for path, line_no, line in iter_lines():
        if any(token in line for token in WHITELIST_LINE):
            continue
        for pattern, reason in BANNED:
            if pattern.search(line):
                rel = os.path.relpath(path, ROOT)
                errors.append(f"{rel}:{line_no}: {reason}: {line.strip()}")
    return errors


def audit_local_links():
    errors = []
    link_re = re.compile(r"\[[^\]]*\]\(([^)]+)\)")
    for path, line_no, line in iter_lines():
        for target in link_re.findall(line):
            target = target.strip().strip("<>")
            if not target or target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            target = target.split("#", 1)[0].split("?", 1)[0]
            if not target:
                continue
            if target.startswith("/"):
                resolved = os.path.join(ROOT, target.lstrip("/"))
            else:
                resolved = os.path.normpath(os.path.join(os.path.dirname(path), target))
            if not os.path.exists(resolved):
                rel = os.path.relpath(path, ROOT)
                errors.append(f"{rel}:{line_no}: 链接不存在: {target}")
    return errors


def audit_no_exact_line_counts():
    """行数极易过期；表格里的“行数”列应为 —。

    只检查形如 `| \`a.cpp\` | 123 | ...` 的“文件 + 纯数字”单元格。
    """
    errors = []
    # 只匹配“文件路径”条目（有 .ext 或含 /），避免把枚举表（INIT = 0）算进来
    row = re.compile(r"^\|\s*`([^`]*(?:\.[A-Za-z0-9]+|/)[^`]*)`\s*\|\s*(\d+)\s*\|")
    for path in DOC_FILES:
        if not os.path.isfile(path):
            continue
        rel = os.path.relpath(path, ROOT)
        with open(path, "r", encoding="utf-8") as handle:
            for line_no, line in enumerate(handle, 1):
                match = row.match(line)
                if match:
                    errors.append(
                        f"{rel}:{line_no}: 不要写精确行数 "
                        f"({match.group(1)} = {match.group(2)})，请用 —")
    return errors


def audit_required_mentions():
    errors = []
    checks = {
        os.path.join(ROOT, "tools", "README.md"): [
            "sim_check", "robot_view", "robot_gazebo", "scenario", "CI",
        ],
        os.path.join(ROOT, "src", "planner", "plan_manage", "config", "robots", "README.md"): [
            "_template.yaml.example", "robot_topics",
        ],
    }
    for path, words in checks.items():
        if not os.path.isfile(path):
            errors.append(f"缺少文档: {os.path.relpath(path, ROOT)}")
            continue
        text = open(path, "r", encoding="utf-8").read()
        for word in words:
            if word not in text:
                errors.append(f"{os.path.relpath(path, ROOT)}: 缺少关键内容 {word!r}")
    return errors


def declared_dependencies():
    """收集 src 下所有 package.xml 声明的依赖名。

    四种标签都算：depend / build_depend / exec_depend / test_depend。
    """
    declared = set()
    tag = re.compile(r"<([A-Za-z_]*depend)>\s*([^<]+?)\s*</\1>")
    for path in glob.glob(os.path.join(ROOT, "src", "**", "package.xml"), recursive=True):
        try:
            with open(path, "r", encoding="utf-8") as handle:
                text = handle.read()
        except OSError:
            continue
        for _tag, name in tag.findall(text):
            declared.add(name.strip())
    return declared


def audit_dependency_claims():
    """文档里的依赖声明必须与 package.xml 实际声明一致。

    这是对"README 说不需要 PCL、plan_env 却依赖 libpcl-all-dev"这类
    文档-构建漂移的兜底：改文案或改 package.xml，任何一侧都会让这里报错。
    """
    errors = []
    declared = declared_dependencies()
    for name, pattern, deps, expected_present in DEPENDENCY_CLAIMS:
        present = sorted(deps & declared)
        for path, line_no, line in iter_lines():
            if not pattern.search(line):
                continue
            rel = os.path.relpath(path, ROOT)
            if expected_present and not present:
                errors.append(
                    f"{rel}:{line_no}: 文档称仍在使用 {name}，但没有任何 package.xml 声明它")
            elif not expected_present and present:
                errors.append(
                    f"{rel}:{line_no}: 文档称不需要/已移除 {name}，"
                    f"但 package.xml 仍声明: {', '.join(present)}")
    return errors


# ---------------------------------------------------------------------------
# 源码 / 配置里引用的 docs/... 路径必须真实存在
#
#   背景：f524804 把整个 docs/ 目录删掉之后，代码注释里仍留着 4 处
#   "见 docs 下的地形速度设计文档"，读者按图索骥只能扑空。
#   Markdown 链接有 audit_local_links 兜底，源码注释没有 —— 这里补上。
# ---------------------------------------------------------------------------
SOURCE_DOC_REF = re.compile(r"(?<![\w/])docs/\S+?\.md")
SOURCE_SUFFIXES = (".cpp", ".h", ".hpp", ".py", ".sh", ".yaml", ".yml")


def iter_source_files():
    for top in ("src", "tools"):
        base = os.path.join(ROOT, top)
        for dirpath, _dirs, files in os.walk(base):
            for name in files:
                # 跳过本文件：它自身就带着匹配用的正则字面量，会自己命中自己
                if name == "docs_audit.py":
                    continue
                if name.endswith(SOURCE_SUFFIXES):
                    yield os.path.join(dirpath, name)


def audit_source_doc_references():
    """注释/配置里提到的 docs 下 Markdown 文件必须存在，否则读者找不到。"""
    errors = []
    for path in iter_source_files():
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as handle:
                lines = handle.read().splitlines()
        except OSError:
            continue
        rel = os.path.relpath(path, ROOT)
        for line_no, line in enumerate(lines, 1):
            for target in SOURCE_DOC_REF.findall(line):
                if not os.path.exists(os.path.join(ROOT, target)):
                    errors.append(f"{rel}:{line_no}: 引用了不存在的文档: {target}")
    return errors


# ---------------------------------------------------------------------------
# .gitignore 里以 /src/ 开头的规则必须指向仍然存在的路径
#
#   背景：仿真栈移除（2ab44e9）后，.gitignore 仍留着 5 条
#   /src/simulator/local_sensing/... 规则，读者会以为仓库里还有仿真代码。
#   这类"分支切分残留"不会导致构建失败，但会持续误导，所以纳入审计。
# ---------------------------------------------------------------------------
def audit_gitignore_src_rules():
    """检查 .gitignore 中 /src/ 开头的规则是否还有对应路径。

    只检查不含通配符的规则（含 * ? [ 的无法静态判定，跳过）。
    """
    errors = []
    path = os.path.join(ROOT, ".gitignore")
    if not os.path.isfile(path):
        return errors
    with open(path, "r", encoding="utf-8") as handle:
        for line_no, line in enumerate(handle, 1):
            rule = line.strip()
            if not rule.startswith("/src/"):
                continue
            if any(ch in rule for ch in "*?["):
                continue
            target = os.path.join(ROOT, rule.lstrip("/"))
            if not os.path.exists(target):
                errors.append(f".gitignore:{line_no}: 规则指向不存在的路径: {rule}")
    return errors


def main():
    errors = []
    errors += audit_banned_text()
    errors += audit_local_links()
    errors += audit_no_exact_line_counts()
    errors += audit_required_mentions()
    errors += audit_dependency_claims()
    errors += audit_source_doc_references()
    errors += audit_gitignore_src_rules()
    if errors:
        print("文档审计失败：")
        for error in errors:
            print("  -", error)
        return 1
    print(f"文档审计通过（{len(set(DOC_FILES))} 个文件）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
