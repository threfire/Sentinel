"""从 MDK 工程读取 CMake 所需的源码、头文件目录和预处理宏。"""

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


RVDS_PORT = "Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F"


def enabled(node, option):
    return node.findtext(f"{option}/CommonProperty/IncludeInBuild", "").strip() != "0"


def cmake_list(name, values):
    entries = []
    for value in dict.fromkeys(values):
        delimiter = "="
        while f"]{delimiter}]" in value:
            delimiter += "="
        entries.append(f"    [{delimiter}[{value}]{delimiter}]\n")
    return f"set({name}\n{''.join(entries)})\n"


def read_project(project, target_name):
    project = project.resolve(strict=True)
    root = project.parent.parent
    targets = ET.parse(project).findall("./Targets/Target")
    target = next((item for item in targets if item.findtext("TargetName") == target_name), None)
    if target is None:
        raise ValueError(f"MDK target not found: {target_name}")
    controls = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
    if controls is None:
        raise ValueError("MDK C compiler settings not found")

    def project_path(raw):
        return (project.parent / raw.strip().replace("\\", "/")).resolve()

    includes, sources = [], []
    swap_port_include, swap_port_source, swap_startup = False, False, False
    for raw in controls.findtext("IncludePath", "").split(";"):
        if not raw.strip():
            continue
        path = project_path(raw)
        if path == root / RVDS_PORT:
            swap_port_include = True
        else:
            includes.append(path.relative_to(root).as_posix())

    for group in target.findall("./Groups/Group"):
        if not enabled(group, "GroupOption"):
            continue
        for item in group.findall("./Files/File"):
            if not enabled(item, "FileOption"):
                continue
            path = project_path(item.findtext("FilePath", ""))
            if path == root / RVDS_PORT / "port.c":
                swap_port_source = True
            elif path == project.parent / "startup_stm32h723xx.s":
                swap_startup = True
            elif path.suffix.lower() == ".c":
                if not path.is_file():
                    raise ValueError(f"MDK source does not exist: {path}")
                sources.append(path.relative_to(root).as_posix())
            elif item.findtext("FileType") in {"1", "2", "4", "8"}:
                raise ValueError(f"MDK source or library needs a GCC equivalent: {path}")

    if not all((swap_port_include, swap_port_source, swap_startup)):
        raise ValueError("MDK startup or FreeRTOS port changed. Review the GCC equivalents.")

    definitions = (value.strip() for value in re.split(r"[,;]", controls.findtext("Define", "")))
    return (
        cmake_list("MDK_SOURCES", sources)
        + cmake_list("MDK_INCLUDE_DIRS", includes)
        + cmake_list("MDK_DEFINES", filter(None, definitions))
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path)
    parser.add_argument("target")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        manifest = read_project(args.project, args.target)
        args.output.write_text(manifest, encoding="utf-8")
    except (OSError, ValueError, ET.ParseError) as error:
        sys.exit(str(error))


if __name__ == "__main__":
    main()
