#!/usr/bin/env python3
"""Import a SolidWorks sw_urdf_exporter package into balancing_description."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET


SUPPORTED_MESH_EXTS = {".stl", ".dae"}


@dataclass
class ImportResult:
    """Validation and conversion summary for a SolidWorks URDF import."""

    output_xacro: Path
    copied_meshes: list[tuple[Path, Path]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)


def _find_urdf(input_dir: Path, explicit_urdf: str | None) -> Path:
    if explicit_urdf:
        urdf_path = Path(explicit_urdf)
        if not urdf_path.is_absolute():
            urdf_path = (input_dir / urdf_path).resolve()
        if not urdf_path.is_file():
            raise FileNotFoundError(f"URDF file not found: {urdf_path}")
        return urdf_path

    candidates = sorted((input_dir / "urdf").glob("*.urdf"))
    if not candidates:
        candidates = sorted(input_dir.glob("*.urdf"))
    if not candidates:
        raise FileNotFoundError(f"No .urdf file found under {input_dir}")
    if len(candidates) > 1:
        names = ", ".join(p.name for p in candidates)
        raise ValueError(f"Multiple .urdf files found ({names}); specify --urdf explicitly.")
    return candidates[0]


def _resolve_mesh_source(filename_attr: str, input_dir: Path, urdf_dir: Path) -> Path | None:
    if filename_attr.startswith("package://"):
        parts = filename_attr[len("package://") :].split("/", 1)
        rel = Path(parts[1]) if len(parts) > 1 else Path(parts[0])
        candidates = [
            input_dir / rel,
            input_dir / "meshes" / rel.name,
        ]
    else:
        raw = Path(filename_attr)
        candidates = [
            urdf_dir / raw,
            input_dir / raw,
            input_dir / "meshes" / raw.name,
        ]

    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    return None


def _parse_vec3(text: str | None) -> tuple[float, float, float] | None:
    if not text:
        return None
    parts = text.split()
    if len(parts) != 3:
        return None
    try:
        return (float(parts[0]), float(parts[1]), float(parts[2]))
    except ValueError:
        return None


def import_sw_urdf(
    input_dir: Path,
    repo_root: Path,
    *,
    urdf: str | None = None,
    base_link: str = "base_link",
    left_wheel_joint: str = "left_wheel_joint",
    right_wheel_joint: str = "right_wheel_joint",
    base_height: float = 0.26,
    dry_run: bool = False,
) -> ImportResult:
    """Validate, rewrite, and import a sw_urdf_exporter package into balancing_description."""
    input_dir = input_dir.resolve()
    repo_root = repo_root.resolve()
    desc_dir = repo_root / "src" / "balancing_description"
    output_xacro = desc_dir / "urdf" / "cad" / "balancing_cad.urdf.xacro"
    mesh_dest_dir = desc_dir / "meshes" / "cad"

    result = ImportResult(output_xacro=output_xacro)
    urdf_path = _find_urdf(input_dir, urdf)

    tree = ET.parse(urdf_path)
    root = tree.getroot()
    if root.tag != "robot":
        result.errors.append(f"Expected <robot> root tag, got <{root.tag}>.")
        return result

    # Normalize root to a xacro-compatible <robot> fragment (matching balancing_base.urdf.xacro).
    root.attrib.clear()
    root.set("xmlns:xacro", "http://www.ros.org/wiki/xacro")

    # Rename base link and wheel joints if requested.
    if base_link != "base_link":
        for link in root.findall("link"):
            if link.get("name") == base_link:
                link.set("name", "base_link")
        for joint in root.findall("joint"):
            for tag in ("parent", "child"):
                el = joint.find(tag)
                if el is not None and el.get("link") == base_link:
                    el.set("link", "base_link")

    joint_renames = {
        left_wheel_joint: "left_wheel_joint",
        right_wheel_joint: "right_wheel_joint",
    }
    for joint in root.findall("joint"):
        jname = joint.get("name", "")
        if jname in joint_renames:
            joint.set("name", joint_renames[jname])

    # Rewrite mesh URIs and track files to copy.
    seen_meshes: dict[Path, Path] = {}
    for mesh_el in root.findall(".//mesh"):
        filename = mesh_el.get("filename", "").strip()
        if not filename:
            result.warnings.append("Encountered <mesh> element with empty filename.")
            continue
        src_path = _resolve_mesh_source(filename, input_dir, urdf_path.parent)
        if src_path is None:
            result.errors.append(f"Referenced mesh not found in {input_dir}: {filename}")
            continue
        if src_path.suffix.lower() not in SUPPORTED_MESH_EXTS:
            result.warnings.append(
                f"Mesh '{src_path.name}' has non-standard extension '{src_path.suffix}'."
            )
        dest_path = mesh_dest_dir / src_path.name
        if src_path in seen_meshes and seen_meshes[src_path] != dest_path:
            result.warnings.append(f"Duplicate mesh basename collision for {src_path.name}.")
        seen_meshes[src_path] = dest_path
        mesh_el.set("filename", f"package://balancing_description/meshes/cad/{src_path.name}")

    result.copied_meshes = sorted(seen_meshes.items(), key=lambda pair: str(pair[1]))

    # Validate links, wheel joints, and inertials.
    links = {link.get("name"): link for link in root.findall("link") if link.get("name")}
    joints = {joint.get("name"): joint for joint in root.findall("joint") if joint.get("name")}

    if "base_link" not in links:
        result.errors.append(
            f"Required link 'base_link' (from --base-link '{base_link}') not found in URDF."
        )

    for req_joint in ("left_wheel_joint", "right_wheel_joint"):
        joint = joints.get(req_joint)
        if joint is None:
            result.errors.append(f"Required joint '{req_joint}' not found in URDF.")
            continue
        jtype = joint.get("type", "")
        if jtype != "continuous":
            result.warnings.append(
                f"Joint '{req_joint}' has type '{jtype}' (expected 'continuous' for DiffDrive)."
            )
        axis_el = joint.find("axis")
        axis_vec = _parse_vec3(axis_el.get("xyz") if axis_el is not None else None)
        if axis_vec is None or (abs(axis_vec[0]) > 1e-3 or abs(axis_vec[1] - 1.0) > 1e-3 or abs(axis_vec[2]) > 1e-3):
            result.warnings.append(
                f"Joint '{req_joint}' axis is {axis_vec}; verify +Y rotation axis (0 1 0) per REP-103."
            )

    for link_name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass_el = inertial.find("mass")
        if mass_el is None:
            result.errors.append(f"Link '{link_name}' has <inertial> without <mass>.")
        else:
            try:
                mass_val = float(mass_el.get("value", "0"))
                if mass_val <= 0.0:
                    result.errors.append(
                        f"Link '{link_name}' has non-positive mass ({mass_val})."
                    )
            except ValueError:
                result.errors.append(f"Link '{link_name}' has invalid mass value.")

        inertia_el = inertial.find("inertia")
        if inertia_el is None:
            result.errors.append(f"Link '{link_name}' has <inertial> without <inertia>.")
        else:
            for comp in ("ixx", "iyy", "izz"):
                try:
                    val = float(inertia_el.get(comp, "0"))
                    if val <= 0.0:
                        result.errors.append(
                            f"Link '{link_name}' has non-positive diagonal inertia {comp}={val}."
                        )
                except ValueError:
                    result.errors.append(
                        f"Link '{link_name}' has invalid inertia value for {comp}."
                    )

    # Insert base_footprint -> base_link if absent.
    if "base_footprint" not in links:
        footprint_link = ET.Element("link", {"name": "base_footprint"})
        base_joint = ET.Element("joint", {"name": "base_joint", "type": "fixed"})
        ET.SubElement(base_joint, "parent", {"link": "base_footprint"})
        ET.SubElement(base_joint, "child", {"link": "base_link"})
        ET.SubElement(
            base_joint,
            "origin",
            {"xyz": f"0.0 0.0 {base_height:.4f}", "rpy": "0.0 0.0 0.0"},
        )
        root.insert(0, base_joint)
        root.insert(0, footprint_link)

    if not dry_run and not result.errors:
        mesh_dest_dir.mkdir(parents=True, exist_ok=True)
        for src_path, dest_path in result.copied_meshes:
            if src_path != dest_path:
                shutil.copy2(src_path, dest_path)

        output_xacro.parent.mkdir(parents=True, exist_ok=True)
        ET.indent(root, space="  ")
        xml_bytes = ET.tostring(root, encoding="utf-8", xml_declaration=True)
        banner = (
            b"<?xml version=\"1.0\"?>\n"
            b"<!-- Auto-generated by scripts/import_sw_urdf.py from SolidWorks sw_urdf_exporter output. -->\n"
        )
        body = xml_bytes.split(b"\n", 1)[1] if b"\n" in xml_bytes else xml_bytes
        output_xacro.write_bytes(banner + body + b"\n")

    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Import sw_urdf_exporter output into src/balancing_description."
    )
    parser.add_argument(
        "--input",
        required=True,
        help="Path to the sw_urdf_exporter package directory.",
    )
    parser.add_argument(
        "--urdf",
        default=None,
        help="Optional .urdf file path (auto-detected under <input>/urdf/ when omitted).",
    )
    parser.add_argument(
        "--base-link",
        default="base_link",
        help="Name of the chassis root link in the exported URDF (default: base_link).",
    )
    parser.add_argument(
        "--left-wheel-joint",
        default="left_wheel_joint",
        help="Name of the left wheel joint in the exported URDF (default: left_wheel_joint).",
    )
    parser.add_argument(
        "--right-wheel-joint",
        default="right_wheel_joint",
        help="Name of the right wheel joint in the exported URDF (default: right_wheel_joint).",
    )
    parser.add_argument(
        "--base-height",
        type=float,
        default=0.26,
        help="Height [m] from base_footprint to base_link when inserting base_footprint (default: 0.26).",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate and report without writing files or copying meshes.",
    )
    parser.add_argument(
        "--repo-root",
        default=str(Path(__file__).resolve().parent.parent),
        help="Repository root directory (defaults to parent of scripts/).",
    )
    args = parser.parse_args(argv)

    result = import_sw_urdf(
        Path(args.input),
        Path(args.repo_root),
        urdf=args.urdf,
        base_link=args.base_link,
        left_wheel_joint=args.left_wheel_joint,
        right_wheel_joint=args.right_wheel_joint,
        base_height=args.base_height,
        dry_run=args.dry_run,
    )

    for warning in result.warnings:
        print(f"[WARN] {warning}", file=sys.stderr)
    for error in result.errors:
        print(f"[ERROR] {error}", file=sys.stderr)

    if result.errors:
        return 1

    action = "Would copy" if args.dry_run else "Copied"
    print(f"{action} {len(result.copied_meshes)} mesh(es) into meshes/cad/.")
    print(f"{'Validated' if args.dry_run else 'Wrote'} {result.output_xacro}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
