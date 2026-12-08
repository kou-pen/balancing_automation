#!/usr/bin/env python3
"""Unit tests for scripts/import_sw_urdf.py."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parent))
import import_sw_urdf as sw_import  # noqa: E402


SAMPLE_SW_URDF = """<?xml version="1.0" encoding="utf-8"?>
<robot name="balancing_sw">
  <link name="chassis_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <mass value="6.5" />
      <inertia ixx="0.06" ixy="0" ixz="0" iyy="0.06" iyz="0" izz="0.08" />
    </inertial>
    <visual>
      <geometry>
        <mesh filename="package://old_sw_pkg/meshes/base.STL" />
      </geometry>
    </visual>
  </link>
  <joint name="wheel_L_joint" type="continuous">
    <parent link="chassis_link" />
    <child link="wheel_L_link" />
    <origin xyz="0 0.18 -0.18" rpy="0 0 0" />
    <axis xyz="0 1 0" />
  </joint>
  <link name="wheel_L_link">
    <inertial>
      <mass value="0.8" />
      <inertia ixx="0.0014" ixy="0" ixz="0" iyy="0.0014" iyz="0" izz="0.0026" />
    </inertial>
  </link>
  <joint name="wheel_R_joint" type="continuous">
    <parent link="chassis_link" />
    <child link="wheel_R_link" />
    <origin xyz="0 -0.18 -0.18" rpy="0 0 0" />
    <axis xyz="0 1 0" />
  </joint>
  <link name="wheel_R_link">
    <inertial>
      <mass value="0.8" />
      <inertia ixx="0.0014" ixy="0" ixz="0" iyy="0.0014" iyz="0" izz="0.0026" />
    </inertial>
  </link>
</robot>
"""


class ImportSwUrdfTests(unittest.TestCase):
    def _create_repo_skeleton(self, root: Path) -> None:
        (root / "src" / "balancing_description" / "urdf" / "cad").mkdir(parents=True)
        (root / "src" / "balancing_description" / "meshes" / "cad").mkdir(parents=True)

    def _create_sw_export(self, sw_dir: Path, urdf_text: str) -> None:
        (sw_dir / "urdf").mkdir(parents=True)
        (sw_dir / "meshes").mkdir(parents=True)
        (sw_dir / "urdf" / "balancing_sw.urdf").write_text(urdf_text, encoding="utf-8")
        (sw_dir / "meshes" / "base.STL").write_bytes(b"solid mock\nendsolid mock\n")

    def test_imports_renames_rewrites_meshes_and_adds_footprint(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            repo_root = tmp_path / "repo"
            sw_dir = tmp_path / "sw_export"
            self._create_repo_skeleton(repo_root)
            self._create_sw_export(sw_dir, SAMPLE_SW_URDF)

            result = sw_import.import_sw_urdf(
                sw_dir,
                repo_root,
                base_link="chassis_link",
                left_wheel_joint="wheel_L_joint",
                right_wheel_joint="wheel_R_joint",
                base_height=0.28,
            )

            self.assertEqual(result.errors, [])
            self.assertEqual(result.warnings, [])
            copied_mesh = repo_root / "src" / "balancing_description" / "meshes" / "cad" / "base.STL"
            self.assertTrue(copied_mesh.is_file())
            self.assertTrue(result.output_xacro.is_file())

            root = ET.parse(result.output_xacro).getroot()
            links = {el.get("name"): el for el in root.findall("link")}
            joints = {el.get("name"): el for el in root.findall("joint")}

            self.assertIn("base_footprint", links)
            self.assertIn("base_link", links)
            self.assertIn("base_joint", joints)
            self.assertIn("left_wheel_joint", joints)
            self.assertIn("right_wheel_joint", joints)

            base_origin = joints["base_joint"].find("origin")
            self.assertIsNotNone(base_origin)
            self.assertEqual(base_origin.get("xyz"), "0.0 0.0 0.2800")

            mesh_el = root.find(".//mesh")
            self.assertIsNotNone(mesh_el)
            self.assertEqual(
                mesh_el.get("filename"),
                "package://balancing_description/meshes/cad/base.STL",
            )

    def test_invalid_inertia_triggers_error(self) -> None:
        bad_urdf = SAMPLE_SW_URDF.replace('ixx="0.06"', 'ixx="-0.01"', 1)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            repo_root = tmp_path / "repo"
            sw_dir = tmp_path / "sw_export"
            self._create_repo_skeleton(repo_root)
            self._create_sw_export(sw_dir, bad_urdf)

            result = sw_import.import_sw_urdf(
                sw_dir,
                repo_root,
                base_link="chassis_link",
                left_wheel_joint="wheel_L_joint",
                right_wheel_joint="wheel_R_joint",
            )

            self.assertTrue(
                any("non-positive diagonal inertia" in err for err in result.errors),
                f"Expected inertia error, got: {result.errors}",
            )
            self.assertFalse(result.output_xacro.exists())


if __name__ == "__main__":
    unittest.main()
