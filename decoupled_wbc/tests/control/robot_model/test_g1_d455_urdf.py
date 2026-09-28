"""The G1-D455 rendering variant must preserve SONIC's control model."""

from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from decoupled_wbc.control.robot_model.instantiation.g1 import instantiate_g1_robot_model


URDF_DIR = Path(__file__).resolve().parents[3] / "control/robot_model/model_data/g1"
BASE_URDF = URDF_DIR / "g1_29dof_with_hand.urdf"
D455_URDF = URDF_DIR / "g1_29dof_with_hand_d455.urdf"
HEAD_VISUAL_MESH = URDF_DIR / "meshes/g1_d455_head_visual.stl"
CAMERA_PROXY_MESH = URDF_DIR / "meshes/g1_d455_camera_proxy.stl"


def _without_head_visual(root: ET.Element) -> ET.Element:
    root = deepcopy(root)
    root.set("name", "g1_29dof_with_hand")
    head = root.find("./link[@name='head_link']")
    assert head is not None
    for visual in list(head.findall("visual")):
        head.remove(visual)
    return root


def _canonical(node: ET.Element) -> tuple:
    return (
        node.tag,
        tuple(sorted(node.attrib.items())),
        (node.text or "").strip(),
        tuple(_canonical(child) for child in node),
    )


def test_g1_d455_changes_only_head_visuals():
    base = ET.parse(BASE_URDF).getroot()
    d455 = ET.parse(D455_URDF).getroot()
    assert d455.get("name") == "g1_29dof_with_hand_d455"
    assert _canonical(_without_head_visual(base)) == _canonical(_without_head_visual(d455))

    head = d455.find("./link[@name='head_link']")
    assert head is not None
    visuals = head.findall("visual")
    assert len(visuals) == 2
    assert visuals[0].find("geometry/mesh").get("filename") == "meshes/g1_d455_head_visual.stl"
    assert visuals[0].find("origin").get("xyz") == "0 0 0.010"

    camera = visuals[1]
    assert camera.get("name") == "d455_body_proxy"
    assert camera.find("geometry/mesh").get("filename") == "meshes/g1_d455_camera_proxy.stl"
    assert camera.find("geometry/mesh").get("scale") == "0.001 0.001 0.001"
    np.testing.assert_allclose(
        np.fromstring(camera.find("origin").get("xyz"), sep=" "),
        (-0.022842, -0.000276745, 0.467255),
        atol=1e-9,
    )
    assert float(camera.find("origin").get("rpy").split()[2]) == pytest.approx(np.pi)


def test_g1_d455_head_mesh_is_available():
    assert HEAD_VISUAL_MESH.is_file()
    assert CAMERA_PROXY_MESH.is_file()


def test_g1_d455_pinocchio_model_preserves_control_and_collision():
    base = instantiate_g1_robot_model()
    d455 = instantiate_g1_robot_model(model_variant="d455")
    base_pin = base.pinocchio_wrapper
    d455_pin = d455.pinocchio_wrapper
    assert base_pin.model.nq == d455_pin.model.nq == 43
    assert list(base_pin.model.names) == list(d455_pin.model.names)
    np.testing.assert_array_equal(base_pin.model.lowerPositionLimit, d455_pin.model.lowerPositionLimit)
    np.testing.assert_array_equal(base_pin.model.upperPositionLimit, d455_pin.model.upperPositionLimit)
    np.testing.assert_array_equal(base_pin.model.effortLimit, d455_pin.model.effortLimit)
    np.testing.assert_array_equal(base_pin.model.velocityLimit, d455_pin.model.velocityLimit)
    assert len(base_pin.collision_model.geometryObjects) == len(d455_pin.collision_model.geometryObjects)
    for original, variant in zip(
        base_pin.collision_model.geometryObjects, d455_pin.collision_model.geometryObjects
    ):
        assert original.name == variant.name
        assert original.meshPath == variant.meshPath
        np.testing.assert_allclose(original.placement.homogeneous, variant.placement.homogeneous)
    assert len(d455_pin.visual_model.geometryObjects) == len(base_pin.visual_model.geometryObjects) + 1
    head_visual = next(
        geometry for geometry in d455_pin.visual_model.geometryObjects
        if geometry.meshPath == str(HEAD_VISUAL_MESH)
    )
    np.testing.assert_allclose(head_visual.placement.translation, (0.0039635, 0.0, -0.044))


def test_g1_d455_variant_rejects_unknown_name():
    with pytest.raises(ValueError, match="Invalid G1 model variant"):
        instantiate_g1_robot_model(model_variant="unknown")
