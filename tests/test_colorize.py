import numpy as np
import pytest

from klampt import Appearance, Geometry3D, TriangleMesh
from klampt.vis.colorize import colorize


@pytest.mark.parametrize("feature", ["faces", "vertices"])
@pytest.mark.parametrize("wrap_geometry", [False, True])
@pytest.mark.parametrize("lighting", [None, [0, 0, -1]])
def test_colorize_triangle_mesh_normals(feature, wrap_geometry, lighting):
    mesh = TriangleMesh()
    mesh.vertices = np.array([
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 3.0],
    ])
    mesh.indices = np.array([[0, 1, 2], [0, 3, 1]], dtype=np.int32)

    if feature == "faces":
        normals = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])
        appearance_feature = Appearance.FACES
    else:
        # The shared vertices average face normals with areas in ratio 1:3.
        shared = [0.0, 3.0 / np.sqrt(10.0), 1.0 / np.sqrt(10.0)]
        normals = np.array([shared, shared, [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])
        appearance_feature = Appearance.VERTICES

    geometry = Geometry3D(mesh) if wrap_geometry else mesh
    appearance = colorize(geometry, "n", feature=feature, lighting=lighting)

    expected = (normals + 1.0) * 0.5
    if lighting is not None:
        expected *= (0.25 + 0.75 * normals[:, 2, np.newaxis])
    np.testing.assert_allclose(
        appearance.getColors(appearance_feature)[:, :3], expected, atol=1e-7
    )
