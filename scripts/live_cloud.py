"""Read ROS PointCloud2 XYZ without assuming packed fields or unpadded rows."""
import numpy as np


def cloud_xyz(message):
    width, height = message.width, message.height
    step, row = message.point_step, message.row_step
    if (not width or not height or step < 12 or row < step * width
            or len(message.data) < height * row):
        raise ValueError("empty or truncated PointCloud2")
    fields = {f.name: f for f in message.fields}
    axes = []
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if (field is None or field.datatype != 7 or field.count != 1
                or not 0 <= field.offset <= step - 4):  # PointField.FLOAT32
            raise ValueError("invalid XYZ field: " + name)
        axes.append(np.ndarray((height, width), dtype=">f4" if message.is_bigendian else "<f4",
                               buffer=message.data, offset=field.offset, strides=(row, step)))
    points = np.stack(axes, axis=-1).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        raise ValueError("no finite returns")
    return points
