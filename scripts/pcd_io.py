"""PCD loading shared by the host console and ROS display tools."""
import numpy as np


def read_pcd_xyz(path):
    """Minimal PCD reader for the dashboard: returns an (N,3) float array."""
    header = {}
    with open(path, "rb") as handle:
        while True:
            line = handle.readline()
            if not line:
                raise ValueError("unexpected EOF in PCD header")
            text = line.decode("ascii", "ignore").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                data_type = parts[1].lower()
                break
        fields = header.get("FIELDS", [])
        sizes = [int(value) for value in header.get("SIZE", [])]
        kinds = header.get("TYPE", [])
        counts = [int(value) for value in header.get("COUNT", ["1"] * len(fields))]
        if len(fields) != len(sizes) or len(fields) != len(kinds):
            raise ValueError("invalid PCD FIELDS/SIZE/TYPE")
        for name in ("x", "y", "z"):
            if name not in fields:
                raise ValueError("PCD has no %s field" % name)
        count = int(header["POINTS"][0])
        point_step = sum(size * number for size, number in zip(sizes, counts))
        if data_type == "binary":
            offsets = {}
            formats = {}
            offset = 0
            for name, size, kind, number in zip(fields, sizes, kinds, counts):
                offsets[name] = offset
                formats[name] = (kind.upper(), size)
                offset += size * number

            def numpy_type(kind, size):
                mapping = {
                    ("F", 4): "<f4", ("F", 8): "<f8",
                    ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4", ("U", 8): "u8",
                    ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4", ("I", 8): "i8",
                }
                return mapping[(kind, size)]

            dtype = np.dtype({
                "names": ["x", "y", "z"],
                "formats": [numpy_type(*formats[name]) for name in ("x", "y", "z")],
                "offsets": [offsets[name] for name in ("x", "y", "z")],
                "itemsize": point_step,
            })
            raw = handle.read(count * point_step)
            if len(raw) < count * point_step:
                raise ValueError("truncated PCD binary data")
            values = np.frombuffer(raw, dtype=dtype, count=count)
            points = np.stack([values[name].astype(np.float64)
                               for name in ("x", "y", "z")], axis=1)
        elif data_type == "ascii":
            indices = [fields.index(name) for name in ("x", "y", "z")]
            rows = []
            for line in handle:
                parts = line.split()
                if len(parts) >= len(fields):
                    rows.append([float(parts[index]) for index in indices])
            points = np.asarray(rows, dtype=np.float64)
        else:
            raise ValueError("unsupported PCD DATA type: " + data_type)
    finite = np.isfinite(points).all(axis=1)
    return points[finite]
