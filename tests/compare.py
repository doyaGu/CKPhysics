"""Compare raw 32-bit fields captured by PhysicsHostTest."""
import argparse
from pathlib import Path


def read(path, count):
    rows = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        fields = line.split()
        if len(fields) != 7 or int(fields[0]) != len(rows):
            raise ValueError(f"{path} has an invalid frame at {len(rows)}")
        rows.append([int(field, 16) for field in fields[1:]])
    if len(rows) != count:
        raise ValueError(f"{path} has {len(rows)} frames, expected {count}")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidates", nargs="+", type=Path)
    args = parser.parse_args()
    required = 1200 if "car-contact" in args.reference.stem else 120
    expected = read(args.reference, required)
    names = ("px", "py", "pz")
    names += ("speed", "gear", "rpm") if "car" in args.reference.stem else ("vx", "vy", "vz")
    if "collision" in args.reference.stem:
        names = ("hit", "order", "normal_y", "speed_y", "contact_y", "shock")
    failed = False
    for path in args.candidates:
        actual = read(path, len(expected))
        count = sum(a != b for a, b in zip(expected, actual))
        print(path.name, "frames differing", count, "of", len(expected))
        failed |= count != 0
        for j, name in enumerate(names):
            different = [i for i, (a, b) in enumerate(zip(expected, actual)) if a[j] != b[j]]
            if different:
                i = different[0]
                print(f"{name} {len(different)} mismatches, first frame {i} "
                      f"{expected[i][j]:08x} != {actual[i][j]:08x}")
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
