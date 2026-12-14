"""Approved Tower 2 wall-trace v2, in metres.

Origin: grid A/3.  +X points to G; +Y points to grid 1.
Positions of office doors and service enclosures remain approximate.
"""

from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class Wall:
    name: str
    x1: float
    y1: float
    x2: float
    y2: float
    kind: str
    confidence: str

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class Opening:
    name: str
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    confidence: str

    def to_dict(self):
        return asdict(self)


def build_layout():
    walls = []
    openings = []

    def wall(name, x1, y1, x2, y2, kind="partition", confidence="interpreted"):
        if x1 == x2 and y1 == y2:
            raise ValueError(f"zero-length wall: {name}")
        if x1 != x2 and y1 != y2:
            raise ValueError(f"non-orthogonal wall: {name}")
        walls.append(Wall(name, x1, y1, x2, y2, kind, confidence))

    def split(name, x1, y1, x2, y2, gaps, kind="partition", confidence="interpreted"):
        vertical = x1 == x2
        if not vertical and y1 != y2:
            raise ValueError(name)
        lo, hi = (y1, y2) if vertical else (x1, x2)
        if lo >= hi:
            raise ValueError(f"wall must run positive axis: {name}")
        cursor = lo
        for index, (gap_lo, gap_hi) in enumerate(gaps, 1):
            if not (cursor < gap_lo < gap_hi < hi):
                raise ValueError(f"invalid gap: {name} {gap_lo, gap_hi}")
            if vertical:
                wall(f"{name}_{index}", x1, cursor, x1, gap_lo, kind, confidence)
                opening = Opening(f"{name}_opening_{index}", x1, gap_lo,
                                  x1, gap_hi, gap_hi - gap_lo, confidence)
            else:
                wall(f"{name}_{index}", cursor, y1, gap_lo, y1, kind, confidence)
                opening = Opening(f"{name}_opening_{index}", gap_lo, y1,
                                  gap_hi, y1, gap_hi - gap_lo, confidence)
            openings.append(opening)
            cursor = gap_hi
        if vertical:
            wall(f"{name}_end", x1, cursor, x1, hi, kind, confidence)
        else:
            wall(f"{name}_end", cursor, y1, hi, y1, kind, confidence)

    # A–G × 1–3 footprint. Exterior openings to omitted areas are closed.
    wall("exterior_south", 0, 0, 39.6, 0, "exterior", "grid")
    wall("exterior_north", 0, 17.8, 39.6, 17.8, "exterior", "grid")
    wall("exterior_west", 0, 0, 0, 17.8, "exterior", "grid")
    wall("exterior_east", 39.6, 0, 39.6, 17.8, "exterior", "grid")

    # West and east core faces; 1.60 m passages connect to the main corridor.
    split("west_core_face", 7.2, 0, 7.2, 17.8, [(7.55, 9.15)],
          confidence="visible_plus_assumed_opening")
    split("east_core_face", 32.4, 0, 32.4, 17.8, [(7.55, 9.15)],
          confidence="visible_plus_assumed_opening")
    for name, coords in [
        ("west_core_mid", (0, 10.8, 7.2, 10.8)),
        ("west_core_stair_lift", (0, 14.6, 7.2, 14.6)),
        ("west_lift_split_1", (2.2, 10.8, 2.2, 14.6)),
        ("west_lift_split_2", (4.7, 10.8, 4.7, 14.6)),
        ("east_service_mid", (32.4, 10.8, 39.6, 10.8)),
        ("east_service_split", (32.4, 14.25, 39.6, 14.25)),
        ("east_service_vertical_1", (35.0, 14.25, 35.0, 17.8)),
        ("east_service_vertical_2", (37.25, 14.25, 37.25, 17.8)),
        ("east_lift_north", (32.4, 7.3, 39.6, 7.3)),
        ("east_stair_north", (32.4, 3.0, 39.6, 3.0)),
        ("east_lift_split_1", (35.1, 3.0, 35.1, 7.3)),
        ("east_lift_split_2", (37.25, 3.0, 37.25, 7.3)),
    ]:
        wall(name, *coords, kind="core")

    # Four enclosed service bays, with one 1.60 m entrance per bay.
    for side_x, side_name in ((12.6, "west"), (27.2, "east")):
        wall(f"service_{side_name}_north", side_x, 10.8, side_x, 17.8,
             "service", "user_direction")
        wall(f"service_{side_name}_south", side_x, 0, side_x, 7.3,
             "service", "user_direction")
    for y, row in ((10.8, "north"), (7.3, "south")):
        split(f"service_{row}_entrances", 12.6, y, 27.2, y,
              [(15.35, 16.95), (22.25, 23.85)],
              "service", "user_direction_approx_opening")
    wall("service_north_divider", 19.9, 10.8, 19.9, 17.8,
         "service", "user_direction")
    wall("service_south_divider", 19.9, 0, 19.9, 7.3,
         "service", "user_direction")

    # Narrow access strips to Kadep / Sekdep. Access runs from the corridor
    # into both office blocks; their 0.90 m door positions are approximate.
    for x, side in ((10.8, "west"), (29.0, "east")):
        split(f"office_{side}_north_side", x, 10.8, x, 17.8,
              [(11.75, 12.65), (14.55, 15.45)],
              "office", "approx_opening")
        split(f"office_{side}_south_side", x, 0, x, 7.3,
              [(1.35, 2.25), (4.75, 5.65)],
              "office", "approx_opening")
    for side, x1, x2 in (("west", 7.2, 10.8), ("east", 29.0, 32.4)):
        for y, row in ((10.8, "north_front"), (14.25, "north_split"),
                       (7.3, "south_front"), (3.0, "south_split")):
            wall(f"office_{side}_{row}", x1, y, x2, y,
                 "office", "interpreted")

    # The black blocks in the raster are solid wall masses. Their 0.70 m
    # footprint is a modelling assumption; grid centres are measured.
    columns = []
    for row, y in (("north", 17.8), ("middle", 10.8), ("south", 0.0)):
        for grid, x in (("A", 0), ("B", 7.2), ("C", 10.8), ("D", 18.0),
                        ("E", 25.2), ("F", 32.4), ("G", 39.6)):
            columns.append({"name": f"column_{grid}_{row}", "x": x,
                            "y": y, "width": 0.70, "depth": 0.70,
                            "confidence": "grid_center_size_assumed"})

    return walls, openings, columns
