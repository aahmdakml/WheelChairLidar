"""Tower 2 wall trace v2, refined from the supplied architectural raster.

Door centres and small-room partitions are approximate raster interpretations;
nominal door and column sizes follow the user's measurements.
"""

from dataclasses import replace

from layout import Opening, Wall, build_layout as build_v1


def build_layout():
    walls, openings, columns = build_v1()

    def remove(name):
        found = [wall for wall in walls if wall.name == name]
        if len(found) != 1:
            raise ValueError(f"Expected one wall named {name}, found {len(found)}")
        walls.remove(found[0])
        return found[0]

    def split_horizontal(name, y, lo, hi, gaps, kind="core",
                         confidence="raster_interpretation"):
        cursor = lo
        for index, (start, end) in enumerate(gaps, 1):
            if not (cursor < start < end < hi):
                raise ValueError(f"Invalid opening on {name}: {start}..{end}")
            walls.append(Wall(f"{name}_{index}", cursor, y, start, y,
                              kind, confidence))
            openings.append(Opening(f"{name}_opening_{index}", start, y,
                                    end, y, end - start, confidence))
            cursor = end
        walls.append(Wall(f"{name}_end", cursor, y, hi, y,
                          kind, confidence))

    def split_vertical(name, x, lo, hi, gaps, kind="core",
                       confidence="raster_interpretation"):
        cursor = lo
        for index, (start, end) in enumerate(gaps, 1):
            if not (cursor < start < end < hi):
                raise ValueError(f"Invalid opening on {name}: {start}..{end}")
            walls.append(Wall(f"{name}_{index}", x, cursor, x, start,
                              kind, confidence))
            openings.append(Opening(f"{name}_opening_{index}", x, start,
                                    x, end, end - start, confidence))
            cursor = end
        walls.append(Wall(f"{name}_end", x, cursor, x, hi,
                          kind, confidence))

    # Two west lift shafts occupy x=1.8..7.2; x=0..1.8 is a stair-side
    # passage open to the lobby. Grid-calibrated raster positions are approximate.
    remove("west_core_mid")
    split_horizontal("west_core_mid", 11.8, 1.8, 7.2,
                     [(2.85, 3.75), (5.25, 6.15)])
    for name, x in (("west_lift_split_1", 1.8),
                    ("west_lift_split_2", 4.5)):
        remove(name)
        walls.append(Wall(name, x, 11.8, x, 14.6,
                          "core", "raster_interpretation"))
    remove("west_core_stair_lift")
    split_horizontal("west_core_stair_lift", 14.6, 0.0, 7.2,
                     [(0.75, 1.65)])

    # R1: the male and female WCs are narrow rooms at the outer edges of the
    # service core. Each has two successive south-side doorways, visible in
    # the cleaned plan, into the lobby-side passage. The centre is occupied
    # by access strips and the Janitor/Panel block, not two broad WC rooms.
    # Door centres are approximate raster readings; nominal width is applied
    # to all single doors below.
    remove("east_service_mid")
    remove("east_service_split")
    remove("east_service_vertical_1")
    remove("east_service_vertical_2")
    # WC entry fronts; the two room/vestibule doors are shifted toward the
    # outside as indicated by the door swings in the raster.
    split_horizontal("east_wc_male_south", 14.75, 32.4, 34.2,
                     [(32.50, 33.20)])
    split_horizontal("east_wc_female_south", 14.75, 37.9, 39.6,
                     [(38.75, 39.45)])
    split_horizontal("east_wc_left_vestibule_front", 13.8, 32.4, 34.2,
                     [(32.50, 33.20)])
    split_horizontal("east_wc_right_vestibule_front", 13.8, 37.9, 39.6,
                     [(38.75, 39.45)])
    for name, x in (("east_wc_male_east", 34.2),
                    ("east_wc_central_divider", 36.0),
                    ("east_wc_female_west", 37.9)):
        walls.append(Wall(name, x, 14.75, x, 17.8,
                          "core", "raster_interpretation"))
    walls.append(Wall("east_janitor_north", 36.0, 14.75, 37.9, 14.75,
                      "core", "raster_interpretation"))
    # The room immediately west of Janitor is entered from the west passage.
    for name, coords in (
        ("east_panel_west", (34.2, 10.0, 34.2, 11.9)),
        ("east_panel_south", (34.2, 10.0, 37.9, 10.0)),
        ("east_panel_north", (34.2, 11.9, 37.9, 11.9)),
        ("east_janitor_west", (36.0, 11.9, 36.0, 14.75)),
    ):
        walls.append(Wall(name, *coords, "core", "raster_interpretation"))
    split_vertical("east_panel_east", 37.9, 10.0, 11.9,
                   [(10.25, 11.15)])
    split_vertical("east_janitor_east", 37.9, 11.9, 14.75,
                   [(12.70, 13.65)])
    split_vertical("east_janitor_adjacent_west", 34.2, 11.9, 14.75,
                   [(12.70, 13.65)])

    # The north edge of the right lift group is about 1.35 m too far north
    # in v1. Move it from y=7.30 to y=5.95 to restore the lobby in front.
    remove("east_lift_north")
    # R2: two lift shafts and an unobstructed passage to their east.
    split_horizontal("east_lift_front", 5.95, 32.4, 37.9,
                     [(33.1, 34.0), (35.9, 36.8)])
    remove("east_stair_north")
    split_horizontal("east_stair_front", 3.0, 32.4, 39.6,
                     [(38.0, 38.9)])
    for name, x in (("east_lift_split_1", 35.1),
                    ("east_lift_split_2", 37.9)):
        remove(name)
        walls.append(Wall(name, x, 3.0, x, 5.95,
                          "core", "raster_interpretation"))

    # The Kadep/Sekdep dividers span the full office-and-access bay. In the
    # north, the upper Kadep uses that full width; its side access strip only
    # runs between the corridor and the divider. Door gaps remain estimates.
    for side, left, right, side_x, gap in (
        ("west", 7.2, 12.6, 10.8, (11.35, 12.25)),
        ("east", 27.2, 32.4, 28.8, (27.55, 28.45)),
    ):
        for row, y in (("north", 13.8), ("south", 3.75)):
            name = f"office_{side}_{row}_split"
            remove(name)
            split_horizontal(name, y, left, right, [gap],
                             "office", "raster_interpretation")

        side_name = f"office_{side}_north_side"
        walls[:] = [wall for wall in walls
                    if not wall.name.startswith(side_name + "_")]
        openings[:] = [opening for opening in openings
                      if not opening.name.startswith(side_name + "_opening_")]
        split_vertical(side_name, side_x, 10.8, 13.8,
                       [(11.75, 12.65)],
                       "office", "raster_interpretation")

    # The east office access strip is about 1.6 m wide in the cleaned plan.
    # Keep its side wall and the two south-room front walls connected.
    for index, wall in enumerate(walls):
        if wall.name.startswith("office_east_south_side_"):
            walls[index] = replace(wall, x1=28.8, x2=28.8,
                                   confidence="raster_estimate")
        elif wall.name in ("office_east_north_front", "office_east_south_front"):
            walls[index] = replace(wall, x1=28.8,
                                   confidence="raster_estimate")
    for index, opening in enumerate(openings):
        if opening.name.startswith("office_east_south_side_opening_"):
            openings[index] = replace(opening, x1=28.8, x2=28.8,
                                      confidence="raster_estimate")

    # The dark blocks are all 1.0 x 1.3 m as confirmed by the user. In the
    # raster some are partly covered by linework, especially E-middle, and
    # must not be resized from their visible black pixel footprints.
    for column in columns:
        column["width"] = 1.0
        column["depth"] = 1.3
        column["confidence"] = "user_dimension_grid_center"

    # B-middle is outside the west core wall in the cleaned plan: the wall's
    # west face is flush with the column's east face. F stays on its west face.
    # Move connected wall ends and door openings together with the core face.
    core_face_x = {7.2: 7.2 + 1.0 / 2 + 0.10 / 2,
                   32.4: 32.4 - 1.0 / 2 + 0.10 / 2}
    for index, wall in enumerate(walls):
        if wall.x1 == wall.x2 and wall.x1 in core_face_x and \
                wall.name.startswith(("west_core_face_", "east_core_face_")):
            x = core_face_x[wall.x1]
            walls[index] = replace(wall, x1=x, x2=x,
                                   confidence="column_corridor_face")
        elif wall.y1 == wall.y2:
            x1 = core_face_x.get(wall.x1, wall.x1)
            x2 = core_face_x.get(wall.x2, wall.x2)
            if (x1, x2) != (wall.x1, wall.x2):
                walls[index] = replace(wall, x1=x1, x2=x2,
                                       confidence="column_corridor_face")
    for index, opening in enumerate(openings):
        if opening.name.startswith(("west_core_face_opening_",
                                    "east_core_face_opening_")):
            x = core_face_x[opening.x1]
            openings[index] = replace(opening, x1=x, x2=x,
                                      confidence="column_corridor_face")

    # The cleaned plan shows the north-side frontage on the south face of
    # the middle-row columns, not on their grid-centre line. Keep the column
    # centres on grid 2 (y=10.8) and bring the adjoining wall ends to the
    # column face at y=10.8-1.3/2=10.15. Since the inside wall is 0.10 m
    # thick, its centre is at y=10.20 and its south collision face is flush
    # with the column's south face. The south-side frontage at y=7.3 is not
    # on that column row and must remain in place.
    middle_south_face = 10.8 - 1.3 / 2
    middle_wall_center = middle_south_face + 0.10 / 2
    middle_fronts = ("service_north_entrances_",
                     "office_west_north_front", "office_east_north_front")
    middle_verticals = ("service_west_north", "service_east_north",
                        "service_north_divider", "office_west_north_side_",
                        "office_east_north_side_")
    for index, wall in enumerate(walls):
        if wall.name.startswith(middle_fronts):
            walls[index] = replace(wall, y1=middle_wall_center,
                                   y2=middle_wall_center,
                                   confidence="plan_column_face")
        elif wall.name.startswith(middle_verticals) and wall.y1 == 10.8:
            walls[index] = replace(wall, y1=middle_wall_center,
                                   confidence="plan_column_face")
    for index, opening in enumerate(openings):
        if opening.name.startswith("service_north_entrances_opening_"):
            openings[index] = replace(opening, y1=middle_wall_center,
                                      y2=middle_wall_center,
                                      confidence="plan_column_face")

    # The second column from the left in this row is C-middle. Place the
    # office-side wall on its east face and enclose the remaining three sides
    # with short returns. The existing office front meets its south face.
    c_east_wall_x = 10.8 + 1.0 / 2 + 0.10 / 2
    for index, wall in enumerate(walls):
        if wall.name.startswith("office_west_north_side_"):
            walls[index] = replace(wall, x1=c_east_wall_x,
                                   x2=c_east_wall_x,
                                   confidence="column_C_wall_face")
    for index, opening in enumerate(openings):
        if opening.name.startswith("office_west_north_side_opening_"):
            openings[index] = replace(opening, x1=c_east_wall_x,
                                      x2=c_east_wall_x,
                                      confidence="column_C_wall_face")
    walls.append(Wall("column_C_middle_north_cap", 10.25, 11.50,
                      11.35, 11.50, "office", "enclosed_column_return"))
    walls.append(Wall("column_C_middle_west_return", 10.25, 10.20,
                      10.25, 11.50, "office", "enclosed_column_return"))

    # Preserve approximate door centres while applying the new nominal width.
    # Main core passages and enclosed service-bay entrances use two leaves;
    # all other modeled doors use one leaf.
    double_prefixes = ("west_core_face_", "east_core_face_",
                       "service_north_entrances_", "service_south_entrances_")
    for index, opening in enumerate(list(openings)):
        horizontal = opening.y1 == opening.y2
        old_lo = opening.x1 if horizontal else opening.y1
        old_hi = opening.x2 if horizontal else opening.y2
        width = 1.35 if opening.name.startswith(double_prefixes) else 0.70
        centre = (old_lo + old_hi) / 2
        if opening.name.startswith(("west_core_face_opening_",
                                    "east_core_face_opening_")):
            centre += 0.40
        new_lo, new_hi = centre - width / 2, centre + width / 2
        if horizontal:
            before = [i for i, wall in enumerate(walls)
                      if wall.y1 == wall.y2 == opening.y1 and wall.x2 == old_lo]
            after = [i for i, wall in enumerate(walls)
                     if wall.y1 == wall.y2 == opening.y1 and wall.x1 == old_hi]
            openings[index] = replace(opening, x1=new_lo, x2=new_hi,
                                      width=width,
                                      confidence="user_width_raster_centre")
            if len(before) != 1 or len(after) != 1:
                raise ValueError(f"Door boundary not unique: {opening.name}")
            walls[before[0]] = replace(walls[before[0]], x2=new_lo)
            walls[after[0]] = replace(walls[after[0]], x1=new_hi)
        else:
            before = [i for i, wall in enumerate(walls)
                      if wall.x1 == wall.x2 == opening.x1 and wall.y2 == old_lo]
            after = [i for i, wall in enumerate(walls)
                     if wall.x1 == wall.x2 == opening.x1 and wall.y1 == old_hi]
            openings[index] = replace(opening, y1=new_lo, y2=new_hi,
                                      width=width,
                                      confidence="user_width_raster_centre")
            if len(before) != 1 or len(after) != 1:
                raise ValueError(f"Door boundary not unique: {opening.name}")
            walls[before[0]] = replace(walls[before[0]], y2=new_lo)
            walls[after[0]] = replace(walls[after[0]], y1=new_hi)

    return walls, openings, columns
