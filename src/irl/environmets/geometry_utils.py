from shapely.affinity import rotate, translate
from shapely.geometry import box


def _build_goal_polygon(planning_problem):
    """Rectangle goal region -> shapely Polygon in cartesian coords."""
    position = planning_problem["goal_position"].squeeze(0).cpu().numpy()
    extent = planning_problem["goal_extent"].squeeze(0).cpu().numpy()  # [length, width]
    orientation = planning_problem["goal_shape_orientation"].squeeze(0).item()  # radians

    half_l, half_w = extent[0] / 2.0, extent[1] / 2.0
    rect = box(-half_l, -half_w, half_l, half_w)
    rect = rotate(rect, orientation, origin=(0, 0), use_radians=True)
    rect = translate(rect, xoff=position[0], yoff=position[1])
    return rect


def _component_bbox(df_row):
    return box(
        df_row["p_lon_min_bb_cartesian"],
        df_row["p_lat_min_bb_cartesian"],
        df_row["p_lon_max_bb_cartesian"],
        df_row["p_lat_max_bb_cartesian"],
    )
