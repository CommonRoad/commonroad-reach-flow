import cr_reach_flow.hello as hello

import cr_reach_flow.cr_reach_flow_core as core


def main():
    p = core.sets.Polygon([(1, 2), (2, 2), (2, 1), (1, 1)])
    print(p.bounding_box())
    print(p.empty())
    p.intersect_halfspace(1, 0, -1)
    print(p.empty())

    poly_lon = core.sets.Polygon([(0, 0), (4, 0), (4, 4), (0, 4)])
    poly_lat = core.sets.Polygon([(1, 1), (5, 1), (5, 5), (1, 5)])
    base_set = core.sets.BaseSet(poly_lon, poly_lat)
    print(base_set.position_rectangle())
    base_set.clamp_positions(p_lat_max=3)
    print(base_set.position_rectangle())

    print(hello.hello())
    print(hello.hello_cpp())

    params = core.layers.propagation.PointMassParameters()
    rs = core.executors.SemanticReachSet(0.1, params)
    initial_node = core.nodes.SemanticReachNode(base_set)
    rs.set_nodes(0, [initial_node])
    rs.compute(1, 4)
    for i in range(5):
        for bset in rs.get_nodes(i):
            print(bset.set.position_rectangle(), bset.parent_ids)


if __name__ == "__main__":
    main()
