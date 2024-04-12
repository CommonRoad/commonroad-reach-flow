import cr_reach_flow.hello as hello

import cr_reach_flow.cr_reach_flow_core as core


def main():
    p = core.sets.Polygon([(1, 2), (2, 2), (2, 1), (1, 1)])
    print(p.bounding_box())
    print(p.empty())
    p.intersect_halfspace(1, 0, -1)
    print(p.empty())
    print(hello.hello())
    print(hello.hello_cpp())


if __name__ == "__main__":
    main()
