import cr_reach_flow.cr_reach_flow_core as core


def hello() -> str:
    return "Hello, CommonRoad (from Python)!"


def hello_cpp() -> str:
    return core.hello()
