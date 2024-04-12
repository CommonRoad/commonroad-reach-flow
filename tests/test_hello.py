import cr_reach_flow.hello as hello


def test_hello():
    assert "hello" in hello.hello().lower()


def test_hello_cpp():
    assert "hello" in hello.hello_cpp().lower()
