from igvc_planning.task_state_machine_node import route_source


def test_route_source_order():
    assert route_source('[[1,2,"a"]]', 'r.yaml', True) == 'json'
    assert route_source('', 'r.yaml', True) == 'file'
    assert route_source('  ', ' r.yaml ', False) == 'file'


def test_route_source_builtin_default_keeps_simulator():
    assert route_source('', '', False) == 'builtin'


def test_route_source_refused_on_real_rover():
    assert route_source('', '', True) == 'refused'
    assert route_source('   ', '  ', True) == 'refused'
