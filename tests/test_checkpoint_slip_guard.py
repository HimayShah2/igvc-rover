from igvc_localization.checkpoint_correction_node import slip_is_bad, slip_blocks_correction


def test_slip_is_bad():
    assert not slip_is_bad(0.05, False, 0.25)
    assert slip_is_bad(0.30, False, 0.25)
    assert slip_is_bad(0.25, False, 0.25)
    assert slip_is_bad(0.0, True, 0.25)


def test_blocks_only_while_recent():
    assert not slip_blocks_correction(None, 100.0, 3.0)
    assert slip_blocks_correction(99.0, 100.0, 3.0)
    assert not slip_blocks_correction(96.0, 100.0, 3.0)
    assert not slip_blocks_correction(99.0, 100.0, 0.0)
