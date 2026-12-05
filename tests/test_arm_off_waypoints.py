from igvc_planning.task_state_machine_node import drop_payload_station


def test_drop_payload_station():
    wps = [(38.0, 1.0, 'CP5a: Payload Approach'), (36.8, 0.0, 'CP5: Payload Station'), (35.0, -1.3, 'Post-pick A')]
    out = drop_payload_station(wps)
    assert [w[2] for w in out] == ['CP5a: Payload Approach', 'Post-pick A']
