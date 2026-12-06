import pytest

from chaos.injectors import FaultConfig, Injector


@pytest.mark.parametrize("params", [
    {"delay_ms":61},{"jitter_ms":-1},{"loss_prob":1.2},{"reorder_prob":float("nan")},
    {"dq_noise_rad_s":-1},{"burst_ms":1.5},{"q_noise_rad":True},{"payload_kg":-1},{"contact_stiffness_scale":0},
])
def test_invalid_faults(params):
    with pytest.raises(ValueError):
        FaultConfig(**params)


def trace(c, length=12):
    link = Injector(c,17)
    packets = [link.transmit(i, 3*i) for i in range(length)]
    return [None if p is None else (p.issue,p.value,p.replay) for p in packets]


def test_delay_blackout_discards_queued_arrivals_and_does_not_flush_on_reconnect():
    cfg = FaultConfig(start_ms=0,delay_ms=2,burst_start_ms=4,burst_ms=3)
    assert trace(cfg,10) == [None,None,(0,0,False),(1,3,False),None,None,None,None,None,(7,21,False)]


def test_replay_has_receive_slot_priority_and_loss_is_on_issue():
    cfg = FaultConfig(start_ms=0,reorder_prob=1,replay_lag_ms=2)
    assert trace(cfg,4) == [(0,0,False),(1,3,False),(0,0,True),(1,3,True)]
    assert trace(FaultConfig(start_ms=2,loss_prob=1),4) == [(0,0,False),(1,3,False),None,None]


def test_fault_streams_reproducible_and_independent_of_noise():
    a=FaultConfig(start_ms=0,jitter_ms=7,delay_ms=5,loss_prob=.2,reorder_prob=.4)
    b=FaultConfig(**dict(a.normalized(),q_noise_rad=.1))
    assert trace(a,150) == trace(b,150)
    x,y = Injector(b,12), Injector(b,13)
    assert x.noise(15,1) != y.noise(15,1)
    assert x.noise(15,1) == x.noise(15,1)
    assert abs(x.noise(15,1)) < .174


def test_delayed_command_owns_its_sample():
    injector=Injector(FaultConfig(start_ms=0,delay_ms=1),7)
    values=[2.,3.]
    assert injector.transmit(0,values) is None
    values[0]=9.
    assert injector.transmit(1,values).value==[2.,3.]
