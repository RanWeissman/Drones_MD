from drone_sim.entities import Store, Package
from drone_sim.grid import Position


def test_store_queue_and_waiting_time():
    store = Store(id=0, position=Position(0, 0))
    assert store.dequeue() is None

    p1 = Package(id=1, store_id=0, client_position=Position(1, 1), arrival_time=0)
    p2 = Package(id=2, store_id=0, client_position=Position(2, 2), arrival_time=2)

    store.enqueue(p1)
    store.enqueue(p2)

    # At time 5, waiting times: (5-0)=5, (5-2)=3  -> 8
    assert store.total_waiting_time(5) == 8

    first = store.dequeue()
    assert first.id == 1
    second = store.dequeue()
    assert second.id == 2
    assert store.dequeue() is None
