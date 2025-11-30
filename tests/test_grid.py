from drone_sim.grid import Position, Grid


def test_distance_and_step_towards():
    p1 = Position(0, 0)
    p2 = Position(3, 4)
    assert abs(p1.distance_to(p2) - 5.0) < 1e-6

    # 4-neighborhood
    step = p1.step_towards(p2, allow_diagonal=False)
    assert step in {Position(1, 0), Position(0, 1)}

    # diagonal move
    step_diag = p1.step_towards(p2, allow_diagonal=True)
    assert step_diag == Position(1, 1)

    grid = Grid(5)
    assert grid.clamp(Position(-1, 10)) == Position(0, 4)
