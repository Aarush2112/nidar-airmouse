"""Offline unit and simulation tests for 15x15 competition mission grid."""

from pathlib import Path
import sys

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from competition_mission_grid import CompetitionArenaGrid  # noqa: E402


def test_world_grid_transforms_and_survivor_tagging():
    arena = CompetitionArenaGrid(size=15, cell_size_m=1.0)
    assert arena.world_to_grid(0.2, 0.8) == (0, 0)
    assert arena.world_to_grid(14.9, 14.9) == (14, 14)
    assert arena.world_to_grid(-0.1, 0.5) is None
    assert arena.grid_to_world(2, 3) == (2.5, 3.5)

    # Low-confidence detection rejected; valid detection tagged and deduplicated
    assert arena.tag_survivor_world(2.3, 3.7, confidence=0.3) is None
    tag = arena.tag_survivor_world(2.3, 3.7, confidence=0.85)
    assert tag is not None and tag.cell == (2, 3)
    assert len(arena.survivors) == 1


def test_bfs_exploration_return_to_entry_and_scoring():
    arena = CompetitionArenaGrid(size=15, cell_size_m=1.0)
    # Open all internal edges for synthetic 15x15 exploration simulation
    for i in range(1, 15):
        for j in range(15):
            arena.set_edge("v", i, j, 0)
    for i in range(15):
        for j in range(1, 15):
            arena.set_edge("h", i, j, 0)

    cur = (0, 0)
    arena.mark_visited(cur)
    steps = 0
    while True:
        path = arena.select_next_frontier_cell(cur)
        if path is None:
            break
        cur = path[-1]
        arena.mark_visited(cur)
        steps += 1
    assert steps == 224  # 15*15 - 1 cells explored

    ret = arena.plan_return_to_entry(cur, (0, 0))
    assert ret is not None and ret[0] == cur and ret[-1] == (0, 0)

    arena.tag_survivor_world(5.4, 7.2, confidence=0.92)
    semantic = arena.render_semantic_ascii(drone_cell=(0, 0))
    assert "D" in semantic and "S" in semantic

    res = arena.score_mission(
        gt_v_wall=arena.v_wall,
        gt_h_wall=arena.h_wall,
        gt_survivors={(5, 7)},
        mission_time_s=180.0,
        exited=True,
        wall_contacts=0,
    )
    assert res["map_cells_correct"] == 225
    assert res["survivors_correct"] == 1
    assert res["points"]["autonomous_exit"] == 50
    assert res["points"]["total_of_600"] == 400.0
