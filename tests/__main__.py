from .test_astar import test_astar_vs_dijkstra, test_manhattan_inadmissible
from .test_incremental import test_lpa_dstar_incremental, test_dstar_moving_robot, test_dstar_in_env, test_trace_and_path
from .test_spacetime import test_st_astar
from .test_agents import test_episode
from .test_grid import test_movingai_loader
from .test_regressions import test_regressions
from .test_architecture import test_core_is_independent_of_reporting

def main():
    test_core_is_independent_of_reporting()
    test_regressions()
    test_astar_vs_dijkstra(); test_manhattan_inadmissible()
    test_lpa_dstar_incremental(); test_dstar_moving_robot()
    test_st_astar(); test_dstar_in_env(); test_movingai_loader(); test_trace_and_path(); test_episode()
    print("TẤT CẢ KIỂM THỬ ĐẠT")

if __name__ == "__main__":
    main()
