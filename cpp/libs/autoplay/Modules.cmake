# Source and dependency map shared by the build and the include audit.
# Public headers keep their original btk/autoplay/<name>.hpp paths.
set(autoplay_modules navigation simulation search solver refinement learning)

set(navigation_sources
    ballistics book graph_algo guide level_analysis modules plan regions search space steer ways)
set(navigation_headers
    ballistics book graph_algo guide level_analysis modules plan regions search space steer terrain)
set(navigation_layers core game extract)

set(simulation_sources fork_session pool runner)
set(simulation_headers actions pool runner)
set(simulation_deps navigation)
set(simulation_layers core runtime)

set(search_sources
    explore level objectives rewards seek seek_actions seek_objectives seek_race seek_state seek_tree)
set(search_headers explore level objectives rewards seek seek_objectives tas)
set(search_deps navigation simulation)
set(search_layers core runtime extract)

set(solver_sources
    goal_policy sector_policy solve solve_rewards solve_sectors solve_legs solve_transplant solve_portfolio detect_mechanisms
    order_mechanisms mechanism_actions mechanism_search solve_mechanisms solve_surf
    solve_helix solve_raft solve_chute solve_convoy solve_detail)
set(solver_headers goal_policy sector_policy solve)
set(solver_deps navigation simulation search)
set(solver_layers core game runtime extract)

set(refinement_sources
    beam_policy refine_road refine refine_bridges refine_beam refine_drive refine_sectors refine_polish
    refine_stretches refine_detail refine_rewards)
set(refinement_headers beam_policy refine)
set(refinement_deps navigation simulation)
set(refinement_layers core runtime)

set(learning_sources learn)
set(learning_headers learn)
set(learning_deps navigation simulation)
set(learning_layers core runtime)
