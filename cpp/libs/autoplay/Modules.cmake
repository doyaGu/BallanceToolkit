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
    explore level objectives seek seek_actions seek_objectives seek_race seek_state seek_tree)
set(search_headers explore level objectives seek seek_objectives)
set(search_deps navigation simulation)
set(search_layers core runtime extract)

set(solver_sources solve solve_mechanisms solve_specials)
set(solver_headers solve)
set(solver_deps navigation simulation search)
set(solver_layers core game runtime extract)

set(refinement_sources refine)
set(refinement_headers refine)
set(refinement_deps navigation simulation)
set(refinement_layers core runtime)

set(learning_sources learn)
set(learning_headers learn)
set(learning_deps navigation simulation)
set(learning_layers core runtime)
