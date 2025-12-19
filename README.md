# Multi-Agent Path Finding (MAPF) Solver

This project implements several Multi-Agent Path Finding (MAPF) algorithms in Python which involves planning collision-free paths for multiple agents moving on a grid from start to goal positions. The project includes implementations of a single-agent planner (space-time A*) and three multi-agent solvers: Independent, Prioritized Planning, and Conflict-Based Search (CBS).

## Algorithms Overview

### Independent Solver
The Independent solver plans a shortest path for each agent separately using A* search, ignoring interactions with other agents. This approach is fast but does not guarantee collision-free solutions—agents may collide with each other since paths are planned in isolation. It serves as a baseline for comparison with more advanced coordination methods.

### Prioritized Planning
Prioritized Planning assigns a fixed priority order to agents and plans paths sequentially from highest to lowest priority. Each agent's path avoids collisions with all previously planned higher-priority agents using space-time A* with constraints. While efficient, this method is suboptimal and incomplete—it may fail to find a solution even when one exists, depending on the priority ordering.

### Conflict-Based Search (CBS)
CBS is a two-level optimal and complete algorithm. It first plans independent shortest paths, then detects collisions and resolves them by branching into a constraint tree. Each node in the tree adds constraints to prevent specific collisions, and new paths are replanned for affected agents. CBS guarantees minimal sum of costs but is computationally more expensive than prioritized planning.

## How to Run the Code

### Prerequisites
- Python 3.7+
- Required packages: `numpy`, `matplotlib`

### Installation
1. Clone the repository:
   ```bash
   git clone <your-repo-url>
   cd <repo-folder>
   ```
2. Install dependencies:
   ```bash
   pip install numpy matplotlib
   ```

### Running Solvers
Use the `run_experiments.py` script with command-line arguments:

```bash
python run_experiments.py --instance instances/<instance_file.txt> --solver <solver_name>
```

Available solvers:
- `Independent`
- `Prioritized`
- `CBS`
- `CBS_Disjoint` (if implemented)

### Examples
```bash
# Run Independent solver on exp0.txt
python run_experiments.py --instance instances/exp0.txt --solver Independent

# Run Prioritized Planning on exp2_1.txt
python run_experiments.py --instance instances/exp2_1.txt --solver Prioritized

# Run CBS on exp3_1.txt
python run_experiments.py --instance instances/exp3_1.txt --solver CBS
```

### Batch Testing
To run multiple test instances and compare results:
```bash
python run_experiments.py --instance "instances/test_*" --solver CBS --batch
```
This generates a `results.csv` file in the root directory.

## References
[1] J. Li, D. Harabor, P. Stuckey, A. Felner, H. Ma, and S. Koenig. Disjoint splitting for multi- agent path finding with conflict-based search. In Proceedings of the International Conference on Automated Planning and Scheduling, pages 279–283, 2019.
