# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a master's thesis project implementing a **hybrid bus-drone routing optimization system**. The core problem is a Vehicle Routing Problem (VRP) variant where drones can either fly directly or leverage bus networks for coverage extension. The project combines operations research algorithms (Branch-and-Price, ALNS) with machine learning models for node selection.

## Build and Run Commands

**No formal build system** - this is a plain Java project using IntelliJ IDEA. Dependencies are managed as project libraries.

```bash
# Compile (requires CPLEX and Gurobi JARs in classpath)
javac -cp ".;cplex.jar;gurobi.jar;*.jar" src/**/*.java

# Run ALNS heuristic algorithm (main entry point for large instances)
java -cp ".;cplex.jar;gurobi.jar;*.jar" HeuristicAlgorithm.HeuristicMain <instance_path> [iterations] [randomSeed]
# Example: java -cp ".;*" HeuristicAlgorithm.HeuristicMain instances/120_2_6_2_39461.json 5000 1

# Run Branch-and-Price exact algorithm (for small instances)
java -cp ".;cplex.jar;gurobi.jar;*.jar" Main

# Run ML model comparison tests
java -cp ".;cplex.jar;gurobi.jar;*.jar" ChooseModelMain

# Run threshold tuning
java -cp ".;cplex.jar;gurobi.jar;*.jar" ThresholdMain
```

**Required JAR dependencies** (configured in IntelliJ):
- `cplex` - IBM ILOG CPLEX for MIP solving
- `gurobi` + `gurobi-javadoc` - Gurobi optimizer
- `alibaba.fastjson2`, `eduworks.json.ld`, `googlecode.json.simple`, `json` - JSON parsing

## Architecture

### Core Data Flow

```
JSON Instance → ExtendGraph (time-expanded graph) → Algorithm → Routes → Output/Visualization
                     ↑                                           ↓
              ML Model Selection                          HTML Visualization
```

### Key Components

**1. ExtendGraph** (`Parameters/ExtendGraph.java`)
- Core data structure converting JSON input into a time-expanded graph
- Contains: adjacency matrices (`c1` for bus edges, `c2` for drone edges), node coordinates, time windows
- Parameters: `T` (time horizon), `drone_num`, `order_num`, `vel_b` (bus velocity), `vel_d` (drone velocity), `R` (drone range)

**2. Algorithm Layer**
- **Branch-and-Price** (`Algorithm/BranchAndPirce/`): Exact method using column generation with CPLEX/Gurobi
  - `ColumnGen.java` - Column generation with resource constraints
  - `BranchAndBound.java` - Branch-and-bound for integer solutions
- **ALNS** (`HeuristicAlgorithm/alns/`): Adaptive Large Neighborhood Search heuristic
  - `ALNSSolver.java` - Main solver with simulated annealing acceptance
  - Destroy operators: RandomRouteRemoval, WorstRouteRemoval, RandomOrderRemoval, RelatedRouteRemoval
  - Repair operators: GreedyRouteGenerationRepair, RegretRouteGenerationRepair, NoisyRouteGenerationRepair
- **Clarke-Wright** (`Algorithm/CW/`): Savings heuristic for initial solutions
  - Uses A* pathfinding considering battery/time constraints

**3. Route Representation** (`Problem/Route.java`)
- Contains: `path` (node sequence), `distance`, `throughOrder`, time window info
- Used across all algorithms for solution representation

### ML Integration

The project uses ML models to predict which graph edges/nodes should be included in the master problem:
- Supported models: Random Forest, Logistic Regression, LightGBM, XGBoost
- Model selection via `ExtendGraph` constructor: `new ExtendGraph(path, -1, "lgb")` where third arg is model type ("none", "rf", "lr", "lgb", "xgb")
- Training data generated in `Main.java` by running column generation on training instances

## Input/Output

**Input**: JSON files in `instances/` directory containing:
- Order locations and time windows
- Bus stop locations and routes
- Drone constraints (battery, speed, count)

**Output**:
- Text results in `Output/` with objective values, timing, route details
- HTML visualizations (`alns_visualization.html`, `column_gen_visualization.html`, `drone_route_visualization.html`) with ECharts/Mermaid diagrams
- Result files with extensions: `.alns.result`, `.cg.result`, `.txt`

## Algorithm Selection Guide

- **Small instances** (< 50 orders): Use Branch-and-Price (`Main.java`) for optimal solutions
- **Large instances** (> 100 orders): Use ALNS (`HeuristicMain.java`) for fast, high-quality solutions
- **Initial solution generation**: Use Clarke-Wright or ALNS with Greedy repair

## Important Notes

- Code comments are in Chinese
- No formal testing framework - manual testing via `Test.java`
- The `dev2` branch is currently active for ALNS development
- Visualizations are auto-generated HTML files that can be opened directly in browsers
- ALNS operator weights are adaptive and logged during execution (configurable via `ALNSConfig`)
