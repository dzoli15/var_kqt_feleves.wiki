# 📘 Developer Guide and System Architecture

> This document provides an "under the hood" look at the `var_kqt_feleves` package. We discuss memory management, mathematical models, and the ROS 2 communication pipeline in detail.

---

## 1. 🏗️ Detailed Architecture and File Structure

The software design follows the principles of **modularity** and **separation of concerns**. The system is divided into three main layers that are loosely coupled.

### 📡 System Overview (High-Level)

```mermaid
flowchart TD
    subgraph Core_Logic ["🧠 **C++ Logic**"]
        direction TB
        MS[MazeSolver]
        Gen[Generator]
        Algo1[A* Search]
        Algo2[DFS Search]
        MS --> Gen
        MS --> Algo1
        MS --> Algo2
    end

    subgraph ROS_Layer ["🤖 **ROS 2 Wrappers**"]
        direction TB
        Node1[PathfinderNode<br>Education Mode]
        Node2[PathfinderNode100<br>Demo Mode]
    end

    subgraph Visualization ["👁️ **Visualization**"]
        RViz[RViz 2]
    end

    MS -.-> Node1
    MS -.-> Node2
    Node1 ==>|/map_grid| RViz
    Node2 ==>|/map_grid_100| RViz

    style Core_Logic fill:#e1f5fe,stroke:#01579b,color:#000000
    style ROS_Layer fill:#e8f5e9,stroke:#2e7d32,color:#000000
    style Visualization fill:#fff3e0,stroke:#ef6c00,color:#000000
    
    classDef default color:#000000,fill:#ffffff,stroke:#333;
```

### 📂 File Structure Analysis

#### 🔹 1. The Brain
This layer is **completely independent** of ROS 2 (except for logging). It can be ported to any C++ project.
* **`maze_solver.hpp` / `.cpp`**: 
    * The central class.
    * **Responsibility:** Managing the map (`std::vector`), running algorithms, performing mathematical calculations.
    * **Feature:** Uses raw memory management and `std` containers for maximum speed.

#### 🔹 2. ROS 2 Wrappers
These classes "wrap" the logic to enable communication with the outside world.
* **`pathfinder_node.cpp` (Automatic Mode)**: 
    * **Goal:** Full demonstration on a small scale (15x15).
    * **Functions:** Generation + A* Search + DFS (All Paths) + Detailed Visualization (MarkerArray).
* **`pathfinder_node_100.cpp` (Demo Mode)**: 
    * **Goal:** Performance demonstration and "Stress Test" (100x100).
    * **Optimization:** To conserve computational resources, calls to pathfinding functions (A*, DFS) are **intentionally disabled for now**; only generation and map publishing run.

#### 🔹 3. Launch Scripts
* **`pathfinder_basic.launch.py`**: `map_size: 15`. Launches: `pathfinder_node` + RViz.
* **`map_100.launch.py`**: `map_size: 100`. Launches: `pathfinder_node_100` + RViz.

---

## 2. 💾 Data Structures and Memory Representation

The efficiency of the system depends on the selection of the appropriate data structure.

### 2.1 🔢 Internal Memory (C++ Heap)
The `MazeSolver` class stores the maze in a **dynamic 2D vector**. Although a 1D vector would be faster, 2D indexing (`[y][x]`) makes the algorithms significantly more readable.

```cpp
// maze_solver.hpp
std::vector<std::vector<int>> map_grid_; 
```

**Cell Value Set:**
The selected values correspond directly to the `nav_msgs/OccupancyGrid` standard, avoiding conversion costs:
* ⬛ **`100` (Black):** Wall / Obstacle.
* ⬜ **`0` (White):** Free Path / Walkable area.
* 🌫️ **`-1` (Gray):** Unknown (only during initialization).

### 2.2 📦 Serialization
ROS 2 messages (DDS) do not support native 2D vectors. Therefore, before publishing, the matrix must be "flattened" into a 1D array (Row-Major Order).

**The Mathematical Transformation:**
$$Index = (y \times Width) + x$$

```cpp
// pathfinder_node.cpp - Implementation of the transformation
grid_msg.data.resize(map_size_ * map_size_);
for (int y = 0; y < map_size_; ++y) {
    for (int x = 0; x < map_size_; ++x) {
        // 2D -> 1D conversion
        grid_msg.data[y * map_size_ + x] = map_grid[y][x]; //
    }
}
```

---

## 3. 🧩 Deep Dive into Algorithms

### 3.1 🌀 Generation: Iterative Recursive Backtracker
The `generateMaze` function is responsible for generating the maze.

**Technical Challenge:**
Recursive algorithms (where the function calls itself) are elegant but dangerous. For a 100x100 maze, the call depth could reach 5000, leading to a **Segmentation Fault** (Stack Overflow) due to C++ Stack size limits.

**Solution: Custom Stack Implementation**
The system uses the Heap memory (`std::stack`) to store the state instead of the C++ call stack.

```mermaid
flowchart TD
    Start(["Start: (1,1)"]) --> Push["Stack.push"]
    Push --> Check{"Neighbor exists?"}
    Check -- YES --> Pick["Random neighbor"]
    Pick --> Wall["Remove wall"]
    Wall --> Push
    Check -- NO --> Pop["Stack.pop<br>(Backtrack)"]
    Pop --> Empty{"Stack empty?"}
    Empty -- NO --> Check
    Empty -- YES --> Done(["Done"])
    
    style Push fill:#d4e157,stroke:#333
    style Pop fill:#ffab91,stroke:#333
```

**Extra: Braiding (Loops)**
Perfect Mazes have no loops. However, this can be boring. The code randomly "punches out" walls at the end of generation to create alternative paths:
```cpp
// Randomly removing walls for "multi-solution" complexity
if (map_grid_[y][x] == 100 && (x % 2 == 0 || y % 2 == 0)) {
    map_grid_[y][x] = 0; //
}
```

### 3.2 ⚡ Pathfinding: A* (A-Star)
In **Education Mode**, the system searches for the shortest path.

* **Data Structure:** `std::priority_queue` (Min-Heap). This guarantees that we always examine the most promising node first.
* **Cost Function:** $f(n) = g(n) + h(n)$
    * $g(n)$: Distance traveled from the start.
    * $h(n)$: Heuristic (estimated distance to goal).
* **Heuristic:** Since diagonal movement is forbidden in the maze, we use **Manhattan distance** (L1 norm):
    $$h(n) = |x_{start} - x_{goal}| + |y_{start} - y_{goal}|$$

> ⚠️ **Developer Note:** The algorithm uses `AStarNode*` raw pointers. Although there is cleanup (`delete`) at the end of the function, this is "exception-unsafe". Introducing `std::unique_ptr` is recommended for future development.

### 3.3 🔍 Search: DFS (Depth-First Search)
The goal of `findAllPathsDFS` is not efficiency, but **completeness**. It finds *all* possible non-looping paths.
* **Method:** Classical recursion.
* **Safety Lock:** This function is **disabled in Demo Mode (100x100)** because runtime and memory requirements would grow exponentially due to the massive number of branches.

---

## 4. ⚙️ Comparison of Operating Modes

The system has two completely distinct "personalities".

| Feature | 🎓 Automatic Mode (`pathfinder_node`) | 🏗️ Demo Mode (`pathfinder_node_100`) |
| :--- | :---: | :---: |
| **Map Size** | 15 x 15 (Small) | 100 x 100 (Huge) |
| **Generation** | ✅ Yes | ✅ Yes |
| **A* Search** | ✅ Yes (Shortest Path) | Setting up |
| **DFS Search** | ✅ Yes (All Paths) | ❌ Disabled |
| **Update Rate** | 10 seconds | 5 seconds |
| **Topic Namespace** | `/map_grid` | `/map_grid_100` |

### 🔄 Lifecycle Diagram (Sequence)

Here is how a cycle proceeds in Education Mode:

```mermaid
sequenceDiagram
    participant Timer as ⏱️ Timer
    participant Node as PathfinderNode
    participant Solver as 🧠 MazeSolver
    participant RViz as 👁️ RViz2

    Timer->>Node: Trigger (10s)
    activate Node
    
    Note right of Node: 1. Generation
    Node->>Solver: generateMaze()
    Solver-->>Node: (Grid updated)
    
    Note right of Node: 2. Search
    Node->>Solver: findShortestPathAStar()
    Solver-->>Node: return Path vector
    
    Note right of Node: 3. Publishing
    Node->>RViz: Publish OccupancyGrid
    Node->>RViz: Publish MarkerArray (Red Line)
    
    deactivate Node
```

---

## 5. 🎨 Visualization (RViz MarkerArray)

Visual feedback is key. The `publish_visualizations` function assembles a complex `MarkerArray`.

### Legend

| Element | RViz Type | Color | Description |
| :--- | :--- | :--- | :--- |
| **Path** | `LINE_STRIP` | 🔴 Red (`1.0, 0, 0`) | The shortest path found. Line thickness is set to half the cell size. |
| **Start Point** | `CUBE` | 🟢 Green (`0, 1.0, 0`) | The maze entry point. |
| **Goal Point** | `CUBE` | 🔵 Blue (`0, 0, 1.0`) | The maze exit point. |
| **Cleanup** | `DELETEALL` | - | A special "erase" message is sent before every update to prevent "ghosts" on the screen. |

---

## 6. 🛠️ Parameters and Configuration

Node behavior can be configured at startup (runtime).

### 🔹 `map_size` (int)
The side length of the maze in cells.
> **💡 Pro Tip:** If you provide an even number (e.g., 50), the system automatically increments it by one (to 51).
> *Reason:* The Recursive Backtracker algorithm's "Wall-Path-Wall" structure mathematically requires an odd-sized grid to ensure a closed border.

### 🔹 `automatic_mode` (bool)
* **`true` (Default):** The internal `wall_timer` triggers maze regeneration periodically.
* **`false` (Manual):** The node waits silently. Generation must be triggered via a ROS 2 Service call:
    ```bash
    ros2 service call /trigger_pathfinding std_srvs/srv/Trigger {}
    ```