# 📘 Developer Handbook and System Architecture

> This document provides insight "under the hood" of the `var_kqt_feleves` package. We discuss memory management, mathematical models, and the ROS 2 communication pipeline in detail.

---

## 1. 🏗️ Detailed Architecture and File Structure

When designing the software, we followed the principles of **modularity** and **separation of concerns**. The system is divided into three main layers that are loosely coupled.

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
        Node1[PathfinderNode<br>Educational Mode]
        Node2[PathfinderNode100<br>Demo Mode]
    end

    subgraph Visualization ["👁️ **Visualization**"]
        RViz[RViz 2]
    end

    MS -.-> Node1
    MS -.-> Node2
    Node1 ==>|/map_grid| RViz
    Node2 ==>|/map_grid_100| RViz

    %% Styles for subgraph titles:
    style Core_Logic fill:#e1f5fe,stroke:#01579b,color:#000000
    style ROS_Layer fill:#e8f5e9,stroke:#2e7d32,color:#000000
    style Visualization fill:#fff3e0,stroke:#ef6c00,color:#000000

    %% Style for all internal nodes:
    classDef default color:#000000,fill:#ffffff,stroke:#333;
```

### 📂 File Structure Analysis

#### 🔹 1. The Brain
This layer is **completely independent** of ROS 2 (except for logging). It can be ported to any C++ project.
* **`maze_solver.hpp` / `.cpp`**: 
    * The central class.
    * **Responsibility:** Managing the map (`std::vector`), running algorithms, mathematical calculations.
    * **Feature:** Uses raw memory management and `std` containers for maximum speed.

#### 🔹 2. ROS 2 Wrappers
These classes "wrap" the logic so it can communicate with the outside world.
* **`pathfinder_node.cpp` (Automatic Mode)**: 
    * **Goal:** Full demonstration on a small scale (15x15).
    * **Functions:** Generation + A* Search + DFS (All paths) + Detailed Visualization (MarkerArray).
* **`pathfinder_node_100.cpp` (Demo Mode)**: 
    * **Goal:** Performance demonstration and "Stress test" (100x100).
    * **Optimization:** To preserve computational capacity, pathfinding function calls (A*, DFS) are **intentionally disabled for now**; only generation and map publishing run.

#### 🔹 3. Launch Scripts
* **`pathfinder_basic.launch.py`**: `map_size: 15`. Launches: `pathfinder_node` + RViz.
* **`map_100.launch.py`**: `map_size: 100`. Launches: `pathfinder_node_100` + RViz.

---

## 2. 💾 Data Structures and Memory Representation

System efficiency depends on choosing the right data structure.

### 2.1 🔢 Internal Memory (C++ Heap)
The `MazeSolver` class stores the maze in a **dynamic 2D vector**. Although a 1D vector would be faster, 2D indexing (`[y][x]`) makes the algorithms significantly more readable.

```cpp
// maze_solver.hpp
std::vector<std::vector<int>> map_grid_; 
```

**Cell Value Set:**
The chosen values correspond directly to the `nav_msgs/OccupancyGrid` standard, avoiding conversion costs:
* ⬛ **`100` (Black):** Wall / Obstacle.
* ⬜ **`0` (White):** Free path / Walkable area.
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

## 3. 🧩 Algorithms Deep Dive

### 3.1 🌀 Generation: Iterative Recursive Backtracker
The `generateMaze` function is responsible for maze generation.

**Technical Challenge:**
Recursive algorithms (where the function calls itself) are elegant but dangerous. For a 100x100 maze, the recursion depth can reach 5000, which would lead to a **Segmentation Fault** (Stack Overflow) due to C++ Stack size limits.

**Solution: Custom Stack Implementation**
The system stores the state in Heap memory (`std::stack`) instead of the C++ call stack.

```mermaid
flowchart TD
    Start(["Start: (1,1)"]) --> Push["Stack.push"]
    Push --> Check{"Neighbor exists?"}
    Check -- YES --> Pick["Pick Random Neighbor"]
    Pick --> Wall["Remove Wall"]
    Wall --> Push
    Check -- NO --> Pop["Stack.pop<br>(Backtrack)"]
    Pop --> Empty{"Stack Empty?"}
    Empty -- NO --> Check
    Empty -- YES --> Done(["Done"])
    
    style Push fill:#d4e157,stroke:#333
    style Pop fill:#ffab91,stroke:#333
```

**Extra: Braiding**
Perfect Mazes have no loops. However, this can be boring. The code randomly "punches holes" in some walls at the end of generation to create alternative paths:
```cpp
// Randomly removing walls for a "multi-solution" character
if (map_grid_[y][x] == 100 && (x % 2 == 0 || y % 2 == 0)) {
    map_grid_[y][x] = 0; //
}
```

### 3.2 ⚡ Pathfinding: A* (A-Star)
In **Educational Mode**, the system searches for the shortest path.

* **Data Structure:** `std::priority_queue` (Min-Heap). This guarantees we always examine the most promising node first.
* **Cost Function:** $f(n) = g(n) + h(n)$
    * $g(n)$: Distance traveled from start.
    * $h(n)$: Heuristic (estimate to goal).
* **Heuristic:** Since diagonal movement is forbidden in the maze, we apply **Manhattan Distance** (L1 norm):
    $$h(n) = |x_{start} - x_{goal}| + |y_{start} - y_{goal}|$$

#### 🎯 Result: The Shortest Path
The algorithm finds the single optimal path (marked in red).

<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/1_lehetsege_utvonal_maze.png?raw=true" width="25%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);">
</div>

<details>
<summary>💻 A* Terminal Detail (Image)</summary>
<br>
<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/1_lehetseges_utvonal.png?raw=true" width="80%" style="border-radius: 6px; border: 1px solid #ddd;">
</div>
</details>

> ⚠️ **Developer Note:** The algorithm uses `AStarNode*` raw pointers. Although there is cleanup (`delete`) at the end of the function, this is "exception-unsafe". Introducing `std::unique_ptr` is recommended for future development.

### 3.3 🔍 Search: DFS (Depth-First Search)
The goal of `findAllPathsDFS` is not efficiency, but **completeness**. It finds *all* possible non-cyclic paths.
* **Method:** Classical recursion.
* **Safety Lock:** This function is **disabled in Demo Mode (100x100)**, as the execution time and memory requirements would grow exponentially due to the massive number of branches.

#### 🌳 Result: All Possible Paths
DFS maps out every existing solution (the dense network in the image). This demonstrates the complexity of the graph.

<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/sok_lehetseges_utvonal_maze.png?raw=true" width="25%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);">
</div>

<details>
<summary>💻 DFS (Recursive) Terminal Detail (Image)</summary>
<br>
<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/sok_lehetseges_utvonal.png?raw=true" width="80%" style="border-radius: 6px; border: 1px solid #ddd;">
</div>
</details>

---

## 4. ⚙️ Operating Modes Comparison

The system has two completely distinct "personalities".

| Feature | 🎓 Automatic Mode (`pathfinder_node`) | 🏗️ Demo Mode (`pathfinder_node_100`) |
| :--- | :---: | :---: |
| **Map Size** | 15 x 15 (Small) | 100 x 100 (Huge) |
| **Generation** | ✅ Yes | ✅ Yes |
| **A* Search** | ✅ Yes (Shortest path) | ✅ Yes (Shortest path) |
| **DFS Search** | ✅ Yes (All paths) | ❌ Disabled |
| **Refresh Rate** | 10 seconds | 5 seconds |
| **Topic Namespace** | `/map_grid` | `/map_grid_100` |

### 📸 Visualization Gallery: Scales and Modes

Here you can see the difference in scale between the two operating modes.

| 🎓 Automatic Mode (15x15) | 🏗️ Demo Mode (100x100) |
| :---: | :---: |
| **Compact, educational view** | **High-performance stress test** |
| <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/automatic_generate.png?raw=true" width="40%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);"> | <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/100_utvonal_maze.png?raw=true" width="40%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);"> |

<details>
<summary>💻 Click here to view related TERMINAL DETAILS (Screenshots)</summary>

<br>

<img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/log.png?raw=true" width="75%" style="border-radius: 6px; border: 1px solid #ddd;"> <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/100_utvonal.png?raw=true" width="75%" style="border-radius: 6px; border: 1px solid #ddd;"> 

> *The terminal images show relevant parts of `pathfinder_node.cpp` and `pathfinder_node_100.cpp`.*
</details>

---

### 🔄 Lifecycle Diagram (Sequence)

This is how a cycle occurs in Educational Mode:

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

Visual feedback is crucial. The `publish_visualizations` function assembles a complex `MarkerArray`.

### Legend

| Element | RViz Type | Color | Description |
| :--- | :--- | :--- | :--- |
| **Path** | `LINE_STRIP` | 🔴 Red (`1.0, 0, 0`) | The shortest path found. Line thickness is set to half a cell. |
| **Start Point** | `CUBE` | 🟢 Green (`0, 1.0, 0`) | The entry point of the maze. |
| **Goal Point** | `CUBE` | 🔵 Blue (`0, 0, 1.0`) | The exit point of the maze. |
| **Cleanup** | `DELETEALL` | - | A special "delete" message is sent before every update to ensure no "ghosts" remain on screen. |

---

## 6. 🛠️ Parameters and Configuration

The behavior of the nodes can be parameterized at runtime.

### 🔹 `map_size` (int)
The side length of the maze in cells.
> **💡 Pro Tip:** If you provide an even number (e.g., 50), the system automatically increases it by one (to 51).
> *Reason:* The "Wall-Path-Wall" structure of the Recursive Backtracker algorithm mathematically ensures a closed border only on an odd grid.

### 🔹 `automatic_mode` (bool)
* **`true` (Default):** The node's internal timer (`wall_timer`) automatically and cyclically regenerates the maze.
* **`false` (Manual):** The node waits "silently". Generation must be triggered via a ROS 2 Service call:
    ```bash
    ros2 service call /trigger_pathfinding std_srvs/srv/Trigger {}
    ```