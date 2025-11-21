# 🤖 ROS 2 Maze Path Planner and Visualizer

> **Short Description:** This **ROS 2 Humble** package is a high-performance application written in **C++** that procedurally generates complex mazes with multiple entrances and exits, and then solves them. Visualization occurs in real-time within the **RViz 2** environment.

---

## 🌟 Features

| Category | Details |
| :--- | :--- |
| **💻 Language** | C++ |
| **🐢 Platform** | ROS 2 Humble (`ament_cmake` build type) |
| **👁️ Visualization** | RViz 2 (`nav_msgs/OccupancyGrid`, `visualization_msgs/MarkerArray`) |

---

## 🧠 Algorithms

The package employs two different approaches for analyzing mazes:

* **🟢 A\* (A-star):**
    * *Goal:* Efficiency.
    * *Result:* Guaranteed to find the **shortest path** between the start and end points.
* **🟠 Depth-First Search (DFS):**
    * *Goal:* Completeness.
    * *Result:* Counts **all possible** non-looping paths within the maze.

---

## 🏗️ Maze Generator

The background generation follows the logic below:

* **Method:** Procedural generation (*Recursive Backtracker* algorithm).
* **Inputs/Outputs:** Multiple randomly placed entrances and exits.
* **Dynamics:** Generation size can be changed as needed.

### 📊 Operational Workflow

```mermaid
graph TD
    A[Start] --> B{Select Mode}
    B -- Automatic --> C[⏱️ Timer Trigger]
    B -- Manual --> D[🛠️ Service Call]
    
    C --> E[Generate Maze]
    D --> E
    
    E --> F{Generation Type}
    F -- Normal --> G[A* and DFS Calculation]
    F -- 100x100 Large Size --> H[Visualization & A* Only]
    
    G --> I[Publish to RViz]
    H --> I
    
    I --> J((RViz 2 Display))
    
    style A fill:#f9f,stroke:#333,stroke-width:2px
    style G fill:#bbf,stroke:#333,stroke-width:2px
    style H fill:#bfb,stroke:#333,stroke-width:2px
    style J fill:#f96,stroke:#333,stroke-width:4px
```

---

## ⚙️ Execution Modes

### 1. 🔄 Automatic Mode
* **Operation:** Continuous replanning.
* **Trigger:** `rclcpp::Timer` (every 10 seconds).
* **Function:** Generation + Full solution search.

### 2. 🛠️ Manual "100x100" Mode
* **Operation:** On-Demand via external command.
* **Trigger:** `rclcpp::Service`.
* **Function:** Creates a massive **100x100 maze**.
* **Warning:** ⚠️ *Due to the excessively large point set, the calculation of "possible paths" (DFS) is disabled here to optimize planning time.*

---

## 🧩 Code Structure

The software architecture focuses on modularity and performance.

* **🚀 MultiThreadedExecutor:** Multi-threaded executor to avoid deadlocks and ensure smooth execution.
* **🎨 Colored Logging:** Formatted and colored terminal logging for easier debugging.
* **Clean Separation:** The logic (`MazeSolver`) is completely independent from ROS communication (`PathfinderNode`).

### Class Relationships

```mermaid
classDiagram
    class PathfinderNode {
        +Timer_callback()
        +Service_callback()
        +Publisher_OccupancyGrid
        +Publisher_MarkerArray
    }
    
    class MazeSolver {
        +GenerateMaze()
        +SolveAStar()
        +SolveDFS()
        -grid_data
    }
    
    class ROS2_Executor {
        +MultiThreadedExecutor
    }

    ROS2_Executor --> PathfinderNode : Executes
    PathfinderNode --> MazeSolver : Uses Logic
```

---

## 📂 File Structure

```plaintext
📦 var_kqt_feleves
 ┣ 📂 images
 ┃ ┗ 📜 101x101_grid.png        # Demo image of the 100x100 mode
 ┣ 📂 include
 ┃ ┣ 📜 maze_solver.hpp         # Pure C++ logic (A*, DFS, Gen) - ROS independent
 ┃ ┣ 📜 pathfinder_node.hpp     # ROS 2 Node declaration (Auto mode)
 ┃ ┗ 📜 pathfinder_node_100.hpp # ROS 2 Node declaration (100x100 mode)
 ┣ 📂 src
 ┃ ┣ 📜 maze_solver.cpp         # Implementation of algorithms
 ┃ ┣ 📜 pathfinder_node.cpp     # Automatic mode (Timer, Publisher, Service)
 ┃ ┣ 📜 pathfinder_node_100.cpp # Manual Node (Publisher, Service)
 ┃ ┗ 📜 pathfinder_node_main.cpp # Main execution Node
 ┣ 📜 .gitignore
 ┣ 📜 CMakeLists.txt            # Build configuration
 ┣ 📜 LICENSE                   # MIT License
 ┣ 📜 README.md                 # Documentation (HU/EN)
 ┗ 📜 package.xml               # Package definitions
```