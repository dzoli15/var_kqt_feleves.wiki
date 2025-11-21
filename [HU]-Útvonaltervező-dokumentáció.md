# 🤖 ROS 2 Labirintus útvonaltervező és vizualizáló

> **Rövid leírás:** Ez a **ROS 2 Humble** csomag egy **C++** nyelven írt, nagy teljesítményű alkalmazás, amely procedurálisan generál komplex, több be- és kijáratos labirintusokat, majd megoldja őket. A vizualizáció valós időben történik **RViz 2** környezetben.

---

## 🌟 Jellemzők

| Kategória | Részletek |
| :--- | :--- |
| **💻 Nyelv** | C++ |
| **🐢 Platform** | ROS 2 Humble (`ament_cmake` build típus) |
| **👁️ Vizualizáció** | RViz 2 (`nav_msgs/OccupancyGrid`, `visualization_msgs/MarkerArray`) |

---

## 🧠 Algoritmusok

A csomag két különböző megközelítést alkalmaz a labirintusok elemzésére:

* **🟢 A\* (A-star):**
    * *Cél:* Hatékonyság.
    * *Eredmény:* Garantáltan megtalálja a **legrövidebb útvonalat** a kezdő- és végpont között.
* **🟠 Depth-First Search (DFS - Mélységi Bejárás):**
    * *Cél:* Teljesség.
    * *Eredmény:* Megszámolja az **összes lehetséges**, nem-hurkolt útvonalat a labirintusban.

---

## 🏗️ Labirintus Generátor

A generálás a háttérben az alábbi logikát követi:

* **Módszer:** Procedurális generálás (*Recursive Backtracker* algoritmus).
* **Bemenetek/Kimenetek:** Több, véletlenszerűen elhelyezett bejárat és kijárat.
* **Dinamika:** Igény szerint változtatható generálási méret.

### 📊 Működési Folyamat

```mermaid
graph TD
    A[Start] --> B{Mód kiválasztása}
    B -- Automatikus --> C[⏱️ Időzítő Trigger]
    B -- Manuális --> D[🛠️ Service Hívás]
    
    C --> E[Labirintus Generálása]
    D --> E
    
    E --> F{Generálás Típusa}
    F -- Normál --> G[A* és DFS Számítás]
    F -- 100x100 Nagy Méret --> H[Csak Vizualizáció & A*]
    
    G --> I[RViz Publikálás]
    H --> I
    
    I --> J((RViz 2 Megjelenítés))
    
    style A fill:#f9f,stroke:#333,stroke-width:2px
    style G fill:#bbf,stroke:#333,stroke-width:2px
    style H fill:#bfb,stroke:#333,stroke-width:2px
    style J fill:#f96,stroke:#333,stroke-width:4px
```

---

## ⚙️ Futtatási Módok

### 1. 🔄 Automatikus Mód
* **Működés:** Folyamatos újratervezés.
* **Trigger:** `rclcpp::Timer` (10 másodpercenként).
* **Funkció:** Generálás + Teljes megoldás keresés.

### 2. 🛠️ Manuális "100x100" Mód
* **Működés:** Külső parancsra (On-Demand).
* **Trigger:** `rclcpp::Service`.
* **Funkció:** Létrehoz egy masszív, **100x100-as labirintust**.
* **Figyelem:** ⚠️ *A túl nagy méretű ponthalmaz miatt a "lehetséges utak" (DFS) kiszámítása itt le van tiltva a tervezési idő optimalizálása érdekében.*

---

## 🧩 Kód Struktúra

A szoftver architektúrája a modularitásra és a teljesítményre összpontosít.

* **🚀 MultiThreadedExecutor:** Többszálú végrehajtó a holtpontok (deadlock) elkerülése és a gördülékeny futás érdekében.
* **🎨 Színes Logolás:** A terminál kimenet formázott és színezett a könnyebb debuggolásért.
* **Tiszta szétválasztás:** A logika (`MazeSolver`) teljesen független a ROS kommunikációtól (`PathfinderNode`).

### Osztály Kapcsolatok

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

## 📂 Fájlstruktúra

```plaintext
📦 var_kqt_feleves
 ┣ 📂 images
 ┃ ┗ 📜 101x101_grid.png        # Bemutató kép a 100x100-as módról
 ┣ 📂 include
 ┃ ┣ 📜 maze_solver.hpp         # Tiszta C++ logika (A*, DFS, Gen) - ROS független
 ┃ ┣ 📜 pathfinder_node.hpp     # ROS 2 Node deklaráció (Auto mód)
 ┃ ┗ 📜 pathfinder_node_100.hpp # ROS 2 Node deklaráció (100x100 mód)
 ┣ 📂 src
 ┃ ┣ 📜 maze_solver.cpp         # Algoritmusok implementációja
 ┃ ┣ 📜 pathfinder_node.cpp     # Autómatkius mód (Időzítő, Publisher, Service)
 ┃ ┣ 📜 pathfinder_node_100.cpp # Manual Node (Publisher, Service)
 ┃ ┗ 📜 pathfinder_node_main.cpp # Fő futtatási Node
 ┣ 📜 .gitignore
 ┣ 📜 CMakeLists.txt            # Build konfiguráció
 ┣ 📜 LICENSE                   # MIT Licenc
 ┣ 📜 README.md                 # Dokumentáció (HU/EN)
 ┗ 📜 package.xml               # Csomag definíciók
```