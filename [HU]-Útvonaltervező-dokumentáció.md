# 📘 Fejlesztői Kézikönyv és Rendszerarchitektúra

> Ez a dokumentum a `var_kqt_feleves` csomag "motorházteteje" alá enged betekintést. Részletesen tárgyaljuk a memóriakezelést, a matematikai modelleket és a ROS 2 kommunikációs pipeline-t.

---

## 1. 🏗️ Részletes Architektúra és Fájlstruktúra

A szoftver tervezésekor a **modularitás** és a **felelősségi körök szétválasztása** elveket követtük. A rendszer három fő rétegre oszlik, amelyek lazán kapcsolódnak egymáshoz.

### 📡 Rendszer Áttekintés (High-Level)

```mermaid
flowchart TD
    subgraph Core_Logic ["🧠 **C++ Logika**"]
        direction TB
        MS[MazeSolver]
        Gen[Generátor]
        Algo1[A* Kereső]
        Algo2[DFS Kereső]
        MS --> Gen
        MS --> Algo1
        MS --> Algo2
    end

    subgraph ROS_Layer ["🤖 **ROS 2 Wrapperek**"]
        direction TB
        Node1[PathfinderNode<br>Oktatási Mód]
        Node2[PathfinderNode100<br>Bemutató Mód]
    end

    subgraph Visualization ["👁️ **Megjelenítés**"]
        RViz[RViz 2]
    end

    MS -.-> Node1
    MS -.-> Node2
    Node1 ==>|/map_grid| RViz
    Node2 ==>|/map_grid_100| RViz

    %% Stílusok a dobozok (subgraph) címeihez:
    style Core_Logic fill:#e1f5fe,stroke:#01579b,color:#000000
    style ROS_Layer fill:#e8f5e9,stroke:#2e7d32,color:#000000
    style Visualization fill:#fff3e0,stroke:#ef6c00,color:#000000

    %% Stílus az összes belső elem (node) szövegéhez:
    classDef default color:#000000,fill:#ffffff,stroke:#333;
```

### 📂 Fájlstruktúra Elemzése

#### 🔹 1. Az Agy
Ez a réteg **teljesen független** a ROS 2-től (kivéve a logolást). Bármilyen C++ projektbe átemelhető.
* **`maze_solver.hpp` / `.cpp`**: 
    * A központi osztály.
    * **Felelősség:** A térkép (`std::vector`) menedzselése, algoritmusok futtatása, matematikai számítások.
    * **Jellemző:** Nyers memóriakezelést és `std` konténereket használ a maximális sebesség érdekében.

#### 🔹 2. ROS 2 Wrapperek
Ezek az osztályok "csomagolják be" a logikát, hogy kommunikálni tudjon a külvilággal.
* **`pathfinder_node.cpp` (Automatikus mód)**: 
    * **Cél:** Teljes körű demonstráció kis méretben (15x15).
    * **Funkciók:** Generálás + A* Keresés + DFS (Összes út) + Részletes Vizualizáció (MarkerArray).
* **`pathfinder_node_100.cpp` (Bemutató Mód)**: 
    * **Cél:** Teljesítménydemonstráció és "Stressz teszt" (100x100).
    * **Optimalizáció:** A számítási kapacitás megőrzése érdekében az útvonalkereső függvények (A*, DFS) hívása **szándékosan ki van tiltva egyelőre**, kizárólag a generálás és a térkép publikálása fut.

#### 🔹 3. Indító Szkriptek (Launch)
* **`pathfinder_basic.launch.py`**: `map_size: 15`. Indítja: `pathfinder_node` + RViz.
* **`map_100.launch.py`**: `map_size: 100`. Indítja: `pathfinder_node_100` + RViz.

---

## 2. 💾 Adatstruktúrák és Memória Reprezentáció

A rendszer hatékonysága a megfelelő adatszerkezet kiválasztásán múlik.

### 2.1 🔢 Belső Memória (C++ Heap)
A `MazeSolver` osztály a labirintust egy **dinamikus 2D vektorban** tárolja. Bár az 1D vektor gyorsabb lenne, a 2D indexelés <br> (`[y][x]`) jelentősen olvashatóbbá teszi az algoritmusokat.

```cpp
// maze_solver.hpp
std::vector<std::vector<int>> map_grid_; 
```

**Cella Értékkészlet:**
A választott értékek közvetlenül megfeleltethetők a `nav_msgs/OccupancyGrid` szabványnak, elkerülve a konverziós költségeket:
* ⬛ **`100` (Fekete):** Fal / Akadály.
* ⬜ **`0` (Fehér):** Szabad út / Járható terület.
* 🌫️ **`-1` (Szürke):** Ismeretlen (csak inicializáláskor).

### 2.2 📦 Szerializáció
A ROS 2 üzenetek (DDS) nem támogatják a natív 2D vektorokat. Ezért publikálás előtt a mátrixot "ki kell lapítani" egy 1D tömbbé (Row-Major Order).

**A matematikai transzformáció:**
$$Index = (y \times Szélesség) + x$$

```cpp
// pathfinder_node.cpp - A transzformáció implementációja
grid_msg.data.resize(map_size_ * map_size_);
for (int y = 0; y < map_size_; ++y) {
    for (int x = 0; x < map_size_; ++x) {
        // 2D -> 1D konverzió
        grid_msg.data[y * map_size_ + x] = map_grid[y][x]; //
    }
}
```

---

## 3. 🧩 Algoritmusok Mélyfúrása

### 3.1 🌀 Generálás: Iteratív Recursive Backtracker
A labirintus generálásáért a `generateMaze` függvény felel.

**Technikai Kihívás:**
A rekurzív algoritmusok (ahol a függvény önmagát hívja) elegánsak, de veszélyesek. Egy 100x100-as labirintusnál a hívási mélység elérheti az 5000-et is, ami a C++ Stack méretkorlátja miatt **Segmentation Fault**-hoz vezetne (Stack Overflow).

**Megoldás: Saját Stack Implementáció**
A rendszer a C++ hívási verem helyett a Heap memóriában (`std::stack`) tárolja az állapotot.

```mermaid
flowchart TD
    Start(["Start: (1,1)"]) --> Push["Stack.push"]
    Push --> Check{"Van szomszéd?"}
    Check -- IGEN --> Pick["Véletlen szomszéd"]
    Pick --> Wall["Fal törlése"]
    Wall --> Push
    Check -- NEM --> Pop["Stack.pop<br>(Visszalépés)"]
    Pop --> Empty{"Üres a Stack?"}
    Empty -- NEM --> Check
    Empty -- IGEN --> Done(["Kész"])
    
    style Push fill:#d4e157,stroke:#333
    style Pop fill:#ffab91,stroke:#333
```

**Extra: Braiding (Hurkolás)**
A tökéletes labirintusokban (Perfect Maze) nincsenek körök. Ez azonban unalmas lehet. A kód a generálás végén véletlenszerűen "kilyukaszt" néhány falat, alternatív útvonalakat teremtve:
```cpp
// Falak véletlenszerű törlése a "többmegoldásos" jellegért
if (map_grid_[y][x] == 100 && (x % 2 == 0 || y % 2 == 0)) {
    map_grid_[y][x] = 0; //
}
```

### 3.2 ⚡ Útvonalkeresés: A* (A-Star)
Az **Oktatási módban** a rendszer a legrövidebb utat keresi.

* **Adatszerkezet:** `std::priority_queue` (Min-Heap). Ez garantálja, hogy mindig a legígéretesebb csomópontot vizsgáljuk meg először.
* **Költségfüggvény:** $f(n) = g(n) + h(n)$
    * $g(n)$: A starttól megtett távolság.
    * $h(n)$: Heurisztika (becslés a célig).
* **Heurisztika:** Mivel a labirintusban átlós lépés tilos, a **Manhattan távolságot** (L1 norma) alkalmazzuk:
    $$h(n) = |x_{start} - x_{cel}| + |y_{start} - y_{cel}|$$

#### 🎯 Eredmény: A Legrövidebb Út
Az algoritmus egyetlen, optimális útvonalat talál meg (pirossal jelölve).

<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/1_lehetsege_utvonal_maze.png?raw=true" width="25%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);">
</div>

<details>
<summary>💻 A* Terminal Részlet (Kép)</summary>
<br>
<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/1_lehetseges_utvonal.png?raw=true" width="80%" style="border-radius: 6px; border: 1px solid #ddd;">
</div>
</details>

> ⚠️ **Fejlesztői Megjegyzés:** Az algoritmus `AStarNode*` nyers pointereket használ. Bár a függvény végén van takarítás (`delete`), ez "exception-unsafe". Jövőbeli fejlesztésként `std::unique_ptr` bevezetése javasolt.

### 3.3 🔍 Keresés: DFS (Mélységi Bejárás)
A `findAllPathsDFS` célja nem a hatékonyság, hanem a **teljesség**. Megkeresi az *összes* lehetséges, nem önmagába visszatérő utat.
* **Módszer:** Klasszikus rekurzió.
* **Biztonsági Zár:** Ez a funkció a **Bemutató módban (100x100) le van tiltva**, mivel a rengeteg elágazás miatt a futási idő és a memóriaigény exponenciálisan nőne.

#### 🌳 Eredmény: Minden Lehetséges Útvonal
A DFS feltérképezi az összes létező megoldást (a képen a sűrű hálózat). Ez demonstrálja a gráf összetettségét.

<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/sok_lehetseges_utvonal_maze.png?raw=true" width="25%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);">
</div>

<details>
<summary>💻 DFS (Rekurzív) Terminal Részlet (Kép)</summary>
<br>
<div align="center">
  <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/sok_lehetseges_utvonal.png?raw=true" width="80%" style="border-radius: 6px; border: 1px solid #ddd;">
</div>
</details>

---

## 4. ⚙️ Működési Módok Összehasonlítása

A rendszer két teljesen különálló "személyiséggel" rendelkezik.

| Funkció | 🎓 Automatikus Mód (`pathfinder_node`) | 🏗️ Bemutató Mód (`pathfinder_node_100`) |
| :--- | :---: | :---: |
| **Térkép Méret** | 15 x 15 (Kicsi) | 100 x 100 (Hatalmas) |
| **Generálás** | ✅ Igen | ✅ Igen |
| **A* Keresés** | ✅ Igen (Legrövidebb út) | ✅ Igen (Legrövidebb út) |
| **DFS Keresés** | ✅ Igen (Minden út) | ❌ Letiltva |
| **Frissítési Ráta** | 10 másodperc | 5 másodperc |
| **Topic Névtér** | `/map_grid` | `/map_grid_100` |

### 📸 Vizualizációs Galéria: Méretek és Módok

Itt látható a különbség a két működési mód léptéke között.

| 🎓 Automatikus Mód (15x15) | 🏗️ Bemutató Mód (100x100) |
| :---: | :---: |
| **Kompakt, oktatási célú nézet** | **Nagy teljesítményű stressz-teszt** |
| <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/automatic_generate.png?raw=true" width="40%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);"> | <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/100_utvonal_maze.png?raw=true" width="40%" style="border-radius: 10px; box-shadow: 0 4px 8px 0 rgba(0,0,0,0.2);"> |

<details>
<summary>💻 Kattints ide a kapcsolódó TERMINAL RÉSZLETEK megtekintéséhez (Screenshotok)</summary>

<br>

<img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/log.png?raw=true" width="75%" style="border-radius: 6px; border: 1px solid #ddd;"> <img src="https://github.com/dzoli15/var_kqt_feleves/blob/main/images/100_utvonal.png?raw=true" width="75%" style="border-radius: 6px; border: 1px solid #ddd;"> 

> *A terminalképek a `pathfinder_node.cpp` és a `pathfinder_node_100.cpp` releváns részeit mutatják.*
</details>

---

### 🔄 Életciklus Diagram (Sequence)

Így zajlik le egy ciklus az Oktatási módban:

```mermaid
sequenceDiagram
    participant Timer as ⏱️ Időzítő
    participant Node as PathfinderNode
    participant Solver as 🧠 MazeSolver
    participant RViz as 👁️ RViz2

    Timer->>Node: Trigger (10s)
    activate Node
    
    Note right of Node: 1. Generálás
    Node->>Solver: generateMaze()
    Solver-->>Node: (Grid frissítve)
    
    Note right of Node: 2. Keresés
    Node->>Solver: findShortestPathAStar()
    Solver-->>Node: return Path vector
    
    Note right of Node: 3. Publikálás
    Node->>RViz: Publish OccupancyGrid
    Node->>RViz: Publish MarkerArray (Piros Vonal)
    
    deactivate Node
```

---

## 5. 🎨 Vizualizáció (RViz MarkerArray)

A vizuális visszacsatolás kulcsfontosságú. A `publish_visualizations` függvény egy komplex `MarkerArray`-t állít össze.

### Jelmagyarázat

| Elem | RViz Típus | Szín | Leírás |
| :--- | :--- | :--- | :--- |
| **Útvonal** | `LINE_STRIP` | 🔴 Piros (`1.0, 0, 0`) | A talált legrövidebb út. A vonal vastagsága a cella felére van állítva. |
| **Start Pont** | `CUBE` | 🟢 Zöld (`0, 1.0, 0`) | A labirintus belépési pontja. |
| **Cél Pont** | `CUBE` | 🔵 Kék (`0, 0, 1.0`) | A labirintus kilépési pontja. |
| **Takarítás** | `DELETEALL` | - | Minden frissítés előtt egy speciális "törlő" üzenetet küldünk, hogy ne maradjanak "szellemek" a képernyőn. |

---

## 6. 🛠️ Paraméterek és Konfiguráció

A node-ok viselkedése indításkor (runtime) paraméterezhető.

### 🔹 `map_size` (int)
A labirintus oldalhossza cellákban.
> **💡 Pro Tipp:** Ha páros számot adsz meg (pl. 50), a rendszer automatikusan megnöveli eggyel (51-re).
> *Ok:* A Recursive Backtracker algoritmus "Fal-Út-Fal" struktúrája matematikailag csak páratlan rácson tud zárt keretet biztosítani.

### 🔹 `automatic_mode` (bool)
* **`true` (Alapértelmezett):** A node belső időzítője (`wall_timer`) automatikusan, ciklikusan újragenerálja a labirintust.
* **`false` (Manuális):** A node "csendben" vár. A generálást egy ROS 2 Service hívással kell indítani:
    ```bash
    ros2 service call /trigger_pathfinding std_srvs/srv/Trigger {}
    ```