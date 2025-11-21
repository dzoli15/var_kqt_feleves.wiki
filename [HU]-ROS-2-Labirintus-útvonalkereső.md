Mi is ez pontosan?
 - Ez a ROS 2 Humble csomag egy C++ nyelven írt alkalmazás, amely procedurálisan generál több kijáratos labirintusokat, majd megoldja őket. Az A* algoritmust használja a legrövidebb út megtalálására, és egy Mélységi Bejárást (DFS) az összes lehetséges megoldás megszámolására. Az eredmények RViz-ben kerülnek vizualizálásra.

Jellemzők
 - Nyelv: C++
 - Platform: ROS 2 Humble (Build típus: ament_cmake)
 - Vizualizáció: RViz 2 (nav_msgs/OccupancyGrid, visualization_msgs/MarkerArray)

Algoritmusok:
 - *A (A-star):** Garantáltan a legrövidebb útvonalat találja meg.
 - DFS (Mélységi Bejárás): Megszámolja az összes lehetséges, nem-hurkolt útvonalat.

Labirintus Generátor:
 - Procedurális generálás (Recursive Backtracker).
 - Több, véletlenszerűen generált be- és kijárat.
 - Igény szerint változtatható generálási méret.

Futtatási Módok:
 - Automatikus: 10 másodpercenként újratervezés (rclcpp::Timer).
 - Manuális 100x100 mód: Külső parancsra vár (rclcpp::Service).

Kód Struktúra:
 - Többszálú végrehajtó (MultiThreadedExecutor) a holtpont elkerülésére.
 - Színes terminál logolás a jobb olvashatóságért.
 - Tiszta szétválasztás: MazeSolver (logika) és PathfinderNode (ROS).

Kódstruktúra [A projekt logikailag két fő részre van bontva a tiszta kód érdekében.]
   include/
           maze_solver.hpp: A labirintus generálás és az algoritmusok (A*, DFS) logikája. Nem ROS-függő.
           pathfinder_node.hpp: A ROS 2 Node osztály deklarációja.
   src/
       maze_solver.cpp: A MazeSolver implementációja.
       pathfinder_node.cpp: A ROS 2 Node implementációja (időzítők, publisherek, szerviz).
       pathfinder_node_main.cpp: A main() függvény, ami elindítja a node-ot.
       CMakeLists.txt / package.xml: A csomag definíciói.

📄 Licenc
 - Ez a projekt az MIT Licenc alatt van publikálva.

....
