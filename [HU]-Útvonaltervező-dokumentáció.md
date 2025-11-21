Mi is ez pontosan?
 - Ez a ROS 2 Humble csomag egy C++ nyelven írt alkalmazás, amely procedurálisan generál több be- és kijáratos labirintusokat, majd megoldja őket. Az A* (A-star) algoritmust használja a legrövidebb út megtalálására, és egy Mélységi Bejárást (Depth-First Search) az összes lehetséges megoldás megszámolására. Az eredmények RViz 2-ben kerülnek vizualizálásra.

Jellemzők
 - Nyelv: C++
 - Platform: ROS 2 Humble (Build típus: ament_cmake)
 - Vizualizáció: RViz 2 (nav_msgs/OccupancyGrid, visualization_msgs/MarkerArray)

Algoritmusok:
 - A* (A-star): Garantáltan a legrövidebb útvonalat találja meg.
 - Depth-First Search (DFS - Mélységi Bejárás): Megszámolja az összes lehetséges, nem-hurkolt útvonalat.

Labirintus Generátor:
 - Procedurális generálás (Recursive Backtracker).
 - Több, véletlenszerűen generált be- és kijárat.
 - Igény szerint változtatható generálási méret.

Futtatási Módok:
 - Automatikus: 10 másodpercenként újratervezés (rclcpp::Timer).
 - Manuális 100x100 mód: Külső parancsra generál egy 100x100-as labirintust a megoldás vizualizációjával, de a lehetséges útak kiszámolása nélkül. - A túl nagy méretű ponthalmaz túl sok lehetséges útvonalat rejt amely tervezési ideje jelentősen magas. (rclcpp::Service).

Kód Struktúra:
 - Többszálú végrehajtó (MultiThreadedExecutor) a holtpont elkerülésére.
 - Színes terminál logolás a jobb olvashatóságért.
 - Tiszta szétválasztás: MazeSolver (logika) és PathfinderNode (ROS).

Fájlstruktúra
 images/
        101x101_grid.png - Bemutató kép a 100x100-as generálási módrol.
 include/
         maze_solver.hpp - A labirintus generálás és az algoritmusok (A*, DFS) logikája. Nem ROS-függő.
         pathfinder_node.hpp - A ROS 2 Node osztály deklarációja automatikus mód esetén.
         pathfinder_node_100.hpp - A ROS 2 Node osztály deklarációja 100x100 mód esetén.
   src/
       maze_solver.cpp - A MazeSolver implementációja.
       pathfinder_node.cpp - A ROS 2 Node implementációja autómatikus mód esetén (időzítők, publisherek, szerviz).
       pathfinder_node_100.cpp - A ROS 2 Node implementációja 100x100 mód esetén (időzítők, publisherek, szerviz).
       pathfinder_node_main.cpp - A main() függvény, ami elindítja a node-ot.
 .gitignore
 CMakeLists.txt - Csomag definiciói.
 LICENSE - Licensz.
 README.md - Rövid bemutatás a csomagról és a futtatási lépések definiálása magyar illetve angol nyelven.
 package.xml - Csomag definíciói.

📄 Licenc
 - Ez a projekt az MIT Licenc alatt van publikálva.

....
