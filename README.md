# Route Planner

A terminal-based (TUI) city navigation system written in C for the **Algorithms Lab** course. It models Dhaka as a weighted graph and uses every algorithm from the course syllabus to plan routes, analyse the road network and plan trips. While doing so it draws a metro-style city map and can show each algorithm's steps as it runs.

![Shortest route from Mirpur 10 to Motijheel, drawn on the city map](screenshots/shortest_route.png)

## Highlights

- **City as a graph.** Places are vertices and roads are edges, each with distance (km), time (min) and fare (Tk). The built-in demo map has 19 places and 31 roads, 10 of them tourist sights.
- **Live traffic.** Each road can be clear, slow, heavy or jammed, which multiplies its travel time by ×1, ×1.5, ×2 or ×3. Roads can be closed, and rush hour can be simulated.
- **Metro-style map.** Roads are routed on a character grid with Dijkstra's algorithm, so lines always join cleanly. Routes, traffic and spanning trees are highlighted on the map.
- **Trace Mode.** Prints every step of an algorithm: Dijkstra relaxations, the BFS queue, DP tables, Kruskal's decisions and binary search steps.
- **Single C file.** About 4,200 lines, no external libraries, and no warnings with `-Wall -Wextra`.

## Architecture

```mermaid
flowchart TB
    A([Start]) --> B[Load Map]
    B --> C[Start Screen]
    C --> D[Main Menu]

    D --> E{Choose Option}

    E --> F[City Map & Traffic]
    E --> G[Route Planning]
    E --> H[Road Network]
    E --> I[Trip Planning]
    E --> J[Tools & Help]

    F --> K[View Map / Manage Traffic]

    G --> L[Shortest Route / Fewest Stops / All Routes]

    H --> M[Connectivity / Minimum Road Network]

    I --> N[Errands / Budget Tour / Fare / Route Analysis]

    J --> O[Map Manager / Sorting Benchmark / Trace Mode / Help]

    K --> P[View Results]
    L --> P
    M --> P
    N --> P
    O --> P

    P --> Q{Continue?}
    Q -->|Yes| D
    Q -->|No| R{Unsaved Changes?}

    R -->|Yes| S[Save or Discard Changes]
    R -->|No| T([Exit])

    S --> T
```

## Features

| Key | Feature | Algorithms |
|---|---|---|
| 0 | City Map & Traffic | Set traffic, rush hour, close roads, DFS connectivity check |
| 1 | Shortest Route | Dijkstra by distance, live-traffic time or fare |
| 2 | Fewest Stops | BFS |
| 3 | All Possible Routes | Recursive DFS + backtracking, ranked with Merge Sort |
| 4 | Connectivity Check | DFS components, reachability |
| 5 | Minimum Road Network | Kruskal (Merge Sort + Union-Find) and Prim, side by side |
| 6 | Errand Planner | Topological sort (Kahn's BFS and DFS), cycle detection |
| 7 | Budget Tour Planner | 0/1 Knapsack (DP) and Fractional Knapsack (greedy) |
| 8 | Fare & Payment | Coin Change DP (fewest notes, number of ways), 0/1 subset sum |
| 9 | Route Analysis | LCS of two routes; LIS, LDS, LNDS, LNIS of elevation |
| M | Map Manager | Binary and linear search, all 5 sorts, add/remove, save/load |
| B | Sorting Benchmark | Bubble, Selection, Insertion, Merge and Quick Sort race |
| T | Trace Mode | Step-by-step output for every algorithm |

## Build and Run

Requires a C compiler (gcc / MinGW) and a terminal of at least **80 × 30** with UTF-8 and colour support (Windows Terminal, or any Linux/macOS terminal).

```bash
# Windows (MinGW)
gcc route_planner.c -o route_planner.exe -O2
route_planner.exe

# Linux / macOS
gcc route_planner.c -o route_planner -O2 -lm
./route_planner
```

## Controls

| Key | Action |
|---|---|
| ↑ ↓ / hotkey | Move in menus / jump to an item |
| Enter | Select |
| Esc | Back (always) |
| ← → | Switch between result views (Map / Details) |
| A | Run the feature again |
| Typing | Filter places by ID, name or part of a name (typos get a "Did you mean?") |

On the City Map: **S** set traffic, **R** rush hour, **C** clear traffic, **X** close/reopen a road, **L** list congested roads, **I** show IDs, **G** plain-ASCII lines.

## Map Files

Edits are saved to `route_map.txt`, which loads automatically on start; without it the demo map is used. The file is plain, commented text:

```text
NAME Dhaka_City_(demo)
VERSION 2
# name  elevation_m  tourist_rating(0-10)  visit_minutes  map_column  map_row
LOCATIONS 19
Airport                  8   0    0   56   3
...
# from_id  to_id  distance_km  free_flow_min  fare_tk  closed(0/1)  traffic(0-3)
ROADS 31
  0   1    5.00    15    30 0 0
...
```

Files are checked before loading, so a damaged file never replaces the current map.

## Project Files

| File | Description |
|---|---|
| `route_planner.c` | Complete source code; a contents table and syllabus map are at the top |
| `Route_Planner_Project_Report.docx` | Full project report |
| `screenshots/` | Images used in this README |

## Limitations

- Demo distances, times, fares and traffic are illustrative, not live data.
- Roads are two-way only.
- Up to 60 places and 400 roads.
- The map is a schematic diagram, not to scale.
