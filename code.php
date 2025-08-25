<?php
/**
 * A* Search for Hatirpul-pukurpar -> UAP using YOUR data.
 * Outputs:
 *  1) Iteration table with Route, Open Fringe, Close Fringe
 *  2) Final best-so-far per node (g,h,f,route)
 *  3) f(n) summary
 */

// ---------------- YOUR GRAPH (Google road distances in km) ----------------
$graph = [
    "Hatirpul-pukurpar" => [
        "Greenlife hospital"        => 0.700,
        "Kathalbagan Bazar"         => 0.600,
        "Bir Uttam CR Dutta Road"   => 0.260,
        "Elephant Road"             => 1.400,
    ],
    "Greenlife hospital" => [
        "Panthapath signal" => 0.550,
    ],
    "Kathalbagan Bazar" => [
        "Panthapath signal" => 0.500,
    ],
    "Bir Uttam CR Dutta Road" => [
        "Panthapath signal" => 0.850,
    ],
    "Elephant Road" => [
        "Mirpur Road" => 0.550,
    ],
    "Mirpur Road" => [
        "Dhanmondi 32" => 1.400,
    ],
    "Dhanmondi 32" => [
        "Panthapath signal" => 0.950,
    ],
    "Panthapath signal" => [
        "UAP" => 0.500,
    ],
    "UAP" => [ /* goal */ ],
];

// ---------------- YOUR HEURISTICS h(n) (straight-line km to UAP) ----------
$h = [
    "Hatirpul-pukurpar"      => 1.050,
    "Greenlife hospital"     => 0.978,
    "Kathalbagan Bazar"      => 0.743,
    "Bir Uttam CR Dutta Road"=> 0.862,
    "Elephant Road"          => 1.780,
    "Mirpur Road"            => 1.810,
    "Dhanmondi 32"           => 1.190,
    "Panthapath signal"      => 0.492,
    "UAP"                    => 0.000,
];

// ---------------- START / GOAL --------------------------------------------
$START = "Hatirpul-pukurpar";
$GOAL  = "UAP";

// ---------------- A* IMPLEMENTATION ---------------------------------------
function astar(array $graph, array $h, string $start, string $goal): array
{
    // Init
    $nodes = array_keys($graph);
    foreach ($nodes as $n) {
        if (!array_key_exists($n, $h)) {
            throw new RuntimeException("Missing heuristic for node '$n'");
        }
    }
    if (!isset($graph[$start])) throw new RuntimeException("Start not in graph");
    if (!isset($graph[$goal]))  throw new RuntimeException("Goal not in graph");

    $g = [];           // best g(n)
    $parent = [];      // parent pointers
    $closed = [];      // closed set
    $bestF = [];       // current best f(n) for nodes in OPEN (not closed)

    foreach ($nodes as $n) {
        $g[$n] = INF;
        $parent[$n] = null;
    }
    $g[$start] = 0.0;

    // PQ: SplPriorityQueue is a max-heap, so negate priorities for min behavior
    $open = new SplPriorityQueue();
    $open->setExtractFlags(SplPriorityQueue::EXTR_DATA);

    $push = function(string $node) use ($open, $g, $h, &$bestF) {
        $f = $g[$node] + $h[$node];
        $priority = -$f - 1e-6 * $h[$node]; // tie-break with smaller h
        $open->insert($node, $priority);
        $bestF[$node] = $f; // track for fringe snapshot
    };

    $push($start);

    // For logging iterations
    $iterations = [];
    $expandedOrder = [];

    $formatFringe = function(array $bestF, array $closed): string {
        // list OPEN = nodes in bestF not in closed, sorted by f asc
        $openList = [];
        foreach ($bestF as $n => $f) {
            if (!isset($closed[$n])) $openList[$n] = $f;
        }
        asort($openList, SORT_NUMERIC);
        $parts = [];
        foreach ($openList as $n => $f) {
            $parts[] = "{$n}: " . number_format($f, 3);
        }
        return empty($parts) ? "—" : implode(", ", $parts);
    };

    $routeTo = function(string $node, array $parent): string {
        $path = [];
        for ($x = $node; $x !== null; $x = $parent[$x]) array_unshift($path, $x);
        return implode(" → ", $path);
    };

    while (!$open->isEmpty()) {
        $u = $open->extract();
        if (isset($closed[$u])) {
            continue; // lazy deletion
        }
        unset($bestF[$u]); // leaving OPEN
        $closed[$u] = true;
        $expandedOrder[] = $u;

        // Log iteration snapshot
        $iterations[] = [
            'expanded' => $u,
            'g' => $g[$u],
            'h' => $h[$u],
            'f' => $g[$u] + $h[$u],
            'route' => $routeTo($u, $parent),
            'open_after' => null,  // fill after neighbors processed
            'close_set' => null,   // fill below
        ];

        if ($u === $goal) {
            // finalize last snapshot fields
            $iterations[count($iterations)-1]['open_after'] = $formatFringe($bestF, $closed);
            $iterations[count($iterations)-1]['close_set']  = "{".implode(", ", $expandedOrder)."}";
            return [
                'path'      => explode(" → ", $routeTo($goal, $parent)),
                'cost'      => $g[$goal],
                'g'         => $g,
                'parent'    => $parent,
                'iterations'=> $iterations,
                'expanded'  => $expandedOrder,
                'bestF'     => $bestF,
                'closed'    => $closed,
            ];
        }

        // Relax neighbors
        foreach ($graph[$u] as $v => $w) {
            $tent = $g[$u] + $w;
            if ($tent < $g[$v]) {
                $g[$v] = $tent;
                $parent[$v] = $u;
                if (!isset($closed[$v])) {
                    $push($v);
                }
            }
        }

        // Complete current iteration snapshot (after neighbors)
        $iterations[count($iterations)-1]['open_after'] = $formatFringe($bestF, $closed);
        $iterations[count($iterations)-1]['close_set']  = "{".implode(", ", $expandedOrder)."}";
    }

    // No path
    return [
        'path'      => [],
        'cost'      => INF,
        'g'         => $g,
        'parent'    => $parent,
        'iterations'=> $iterations,
        'expanded'  => $expandedOrder,
        'bestF'     => $bestF,
        'closed'    => $closed,
    ];
}

// ---------------- RUN ------------------------------------------------------
$result = astar($graph, $h, $START, $GOAL);

// ---------------- PRINT HELPERS -------------------------------------------
function line() { echo str_repeat("-", 120).PHP_EOL; }
function fmt($x) { return number_format($x, 3); }

// ---------------- OUTPUT: ITERATION TABLE ---------------------------------
echo "A* Iterations (Start: {$GLOBALS['START']}, Goal: {$GLOBALS['GOAL']})".PHP_EOL;
line();
printf("%-4s | %-24s | %-7s | %-7s | %-7s | %-50s | %-s\n",
    "Itr", "Node Expanded", "g(n)", "h(n)", "f(n)", "Route (best-so-far to this node)", "Open Fringe after expansion  |  Close Fringe");
line();

foreach ($result['iterations'] as $i => $it) {
    $rowLeft = sprintf("%-4d | %-24s | %-7s | %-7s | %-7s | %-50s | ",
        $i+1,
        $it['expanded'],
        fmt($it['g']),
        fmt($it['h']),
        fmt($it['f']),
        $it['route']
    );
    $rowRight = $it['open_after']."  |  ".$it['close_set'];
    echo $rowLeft.$rowRight.PHP_EOL;
}
line();
echo PHP_EOL;

// ---------------- OUTPUT: FINAL BEST-SO-FAR FOR EVERY NODE ----------------
echo "Final best-so-far to EVERY node (g, h, f, route)".PHP_EOL;
line();
printf("%-24s | %-7s | %-7s | %-7s | %-s\n", "Node", "g(n)", "h(n)", "f(n)", "Route");
line();

$allNodes = array_keys($graph);
sort($allNodes);
foreach ($allNodes as $n) {
    $g = $result['g'][$n];
    $hval = $h[$n];
    $f = $g + $hval;

    // reconstruct best-known route for node n
    $route = [];
    $cur = $n;
    $seenGuard = 0;
    while ($cur !== null && $seenGuard < 100) {
        array_unshift($route, $cur);
        $cur = $result['parent'][$cur];
        $seenGuard++;
    }
    if ($seenGuard >= 100) { $route = [$n]; } // guard against cycles (shouldn't happen)

    printf("%-24s | %-7s | %-7s | %-7s | %s\n",
        $n,
        is_infinite($g) ? "INF" : fmt($g),
        fmt($hval),
        is_infinite($g) ? "INF" : fmt($f),
        implode(" → ", $route)
    );
}
line();
echo PHP_EOL;

// ---------------- OUTPUT: f(n) SUMMARY ------------------------------------
echo "f(n) summary (all nodes)".PHP_EOL;
line();
printf("%-24s | %-7s | %-7s | %-7s\n", "Node", "g(n)", "h(n)", "f(n)");
line();
foreach ($allNodes as $n) {
    $g = $result['g'][$n];
    $f = $g + $h[$n];
    printf("%-24s | %-7s | %-7s | %-7s\n",
        $n,
        is_infinite($g) ? "INF" : fmt($g),
        fmt($h[$n]),
        is_infinite($g) ? "INF" : fmt($f)
    );
}
line();

// ---------------- OUTPUT: OPTIMAL PATH ------------------------------------
if (!empty($result['path'])) {
    echo "Optimal Path: ".implode(" → ", $result['path']).PHP_EOL;
    echo "Total Cost (km): ".fmt($result['cost']).PHP_EOL;
} else {
    echo "No path found.".PHP_EOL;
}
