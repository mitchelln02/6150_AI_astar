from heuristics.heuristic1 import h1
from heuristics.heuristic2 import h2
#from search.a_star_iterative import astar_iterative
import numpy as np

initial_states = [
    [
        [1,2,3],
        [7,4,5],
        [6,8,0]
    ],
    [
        [2,8,1],
        [3,4,6],
        [7,5,0]
    ],
    [
        [7,2,4],
        [5,0,6],
        [8,3,1]
    ],
    [
        [1,2,3],
        [4,8,0],
        [7,6,5]
    ]
]

goal_states = [
    [
        [1,2,3],
        [8,6,4],
        [7,5,0]
    ],
    [
        [3,2,1],
        [8,0,4],
        [7,5,6]
    ],
    [
        [1,2,3],
        [4,5,6],
        [7,8,0]
    ],
    [
        [1,2,3],
        [4,5,6],
        [7,8,0]
    ]
]




