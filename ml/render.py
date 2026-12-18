"""Draw a map and a trajectory (colour = mode). Used by every stage.

draw(grid, states, goal, title, path)  -> PNG
animate(grid, states, goal, path)      -> GIF (optional)
Colours: terrain in greys/browns, hexapod path blue, shell path orange,
morph points as stars.
"""

import matplotlib.pyplot as plt


def draw(grid, states, goal, title, path):
    raise NotImplementedError


def animate(grid, states, goal, path):
    raise NotImplementedError
