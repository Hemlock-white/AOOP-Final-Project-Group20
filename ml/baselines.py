"""Non-learning comparison policies, same interface as the BC policy:
    policy(obs, env) -> action

all_hexapod  : shortest-time path with mode fixed to HEXAPOD (Dijkstra, no morph)
rule_n(N)    : walk the hexapod path; morph to shell when the next N cells
               along it are SMOOTH, morph back before a non-smooth cell
"""


def all_hexapod(grid, start, goal, table):
    raise NotImplementedError


def rule_n(n):
    raise NotImplementedError
