# SPDX-License-Identifier: Apache-2.0
"""Splits a layer of the kernel into a chain of crates, each small enough for the prover to hold.

Each part goes above all that it uses, so the crates come from one order of the parts. Every part first gets a
height: one more than what it uses, on average, and near the rest of its module and near its type. The parts are
taken in that order, as far as their uses allow. Then each crate ends at the minimum cut close to its size that
keeps modules whole and methods with their types.
"""

import collections
import heapq

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import breadth_first_order, maximum_flow
from scipy.sparse.linalg import cg

INFINITE = 10**8
# What it costs to take a line from its module, in lines that the crate's end moves by; and what it costs to
# take a method from its type.
MODULE = 5
METHOD = 500
# How hard a module pulls its parts to one height.
SPRING = 100
# Capacities are whole numbers, so they count tenths of a line.
SCALE = 10
# When no cut leaves a crate this full, modules and methods count for less.
FULL = 0.7


class Layer:
    """The parts of a layer, with those that have to stay together as one node."""

    def __init__(self, units, size, uses, methods, groups, components):
        """`uses` has the parts that each one uses, `methods` pairs of a type and its method, and `groups` the
        representative of each part that has to stay with others."""
        inside = set(units)
        place = {unit: groups.get(unit, unit) for unit in units}
        edges = collections.defaultdict(set)
        for unit in units:
            edges[place[unit]].update(place[to] for to in uses.get(unit, ()) if to in inside and place[to] != place[unit])
        circles = components(edges, sorted(set(place.values())))
        number = {node: at for at, circle in enumerate(circles) for node in circle}
        self.node = {unit: number[place[unit]] for unit in units}
        self.count = len(circles)
        self.weight = np.zeros(self.count)
        modules = {module: at for at, module in enumerate(sorted({unit[0] for unit in units}))}
        self.modules = len(modules)
        self.share = collections.Counter()
        for unit in units:
            lines = max(size[unit], 0.2)
            self.weight[self.node[unit]] += lines
            self.share[self.node[unit], modules[unit[0]]] += lines
        self.uses = sorted({(number[a], number[b]) for a, targets in edges.items() for b in targets if number[a] != number[b]})
        self.methods = collections.Counter(
            (self.node[owner], self.node[method])
            for owner, method in methods
            if owner in inside and method in inside and self.node[owner] != self.node[method]
        )

    def heights(self):
        """The heights that satisfy the uses and the pulls best, by least squares."""
        size = self.count + self.modules
        rows, columns, values, right = [], [], [], np.zeros(size)
        diagonal = np.full(size, 1e-6)

        def pull(a, b, strength, apart):
            diagonal[a] += strength
            diagonal[b] += strength
            rows.extend((a, b))
            columns.extend((b, a))
            values.extend((-strength, -strength))
            right[a] += strength * apart
            right[b] -= strength * apart

        used = collections.Counter(user for user, _ in self.uses)
        for user, to in self.uses:
            pull(user, to, (min(self.weight[user], self.weight[to]) / used[user]) ** 0.5, 1)
        for (node, module), lines in self.share.items():
            pull(node, self.count + module, SPRING * lines**0.5, 0)
        for owner, method in self.methods:
            pull(owner, method, 2, 0)
        every = list(range(size))
        matrix = csr_matrix((values + list(diagonal), (rows + every, columns + every)), shape=(size, size))
        return cg(matrix, right, rtol=1e-6, maxiter=3000)[0]

    def positions(self):
        """How many lines come before the middle of each node, in an order that has the used ones first."""
        height = self.heights()
        waits, users = collections.Counter(), collections.defaultdict(list)
        for user, to in self.uses:
            waits[user] += 1
            users[to].append(user)
        ready = [(height[node], node) for node in range(self.count) if not waits[node]]
        heapq.heapify(ready)
        position, before = np.empty(self.count), 0
        while ready:
            _, node = heapq.heappop(ready)
            position[node] = before + self.weight[node] / 2
            before += self.weight[node]
            for user in users[node]:
                waits[user] -= 1
                if not waits[user]:
                    heapq.heappush(ready, (height[user], user))
        return position

    def below(self, end, position, taken, most, ease):
        """The nodes of the crates up to the one that ends near `end` lines: what is `taken` is among them."""
        source, sink = self.count + self.modules, self.count + self.modules + 1
        capacity = collections.defaultdict(int)
        for node in range(self.count):
            if taken[node]:
                capacity[source, node] += INFINITE
                continue
            pull = self.weight[node] * min(3, max(-3, (end - position[node]) / (most / 2)))
            if pull > 0:
                capacity[source, node] += int(pull * SCALE)
            else:
                capacity[node, sink] += int(-pull * SCALE)
        for user, to in self.uses:
            capacity[user, to] += INFINITE
        for (node, module), lines in self.share.items():
            cost = int(ease * MODULE * lines * SCALE) + 1
            capacity[node, self.count + module] += cost
            capacity[self.count + module, node] += cost
        for (owner, method), number in self.methods.items():
            capacity[owner, method] += int(max(1, ease**0.5 * METHOD * number * SCALE))
        ends = list(capacity)
        flows = np.array([min(capacity[it], INFINITE) for it in ends], dtype=np.int32)
        matrix = csr_matrix((flows, ([a for a, _ in ends], [b for _, b in ends])), shape=(sink + 1, sink + 1))
        rest = matrix - maximum_flow(matrix, source, sink).flow
        rest.data[rest.data < 0] = 0
        rest.eliminate_zeros()
        reached = np.zeros(sink + 1, bool)
        reached[breadth_first_order(rest, source, return_predecessors=False)] = True
        return reached[: self.count]

    def split(self, sizes):
        """The number of each part's crate, from 0, where none but a larger circle has more lines than `sizes` has for
        it, or than its last number."""
        position = self.positions()
        crate = np.zeros(self.count, int)
        taken, number = np.zeros(self.count, bool), 0
        while self.weight[~taken].sum() > (most := sizes[min(number, len(sizes) - 1)]) * 1.02:
            before = self.weight[taken].sum()
            best, found, high = None, 0, 0
            for ease in (1, 0.5, 0.25, 0.12, 0.06, 0.03, 0.01):
                low, high = before, before + 3 * most
                for _ in range(8):
                    end = (low + high) / 2
                    nodes = self.below(end, position, taken, most, ease)
                    lines = self.weight[nodes].sum() - before
                    if lines <= most:
                        low = end
                        if lines > found:
                            best, found = nodes, lines
                    else:
                        high = end
                if found >= most * FULL:
                    break
            if found < most * 0.1:
                # A circle is larger than a crate should be. It gets one of its own.
                best = self.below(high, position, taken, most, ease)
            crate[best & ~taken] = number
            taken |= best
            number += 1
        crate[~taken] = number
        return {unit: int(crate[node]) for unit, node in self.node.items()}
