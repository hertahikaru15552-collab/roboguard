"""ASTM E1049-85 rainflow for a finite, open history, with unbinned cycle values."""
from dataclasses import dataclass
from math import isfinite
from typing import Iterable, Iterator, NamedTuple


class Point(NamedTuple):
    index: int
    value: float


@dataclass(frozen=True)
class Cycle:
    range: float
    mean: float
    count: float
    start: int
    end: int

    @property
    def amplitude(self) -> float:
        return self.range / 2


def turning_points(values: Iterable[float]) -> Iterator[Point]:
    """Endpoints and strict reversals; use the first sample of an interior plateau."""
    previous = None
    rising = None
    for index, sample in enumerate(values):
        value = float(sample)
        if not isfinite(value):
            raise ValueError(f"nonfinite load at sample {index}")
        point = Point(index, value)
        if previous is None:
            previous = point
            yield point
        elif value != previous.value:
            going_up = value > previous.value
            if rising is not None and going_up != rising:
                yield previous
            previous = point
            rising = going_up
    if rising is not None:
        yield Point(index, previous.value)


def _cycle(left: Point, right: Point, count: float) -> Cycle:
    return Cycle(abs(right.value - left.value), left.value/2 + right.value/2,
                 count, left.index, right.index)


def rainflow(values: Iterable[float]) -> Iterator[Cycle]:
    """Emit closed inner cycles and the boundary half cycles of one record."""
    stack = []
    for point in turning_points(values):
        stack.append(point)
        while len(stack) >= 3:
            b, c, d = stack[-3:]
            middle = abs(b.value - c.value)
            if abs(c.value - d.value) < middle:
                break
            if len(stack) == 3:
                # B is the open start: B-C has only one observed traversal.
                yield _cycle(b, c, 0.5)
                del stack[0]
            else:
                a = stack[-4]
                if abs(a.value - b.value) < middle:
                    break
                yield _cycle(b, c, 1.0)
                del stack[-3:-1]
    for left, right in zip(stack, stack[1:]):
        yield _cycle(left, right, 0.5)
