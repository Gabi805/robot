from math import fabs
import math


def get_distance(x1: float, y1: float, x2: float, y2: float) -> float:
    """
    :param x1: point 1 x
    :param y1: point 1 y
    :param x2: point 2 x
    :param y2: point 2 y
    :return: distance between point 1 and 2
    """
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)


def get_angle_radius(x: float, y: float) -> float:
    """
    :param x: radius x
    :param y: radius y
    :return: angle in radians
    """
    return math.atan2(y, x)


def in_tolerance(set_point: float, current_position: float, tolerance: float) -> bool:
    return fabs(set_point - current_position) < tolerance

def at_tolerance(set_point: float, current_point: float, tolerance: float) -> bool:
    return abs(set_point - current_point) <= tolerance