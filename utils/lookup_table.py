import numpy as np

import utils.math_util
from consts.field_consts import FieldConsts


X = FieldConsts.Hub.hub_middle_x
Y = FieldConsts.Hub.hub_middle_y

dists = np.array([0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0])
vals = np.array([0.0, 5.0, 10.0, 20.0, 30.0, 40.0, 50.0])


def lookup_from_xy(x: float, y: float) -> float:
    """
    :param x: x coordinate of robot
    :param y: y coordinate of robot
    :return: the power that needs to be to shoot into HUB
    """
    d = math_util.get_distance(x, y, X, Y)
    return np.interp(d, dists, vals)
