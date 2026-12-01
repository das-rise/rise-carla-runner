from math import acos, pi, sqrt
from typing import Generator, List, NamedTuple, Tuple

import carla

from rirun.utils import carla_tools


class CarlaTrajectoryPoint(NamedTuple):
    transform: carla.Transform
    time: float
    speed: float


class TrajectoryPoint(NamedTuple):
    x: float
    y: float
    time: float
    heading: float
    speed: float


class Trajectory:
    def __init__(self, bare_route: List[Tuple]) -> None:
        """
        Create an instance of Trajectory containing a bare route.

        Args:
            bare_route (List[Tuple):   A route passed as a list of (x=easting, y=northing, time s, [heading deg], [speed km/h]) tuples
        """
        if len(bare_route) == 0:
            raise ValueError(
                "Bare route is empty; a trajectory needs at least one point."
            )

        self._x = []
        self._y = []
        self._t = []
        self._h = []
        self._s = []
        self._len_trajectory = 0

        num_fields = len(bare_route[0])

        if num_fields == 3:
            # No headings, no speeds
            self._has_headings = False
            self._has_speeds = False

            for x, y, t in bare_route:
                self._x.append(x)
                self._y.append(y)
                self._t.append(t)
                self._len_trajectory += 1

        elif num_fields == 4:
            # Has headings, no speeds
            self._has_headings = True
            self._has_speeds = False

            for x, y, t, h in bare_route:
                self._x.append(x)
                self._y.append(y)
                self._t.append(t)
                self._h.append(h)
                self._len_trajectory += 1

        elif num_fields == 5:
            # Has headings, has speeds
            self._has_headings = True
            self._has_speeds = True

            for x, y, t, h, s in bare_route:
                self._x.append(x)
                self._y.append(y)
                self._t.append(t)
                self._h.append(h)
                self._s.append(s)
                self._len_trajectory += 1

        else:
            raise ValueError(
                f"Bare route has invalid number of fields ({num_fields}). Expected 3, 4 or 5."
            )

        for i in range(1, self._len_trajectory):
            if self._t[i] <= self._t[i - 1]:
                raise ValueError(
                    f"Bare route times are not strictly increasing at index {i} "
                    f"({self._t[i - 1]} -> {self._t[i]})."
                )

    def get_trajectory(self) -> Generator[TrajectoryPoint, None, None]:
        """
        Return a generator over the entire trajectory, consisting of named tuples
        """
        for i in range(self._len_trajectory):
            yield TrajectoryPoint(
                self._x[i],
                self._y[i],
                self._t[i],
                self._h[i] if self._has_headings else None,
                self._s[i] if self._has_speeds else None,
            )

    def get_carla_trajectory(self) -> Generator[CarlaTrajectoryPoint, None, None]:
        """
        Return a generator over the entire trajectory, consisting of carla.Transform, timestamps, and speeds
        """
        for i in range(self._len_trajectory):
            yield CarlaTrajectoryPoint(
                carla.Transform(
                    carla.Location(self._x[i], self._y[i], 0),
                    carla.Rotation(0, self._h[i] if self._has_headings else None, 0),
                ),
                self._t[i],
                self._s[i] if self._has_speeds else None,
            )

    def apply_carla_coord_conversion(self) -> None:
        """
        Apply the shift from y -> -y (inverting the northing) that is required for correct translation to Carla.
        """
        self._y = [-y for y in self._y]

    def apply_offset(self, x_offset: float, y_offset: float) -> None:
        """
        Shift all trajectory coordinates by the given offsets.
        Use this to undo a coordinate origin shift applied during data extraction
        (e.g. the --offset argument of savant2rirun) before calling apply_carla_coord_conversion.

        Args:
            x_offset (float): Value to add to all x coordinates.
            y_offset (float): Value to add to all y coordinates.
        """
        self._x = [x + x_offset for x in self._x]
        self._y = [y + y_offset for y in self._y]

    def add_headings(self, headings: List[carla.Rotation]) -> None:
        """
        Add headings to a trajectory.

        Args:
            headings (List[carla.Rotation]): The current heading in the trajectory
        """
        assert len(headings) == self._len_trajectory, (
            f"Number of headings [{len(headings)}] does not equal length of trajectory [{self._len_trajectory}]"
        )
        self._h = []
        for h in headings:
            self._h.append(h)
        self._has_headings = True

    def add_speeds(self, speeds: List[float]) -> None:
        """
        Add speeds to a trajectory.

        Args:
            speeds (List[float]): The current speed in the trajectory in km/h
        """
        assert len(speeds) == self._len_trajectory, (
            f"Number of speeds [{len(speeds)}] does not equal length of trajectory [{self._len_trajectory}]"
        )
        self._s = []
        for s in speeds:
            self._s.append(s)
        self._has_speeds = True

    def gen_speeds(self) -> None:
        """
        Generate the speed values in km/h by calculating them from the bare route.
        """
        assert not self._has_speeds, "Already has speeds, will not overwrite."

        def speed_kmh(
            x1: float, y1: float, t1: float, x2: float, y2: float, t2: float
        ) -> float:
            return sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2) / (t2 - t1) * 3.6

        speeds = []
        speeds.append(None)
        traj_curr = self.get_trajectory()
        traj_next = self.get_trajectory()

        traj_point_curr = None
        traj_point_next = None

        while True:
            try:
                traj_point_next = next(traj_next)
                if traj_point_curr is None:
                    traj_point_curr = next(traj_curr)
                    continue

                speed = speed_kmh(
                    traj_point_curr.x,
                    traj_point_curr.y,
                    traj_point_curr.time,
                    traj_point_next.x,
                    traj_point_next.y,
                    traj_point_next.time,
                )
                speeds.append(speed)
                traj_point_curr = next(traj_curr)

            except StopIteration:
                break

        speeds[0] = speeds[1]

        self.add_speeds(speeds)

    def gen_headings(self, mode: str = "straight") -> None:
        """
        Generate the headings by calculating them from the bare route.
        Args:
            mode (str): The mode to use for heading generation. "straight" (default): Calculate headings based on the angle between the current and the next trajectory point. "spline": Create a spline curve over the trajectory to generate heading angles.
        """
        assert mode in ["straight", "spline"], (
            f"Invalid mode {mode} for heading generation. Expected 'straight' or 'spline'."
        )

        if mode == "straight":

            def get_angle(x1: float, y1: float, x2: float, y2: float) -> float:
                """
                Calculate the yaw (in Carla lingo) as the angle in the plane relative to the x-axis
                """
                vector = [x2 - x1, y2 - y1]
                vector_len = sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
                unit = [1, 0]
                angle_rad = acos(
                    (vector[0] * unit[0] + vector[1] * unit[1]) / vector_len
                )
                angle_deg = angle_rad * 180 / pi
                if vector[1] < 0:  # correct for vectors in the left half plane
                    angle_deg = 360 - angle_deg
                return angle_deg

            headings = []
            headings.append(None)
            traj_curr = self.get_trajectory()
            traj_next = self.get_trajectory()

            traj_point_curr = None
            traj_point_next = None

            placeholder_is_active = False
            placeholder = "placeholder"
            while True:
                try:
                    traj_point_next = next(traj_next)
                    if traj_point_curr is None:
                        pass

                    elif (
                        traj_point_curr.x == traj_point_next.x
                        and traj_point_curr.y == traj_point_next.y
                    ):
                        # in this case, the vehicle is stationary and we set a placeholder
                        headings.append(placeholder)
                        placeholder_is_active = True

                    else:
                        heading = get_angle(
                            traj_point_curr.x,
                            traj_point_curr.y,
                            traj_point_next.x,
                            traj_point_next.y,
                        )
                        headings.append(heading)

                        if placeholder_is_active:
                            # that means that the vehicle was stationary until now. In that case, replace all headings of the just-ended stationary phase with the current heading
                            for i, h in enumerate(headings):
                                if h == placeholder:
                                    headings[i] = heading
                            placeholder_is_active = False

                    traj_point_curr = next(traj_curr)

                except StopIteration:
                    break

            headings[0] = headings[1]
            self.add_headings(headings)

        elif mode == "spline":
            import scipy.interpolate as interpolate

            # Remove consecutive duplicate points, tracking original indices
            dedup_x = [self._x[0]]
            dedup_y = [self._y[0]]
            dedup_indices = [0]
            for i in range(1, self._len_trajectory):
                if self._x[i] != self._x[i - 1] or self._y[i] != self._y[i - 1]:
                    dedup_x.append(self._x[i])
                    dedup_y.append(self._y[i])
                    dedup_indices.append(i)

            if len(dedup_x) <= 3:
                self.gen_headings(mode="straight")
                return

            tck, u = interpolate.splprep([dedup_x, dedup_y], k=3, s=100)
            dx, dy = interpolate.splev(u, tck, der=1)

            # Compute headings for deduplicated points
            dedup_headings = []
            for dxi, dyi in zip(dx, dy):
                vec_len = sqrt(dxi**2 + dyi**2)
                angle_rad = acos(dxi / vec_len)
                angle_deg = angle_rad * 180 / pi
                if dyi < 0:
                    angle_deg = 360 - angle_deg
                dedup_headings.append(angle_deg)

            # Expand back: duplicates get the same heading as the kept point
            headings = [None] * self._len_trajectory
            for j, orig_idx in enumerate(dedup_indices):
                headings[orig_idx] = dedup_headings[j]
            for i in range(self._len_trajectory):
                if headings[i] is None:
                    headings[i] = headings[i - 1]

            self.add_headings(headings)

    def plot(self, world: carla.World) -> None:
        """
        Visualize the trajectory in the world

        Args:
            world (carla.World):    The Carla world in which to plot the trajectory.
        """
        for trafo, _, _ in self.get_carla_trajectory():
            loc = trafo.location
            loc.z += 0.2
            carla_tools.highlight_location(world, loc)
