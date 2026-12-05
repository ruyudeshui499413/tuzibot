"""用棚舍参数生成工作线、笼位目标和料站泊位。单位为米。"""

from dataclasses import dataclass, field
from math import pi


EAST, NORTH, WEST, SOUTH = 0.0, pi / 2, pi, -pi / 2
WORK_SETBACK = 0.375
REFILL_PORT = 0.26
HEADLAND = 2.20
CROSS_OFFSET = 0.90
DOCK_OFFSET = 1.50


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Station:
    name: str
    end: str
    aisle: int


@dataclass(frozen=True)
class Layout:
    rows: int = 2
    tiers: int = 2
    bays: int = 20
    pitch: float = 0.40
    aisle: float = 1.20
    rack_depth: float = 2.10
    stations: tuple = field(default_factory=lambda: (Station('料仓 A', 'near', 0),))

    def __post_init__(self):
        for value, lower, upper, label in (
            (self.rows, 2, 4, '双面笼列数'), (self.tiers, 1, 4, '层数'), (self.bays, 20, 200, '每排每层笼位数'),
        ):
            if type(value) is not int or not lower <= value <= upper:
                raise ValueError(f'{label}必须为 {lower} 至 {upper} 的整数')
        for value, lower, upper, label in (
            (self.pitch, 0.25, 2.0, '笼位节距'), (self.aisle, 1.0, 3.0, '过道净宽'),
            (self.rack_depth, 0.60, 3.5, '双面笼架外宽'),
        ):
            if not isinstance(value, (int, float)) or not lower <= value <= upper:
                raise ValueError(f'{label}必须在 {lower} 至 {upper} m')
        names, slots = set(), set()
        for station in self.stations:
            if (not station.name.strip() or station.name in names
                    or type(station.aisle) is not int or not 0 <= station.aisle <= self.rows
                    or station.end not in ('near', 'far') or (station.end, station.aisle) in slots):
                raise ValueError('料站名称和位置须唯一，过道编号从 0 到双面笼列数')
            names.add(station.name)
            slots.add((station.end, station.aisle))

    @classmethod
    def from_dict(cls, data):
        settings = dict(data)
        if 'stations' in settings:
            settings['stations'] = tuple(Station(**entry) for entry in settings['stations'])
        return cls(**settings)

    @property
    def length(self):
        return self.bays * self.pitch

    @property
    def width(self):
        return self.rows * self.rack_depth + (self.rows + 1) * self.aisle

    @property
    def row_count(self):
        return 2 * self.rows

    @property
    def head_end(self):
        return self.stations[0].end if self.stations else 'near'

    def head_view(self, x, y):
        """将地图坐标换成离棚头、离左墙的距离，同一变换可逆。"""
        return (self.length - x, y) if self.head_end == 'far' else (x, self.width - y)

    @property
    def crosses(self):
        return -CROSS_OFFSET, self.length + CROSS_OFFSET

    def aisle_bounds(self, index):
        bottom = index * (self.rack_depth + self.aisle)
        return bottom, bottom + self.aisle

    def rack_bounds(self, row):
        bottom = self.aisle_bounds(row - 1)[1]
        return bottom, bottom + self.rack_depth

    def lanes(self):
        for row in range(1, self.rows + 1):
            bottom, top = self.rack_bounds(row)
            yield row, 'south', bottom - WORK_SETBACK
            yield row, 'north', top + WORK_SETBACK

    def logical_row(self, column, face):
        south_index = 2 * column - (face == 'south')
        return self.row_count + 1 - south_index if self.head_end == 'near' else south_index

    def logical_bay(self, bay):
        """棚头编号与地图 X 递增编号互换。"""
        return self.bays + 1 - bay if self.head_end == 'far' else bay

    def cage_pose(self, row, tier, bay):
        if (any(type(v) is not int for v in (row, tier, bay))
                or not 1 <= row <= self.row_count or not 1 <= tier <= self.tiers
                or not 1 <= bay <= self.bays):
            raise ValueError('笼位编号超出地图范围')
        south_index = self.row_count + 1 - row if self.head_end == 'near' else row
        column = (south_index + 1) // 2
        face = 'south' if south_index % 2 else 'north'
        return self.face_pose(column, face, self.logical_bay(bay))

    def face_pose(self, column, face, bay):
        bottom, top = self.rack_bounds(column)
        y, yaw = (bottom - WORK_SETBACK, EAST) if face == 'south' else (top + WORK_SETBACK, WEST)
        return Pose((bay - 0.5) * self.pitch, y, yaw)

    def station_pose(self, station):
        low, high = self.aisle_bounds(station.aisle)
        # 靠墙过道的料站稍向棚内侧移，给进入泊位前的转向留空间。
        y = min(self.width - 0.68, max(0.68, (low + high) / 2))
        if station.end == 'near':
            return Pose(-DOCK_OFFSET, y, WEST)
        return Pose(self.length + DOCK_OFFSET, y, EAST)

    def target_pose(self, target):
        if target['kind'] == 'cage':
            row, tier, bay = (target[key] for key in ('row', 'tier', 'bay'))
            if 'face' in target:
                # 已发出的旧请求使用笼列加笼面，沿地图 +X 对笼位编号。
                face = target['face']
                if type(row) is not int or not 1 <= row <= self.rows or face not in ('south', 'north'):
                    raise ValueError('旧版笼列或笼面超出地图范围')
                row, bay = self.logical_row(row, face), self.logical_bay(bay) if type(bay) is int else bay
            return self.cage_pose(row, tier, bay)
        if target['kind'] == 'station':
            station = next((s for s in self.stations if s.name == target['name']), None)
            if station:
                return self.station_pose(station)
            raise ValueError('地图中没有这个料站')
        raise ValueError('目标须为笼位或料站')
