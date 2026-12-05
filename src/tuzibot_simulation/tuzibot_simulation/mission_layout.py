"""从兔棚 SDF 提取笼位、工作线及单端补料路线。"""

from dataclasses import dataclass
from math import pi


@dataclass(frozen=True)
class Stop:
    x: float
    y: float
    heading: float
    reverse: bool = False
    action: str = ''
    label: str = ''
    speed: float = 0.65


REFILL_PORT_X = 0.26


def xy(element):
    return tuple(map(float, element.findtext('pose').split()[:2]))


def plan(world):
    floor = world.find("model[@name='barn_shell']/link")
    station = world.find("model[@name='refill_and_charge_station']")
    station_x, dock_y = xy(station)
    dock_x = station_x + xy(station.find("link/visual[@name='refill_spout']"))[0] + REFILL_PORT_X
    cross_x = station_x + 1.08
    start = Stop(dock_x, dock_y, pi)
    stops = [Stop(cross_x, dock_y, pi, True, speed=0.22)]
    y = dock_y
    racks = [m for m in world.findall('model') if m.get('name').startswith('cage_row_')]
    for row, rack in enumerate(racks, 1):
        for face, side in (('neg', -1), ('pos', 1)):
            aisle = row if side < 0 else row - 1
            guide = 'pos_yellow' if side < 0 else 'neg_blue'
            line = floor.find(f"visual[@name='aisle_{aisle}_{guide}']")
            lane = xy(line)[1]
            heading = 0.0 if side < 0 else pi
            stops.append(Stop(cross_x, lane, pi / 2 if lane > y else -pi / 2))
            y = lane
            jobs = []
            for bay in rack.findall('link'):
                if not bay.get('name').startswith('bay_'):
                    continue
                name = bay.get('name')
                index = int(name.split('_')[1])
                fixture = bay.find(f"visual[@name='{name}_{face}_l2_square_bottom']")
                label = f'R{row} {face.upper()}'
                jobs.append((xy(fixture)[0], f'{label} B{index+1} UPPER'))
                if index % 2 == 0:
                    divider = bay.find(f"visual[@name='{name}_{face}_l1_shared_divider_top']")
                    center = xy(divider)[0]
                    jobs.extend(((center - 0.04, f'{label} B{index+1} LOWER'),
                                 (center + 0.04, f'{label} B{index+2} LOWER')))
            for x, label in sorted(jobs):
                stops.append(Stop(x, lane, heading, side > 0, 'feed', label))
            stops.append(Stop(cross_x, lane, heading, side < 0))
        stops.append(Stop(cross_x, dock_y, pi / 2 if dock_y > y else -pi / 2))
        stops.append(Stop(dock_x, dock_y, pi, action='refill', label=f'ROW {row} REFILL', speed=0.18))
        y = dock_y
        if row < len(racks):
            stops.append(Stop(cross_x, dock_y, pi, True, speed=0.22))
    return start, stops
